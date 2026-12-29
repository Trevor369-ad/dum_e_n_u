#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <moveit_task_constructor_msgs/msg/solution.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>
#include <vector>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("move_arm_sequence");
namespace mtc = moveit::task_constructor;

namespace
{
// Id of the step the current thread (= one arm's lane) is executing; used to attach messages to steps.
thread_local int g_step_id = -1;

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}

std::vector<std::string> splitString(const std::string& s, char delim)
{
  std::vector<std::string> out;
  std::string item;
  std::istringstream iss(s);
  while (std::getline(iss, item, delim)) out.push_back(item);
  return out;
}

bool isArm(const std::string& a)
{
  return a == "dum_u" || a == "dum_e";
}

std::string substArm(std::string pattern, const std::string& arm)
{
  const std::string key = "{arm}";
  size_t pos;
  while ((pos = pattern.find(key)) != std::string::npos) pattern.replace(pos, key.size(), arm);
  return pattern;
}

bool toVec3(const rclcpp::Parameter& p, Eigen::Vector3d& out)
{
  std::vector<double> v;
  if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    v = p.as_double_array();
  } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    for (auto i : p.as_integer_array()) v.push_back(static_cast<double>(i));
  } else {
    return false;
  }
  if (v.size() != 3) return false;
  out = Eigen::Vector3d(v[0], v[1], v[2]);
  return true;
}

// ---- minimal JSON helpers (the UI messages are small and flat) ----
std::string jesc(const std::string& s)
{
  std::string o;
  for (unsigned char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) {
          char b[8];
          std::snprintf(b, sizeof b, "\\u%04x", c);
          o += b;
        } else {
          o += static_cast<char>(c);
        }
    }
  }
  return o;
}

std::string jstr(const std::string& s)
{
  return "\"" + jesc(s) + "\"";
}

std::string jvec(const Eigen::Vector3d& v)
{
  std::ostringstream o;
  o << std::setprecision(6) << "[" << v.x() << "," << v.y() << "," << v.z() << "]";
  return o.str();
}

struct Step
{
  enum class Type { MOVE, OPEN, CLOSE, DELAY, HOME, DOCK, SIGNAL, WAIT_FOR };
  Type type = Type::MOVE;
  int id = -1;         // position in the expanded sequence, used by the UI
  std::string text;    // original line, for logs
  std::string arm;     // explicit arm from the yaml ("" = not given)
  std::string lane;    // resolved arm that executes this step
  std::string target;  // object key or "xyz", for logs
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
  double dz = 0.0;
  double seconds = 0.0;
  std::string event;        // signal / wait_for
  bool all = false;         // home all / dock all
  bool dock_first = false;  // wait_for ... dock
};

struct StepStatus
{
  std::string text;
  std::string lane;
  std::string state;  // pending | running | waiting | done | failed | skipped
  std::string msg;
};

struct Zone
{
  Eigen::Vector3d min = Eigen::Vector3d::Zero();
  Eigen::Vector3d max = Eigen::Vector3d::Zero();
  std::string holder;  // arm currently occupying the zone ("" = free)
};

std::chrono::steady_clock::time_point deadlineIn(double seconds)
{
  return std::chrono::steady_clock::now() +
         std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}
}  // namespace

class MoveArmSequenceNode
{
public:
  explicit MoveArmSequenceNode(const rclcpp::NodeOptions& options)
    : node_{ std::make_shared<rclcpp::Node>("move_arm_sequence", options) }
  {
    auto declare = [&](const std::string& name, auto default_value) {
      using T = decltype(default_value);
      if (!node_->has_parameter(name)) node_->declare_parameter<T>(name, default_value);
    };

    declare("sequence", std::vector<std::string>{});
    declare("selection_use_z", false);
    declare("stop_on_failure", true);   // a failed step aborts every lane
    declare("inter_step_delay", 0.0);   // extra pause after every step of a lane [s]
    declare("execute", true);           // false = plan only
    declare("wait_timeout", 300.0);     // max time a lane waits for an event [s]
    declare("zone_wait_timeout", 300.0);

    // UI support
    declare("start_paused", false);            // hold every lane before its first step until 'resume'
    declare("keep_alive_after_finish", true);  // keep the node (and its status topic) up after the sequence ends

    // How trajectories reach the robot. Direct execution is what allows both arms to move at once.
    declare("direct_execution", true);
    declare("arm_trajectory_action", std::string("/{arm}_manipulator_controller/follow_joint_trajectory"));
    declare("hand_action", std::string("/{arm}_hand_controller/gripper_cmd"));
    declare("gripper_max_effort", 0.0);
    declare("gripper_timeout", 10.0);
    declare("exec_timeout_margin", 10.0);
    declare("settle_time", 0.3);        // pause after each execution so joint_states catch up [s]

    declare("tool_roll", 0.0);
    declare("tool_pitch", M_PI);
    declare("tool_yaw", 0.0);
    declare("tool_yaw_auto", true);
    declare("rpy_in_degrees", false);

    declare("ik_offset_x", 0.0);
    declare("ik_offset_y", 0.0);
    declare("ik_offset_z", 0.0);
    declare("ik_roll", 0.0);
    declare("ik_pitch", 0.0);
    declare("ik_yaw", 0.0);

    declare("ik_timeout", 0.2);
    declare("ik_max_solutions", 12);
    declare("ik_min_solution_distance", 0.01);

    declare("connect_timeout", 15.0);
    declare("max_velocity_scaling", 0.5);
    declare("max_acceleration_scaling", 0.5);
    declare("plan_attempts", 5);

    declare("hand_open_pose", std::string("open"));
    declare("hand_close_pose", std::string("close"));
    declare("ready_pose", std::string("ready"));

    declare("ground_enabled", false);
    declare("ground_top_z", -0.001);
    declare("ground_size_xy", 2.0);
    declare("ground_thickness", 0.02);
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface()
  {
    return node_->get_node_base_interface();
  }

  bool keepAlive() const
  {
    return node_->get_parameter("keep_alive_after_finish").as_bool();
  }

  void setupPlanningScene()
  {
    if (!node_->get_parameter("ground_enabled").as_bool()) return;

    moveit::planning_interface::PlanningSceneInterface psi;
    moveit_msgs::msg::CollisionObject ground;
    ground.id = "ground";
    ground.header.frame_id = "world";
    ground.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyCollisionObject(ground);

    const double size = node_->get_parameter("ground_size_xy").as_double();
    const double thickness = node_->get_parameter("ground_thickness").as_double();
    ground.primitives.resize(1);
    ground.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    ground.primitives[0].dimensions = { size, size, thickness };
    geometry_msgs::msg::Pose pose;
    pose.position.z = node_->get_parameter("ground_top_z").as_double() - thickness / 2.0;
    pose.orientation.w = 1.0;
    ground.primitive_poses.push_back(pose);
    ground.operation = moveit_msgs::msg::CollisionObject::ADD;
    psi.applyCollisionObject(ground);
  }

  bool run()
  {
    RCLCPP_INFO(LOGGER, "move_arm_sequence v3 (parallel lanes + UI hooks)");
    initUi();
    const bool ok = runImpl();
    if (ok) {
      setRunState("done", "");
    } else if (run_state_ != "failed") {
      setRunState("failed", "see the node log");
    }
    // give the status timer a chance to publish the final state
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return ok;
  }

private:
  enum class Outcome { OK, PLAN_FAILED, EXEC_FAILED };
  using FJT = control_msgs::action::FollowJointTrajectory;
  using GripperCmd = control_msgs::action::GripperCommand;

  // ----------------------------------------------------------------- UI hooks
  // Topics (node name move_arm_sequence):
  //   ~/status  std_msgs/String JSON, transient_local, republished on change (and every second)
  //   ~/config  std_msgs/String JSON, transient_local, objects / docks / zones / bases
  // Services:
  //   ~/pause, ~/resume  std_srvs/Trigger
  void initUi()
  {
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    status_pub_ = node_->create_publisher<std_msgs::msg::String>("~/status", latched);
    config_pub_ = node_->create_publisher<std_msgs::msg::String>("~/config", latched);

    pause_srv_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/pause", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          setPaused(true);
          res->success = true;
          res->message = "paused: each arm stops after its current motion";
        });
    resume_srv_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/resume", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          setPaused(false);
          res->success = true;
          res->message = "resumed";
        });

    setRunState("starting", "");
    status_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), [this]() { publishStatus(); });
  }

  void setRunState(const std::string& state, const std::string& error)
  {
    std::lock_guard<std::mutex> lk(status_mtx_);
    run_state_ = state;
    run_error_ = error;
  }

  void setStepState(int id, const std::string& state)
  {
    if (id < 0) return;
    std::lock_guard<std::mutex> lk(status_mtx_);
    if (id < static_cast<int>(status_.size())) status_[id].state = state;
  }

  void setStepMessage(int id, const std::string& msg)
  {
    if (id < 0) return;
    std::lock_guard<std::mutex> lk(status_mtx_);
    if (id < static_cast<int>(status_.size())) status_[id].msg = msg;
  }

  void markSkippedIfPending(int id, const std::string& why)
  {
    std::lock_guard<std::mutex> lk(status_mtx_);
    if (id >= 0 && id < static_cast<int>(status_.size()) && status_[id].state == "pending") {
      status_[id].state = "skipped";
      status_[id].msg = why;
    }
  }

  // Attach a reason to the step this thread is running (shown in the UI, kept if the step fails)
  void stepNote(const std::string& msg)
  {
    setStepMessage(g_step_id, msg);
  }

  void publishStatus()
  {
    std::vector<StepStatus> st;
    std::string rs, err;
    {
      std::lock_guard<std::mutex> lk(status_mtx_);
      st = status_;
      rs = run_state_;
      err = run_error_;
    }
    std::vector<std::string> events;
    std::map<std::string, std::string> zone_holders;
    bool paused;
    {
      std::lock_guard<std::mutex> lk(sync_mtx_);
      events.assign(events_.begin(), events_.end());
      for (const auto& kv : zones_) zone_holders[kv.first] = kv.second.holder;
      paused = paused_;
    }

    std::ostringstream o;
    o << "{\"type\":\"status\",\"run_state\":" << jstr(rs) << ",\"error\":" << jstr(err)
      << ",\"paused\":" << (paused ? "true" : "false") << ",\"steps\":[";
    for (size_t i = 0; i < st.size(); ++i) {
      if (i) o << ",";
      o << "{\"id\":" << i << ",\"text\":" << jstr(st[i].text) << ",\"arm\":" << jstr(st[i].lane)
        << ",\"state\":" << jstr(st[i].state) << ",\"msg\":" << jstr(st[i].msg) << "}";
    }
    o << "],\"events\":[";
    for (size_t i = 0; i < events.size(); ++i) o << (i ? "," : "") << jstr(events[i]);
    o << "],\"zones\":{";
    bool first = true;
    for (const auto& kv : zone_holders) {
      o << (first ? "" : ",") << jstr(kv.first) << ":" << jstr(kv.second);
      first = false;
    }
    o << "}}";

    const std::string js = o.str();
    const auto now = std::chrono::steady_clock::now();
    if (js == last_status_json_ && now - last_status_pub_ < std::chrono::seconds(1)) return;
    last_status_json_ = js;
    last_status_pub_ = now;
    std_msgs::msg::String msg;
    msg.data = js;
    status_pub_->publish(msg);
  }

  void publishConfig()
  {
    std::ostringstream o;
    o << "{\"type\":\"config\",\"objects\":[";
    bool first = true;
    for (const auto& kv : objects_) {
      const auto slash = kv.first.find('/');
      o << (first ? "" : ",") << "{\"key\":" << jstr(kv.first) << ",\"category\":" << jstr(kv.first.substr(0, slash))
        << ",\"id\":" << jstr(kv.first.substr(slash + 1)) << ",\"xyz\":" << jvec(kv.second) << "}";
      first = false;
    }
    o << "],\"docks\":{";
    first = true;
    for (const auto& kv : docks_) {
      o << (first ? "" : ",") << jstr(kv.first) << ":" << jvec(kv.second);
      first = false;
    }
    o << "},\"bases\":{";
    first = true;
    for (const auto& kv : bases_) {
      o << (first ? "" : ",") << jstr(kv.first) << ":" << jvec(kv.second);
      first = false;
    }
    o << "},\"zones\":[";
    first = true;
    {
      std::lock_guard<std::mutex> lk(sync_mtx_);
      for (const auto& kv : zones_) {
        o << (first ? "" : ",") << "{\"name\":" << jstr(kv.first) << ",\"min\":" << jvec(kv.second.min)
          << ",\"max\":" << jvec(kv.second.max) << "}";
        first = false;
      }
    }
    o << "]}";
    std_msgs::msg::String msg;
    msg.data = o.str();
    config_pub_->publish(msg);
  }

  // ------------------------------------------------------------ pause/resume
  void setPaused(bool paused)
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    if (paused_ != paused) RCLCPP_INFO(LOGGER, paused ? "PAUSED" : "RESUMED");
    paused_ = paused;
    sync_cv_.notify_all();
  }

  // Blocks while paused. Returns false if the run was aborted meanwhile.
  bool waitIfPaused(const std::string& arm, int step_id)
  {
    std::unique_lock<std::mutex> lk(sync_mtx_);
    if (!paused_ || abort_) return !abort_;
    RCLCPP_INFO(LOGGER, "[%s] paused, holding", arm.c_str());
    setStepMessage(step_id, "held: paused");
    while (paused_ && !abort_) {
      if (!rclcpp::ok()) {
        abort_ = true;
        break;
      }
      sync_cv_.wait_for(lk, std::chrono::milliseconds(200));
    }
    setStepMessage(step_id, "");
    if (!abort_) RCLCPP_INFO(LOGGER, "[%s] resumed", arm.c_str());
    return !abort_;
  }

  // -------------------------------------------------------------------- run
  bool runImpl()
  {
    if (!setup()) {
      setRunState("failed", "setup failed, see the node log");
      return false;
    }

    // ---- Parse ----
    const auto lines = node_->get_parameter("sequence").as_string_array();
    if (lines.empty()) {
      RCLCPP_ERROR(LOGGER, "Parameter 'sequence' is empty, nothing to do");
      setRunState("failed", "sequence is empty");
      return false;
    }
    std::vector<Step> parsed;
    bool ok = true;
    for (size_t i = 0; i < lines.size(); ++i) {
      Step s;
      std::string err;
      if (!parseStep(lines[i], s, err)) {
        RCLCPP_ERROR(LOGGER, "sequence[%zu] \"%s\": %s", i, lines[i].c_str(), err.c_str());
        ok = false;
        continue;
      }
      parsed.push_back(s);
    }
    if (!ok) {
      setRunState("failed", "sequence has errors, see the node log");
      return false;
    }

    // ---- Assign each step to an arm's lane ----
    // Move: explicit arm= or nearest base. Everything else: explicit arm, or the arm of the previous step.
    // "home all" / "dock all" expand into one step per arm.
    for (auto& arm : arms_) lanes_[arm];  // make sure both lanes exist
    auto addStep = [&](Step& s) {
      {
        std::lock_guard<std::mutex> lk(status_mtx_);
        s.id = static_cast<int>(status_.size());
        status_.push_back(StepStatus{ s.text, s.lane, "pending", "" });
      }
      lanes_[s.lane].push_back(s);
    };
    std::string prev_arm;
    for (size_t i = 0; i < parsed.size(); ++i) {
      Step s = parsed[i];
      if (s.all) {
        for (auto& arm : arms_) {
          Step c = s;
          c.arm = arm;
          c.lane = arm;
          c.all = false;
          addStep(c);
        }
        prev_arm.clear();  // "all" leaves no single arm to inherit
        continue;
      }
      if (s.type == Step::Type::MOVE) {
        s.lane = s.arm.empty() ? nearestArm(s.pos + Eigen::Vector3d(0, 0, s.dz)) : s.arm;
      } else {
        s.lane = s.arm.empty() ? prev_arm : s.arm;
        if (s.lane.empty()) {
          RCLCPP_ERROR(LOGGER, "sequence[%zu] \"%s\": no previous step to take the arm from, add dum_u or dum_e",
                       i, s.text.c_str());
          ok = false;
          continue;
        }
      }
      prev_arm = s.lane;
      addStep(s);
    }
    if (!ok || !validate()) {
      setRunState("failed", "sequence has errors, see the node log");
      return false;
    }

    for (auto& arm : arms_) {
      RCLCPP_INFO(LOGGER, "lane %s: %zu step(s)", arm.c_str(), lanes_[arm].size());
      for (const auto& s : lanes_[arm]) RCLCPP_INFO(LOGGER, "    %s", s.text.c_str());
      lane_ok_[arm] = true;
    }

    publishConfig();
    if (node_->get_parameter("start_paused").as_bool()) {
      setPaused(true);
      RCLCPP_INFO(LOGGER, "start_paused: waiting for 'resume' (UI button or 'ros2 service call ~/resume')");
    }

    // ---- Run both lanes at the same time ----
    setRunState("running", "");
    std::vector<std::thread> threads;
    for (auto& arm : arms_) {
      if (lanes_[arm].empty()) continue;
      threads.emplace_back([this, arm]() { runLane(arm); });
    }
    for (auto& t : threads) t.join();

    bool all_ok = true;
    for (auto& arm : arms_) all_ok = all_ok && lane_ok_[arm];
    RCLCPP_INFO(LOGGER, all_ok ? "Sequence complete." : "Sequence finished with failures.");
    return all_ok;
  }

  // ------------------------------------------------------------------ setup
  bool setup()
  {
    {
      mtc::Task t;
      t.loadRobotModel(node_);
      robot_model_ = std::const_pointer_cast<moveit::core::RobotModel>(t.getRobotModel());
    }

    moveit::core::RobotState st(robot_model_);
    st.setToDefaultValues();
    st.update();
    for (const auto& arm : arms_) {
      for (const std::string& g : { arm + "_manipulator", arm + "_hand" }) {
        if (!robot_model_->hasJointModelGroup(g)) {
          RCLCPP_ERROR(LOGGER, "Planning group '%s' not found in the robot model", g.c_str());
          return false;
        }
      }
      if (!robot_model_->hasLinkModel(arm + "_base_link")) {
        RCLCPP_ERROR(LOGGER, "Link '%s_base_link' not found", arm.c_str());
        return false;
      }
      bases_[arm] = st.getGlobalLinkTransform(arm + "_base_link").translation();
      RCLCPP_INFO(LOGGER, "%s base at [%.3f %.3f %.3f]", arm.c_str(), bases_[arm].x(), bases_[arm].y(),
                  bases_[arm].z());

      // One planner pair per arm so the two lane threads never share planner state
      auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
      sampling->setProperty("max_velocity_scaling_factor", node_->get_parameter("max_velocity_scaling").as_double());
      sampling->setProperty("max_acceleration_scaling_factor",
                            node_->get_parameter("max_acceleration_scaling").as_double());
      samplings_[arm] = sampling;
      interps_[arm] = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
      docked_[arm] = false;
      lane_ok_[arm] = true;
    }

    angle_k_ = node_->get_parameter("rpy_in_degrees").as_bool() ? M_PI / 180.0 : 1.0;
    const double ir = node_->get_parameter("ik_roll").as_double() * angle_k_;
    const double ip = node_->get_parameter("ik_pitch").as_double() * angle_k_;
    const double iy = node_->get_parameter("ik_yaw").as_double() * angle_k_;
    ik_frame_ = Eigen::Isometry3d::Identity();
    ik_frame_.linear() = (Eigen::AngleAxisd(iy, Eigen::Vector3d::UnitZ()) *
                          Eigen::AngleAxisd(ip, Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(ir, Eigen::Vector3d::UnitX()))
                             .matrix();
    ik_frame_.translation() = Eigen::Vector3d(node_->get_parameter("ik_offset_x").as_double(),
                                              node_->get_parameter("ik_offset_y").as_double(),
                                              node_->get_parameter("ik_offset_z").as_double());

    direct_ = node_->get_parameter("direct_execution").as_bool();
    if (direct_ && node_->get_parameter("execute").as_bool()) {
      bool ok = true;
      for (const auto& arm : arms_) {
        const std::string an = substArm(node_->get_parameter("arm_trajectory_action").as_string(), arm);
        const std::string hn = substArm(node_->get_parameter("hand_action").as_string(), arm);
        arm_clients_[arm] = rclcpp_action::create_client<FJT>(node_, an);
        hand_clients_[arm] = rclcpp_action::create_client<GripperCmd>(node_, hn);
        if (!arm_clients_[arm]->wait_for_action_server(std::chrono::seconds(3))) {
          RCLCPP_ERROR(LOGGER, "Action server '%s' not available (check 'arm_trajectory_action')", an.c_str());
          ok = false;
        }
        if (!hand_clients_[arm]->wait_for_action_server(std::chrono::seconds(3))) {
          RCLCPP_ERROR(LOGGER, "Action server '%s' not available (check 'hand_action')", hn.c_str());
          ok = false;
        }
      }
      if (!ok) {
        RCLCPP_ERROR(LOGGER, "Fix the action names, or set direct_execution: false (arms then move one at a time "
                             "through move_group)");
        return false;
      }
    }

    loadObjects();
    loadDocks();
    loadZones();
    return true;
  }

  // Any key under objects: is a category, so you are not limited to A and B.
  void loadObjects()
  {
    const auto listed = node_->list_parameters({ "objects" }, 10);
    for (const auto& name : listed.names) {
      const auto parts = splitString(name, '.');
      if (parts.size() != 3 || parts[1].empty() || parts[2].empty()) {
        RCLCPP_WARN(LOGGER, "Ignoring '%s': expected objects.<category>.<id>", name.c_str());
        continue;
      }
      const std::string& cat = parts[1];
      const std::string& id = parts[2];
      Eigen::Vector3d v;
      if (!toVec3(node_->get_parameter(name), v)) {
        RCLCPP_WARN(LOGGER, "Ignoring '%s': value must be a list of 3 numbers [x, y, z]", name.c_str());
        continue;
      }
      objects_[cat + "/" + id] = v;
      RCLCPP_INFO(LOGGER, "object %s/%s at [%.3f %.3f %.3f]", cat.c_str(), id.c_str(), v.x(), v.y(), v.z());
    }

    std::map<std::string, int> counts;
    for (const auto& kv : objects_) ++counts[kv.first.substr(0, kv.first.find('/'))];
    for (const auto& c : counts) RCLCPP_INFO(LOGGER, "category %s: %d object(s)", c.first.c_str(), c.second);
  }

  void loadDocks()
  {
    for (const auto& arm : arms_) {
      const std::string name = "docking_station." + arm;
      if (!node_->has_parameter(name)) continue;
      Eigen::Vector3d v;
      if (!toVec3(node_->get_parameter(name), v)) {
        RCLCPP_WARN(LOGGER, "Ignoring '%s': value must be a list of 3 numbers [x, y, z]", name.c_str());
        continue;
      }
      docks_[arm] = v;
      RCLCPP_INFO(LOGGER, "docking station for %s at [%.3f %.3f %.3f]", arm.c_str(), v.x(), v.y(), v.z());
      if (nearestArm(v) != arm)
        RCLCPP_WARN(LOGGER, "Docking station for %s is closer to %s's base; check the coordinates", arm.c_str(),
                    otherArm(arm).c_str());
    }
  }

  // zones.<name>.min / zones.<name>.max : [x, y, z] boxes that only one arm may occupy at a time
  void loadZones()
  {
    std::map<std::string, Eigen::Vector3d> mins, maxs;
    const auto listed = node_->list_parameters({ "zones" }, 10);
    for (const auto& name : listed.names) {
      const auto parts = splitString(name, '.');
      if (parts.size() != 3 || (parts[2] != "min" && parts[2] != "max")) {
        RCLCPP_WARN(LOGGER, "Ignoring '%s': expected zones.<name>.min or zones.<name>.max", name.c_str());
        continue;
      }
      Eigen::Vector3d v;
      if (!toVec3(node_->get_parameter(name), v)) {
        RCLCPP_WARN(LOGGER, "Ignoring '%s': value must be a list of 3 numbers", name.c_str());
        continue;
      }
      (parts[2] == "min" ? mins : maxs)[parts[1]] = v;
    }
    for (const auto& kv : mins) {
      const auto it = maxs.find(kv.first);
      if (it == maxs.end()) {
        RCLCPP_WARN(LOGGER, "Zone '%s' has min but no max, ignored", kv.first.c_str());
        continue;
      }
      Zone z;
      z.min = kv.second.cwiseMin(it->second);
      z.max = kv.second.cwiseMax(it->second);
      zones_[kv.first] = z;
      RCLCPP_INFO(LOGGER, "zone %s: [%.2f %.2f %.2f] .. [%.2f %.2f %.2f]", kv.first.c_str(), z.min.x(), z.min.y(),
                  z.min.z(), z.max.x(), z.max.y(), z.max.z());
    }
  }

  bool resolveObject(const std::string& ref, Eigen::Vector3d& out, std::string& key, std::string& err) const
  {
    if (ref.find('/') != std::string::npos) {
      const auto it = objects_.find(ref);
      if (it == objects_.end()) {
        err = "unknown object '" + ref + "'";
        return false;
      }
      out = it->second;
      key = ref;
      return true;
    }
    std::vector<std::string> matches;
    const std::string suffix = "/" + ref;
    for (const auto& kv : objects_) {
      if (kv.first.size() > suffix.size() &&
          kv.first.compare(kv.first.size() - suffix.size(), suffix.size(), suffix) == 0)
        matches.push_back(kv.first);
    }
    if (matches.empty()) {
      err = "unknown object id '" + ref + "'";
      return false;
    }
    if (matches.size() > 1) {
      err = "id '" + ref + "' exists in more than one category, use <category>/" + ref;
      return false;
    }
    out = objects_.at(matches[0]);
    key = matches[0];
    return true;
  }

  // ---------------------------------------------------------------- parsing
  bool parseStep(const std::string& text, Step& s, std::string& err) const
  {
    std::istringstream iss(text);
    std::vector<std::string> tok;
    std::string t;
    while (iss >> t) tok.push_back(t);
    if (tok.empty()) {
      err = "empty step";
      return false;
    }
    s.text = text;
    const std::string cmd = toLower(tok[0]);

    // Options accepted after the main arguments: dum_u | dum_e | arm=.. | dz=.. | all | dock
    auto parseOption = [&](const std::string& tk) -> bool {
      const auto eq = tk.find('=');
      if (eq == std::string::npos) {
        if (isArm(tk)) {
          s.arm = tk;
          return true;
        }
        if (toLower(tk) == "all") {
          s.all = true;
          return true;
        }
        if (toLower(tk) == "dock") {
          s.dock_first = true;
          return true;
        }
        return false;
      }
      const std::string key = toLower(tk.substr(0, eq));
      const std::string val = tk.substr(eq + 1);
      if (key == "arm") {
        if (!isArm(val)) return false;
        s.arm = val;
        return true;
      }
      if (key == "dz") {
        s.dz = std::stod(val);
        return true;
      }
      return false;
    };

    try {
      if (cmd == "move") {
        s.type = Step::Type::MOVE;
        if (tok.size() < 2) {
          err = "move needs a target (object id or 'xyz X Y Z')";
          return false;
        }
        size_t i = 2;
        if (toLower(tok[1]) == "xyz") {
          if (tok.size() < 5) {
            err = "'move xyz' needs three numbers";
            return false;
          }
          s.pos = Eigen::Vector3d(std::stod(tok[2]), std::stod(tok[3]), std::stod(tok[4]));
          s.target = "xyz";
          i = 5;
        } else if (!resolveObject(tok[1], s.pos, s.target, err)) {
          return false;
        }
        for (; i < tok.size(); ++i) {
          if (!parseOption(tok[i])) {
            err = "unknown option '" + tok[i] + "'";
            return false;
          }
        }
        if (s.all || s.dock_first) {
          err = "'all' and 'dock' are not valid on a move";
          return false;
        }
      } else if (cmd == "open" || cmd == "close" || cmd == "home" || cmd == "dock") {
        s.type = cmd == "open" ? Step::Type::OPEN :
                 (cmd == "close" ? Step::Type::CLOSE : (cmd == "home" ? Step::Type::HOME : Step::Type::DOCK));
        for (size_t i = 1; i < tok.size(); ++i) {
          if (!parseOption(tok[i])) {
            err = "unknown option '" + tok[i] + "' (expected dum_u, dum_e or all)";
            return false;
          }
        }
        if (s.dock_first || (s.all && !s.arm.empty()) ||
            (s.all && (s.type == Step::Type::OPEN || s.type == Step::Type::CLOSE))) {
          err = "invalid combination of options";
          return false;
        }
      } else if (cmd == "delay" || cmd == "sleep") {
        s.type = Step::Type::DELAY;
        if (tok.size() < 2) {
          err = "delay needs a number of seconds";
          return false;
        }
        s.seconds = std::stod(tok[1]);
        if (s.seconds < 0.0) {
          err = "delay must be >= 0";
          return false;
        }
        for (size_t i = 2; i < tok.size(); ++i) {
          if (!parseOption(tok[i]) || s.all || s.dock_first) {
            err = "unknown option '" + tok[i] + "'";
            return false;
          }
        }
      } else if (cmd == "signal" || cmd == "wait_for") {
        s.type = cmd == "signal" ? Step::Type::SIGNAL : Step::Type::WAIT_FOR;
        if (tok.size() < 2 || tok[1].find('=') != std::string::npos) {
          err = cmd + " needs an event name";
          return false;
        }
        s.event = tok[1];
        for (size_t i = 2; i < tok.size(); ++i) {
          if (!parseOption(tok[i]) || s.all) {
            err = "unknown option '" + tok[i] + "'";
            return false;
          }
        }
        if (s.dock_first && s.type == Step::Type::SIGNAL) {
          err = "'dock' is only valid on wait_for";
          return false;
        }
      } else {
        err = "unknown command '" + tok[0] + "' (move, open, close, delay, home, dock, signal, wait_for)";
        return false;
      }
    } catch (const std::exception&) {
      err = "invalid number";
      return false;
    }
    return true;
  }

  // Checks that cannot be done step by step: docks exist, every wait_for can be satisfied.
  bool validate() const
  {
    bool ok = true;
    for (const auto& arm : arms_) {
      const auto& steps = lanes_.at(arm);
      for (size_t k = 0; k < steps.size(); ++k) {
        const Step& s = steps[k];
        if ((s.type == Step::Type::DOCK || (s.type == Step::Type::WAIT_FOR && s.dock_first)) && !docks_.count(arm)) {
          RCLCPP_ERROR(LOGGER, "\"%s\": no docking_station.%s coordinate defined", s.text.c_str(), arm.c_str());
          ok = false;
        }
        if (s.type != Step::Type::WAIT_FOR) continue;

        bool satisfiable = false;
        for (const auto& other : arms_) {
          const auto& osteps = lanes_.at(other);
          for (size_t j = 0; j < osteps.size(); ++j) {
            if (osteps[j].type == Step::Type::SIGNAL && osteps[j].event == s.event &&
                (other != arm || j < k))
              satisfiable = true;
          }
        }
        if (!satisfiable) {
          RCLCPP_ERROR(LOGGER, "\"%s\" (%s lane) can never be satisfied: no 'signal %s' in the other lane or "
                               "earlier in this one (would wait forever)",
                       s.text.c_str(), arm.c_str(), s.event.c_str());
          ok = false;
        }
      }
    }
    return ok;
  }

  // ------------------------------------------------------------- arm choice
  std::string nearestArm(const Eigen::Vector3d& p) const
  {
    const bool use_z = node_->get_parameter("selection_use_z").as_bool();
    auto dist = [&](const std::string& arm) {
      Eigen::Vector3d d = p - bases_.at(arm);
      if (!use_z) d.z() = 0.0;
      return d.norm();
    };
    return dist("dum_e") <= dist("dum_u") ? "dum_e" : "dum_u";
  }

  static std::string otherArm(const std::string& arm)
  {
    return arm == "dum_e" ? "dum_u" : "dum_e";
  }

  // ------------------------------------------------------------------ lanes
  void runLane(const std::string& arm)
  {
    const auto& steps = lanes_.at(arm);
    const bool stop_on_failure = node_->get_parameter("stop_on_failure").as_bool();
    const double inter_delay = node_->get_parameter("inter_step_delay").as_double();

    size_t i = 0;
    for (; i < steps.size() && rclcpp::ok() && !abort_; ++i) {
      const Step& s = steps[i];
      if (!waitIfPaused(arm, s.id)) break;  // aborted while paused; this step stays pending -> skipped below

      g_step_id = s.id;
      setStepState(s.id, "running");
      RCLCPP_INFO(LOGGER, "[%s %zu/%zu] %s", arm.c_str(), i + 1, steps.size(), s.text.c_str());

      if (executeStep(arm, s)) {
        setStepState(s.id, "done");
      } else if (abort_) {
        setStepState(s.id, "skipped");
        setStepMessage(s.id, "aborted");
        ++i;
        break;
      } else {
        setStepState(s.id, "failed");
        RCLCPP_ERROR(LOGGER, "[%s] step %zu failed: %s", arm.c_str(), i + 1, s.text.c_str());
        lane_ok_[arm] = false;
        if (stop_on_failure) {
          setAbort();
          ++i;
          break;
        }
      }
      if (inter_delay > 0.0 && s.type != Step::Type::DELAY) sleepFor(inter_delay);
    }
    for (; i < steps.size(); ++i) markSkippedIfPending(steps[i].id, "not run");
    g_step_id = -1;

    std::vector<std::string> held = heldZones(arm);
    if (!held.empty()) {
      std::string names;
      for (const auto& n : held) names += n + " ";
      RCLCPP_WARN(LOGGER, "[%s] lane finished while still inside zone(s): %s. The other arm cannot enter them; "
                          "end the lane with a dock or home step if it needs to.",
                  arm.c_str(), names.c_str());
    }
    RCLCPP_INFO(LOGGER, "[%s] lane done", arm.c_str());
  }

  bool executeStep(const std::string& arm, const Step& s)
  {
    switch (s.type) {
      case Step::Type::DELAY:
        sleepFor(s.seconds);
        return true;

      case Step::Type::MOVE:
        return moveToPoint(arm, s.pos + Eigen::Vector3d(0, 0, s.dz), false, s.text);

      case Step::Type::OPEN:
      case Step::Type::CLOSE:
        return moveGripper(arm, s.type == Step::Type::OPEN) == Outcome::OK;

      case Step::Type::HOME: {
        if (goHome(arm) != Outcome::OK) return false;
        releaseZonesExcept(arm, {});
        docked_[arm] = false;
        return true;
      }

      case Step::Type::DOCK:
        return dockArm(arm);

      case Step::Type::SIGNAL:
        signalEvent(s.event, arm);
        return true;

      case Step::Type::WAIT_FOR:
        if (s.dock_first && !docked_[arm]) {
          RCLCPP_INFO(LOGGER, "[%s] docking before waiting for '%s'", arm.c_str(), s.event.c_str());
          if (!dockArm(arm)) return false;
        }
        return waitEvent(s.event, arm);
    }
    return false;
  }

  // -------------------------------------------------------- events & zones
  void setAbort()
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    abort_ = true;
    sync_cv_.notify_all();
  }

  void signalEvent(const std::string& name, const std::string& arm)
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    events_.insert(name);
    RCLCPP_INFO(LOGGER, "[%s] signal '%s'", arm.c_str(), name.c_str());
    sync_cv_.notify_all();
  }

  bool waitEvent(const std::string& name, const std::string& arm)
  {
    std::unique_lock<std::mutex> lk(sync_mtx_);
    const auto deadline = deadlineIn(node_->get_parameter("wait_timeout").as_double());
    bool waited = false;
    while (!abort_ && !events_.count(name)) {
      if (!waited) {
        waited = true;
        RCLCPP_INFO(LOGGER, "[%s] waiting for '%s'...", arm.c_str(), name.c_str());
        setStepState(g_step_id, "waiting");
        setStepMessage(g_step_id, "waiting for event '" + name + "'");
      }
      if (!rclcpp::ok()) {
        abort_ = true;
        break;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        RCLCPP_ERROR(LOGGER, "[%s] timed out waiting for '%s'", arm.c_str(), name.c_str());
        stepNote("timed out waiting for event '" + name + "'");
        return false;
      }
      sync_cv_.wait_until(lk, std::min(deadline, now + std::chrono::milliseconds(200)));
    }
    if (abort_) return false;
    if (waited) {
      RCLCPP_INFO(LOGGER, "[%s] '%s' received, continuing", arm.c_str(), name.c_str());
      setStepState(g_step_id, "running");
      setStepMessage(g_step_id, "");
    }
    return true;
  }

  std::vector<std::string> zonesContaining(const Eigen::Vector3d& p) const
  {
    std::vector<std::string> out;
    for (const auto& kv : zones_) {
      const Zone& z = kv.second;
      if ((p.array() >= z.min.array()).all() && (p.array() <= z.max.array()).all()) out.push_back(kv.first);
    }
    return out;
  }

  // Takes all requested zones at once (no partial holds), or waits until every one is free.
  bool acquireZones(const std::string& arm, const std::vector<std::string>& names)
  {
    if (names.empty()) return true;
    std::unique_lock<std::mutex> lk(sync_mtx_);
    auto blocker = [&]() -> std::string {
      for (const auto& n : names) {
        const auto& h = zones_.at(n).holder;
        if (!h.empty() && h != arm) return h;
      }
      return "";
    };
    const auto deadline = deadlineIn(node_->get_parameter("zone_wait_timeout").as_double());
    bool waited = false;
    while (!abort_) {
      const std::string b = blocker();
      if (b.empty()) break;
      if (!waited) {
        waited = true;
        RCLCPP_INFO(LOGGER, "[%s] waiting for %s to leave zone '%s'...", arm.c_str(), b.c_str(), names[0].c_str());
        setStepState(g_step_id, "waiting");
        setStepMessage(g_step_id, "waiting: zone '" + names[0] + "' is held by " + b);
      }
      if (!rclcpp::ok()) {
        abort_ = true;
        break;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        RCLCPP_ERROR(LOGGER, "[%s] timed out waiting for zone '%s' (is the other arm parked inside it?)",
                     arm.c_str(), names[0].c_str());
        stepNote("timed out waiting for zone '" + names[0] + "'");
        return false;
      }
      sync_cv_.wait_until(lk, std::min(deadline, now + std::chrono::milliseconds(200)));
    }
    if (abort_) return false;
    for (const auto& n : names) zones_.at(n).holder = arm;
    if (waited) {
      RCLCPP_INFO(LOGGER, "[%s] zone '%s' is free, entering", arm.c_str(), names[0].c_str());
      setStepState(g_step_id, "running");
      setStepMessage(g_step_id, "");
    }
    return true;
  }

  void releaseZonesExcept(const std::string& arm, const std::vector<std::string>& keep)
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    bool changed = false;
    for (auto& kv : zones_) {
      if (kv.second.holder != arm) continue;
      if (std::find(keep.begin(), keep.end(), kv.first) != keep.end()) continue;
      kv.second.holder.clear();
      changed = true;
      RCLCPP_INFO(LOGGER, "[%s] left zone '%s'", arm.c_str(), kv.first.c_str());
    }
    if (changed) sync_cv_.notify_all();
  }

  std::vector<std::string> heldZones(const std::string& arm)
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    std::vector<std::string> out;
    for (const auto& kv : zones_)
      if (kv.second.holder == arm) out.push_back(kv.first);
    return out;
  }

  void sleepFor(double seconds)
  {
    const auto end = deadlineIn(seconds);
    while (rclcpp::ok() && !abort_ && std::chrono::steady_clock::now() < end)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  // ------------------------------------------------------- motion building
  // Moves the TCP to p. Zones that contain p are reserved first and kept; all others held by this arm are
  // released once the move has finished.
  bool moveToPoint(const std::string& arm, const Eigen::Vector3d& p, bool is_dock,
                   const std::string& step_ = "not specified")
  {
    const auto needed = zonesContaining(p);
    if (!acquireZones(arm, needed)) return false;
    if (moveWithArm(arm, p, step_) != Outcome::OK) return false;
    releaseZonesExcept(arm, needed);
    docked_[arm] = is_dock;
    return true;
  }

  bool dockArm(const std::string& arm)
  {
    RCLCPP_INFO(LOGGER, "[%s] docking", arm.c_str());
    return moveToPoint(arm, docks_.at(arm), true, "dock");
  }

  Outcome moveWithArm(const std::string& arm, const Eigen::Vector3d& pos, const std::string& step_ = "not specified")
  {
    const std::string group = arm + "_manipulator";
    const std::string tcp_link = arm + "_tcp_link";
    const Eigen::Vector3d& base = bases_.at(arm);
    const double theta = std::atan2(pos.y() - base.y(), pos.x() - base.x());

    const double r = node_->get_parameter("tool_roll").as_double() * angle_k_;
    const double p = node_->get_parameter("tool_pitch").as_double() * angle_k_;
    const double y = node_->get_parameter("tool_yaw").as_double() * angle_k_;

    auto make_pose = [&](double yaw) {
      const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX());
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "world";
      ps.pose.position.x = pos.x();
      ps.pose.position.y = pos.y();
      ps.pose.position.z = pos.z();
      ps.pose.orientation = tf2::toMsg(q);
      return ps;
    };

    std::vector<geometry_msgs::msg::PoseStamped> targets;
    if (node_->get_parameter("tool_yaw_auto").as_bool()) {
      targets.push_back(make_pose(theta + M_PI / 2));
      targets.push_back(make_pose(theta - M_PI / 2));
    } else {
      targets.push_back(make_pose(y));
    }

    RCLCPP_INFO(LOGGER, "[%s] -> [%.3f %.3f %.3f] (distance to base %.3f m)", arm.c_str(), pos.x(), pos.y(), pos.z(),
                (pos - base).norm());

    mtc::Task task;
    task.stages()->setName("move " + arm);
    task.setRobotModel(robot_model_);

    auto current = std::make_unique<mtc::stages::CurrentState>("current");
    mtc::Stage* current_ptr = current.get();
    task.add(std::move(current));

    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to target: " + step_, mtc::stages::Connect::GroupPlannerVector{ { group, samplings_.at(arm) } });
    connect->setTimeout(node_->get_parameter("connect_timeout").as_double());
    connect->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(connect));

    auto pose_gen = std::make_unique<mtc::stages::FixedCartesianPoses>("target pose");
    for (const auto& t : targets) pose_gen->addPose(t);
    pose_gen->setMonitoredStage(current_ptr);

    auto ik = std::make_unique<mtc::stages::ComputeIK>("target pose IK", std::move(pose_gen));
    ik->setGroup(group);
    ik->setIKFrame(ik_frame_, tcp_link);
    ik->setTimeout(node_->get_parameter("ik_timeout").as_double());
    ik->setMaxIKSolutions(node_->get_parameter("ik_max_solutions").as_int());
    ik->setMinSolutionDistance(node_->get_parameter("ik_min_solution_distance").as_double());
    ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    task.add(std::move(ik));

    return planAndExecute(task, arm, false);
  }

  Outcome moveGripper(const std::string& arm, bool open)
  {
    const std::string pose = node_->get_parameter(open ? "hand_open_pose" : "hand_close_pose").as_string();
    RCLCPP_INFO(LOGGER, "[%s] hand -> '%s'", arm.c_str(), pose.c_str());

    mtc::Task task;
    task.stages()->setName(std::string(open ? "open " : "close ") + arm + " hand");
    task.setRobotModel(robot_model_);
    task.add(std::make_unique<mtc::stages::CurrentState>("current"));

    auto mv = std::make_unique<mtc::stages::MoveTo>(open ? "open hand" : "close hand", interps_.at(arm));
    mv->setGroup(arm + "_hand");
    mv->setGoal(pose);
    task.add(std::move(mv));

    return planAndExecute(task, arm, true);
  }

  Outcome goHome(const std::string& arm)
  {
    const std::string pose = node_->get_parameter("ready_pose").as_string();
    RCLCPP_INFO(LOGGER, "[%s] -> '%s'", arm.c_str(), pose.c_str());

    mtc::Task task;
    task.stages()->setName("home " + arm);
    task.setRobotModel(robot_model_);
    task.add(std::make_unique<mtc::stages::CurrentState>("current"));

    auto mv = std::make_unique<mtc::stages::MoveTo>("go home", interps_.at(arm));
    mv->setGroup(arm + "_manipulator");
    mv->setGoal(pose);
    task.add(std::move(mv));

    return planAndExecute(task, arm, false);
  }

  // ------------------------------------------------------ plan and execute
  Outcome planAndExecute(mtc::Task& task, const std::string& arm, bool hand)
  {
    {
      // Planning pipelines are created inside init(); do that one task at a time
      std::lock_guard<std::mutex> lk(init_mtx_);
      try {
        task.init();
      } catch (mtc::InitStageException& e) {
        RCLCPP_ERROR_STREAM(LOGGER, e);
        stepNote("task init failed");
        return Outcome::PLAN_FAILED;
      }
    }
    if (!task.plan(node_->get_parameter("plan_attempts").as_int())) {
      RCLCPP_ERROR(LOGGER, "[%s] planning failed ('no IK found' = unreachable pose; failure at 'move to target' = "
                           "collision / no path)",
                   arm.c_str());
      stepNote("planning failed (no IK or no collision-free path)");
      return Outcome::PLAN_FAILED;
    }

    task.introspection().publishSolution(*task.solutions().front());

    if (!node_->get_parameter("execute").as_bool()) {
      RCLCPP_INFO(LOGGER, "[%s] execute=false, planned only", arm.c_str());
      return Outcome::OK;
    }

    // A pause requested while planning holds the arm here, before it starts moving
    if (!waitIfPaused(arm, g_step_id)) return Outcome::EXEC_FAILED;

    if (!direct_) {
      // Through move_group: only one trajectory at a time
      std::lock_guard<std::mutex> lk(exec_mtx_);
      const auto result = task.execute(*task.solutions().front());
      if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        RCLCPP_ERROR(LOGGER, "[%s] execution failed (error code %d)", arm.c_str(), result.val);
        stepNote("execution failed (error code " + std::to_string(result.val) + ")");
        return Outcome::EXEC_FAILED;
      }
      return Outcome::OK;
    }

    // Direct to the controllers: both arms can run at the same time
    moveit_task_constructor_msgs::msg::Solution msg;
    task.solutions().front()->toMsg(msg);
    for (const auto& sub : msg.sub_trajectory) {
      const auto& jt = sub.trajectory.joint_trajectory;
      if (jt.points.empty()) continue;
      const bool ok = hand ? sendGripper(arm, jt) : sendArmTrajectory(arm, jt);
      if (!ok) return Outcome::EXEC_FAILED;
    }
    sleepFor(node_->get_parameter("settle_time").as_double());
    return Outcome::OK;
  }

  bool sendArmTrajectory(const std::string& arm, const trajectory_msgs::msg::JointTrajectory& jt)
  {
    auto client = arm_clients_.at(arm);
    FJT::Goal goal;
    goal.trajectory = jt;
    goal.trajectory.header.stamp = builtin_interfaces::msg::Time();  // start now

    auto gh_future = client->async_send_goal(goal);
    if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "[%s] trajectory goal was not accepted in time", arm.c_str());
      stepNote("trajectory goal not accepted in time");
      return false;
    }
    auto gh = gh_future.get();
    if (!gh) {
      RCLCPP_ERROR(LOGGER, "[%s] trajectory goal rejected by the controller", arm.c_str());
      stepNote("trajectory rejected by the controller");
      return false;
    }
    auto res_future = client->async_get_result(gh);
    const double duration = rclcpp::Duration(jt.points.back().time_from_start).seconds();
    const double limit = duration + node_->get_parameter("exec_timeout_margin").as_double();
    if (res_future.wait_for(std::chrono::duration<double>(limit)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "[%s] trajectory did not finish within %.1f s, cancelling", arm.c_str(), limit);
      client->async_cancel_goal(gh);
      stepNote("trajectory did not finish in time");
      return false;
    }
    const auto res = res_future.get();
    if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(LOGGER, "[%s] trajectory execution failed (code %d)", arm.c_str(), static_cast<int>(res.code));
      stepNote("trajectory execution failed (code " + std::to_string(static_cast<int>(res.code)) + ")");
      return false;
    }
    return true;
  }

  bool sendGripper(const std::string& arm, const trajectory_msgs::msg::JointTrajectory& jt)
  {
    auto client = hand_clients_.at(arm);
    if (jt.points.back().positions.empty()) return true;
    GripperCmd::Goal goal;
    goal.command.position = jt.points.back().positions.front();
    goal.command.max_effort = node_->get_parameter("gripper_max_effort").as_double();

    auto gh_future = client->async_send_goal(goal);
    if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "[%s] gripper goal was not accepted in time", arm.c_str());
      stepNote("gripper goal not accepted in time");
      return false;
    }
    auto gh = gh_future.get();
    if (!gh) {
      RCLCPP_ERROR(LOGGER, "[%s] gripper goal rejected by the controller", arm.c_str());
      stepNote("gripper goal rejected");
      return false;
    }
    auto res_future = client->async_get_result(gh);
    const double limit = node_->get_parameter("gripper_timeout").as_double();
    if (res_future.wait_for(std::chrono::duration<double>(limit)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "[%s] gripper did not finish within %.1f s, cancelling", arm.c_str(), limit);
      client->async_cancel_goal(gh);
      stepNote("gripper did not finish in time");
      return false;
    }
    const auto res = res_future.get();
    const bool stalled = res.result && res.result->stalled;  // closing on an object stalls, which is fine
    if (res.code != rclcpp_action::ResultCode::SUCCEEDED && !stalled) {
      RCLCPP_ERROR(LOGGER, "[%s] gripper command failed (code %d)", arm.c_str(), static_cast<int>(res.code));
      stepNote("gripper command failed");
      return false;
    }
    return true;
  }

  // ---------------------------------------------------------------- members
  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelPtr robot_model_;
  const std::vector<std::string> arms_{ "dum_e", "dum_u" };
  bool direct_ = true;
  double angle_k_ = 1.0;
  Eigen::Isometry3d ik_frame_ = Eigen::Isometry3d::Identity();

  std::map<std::string, Eigen::Vector3d> bases_;
  std::map<std::string, Eigen::Vector3d> objects_;  // key "<category>/<id>"
  std::map<std::string, Eigen::Vector3d> docks_;
  std::map<std::string, Zone> zones_;               // guarded by sync_mtx_ after startup
  std::map<std::string, std::vector<Step>> lanes_;
  std::map<std::string, bool> docked_;              // each entry only touched by its own lane thread
  std::map<std::string, bool> lane_ok_;

  std::map<std::string, std::shared_ptr<mtc::solvers::PipelinePlanner>> samplings_;
  std::map<std::string, std::shared_ptr<mtc::solvers::JointInterpolationPlanner>> interps_;
  std::map<std::string, rclcpp_action::Client<FJT>::SharedPtr> arm_clients_;
  std::map<std::string, rclcpp_action::Client<GripperCmd>::SharedPtr> hand_clients_;

  // Synchronisation between lanes: events, zones, pause and abort. Lock order: sync_mtx_ -> status_mtx_.
  std::mutex sync_mtx_;
  std::condition_variable sync_cv_;
  std::set<std::string> events_;
  bool paused_ = false;                  // guarded by sync_mtx_
  std::atomic<bool> abort_{ false };
  std::mutex init_mtx_;
  std::mutex exec_mtx_;

  // Status for the UI
  std::mutex status_mtx_;
  std::vector<StepStatus> status_;       // index = Step::id
  std::string run_state_ = "starting";   // starting | running | done | failed
  std::string run_error_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr config_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::string last_status_json_;
  std::chrono::steady_clock::time_point last_status_pub_{};
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<MoveArmSequenceNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->getNodeBaseInterface());
  std::thread spin([&executor]() { executor.spin(); });

  node->setupPlanningScene();
  const bool ok = node->run();

  // Stay up after the sequence so the UI keeps showing the final state (Ctrl-C to quit)
  if (node->keepAlive() && rclcpp::ok()) {
    RCLCPP_INFO(LOGGER, "Sequence finished; staying alive for the UI. Press Ctrl-C to exit.");
    while (rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  executor.cancel();
  spin.join();
  // rclcpp::shutdown();
  return ok ? 0 : 1;
}