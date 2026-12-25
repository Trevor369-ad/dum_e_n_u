#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <cmath>
#include <thread>
#include <vector>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("move_arm_to_pose");
namespace mtc = moveit::task_constructor;

class MoveArmToPoseNode
{
public:
  explicit MoveArmToPoseNode(const rclcpp::NodeOptions& options)
    : node_{ std::make_shared<rclcpp::Node>("move_arm_to_pose", options) }
  {
    auto declare = [&](const std::string& name, auto default_value) {
      using T = decltype(default_value);
      if (!node_->has_parameter(name)) node_->declare_parameter<T>(name, default_value);
    };

    declare("arm", std::string("dum_u"));        // "dum_u" or "dum_e"
    declare("frame_id", std::string("world"));
    declare("target_x", 0.30);
    declare("target_y", 0.00);
    declare("target_z", 0.20);
    declare("target_roll", 0.0);
    declare("target_pitch", 0.0);
    declare("target_yaw", 0.0);
    declare("target_yaw_auto", true);            // compute arm-plane yaw, ignore target_yaw
    declare("rpy_in_degrees", false);

    // Offset of the IK frame relative to <arm>_tcp_link (identity = raw TCP)
    declare("ik_offset_x", 0.0);
    declare("ik_offset_y", 0.0);
    declare("ik_offset_z", 0.0);
    declare("ik_roll", 0.0);
    declare("ik_pitch", 0.0);
    declare("ik_yaw", 0.0);

    declare("ik_timeout", 0.1);
    declare("ik_max_solutions", 12);
    declare("ik_min_solution_distance", 0.01);

    declare("connect_timeout", 15.0);
    declare("max_velocity_scaling", 0.5);
    declare("max_acceleration_scaling", 0.5);
    declare("plan_attempts", 5);
    declare("execute", true);

    declare("diagnose", true);                   // sweep IK over orientations before planning
    declare("diagnose_timeout", 0.2);
    declare("diagnose_seeds", 5);

    declare("ground_enabled", false);
    declare("ground_top_z", -0.001);
    declare("ground_size_xy", 2.0);
    declare("ground_thickness", 0.02);
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface()
  {
    return node_->get_node_base_interface();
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
    RCLCPP_INFO(LOGGER, "move_arm_to_pose v3 (yaw_auto + diagnose)");

    const std::string arm = node_->get_parameter("arm").as_string();
    if (arm != "dum_u" && arm != "dum_e") {
      RCLCPP_ERROR(LOGGER, "Parameter 'arm' must be 'dum_u' or 'dum_e', got '%s'", arm.c_str());
      return false;
    }
    const std::string group = arm + "_manipulator";
    const std::string tcp_link = arm + "_tcp_link";
    const std::string base_link = arm + "_base_link";

    const double k = node_->get_parameter("rpy_in_degrees").as_bool() ? M_PI / 180.0 : 1.0;
    const double r = node_->get_parameter("target_roll").as_double() * k;
    const double p = node_->get_parameter("target_pitch").as_double() * k;
    const double y = node_->get_parameter("target_yaw").as_double() * k;

    const double tx = node_->get_parameter("target_x").as_double();
    const double ty = node_->get_parameter("target_y").as_double();
    const double tz = node_->get_parameter("target_z").as_double();
    const std::string frame_id = node_->get_parameter("frame_id").as_string();

    // ---- IK frame (offset from tcp link) ----
    const double ir = node_->get_parameter("ik_roll").as_double() * k;
    const double ip = node_->get_parameter("ik_pitch").as_double() * k;
    const double iy = node_->get_parameter("ik_yaw").as_double() * k;
    Eigen::Isometry3d ik_frame = Eigen::Isometry3d::Identity();
    ik_frame.linear() = (Eigen::AngleAxisd(iy, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(ip, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(ir, Eigen::Vector3d::UnitX())).matrix();
    ik_frame.translation() = Eigen::Vector3d(node_->get_parameter("ik_offset_x").as_double(),
                                             node_->get_parameter("ik_offset_y").as_double(),
                                             node_->get_parameter("ik_offset_z").as_double());

    // ---- Task + robot model ----
    mtc::Task task;
    task.stages()->setName("move " + arm + " to pose");
    task.loadRobotModel(node_);

    const auto robot_model = task.getRobotModel();
    const auto* jmg = robot_model->getJointModelGroup(group);
    if (!jmg) {
      RCLCPP_ERROR(LOGGER, "Planning group '%s' not found in the robot model", group.c_str());
      return false;
    }
    const auto solver = jmg->getSolverInstance();
    RCLCPP_INFO(LOGGER, "IK for %s: %s, default timeout %.4f s, tip link '%s'", group.c_str(),
                solver ? typeid(*solver).name() : "NO SOLVER LOADED", jmg->getDefaultIKTimeout(),
                solver ? solver->getTipFrame().c_str() : "?");

    // ---- Base position (for yaw_auto and reach info) ----
    moveit::core::RobotState model_state(robot_model);
    model_state.setToDefaultValues();
    model_state.update();
    const Eigen::Vector3d base = model_state.getGlobalLinkTransform(base_link).translation();
    const double theta = std::atan2(ty - base.y(), tx - base.x());
    RCLCPP_INFO(LOGGER, "base=[%.3f %.3f %.3f], target=[%.3f %.3f %.3f], bearing %.1f deg, horizontal dist %.3f m, "
                        "dz %.3f m",
                base.x(), base.y(), base.z(), tx, ty, tz, theta * 180.0 / M_PI,
                std::hypot(tx - base.x(), ty - base.y()), tz - base.z());

    auto make_rot = [&](double yaw_val, double pitch_val) {
      return Eigen::Quaterniond(Eigen::AngleAxisd(yaw_val, Eigen::Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(pitch_val, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()));
    };
    auto make_pose = [&](double yaw_val) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = frame_id;
      ps.pose.position.x = tx;
      ps.pose.position.y = ty;
      ps.pose.position.z = tz;
      ps.pose.orientation = tf2::toMsg(make_rot(yaw_val, p));
      return ps;
    };

    // ---- Diagnostic: direct IK sweep (no MTC) ----
    if (node_->get_parameter("diagnose").as_bool()) {
      const double timeout = node_->get_parameter("diagnose_timeout").as_double();
      const int seeds = node_->get_parameter("diagnose_seeds").as_int();
      int successes = 0;
      RCLCPP_INFO(LOGGER, "Diagnose: sweeping yaw (15 deg steps) x pitch {0, 90, 180, -90 deg} at the target "
                          "position, %d seeds each...", seeds);
      for (double pitch_val : { 0.0, M_PI / 2, M_PI, -M_PI / 2 }) {
        for (int i = 0; i < 24; ++i) {
          const double yaw_val = -M_PI + i * (M_PI / 12.0);
          Eigen::Isometry3d tgt = Eigen::Isometry3d::Identity();
          tgt.linear() = make_rot(yaw_val, pitch_val).toRotationMatrix();
          tgt.translation() = Eigen::Vector3d(tx, ty, tz);
          const Eigen::Isometry3d tcp_pose = tgt * ik_frame.inverse();  // ik_frame pose -> tcp link pose

          for (int s = 0; s < seeds; ++s) {
            moveit::core::RobotState st(robot_model);
            st.setToDefaultValues();
            if (s > 0) st.setToRandomPositions(jmg);
            st.update();
            if (st.setFromIK(jmg, tcp_pose, tcp_link, timeout)) {
              ++successes;
              RCLCPP_INFO(LOGGER, "  IK OK: pitch %6.1f deg, yaw %7.1f deg (seed %d)", pitch_val * 180.0 / M_PI,
                          yaw_val * 180.0 / M_PI, s);
              break;
            }
          }
        }
      }
      if (successes == 0) {
        RCLCPP_WARN(LOGGER, "Diagnose: NO orientation is reachable at this position. It is likely out of reach "
                            "(see the distance line above), too low/high, or the IK solver cannot converge. "
                            "Try a closer point or a different kinematics solver.");
      } else {
        RCLCPP_INFO(LOGGER, "Diagnose: %d reachable orientation(s) found; use one of them as target_pitch / "
                            "target_yaw with target_yaw_auto: false.", successes);
      }
    }

    // ---- Candidate target poses ----
    std::vector<geometry_msgs::msg::PoseStamped> targets;
    if (node_->get_parameter("target_yaw_auto").as_bool()) {
      targets.push_back(make_pose(theta + M_PI / 2));
      targets.push_back(make_pose(theta - M_PI / 2));
    } else {
      targets.push_back(make_pose(y));
    }
    RCLCPP_INFO(LOGGER, "Moving %s to xyz=[%.3f %.3f %.3f] in '%s', %zu candidate orientation(s)", arm.c_str(), tx,
                ty, tz, frame_id.c_str(), targets.size());

    // ---- Stages ----
    auto current = std::make_unique<mtc::stages::CurrentState>("current");
    mtc::Stage* current_ptr = current.get();
    task.add(std::move(current));

    auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling->setProperty("max_velocity_scaling_factor", node_->get_parameter("max_velocity_scaling").as_double());
    sampling->setProperty("max_acceleration_scaling_factor",
                          node_->get_parameter("max_acceleration_scaling").as_double());

    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to target", mtc::stages::Connect::GroupPlannerVector{ { group, sampling } });
    connect->setTimeout(node_->get_parameter("connect_timeout").as_double());
    connect->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(connect));

    auto pose_gen = std::make_unique<mtc::stages::FixedCartesianPoses>("target pose");
    for (const auto& t : targets) pose_gen->addPose(t);
    pose_gen->setMonitoredStage(current_ptr);

    auto ik = std::make_unique<mtc::stages::ComputeIK>("target pose IK", std::move(pose_gen));
    ik->setGroup(group);
    ik->setIKFrame(ik_frame, tcp_link);
    ik->setTimeout(node_->get_parameter("ik_timeout").as_double());
    ik->setMaxIKSolutions(node_->get_parameter("ik_max_solutions").as_int());
    ik->setMinSolutionDistance(node_->get_parameter("ik_min_solution_distance").as_double());
    ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
    task.add(std::move(ik));

    // ---- Plan & execute ----
    try {
      task.init();
    } catch (mtc::InitStageException& e) {
      RCLCPP_ERROR_STREAM(LOGGER, e);
      return false;
    }

    if (!task.plan(node_->get_parameter("plan_attempts").as_int())) {
      RCLCPP_ERROR(LOGGER, "Planning failed. 'no IK found' at 'target pose IK' = unreachable pose; failure at "
                           "'move to target' = collision / no path.");
      return false;
    }

    task.introspection().publishSolution(*task.solutions().front());

    if (!node_->get_parameter("execute").as_bool()) {
      RCLCPP_INFO(LOGGER, "execute=false, planned only (solution published to RViz)");
      return true;
    }

    auto result = task.execute(*task.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Execution failed (error code %d)", result.val);
      return false;
    }

    RCLCPP_INFO(LOGGER, "Reached target pose.");
    return true;
  }

private:
  rclcpp::Node::SharedPtr node_;
};


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<MoveArmToPoseNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;
 
  auto spin = std::make_unique<std::thread>([&executor, &node]() {
    executor.add_node(node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(node->getNodeBaseInterface());
  });

  node->setupPlanningScene();
  const bool ok = node->run();

  spin->join();
  return ok ? 0 : 1;
}