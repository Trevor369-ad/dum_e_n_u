#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <thread>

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

    // Which arm and target
    declare("arm", std::string("dum_u"));        // "dum_u" or "dum_e"
    declare("frame_id", std::string("world"));   // frame the target pose is expressed in
    declare("target_x", 0.30);
    declare("target_y", 0.00);
    declare("target_z", 0.20);
    declare("target_roll", 0.0);
    declare("target_pitch", 0.0);
    declare("target_yaw", 0.0);
    declare("rpy_in_degrees", false);

    // Optional offset of the IK frame relative to <arm>_tcp_link (identity = raw TCP).
    // Use the same values as grasp_offset_x/z and grasp_roll/pitch/yaw in the pick-and-place node
    // if you want poses to match it.
    declare("ik_offset_x", 0.0);
    declare("ik_offset_y", 0.0);
    declare("ik_offset_z", 0.0);
    declare("ik_roll", 0.0);
    declare("ik_pitch", 0.0);
    declare("ik_yaw", 0.0);

    // IK
    declare("ik_timeout", 0.1);
    declare("ik_max_solutions", 12);
    declare("ik_min_solution_distance", 0.01);

    // Planning / execution
    declare("connect_timeout", 15.0);
    declare("max_velocity_scaling", 0.5);
    declare("max_acceleration_scaling", 0.5);
    declare("plan_attempts", 5);
    declare("execute", true);

    // Optional ground plane (same as the pick-and-place node)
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
    const std::string arm = node_->get_parameter("arm").as_string();
    if (arm != "dum_u" && arm != "dum_e") {
      RCLCPP_ERROR(LOGGER, "Parameter 'arm' must be 'dum_u' or 'dum_e', got '%s'", arm.c_str());
      return false;
    }
    const std::string group = arm + "_manipulator";
    const std::string tcp_link = arm + "_tcp_link";

    const bool deg = node_->get_parameter("rpy_in_degrees").as_bool();
    const double k = deg ? M_PI / 180.0 : 1.0;

    // ---- Target pose ----
    const double r = node_->get_parameter("target_roll").as_double() * k;
    const double p = node_->get_parameter("target_pitch").as_double() * k;
    const double y = node_->get_parameter("target_yaw").as_double() * k;
    // Convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    const Eigen::Quaterniond q = Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX());

    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = node_->get_parameter("frame_id").as_string();
    target.pose.position.x = node_->get_parameter("target_x").as_double();
    target.pose.position.y = node_->get_parameter("target_y").as_double();
    target.pose.position.z = node_->get_parameter("target_z").as_double();
    target.pose.orientation = tf2::toMsg(q);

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

    RCLCPP_INFO(LOGGER, "Moving %s (group %s, ik link %s) to xyz=[%.3f %.3f %.3f] rpy=[%.3f %.3f %.3f] rad in '%s'",
                arm.c_str(), group.c_str(), tcp_link.c_str(), target.pose.position.x, target.pose.position.y,
                target.pose.position.z, r, p, y, target.header.frame_id.c_str());

    // ---- Build task ----
    mtc::Task task;
    task.stages()->setName("move " + arm + " to pose");
    task.loadRobotModel(node_);

    const auto* jmg = task.getRobotModel()->getJointModelGroup(group);
    if (!jmg) {
      RCLCPP_ERROR(LOGGER, "Planning group '%s' not found in the robot model", group.c_str());
      return false;
    }
    const auto solver = jmg->getSolverInstance();
    RCLCPP_INFO(LOGGER, "IK for %s: %s, default timeout %.4f s", group.c_str(),
                solver ? typeid(*solver).name() : "NO SOLVER LOADED", jmg->getDefaultIKTimeout());

    auto current = std::make_unique<mtc::stages::CurrentState>("current");
    mtc::Stage* current_ptr = current.get();
    task.add(std::move(current));

    auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling->setProperty("max_velocity_scaling_factor", node_->get_parameter("max_velocity_scaling").as_double());
    sampling->setProperty("max_acceleration_scaling_factor",
                          node_->get_parameter("max_acceleration_scaling").as_double());

    // Connect: current state -> IK solution
    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to target", mtc::stages::Connect::GroupPlannerVector{ { group, sampling } });
    connect->setTimeout(node_->get_parameter("connect_timeout").as_double());
    connect->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(connect));

    // Target pose generator wrapped in ComputeIK so we control the IK timeout
    auto pose_gen = std::make_unique<mtc::stages::FixedCartesianPoses>("target pose");
    pose_gen->addPose(target);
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
      RCLCPP_ERROR(LOGGER, "Planning failed. Check the stage table: 0 solutions at 'target pose IK' means "
                           "unreachable/wrong orientation; solutions there but failure at 'move to target' means collision.");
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
  executor.add_node(node->getNodeBaseInterface());
  std::thread spin([&executor]() { executor.spin(); });

  node->setupPlanningScene();
  const bool ok = node->run();

  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}