// #include <rclcpp/rclcpp.hpp>
// #include <moveit/planning_scene/planning_scene.h>
// #include <moveit/planning_scene_interface/planning_scene_interface.h>
// #include <moveit/task_constructor/task.h>
// #include <moveit/task_constructor/solvers.h>
// #include <moveit/task_constructor/stages.h>

// #if __has_include(<tf2_eigen/tf2_eigen.hpp>)
// #include <tf2_eigen/tf2_eigen.hpp>
// #else
// #include <tf2_eigen/tf2_eigen.h>
// #endif

// static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
// namespace mtc = moveit::task_constructor;

// class MTCTaskNode
// {
// public:
//   MTCTaskNode(const rclcpp::NodeOptions& options);
//   rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
//   void doTask();
//   void setupPlanningScene();

// private:
//   mtc::Task createTask();
//   mtc::Task task_;
//   rclcpp::Node::SharedPtr node_;
//   // Keep PSI alive so it doesn't drop collision objects
//   std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
// };

// MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
//   : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
// {
// }

// rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
// {
//   return node_->get_node_base_interface();
// }

// void MTCTaskNode::setupPlanningScene()
// {
//   moveit_msgs::msg::CollisionObject object;
//   object.id = "object";
//   object.header.frame_id = "world";
//   object.primitives.resize(1);
//   object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
//   // Radius: 2cm, Height: 10cm
//   object.primitives[0].dimensions = { 0.1, 0.02 }; 

//   geometry_msgs::msg::Pose pose;
//   pose.position.x = 0.35;  // 35 cm directly in front of the robot
//   pose.position.y = 0.0;
//   pose.position.z = 0.12;  // Sitting on the floor (half of the 10cm height)
//   pose.orientation.w = 1.0;
//   object.pose = pose;

//   psi_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();
//   psi_->applyCollisionObject(object);
// }

// void MTCTaskNode::doTask()
// {
//   task_ = createTask();

//   try {
//     task_.init();
//   } catch (mtc::InitStageException& e) {
//     RCLCPP_ERROR_STREAM(LOGGER, e);
//     return;
//   }

//   if (!task_.plan(5)) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
//     return;
//   }
  
//   task_.introspection().publishSolution(*task_.solutions().front());

//   auto result = task_.execute(*task_.solutions().front());
//   if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
//     return;
//   }

//   RCLCPP_INFO(LOGGER, "Task Execution Complete!");
// }

// mtc::Task MTCTaskNode::createTask()
// {
//   mtc::Task task;
//   task.stages()->setName("dum_e pick task");
//   task.loadRobotModel(node_);

//   const auto& arm_group_name = "dum_e_manipulator";
//   const auto& hand_group_name = "dum_e_hand";
//   const auto& hand_frame = "tcp_link"; // Your new perfect frame!

//   task.setProperty("group", arm_group_name);
//   task.setProperty("eef", hand_group_name);
//   task.setProperty("ik_frame", hand_frame);

//   mtc::Stage* current_state_ptr = nullptr;

//   auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
//   current_state_ptr = stage_state_current.get();
//   task.add(std::move(stage_state_current));

//   auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
//   auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  
//   auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
//   // cartesian_planner->setMaxVelocityScalingFactor(1.0);
//   // cartesian_planner->setMaxAccelerationScalingFactor(1.0);
//   // cartesian_planner->setStepSize(.01);

//   // 1. Open Hand
//   auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
//   stage_open_hand->setGroup(hand_group_name);
//   stage_open_hand->setGoal("open");
//   task.add(std::move(stage_open_hand));

//   // 2. Move to Pick
//   auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
//     "move to pick", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
//   stage_move_to_pick->setTimeout(10.0);
//   stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
//   task.add(std::move(stage_move_to_pick));

//   // 3. Pick Object Container
//   {
//     auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
//     task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
//     grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

//     // 3a. Approach Object (Move forward along tcp_link Z axis)
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
//       stage->properties().set("marker_ns", "approach_object");
//       stage->properties().set("link", hand_frame);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(0.02, 0.15); // Move 5 to 15 cm forward

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = hand_frame;
//       vec.vector.z = 1.0; // tcp_link Z axis points forward!
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     // 3b. Generate Grasp Pose
//     {
//       auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
//       stage->properties().configureInitFrom(mtc::Stage::PARENT);
//       stage->properties().set("marker_ns", "grasp_pose");
//       stage->setPreGraspPose("open");
//       stage->setObject("object");
//       stage->setAngleDelta(M_PI / 36); // Try multiple angles around the cylinder
//       stage->setMonitoredStage(current_state_ptr);

//       // THE FIX: Rotate -90 degrees around Y so the gripper approaches from the side!
//       Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
      
//       Eigen::Matrix3d rotation_matrix;
//       rotation_matrix <<  0,  0, -1,
//                           0,  1,  0,
//                           1,  0,  0;
//       grasp_frame_transform.linear() = rotation_matrix;
//       grasp_frame_transform.translation().z() = 0.0; // Keep offset at 0

//       auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
//       wrapper->setMaxIKSolutions(12);
//       wrapper->setMinSolutionDistance(0.01); // Lower distance to accept more solutions
//       wrapper->setIKFrame(grasp_frame_transform, hand_frame);
//       wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
//       wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
//       grasp->insert(std::move(wrapper));
//     }

//     // 3c. Allow Collision
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
//       stage->allowCollisions("object",
//                              task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
//                              true);
//       grasp->insert(std::move(stage));
//     }

//     // 3d. Close Hand
//     {
//       auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
//       stage->setGroup(hand_group_name);
//       stage->setGoal("close");
//       grasp->insert(std::move(stage));
//     }

//     // 3e. Attach Object
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
//       stage->attachObject("object", hand_frame);
//       grasp->insert(std::move(stage));
//     }

//     // 3f. Lift Object (Move UP along world Z axis)
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(0.05, 0.2); // Lift 5 to 20 cm up
//       stage->setIKFrame(hand_frame);
//       stage->properties().set("marker_ns", "lift_object");

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = "world"; 
//       vec.vector.z = 1.0; // World Z axis points UP
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     task.add(std::move(grasp));
//   }

//   return task;
// }

// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::NodeOptions options;
//   options.automatically_declare_parameters_from_overrides(true);

//   auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
//   rclcpp::executors::MultiThreadedExecutor executor;

//   auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
//     executor.add_node(mtc_task_node->getNodeBaseInterface());
//     executor.spin();
//     executor.remove_node(mtc_task_node->getNodeBaseInterface());
//   });

//   mtc_task_node->setupPlanningScene();
//   mtc_task_node->doTask();

//   rclcpp::shutdown();
//   spin_thread->join();
//   return 0;
// }









// #include <rclcpp/rclcpp.hpp>
// #include <moveit/planning_scene/planning_scene.h>
// #include <moveit/planning_scene_interface/planning_scene_interface.h>
// #include <moveit/task_constructor/task.h>
// #include <moveit/task_constructor/solvers.h>
// #include <moveit/task_constructor/stages.h>

// #if __has_include(<tf2_eigen/tf2_eigen.hpp>)
// #include <tf2_eigen/tf2_eigen.hpp>
// #else
// #include <tf2_eigen/tf2_eigen.h>
// #endif

// static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
// namespace mtc = moveit::task_constructor;

// class MTCTaskNode
// {
// public:
//   MTCTaskNode(const rclcpp::NodeOptions& options);
//   rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
//   void doTask();
//   void setupPlanningScene();

// private:
//   mtc::Task createTask();
//   mtc::Task task_;
//   rclcpp::Node::SharedPtr node_;
//   std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
// };

// MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
//   : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
// {
//   // DECLARE ALL PARAMETERS WITH DEFAULTS
//   node_->declare_parameter<double>("object_radius", 0.02);
//   node_->declare_parameter<double>("object_height", 0.10);
//   node_->declare_parameter<double>("object_x", 0.35);
//   node_->declare_parameter<double>("object_y", 0.00);
//   node_->declare_parameter<double>("object_z", 0.12);

//   node_->declare_parameter<std::string>("hand_open_pose", "open");
//   node_->declare_parameter<std::string>("hand_close_pose", "close");

//   node_->declare_parameter<double>("connect_timeout", 10.0);
//   node_->declare_parameter<double>("cartesian_step_size", 0.01);
//   node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);

//   node_->declare_parameter<double>("approach_min_dist", 0.02);
//   node_->declare_parameter<double>("approach_max_dist", 0.15);

//   node_->declare_parameter<double>("grasp_angle_delta", M_PI / 36);
//   node_->declare_parameter<int>("grasp_max_ik_solutions", 12);
//   node_->declare_parameter<double>("grasp_min_ik_distance", 0.01);
//   node_->declare_parameter<double>("grasp_offset_z", 0.0);

//   node_->declare_parameter<double>("lift_min_dist", 0.05);
//   node_->declare_parameter<double>("lift_max_dist", 0.20);
// }

// rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
// {
//   return node_->get_node_base_interface();
// }

// void MTCTaskNode::setupPlanningScene()
// {
//   psi_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

//   // 1. Remove the old object first so we don't get ghost collisions during iteration!
//   moveit_msgs::msg::CollisionObject remove_object;
//   remove_object.id = "object";
//   remove_object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
//   psi_->applyCollisionObject(remove_object);

//   // 2. Read object params
//   double radius = node_->get_parameter("object_radius").as_double();
//   double height = node_->get_parameter("object_height").as_double();
//   double obj_x = node_->get_parameter("object_x").as_double();
//   double obj_y = node_->get_parameter("object_y").as_double();
//   double obj_z = node_->get_parameter("object_z").as_double();

//   // 3. Spawn the new object
//   moveit_msgs::msg::CollisionObject object;
//   object.id = "object";
//   object.header.frame_id = "world";
//   object.primitives.resize(1);
//   object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
//   object.primitives[0].dimensions = { height, radius }; 

//   geometry_msgs::msg::Pose pose;
//   pose.position.x = obj_x;
//   pose.position.y = obj_y;
//   pose.position.z = obj_z;
//   pose.orientation.w = 1.0;
//   object.pose = pose;

//   object.operation = moveit_msgs::msg::CollisionObject::ADD;
//   psi_->applyCollisionObject(object);
// }

// void MTCTaskNode::doTask()
// {
//   task_ = createTask();

//   try {
//     task_.init();
//   } catch (mtc::InitStageException& e) {
//     RCLCPP_ERROR_STREAM(LOGGER, e);
//     return;
//   }

//   if (!task_.plan(5)) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
//     return;
//   }
  
//   task_.introspection().publishSolution(*task_.solutions().front());

//   auto result = task_.execute(*task_.solutions().front());
//   if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
//     return;
//   }

//   RCLCPP_INFO(LOGGER, "Task Execution Complete!");
// }

// mtc::Task MTCTaskNode::createTask()
// {
//   mtc::Task task;
//   task.stages()->setName("dum_e pick task");
//   task.loadRobotModel(node_);

//   const auto& arm_group_name = "dum_e_manipulator";
//   const auto& hand_group_name = "dum_e_hand";
//   const auto& hand_frame = "tcp_link"; 

//   task.setProperty("group", arm_group_name);
//   task.setProperty("eef", hand_group_name);
//   task.setProperty("ik_frame", hand_frame);

//   mtc::Stage* current_state_ptr = nullptr;
//   auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
//   current_state_ptr = stage_state_current.get();
//   task.add(std::move(stage_state_current));

//   auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
//   auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  
//   auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
//   cartesian_planner->setStepSize(node_->get_parameter("cartesian_step_size").as_double());
//   cartesian_planner->setJumpThreshold(node_->get_parameter("cartesian_jump_threshold").as_double()); // Fixes the warning!

//   // 1. Open Hand
//   auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
//   stage_open_hand->setGroup(hand_group_name);
//   stage_open_hand->setGoal(node_->get_parameter("hand_open_pose").as_string());
//   task.add(std::move(stage_open_hand));

//   // 2. Move to Pick
//   auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
//     "move to pick", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
//   stage_move_to_pick->setTimeout(node_->get_parameter("connect_timeout").as_double());
//   stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
//   task.add(std::move(stage_move_to_pick));

//   // 3. Pick Object Container
//   {
//     auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
//     task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
//     grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

//     // 3a. Approach Object
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
//       stage->properties().set("marker_ns", "approach_object");
//       stage->properties().set("link", hand_frame);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//           node_->get_parameter("approach_min_dist").as_double(),
//           node_->get_parameter("approach_max_dist").as_double()); 

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = hand_frame;
//       vec.vector.z = 1.0;
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     // 3b. Generate Grasp Pose
//     {
//       auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
//       stage->properties().configureInitFrom(mtc::Stage::PARENT);
//       stage->properties().set("marker_ns", "grasp_pose");
//       stage->setPreGraspPose(node_->get_parameter("hand_open_pose").as_string());
//       stage->setObject("object");
//       stage->setAngleDelta(node_->get_parameter("grasp_angle_delta").as_double()); 
//       stage->setMonitoredStage(current_state_ptr);

//       Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
//       Eigen::Matrix3d rotation_matrix;
//       rotation_matrix <<  0,  0, -1,
//                           0,  1,  0,
//                           1,  0,  0;
//       grasp_frame_transform.linear() = rotation_matrix;
//       grasp_frame_transform.translation().z() = node_->get_parameter("grasp_offset_z").as_double(); 

//       auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
//       wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
//       wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double()); 
//       wrapper->setIKFrame(grasp_frame_transform, hand_frame);
//       wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
//       wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
//       grasp->insert(std::move(wrapper));
//     }

//     // 3c. Allow Collision
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
//       stage->allowCollisions("object",
//                              task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
//                              true);
//       grasp->insert(std::move(stage));
//     }

//     // 3d. Close Hand
//     {
//       auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
//       stage->setGroup(hand_group_name);
//       stage->setGoal(node_->get_parameter("hand_close_pose").as_string());
//       grasp->insert(std::move(stage));
//     }

//     // 3e. Attach Object
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
//       stage->attachObject("object", hand_frame);
//       grasp->insert(std::move(stage));
//     }

//     // 3f. Lift Object
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//           node_->get_parameter("lift_min_dist").as_double(), 
//           node_->get_parameter("lift_max_dist").as_double());
//       stage->setIKFrame(hand_frame);
//       stage->properties().set("marker_ns", "lift_object");

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = "world"; 
//       vec.vector.z = 1.0; 
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     task.add(std::move(grasp));
//   }

//   return task;
// }

// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::NodeOptions options;
//   // This line is what allows it to read the YAML file automatically!
//   options.automatically_declare_parameters_from_overrides(true);

//   auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
//   rclcpp::executors::MultiThreadedExecutor executor;

//   auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
//     executor.add_node(mtc_task_node->getNodeBaseInterface());
//     executor.spin();
//     executor.remove_node(mtc_task_node->getNodeBaseInterface());
//   });

//   mtc_task_node->setupPlanningScene();
//   mtc_task_node->doTask();

//   rclcpp::shutdown();
//   spin_thread->join();
//   return 0;
// }

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/stages/predicate_filter.h>

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

// Pointer to pass the attached object forward to the Place stage
mtc::Stage* attach_object_stage = nullptr;

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();
  void setupPlanningScene();

private:
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
};

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
  // DECLARE PARAMETERS SAFELY (Check if the YAML already loaded them first!)
  
  if (!node_->has_parameter("object_radius")) node_->declare_parameter<double>("object_radius", 0.02);
  if (!node_->has_parameter("object_height")) node_->declare_parameter<double>("object_height", 0.10);
  if (!node_->has_parameter("object_x")) node_->declare_parameter<double>("object_x", 0.35);
  if (!node_->has_parameter("object_y")) node_->declare_parameter<double>("object_y", 0.00);
  if (!node_->has_parameter("object_z")) node_->declare_parameter<double>("object_z", 0.12);

  if (!node_->has_parameter("hand_open_pose")) node_->declare_parameter<std::string>("hand_open_pose", "open");
  if (!node_->has_parameter("hand_close_pose")) node_->declare_parameter<std::string>("hand_close_pose", "close");
  if (!node_->has_parameter("manipulator_ready_pose")) node_->declare_parameter<std::string>("manipulator_ready_pose", "ready");

  if (!node_->has_parameter("connect_timeout")) node_->declare_parameter<double>("connect_timeout", 10.0);
  if (!node_->has_parameter("cartesian_step_size")) node_->declare_parameter<double>("cartesian_step_size", 0.01);
  if (!node_->has_parameter("cartesian_jump_threshold")) node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);

  if (!node_->has_parameter("approach_min_dist")) node_->declare_parameter<double>("approach_min_dist", 0.02);
  if (!node_->has_parameter("approach_max_dist")) node_->declare_parameter<double>("approach_max_dist", 0.15);

  if (!node_->has_parameter("grasp_angle_delta")) node_->declare_parameter<double>("grasp_angle_delta", M_PI / 36.0);
  if (!node_->has_parameter("grasp_max_ik_solutions")) node_->declare_parameter<int>("grasp_max_ik_solutions", 12);
  if (!node_->has_parameter("grasp_min_ik_distance")) node_->declare_parameter<double>("grasp_min_ik_distance", 0.01);

  if (!node_->has_parameter("grasp_roll")) node_->declare_parameter<double>("grasp_roll", 0.0);
  if (!node_->has_parameter("grasp_pitch")) node_->declare_parameter<double>("grasp_pitch", 0.0);
  if (!node_->has_parameter("grasp_yaw")) node_->declare_parameter<double>("grasp_yaw", 0.0);
  if (!node_->has_parameter("grasp_offset_z")) node_->declare_parameter<double>("grasp_offset_z", 0.0);
  if (!node_->has_parameter("grasp_offset_x")) node_->declare_parameter<double>("grasp_offset_x", 0.0);

  if (!node_->has_parameter("lift_min_dist")) node_->declare_parameter<double>("lift_min_dist", 0.05);
  if (!node_->has_parameter("lift_max_dist")) node_->declare_parameter<double>("lift_max_dist", 0.20);
  if (!node_->has_parameter("grasp_min_angle")) node_->declare_parameter<double>("grasp_min_angle", -M_PI / 2.0); // -90 deg
  if (!node_->has_parameter("grasp_max_angle")) node_->declare_parameter<double>("grasp_max_angle", M_PI / 2.0);  // +90 deg
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

void MTCTaskNode::setupPlanningScene()
{
  psi_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

  moveit_msgs::msg::CollisionObject remove_object;
  remove_object.id = "object";
  remove_object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  psi_->applyCollisionObject(remove_object);

  moveit_msgs::msg::CollisionObject object;
  object.id = "object";
  object.header.frame_id = "world";
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  object.primitives[0].dimensions = { 
    node_->get_parameter("object_height").as_double(), 
    node_->get_parameter("object_radius").as_double() 
  }; 

  geometry_msgs::msg::Pose pose;
  pose.position.x = node_->get_parameter("object_x").as_double();
  pose.position.y = node_->get_parameter("object_y").as_double();
  pose.position.z = node_->get_parameter("object_z").as_double();
  pose.orientation.w = 1.0;
  object.pose = pose;

  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  psi_->applyCollisionObject(object);
}

void MTCTaskNode::doTask()
{
  task_ = createTask();

  try {
    task_.init();
  } catch (mtc::InitStageException& e) {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }

  if (!task_.plan(5)) {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }
  
  task_.introspection().publishSolution(*task_.solutions().front());

  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }

  RCLCPP_INFO(LOGGER, "Task Execution Complete!");
}

mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("dum_e pick task");
  task.loadRobotModel(node_);

  const auto& arm_group_name = "dum_e_manipulator";
  const auto& hand_group_name = "dum_e_hand";
  const auto& hand_frame = "tcp_link"; 

  task.setProperty("group", arm_group_name);
  task.setProperty("eef", hand_group_name);
  task.setProperty("ik_frame", hand_frame);

  mtc::Stage* current_state_ptr = nullptr;
  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
  current_state_ptr = stage_state_current.get();
  task.add(std::move(stage_state_current));

  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setStepSize(node_->get_parameter("cartesian_step_size").as_double());
  cartesian_planner->setJumpThreshold(node_->get_parameter("cartesian_jump_threshold").as_double()); 

  auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
  stage_open_hand->setGroup(hand_group_name);
  stage_open_hand->setGoal(node_->get_parameter("hand_open_pose").as_string());
  task.add(std::move(stage_open_hand));

  auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
    "move to pick", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
  stage_move_to_pick->setTimeout(node_->get_parameter("connect_timeout").as_double());
  stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(stage_move_to_pick));

  {
    auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
    task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
    grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
      stage->properties().set("marker_ns", "approach_object");
      stage->properties().set("link", hand_frame);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(
          node_->get_parameter("approach_min_dist").as_double(),
          node_->get_parameter("approach_max_dist").as_double()); 

      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = 1.0;
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }


    // 3b. Generate Grasp Pose
    {
      auto grasp_generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
      
      // THE FIX: Explicitly set the 'eef' property instead of trying to inherit it through the filter!
      grasp_generator->properties().set("eef", hand_group_name);
      
      grasp_generator->properties().set("marker_ns", "grasp_pose");
      grasp_generator->setPreGraspPose(node_->get_parameter("hand_open_pose").as_string());
      grasp_generator->setObject("object");
      grasp_generator->setAngleDelta(node_->get_parameter("grasp_angle_delta").as_double()); 
      grasp_generator->setMonitoredStage(current_state_ptr);

      // --- THE BOUNCER: PREDICATE FILTER ---
      double min_angle = node_->get_parameter("grasp_min_angle").as_double();
      double max_angle = node_->get_parameter("grasp_max_angle").as_double();

      auto filter = std::make_unique<mtc::stages::PredicateFilter>("filter grasp angles", std::move(grasp_generator));
      filter->setPredicate([min_angle, max_angle](const mtc::SolutionBase& s, std::string& comment) {
        
        const auto& target = s.start()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose");
        
        double w = target.pose.orientation.w;
        double x = target.pose.orientation.x;
        double y = target.pose.orientation.y;
        double z = target.pose.orientation.z;
        double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

        // --- SMART ANGLE CHECK (Handles wrap-around ranges!) ---
        bool is_valid = false;
        
        if (min_angle <= max_angle) {
          // Normal range (e.g., -90 to +90)
          is_valid = (yaw >= min_angle && yaw <= max_angle);
        } else {
          // Wrap-around range (e.g., +90 to -90)
          is_valid = (yaw >= min_angle || yaw <= max_angle);
        }

        if (is_valid) {
          return true;
        } else {
          comment = "Angle outside allowed range";
          return false;
        }
      });

      // --- APPLY YAML ROLL, PITCH, YAW TO GRASP ROTATION ---
      double roll = node_->get_parameter("grasp_roll").as_double();
      double pitch = node_->get_parameter("grasp_pitch").as_double();
      double yaw_offset = node_->get_parameter("grasp_yaw").as_double();

      Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
      Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
      Eigen::AngleAxisd yawAngle(yaw_offset, Eigen::Vector3d::UnitZ());

      Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
      grasp_frame_transform.linear() = (yawAngle * pitchAngle * rollAngle).matrix();
      grasp_frame_transform.translation().z() = node_->get_parameter("grasp_offset_z").as_double(); 
      grasp_frame_transform.translation().x() = node_->get_parameter("grasp_offset_x").as_double(); 

      auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(filter));
      wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
      wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double()); 
      wrapper->setIKFrame(grasp_frame_transform, hand_frame);
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      grasp->insert(std::move(wrapper));
    }

    // 3c. Allow Collision (Fingers are allowed to touch the object!)
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
      stage->allowCollisions("object",
                             task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
                             true);
      grasp->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
      stage->setGroup(hand_group_name);
      stage->setGoal(node_->get_parameter("hand_close_pose").as_string());
      grasp->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject("object", hand_frame);
      attach_object_stage = stage.get();
      grasp->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(
          node_->get_parameter("lift_min_dist").as_double(), 
          node_->get_parameter("lift_max_dist").as_double());
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "lift_object");

      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world"; 
      vec.vector.z = 1.0; 
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }

    task.add(std::move(grasp));
  }
  
  // ========================================================
  // PLACE PHASE
  // ========================================================

  auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
    "move to place", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
  stage_move_to_place->setTimeout(node_->get_parameter("connect_timeout").as_double());
  stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(stage_move_to_place));

  {
    auto place = std::make_unique<mtc::SerialContainer>("place object");
    task.properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
    place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    // 5a. Lower Object
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
      stage->properties().set("marker_ns", "lower_object");
      stage->properties().set("link", hand_frame);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(
        node_->get_parameter("lower_min_dist").as_double(),
        node_->get_parameter("lower_max_dist").as_double()
      );

      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.z = -1.0; // Move DOWN
      stage->setDirection(vec);
      place->insert(std::move(stage));
    }

    // 5b. Generate Place Pose
    {
      auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      stage->properties().set("marker_ns", "place_pose");
      stage->setObject("object"); // Target the object, not the gripper!

      geometry_msgs::msg::PoseStamped target_pose_msg;
      target_pose_msg.header.frame_id = "world";
      target_pose_msg.pose.position.x = node_->get_parameter("place_x").as_double();
      target_pose_msg.pose.position.y = node_->get_parameter("place_y").as_double();
      target_pose_msg.pose.position.z = node_->get_parameter("place_z").as_double();

      double roll = node_->get_parameter("place_roll").as_double();
      double pitch = node_->get_parameter("place_pitch").as_double();
      double yaw = node_->get_parameter("place_yaw").as_double();
      Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
      Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
      Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
      Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
      
      target_pose_msg.pose.orientation.w = q.w();
      target_pose_msg.pose.orientation.x = q.x();
      target_pose_msg.pose.orientation.y = q.y();
      target_pose_msg.pose.orientation.z = q.z();

      stage->setPose(target_pose_msg);
      stage->setMonitoredStage(attach_object_stage); // Must link back to when we picked it up!

      auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
      wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
      wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
      
      // CRITICAL: When placing, the IK Frame is the object itself!
      wrapper->setIKFrame("object");
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      place->insert(std::move(wrapper));
    }

    // 5c. Open Hand
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
      stage->setGroup(hand_group_name);
      stage->setGoal(node_->get_parameter("hand_open_pose").as_string());
      place->insert(std::move(stage));
    }

    // 5d. Forbid Collision (hand, object)
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
      stage->allowCollisions("object",
                             task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
                             false);
      place->insert(std::move(stage));
    }

    // 5e. Detach Object
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      stage->detachObject("object", hand_frame);
      place->insert(std::move(stage));
    }

    // 5f. Retreat
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(
        node_->get_parameter("retreat_min_dist").as_double(),
        node_->get_parameter("retreat_max_dist").as_double()
      );
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "retreat");

      // Retreat moves backwards along the gripper's Z axis (-1.0)
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = -1.0; 
      stage->setDirection(vec);
      place->insert(std::move(stage));
    }
    
    task.add(std::move(place));
  } 

  auto ready = std::make_unique<mtc::stages::MoveTo>("ready pose", interpolation_planner);
  ready->setGroup(arm_group_name);
  ready->setGoal(node_->get_parameter("manipulator_ready_pose").as_string());
  task.add(std::move(ready));

  return task;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  mtc_task_node->setupPlanningScene();
  mtc_task_node->doTask();

  spin_thread->join();
  return 0;
}



// //////////////////////////////Complete Pick and Place//////////////////////////////////
// #include <rclcpp/rclcpp.hpp>
// #include <moveit/planning_scene/planning_scene.h>
// #include <moveit/planning_scene_interface/planning_scene_interface.h>
// #include <moveit/task_constructor/task.h>
// #include <moveit/task_constructor/solvers.h>
// #include <moveit/task_constructor/stages.h>
// #include <moveit/task_constructor/stages/predicate_filter.h>

// #if __has_include(<tf2_eigen/tf2_eigen.hpp>)
// #include <tf2_eigen/tf2_eigen.hpp>
// #else
// #include <tf2_eigen/tf2_eigen.h>
// #endif

// static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
// namespace mtc = moveit::task_constructor;

// class MTCTaskNode
// {
// public:
//   MTCTaskNode(const rclcpp::NodeOptions& options);
//   rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
//   void doTask();
//   void setupPlanningScene();

// private:
//   mtc::Task createTask();
//   mtc::Task task_;
//   rclcpp::Node::SharedPtr node_;
//   std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
// };

// MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
//   : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
// {
//   // --- EXISTING PICK PARAMETERS ---
//   if (!node_->has_parameter("object_radius")) node_->declare_parameter<double>("object_radius", 0.02);
//   if (!node_->has_parameter("object_height")) node_->declare_parameter<double>("object_height", 0.10);
//   if (!node_->has_parameter("object_x")) node_->declare_parameter<double>("object_x", 0.35);
//   if (!node_->has_parameter("object_y")) node_->declare_parameter<double>("object_y", 0.00);
//   if (!node_->has_parameter("object_z")) node_->declare_parameter<double>("object_z", 0.05);

//   if (!node_->has_parameter("hand_open_pose")) node_->declare_parameter<std::string>("hand_open_pose", "open");
//   if (!node_->has_parameter("hand_close_pose")) node_->declare_parameter<std::string>("hand_close_pose", "close");

//   if (!node_->has_parameter("connect_timeout")) node_->declare_parameter<double>("connect_timeout", 15.0);
//   if (!node_->has_parameter("cartesian_step_size")) node_->declare_parameter<double>("cartesian_step_size", 0.01);
//   if (!node_->has_parameter("cartesian_jump_threshold")) node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);

//   if (!node_->has_parameter("approach_min_dist")) node_->declare_parameter<double>("approach_min_dist", 0.02);
//   if (!node_->has_parameter("approach_max_dist")) node_->declare_parameter<double>("approach_max_dist", 0.15);

//   if (!node_->has_parameter("grasp_angle_delta")) node_->declare_parameter<double>("grasp_angle_delta", M_PI / 12.0);
//   if (!node_->has_parameter("grasp_max_ik_solutions")) node_->declare_parameter<int>("grasp_max_ik_solutions", 12);
//   if (!node_->has_parameter("grasp_min_ik_distance")) node_->declare_parameter<double>("grasp_min_ik_distance", 0.01);

//   if (!node_->has_parameter("grasp_roll")) node_->declare_parameter<double>("grasp_roll", 0.0);
//   if (!node_->has_parameter("grasp_pitch")) node_->declare_parameter<double>("grasp_pitch", 0.0);
//   if (!node_->has_parameter("grasp_yaw")) node_->declare_parameter<double>("grasp_yaw", 0.0);
//   if (!node_->has_parameter("grasp_offset_z")) node_->declare_parameter<double>("grasp_offset_z", 0.0);
//   if (!node_->has_parameter("grasp_offset_x")) node_->declare_parameter<double>("grasp_offset_x", 0.0);

//   if (!node_->has_parameter("lift_min_dist")) node_->declare_parameter<double>("lift_min_dist", 0.05);
//   if (!node_->has_parameter("lift_max_dist")) node_->declare_parameter<double>("lift_max_dist", 0.20);
//   if (!node_->has_parameter("grasp_min_angle")) node_->declare_parameter<double>("grasp_min_angle", -M_PI / 2.0);
//   if (!node_->has_parameter("grasp_max_angle")) node_->declare_parameter<double>("grasp_max_angle", M_PI / 2.0); 

//   // --- NEW PLACE PARAMETERS ---
//   if (!node_->has_parameter("place_x")) node_->declare_parameter<double>("place_x", 0.35);
//   if (!node_->has_parameter("place_y")) node_->declare_parameter<double>("place_y", 0.20);
//   if (!node_->has_parameter("place_z")) node_->declare_parameter<double>("place_z", 0.05);
//   if (!node_->has_parameter("place_roll")) node_->declare_parameter<double>("place_roll", 0.0);
//   if (!node_->has_parameter("place_pitch")) node_->declare_parameter<double>("place_pitch", 0.0);
//   if (!node_->has_parameter("place_yaw")) node_->declare_parameter<double>("place_yaw", 0.0);

//   if (!node_->has_parameter("lower_min_dist")) node_->declare_parameter<double>("lower_min_dist", 0.02);
//   if (!node_->has_parameter("lower_max_dist")) node_->declare_parameter<double>("lower_max_dist", 0.15);
//   if (!node_->has_parameter("retreat_min_dist")) node_->declare_parameter<double>("retreat_min_dist", 0.05);
//   if (!node_->has_parameter("retreat_max_dist")) node_->declare_parameter<double>("retreat_max_dist", 0.20);
// }

// rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
// {
//   return node_->get_node_base_interface();
// }

// void MTCTaskNode::setupPlanningScene()
// {
//   psi_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

//   moveit_msgs::msg::CollisionObject remove_object;
//   remove_object.id = "object";
//   remove_object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
//   psi_->applyCollisionObject(remove_object);

//   moveit_msgs::msg::CollisionObject object;
//   object.id = "object";
//   object.header.frame_id = "world";
//   object.primitives.resize(1);
//   object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
//   object.primitives[0].dimensions = { 
//     node_->get_parameter("object_height").as_double(), 
//     node_->get_parameter("object_radius").as_double() 
//   }; 

//   geometry_msgs::msg::Pose pose;
//   pose.position.x = node_->get_parameter("object_x").as_double();
//   pose.position.y = node_->get_parameter("object_y").as_double();
//   pose.position.z = node_->get_parameter("object_z").as_double();
//   pose.orientation.w = 1.0;
//   object.pose = pose;

//   object.operation = moveit_msgs::msg::CollisionObject::ADD;
//   psi_->applyCollisionObject(object);
// }

// void MTCTaskNode::doTask()
// {
//   task_ = createTask();

//   try {
//     task_.init();
//   } catch (mtc::InitStageException& e) {
//     RCLCPP_ERROR_STREAM(LOGGER, e);
//     return;
//   }

//   if (!task_.plan(5)) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
//     return;
//   }
  
//   task_.introspection().publishSolution(*task_.solutions().front());

//   auto result = task_.execute(*task_.solutions().front());
//   if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
//     RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
//     return;
//   }

//   RCLCPP_INFO(LOGGER, "Task Execution Complete!");
// }

// mtc::Task MTCTaskNode::createTask()
// {
//   mtc::Task task;
//   task.stages()->setName("dum_e pick and place");
//   task.loadRobotModel(node_);

//   const auto& arm_group_name = "dum_e_manipulator";
//   const auto& hand_group_name = "dum_e_hand";
//   const auto& hand_frame = "tcp_link"; 

//   task.setProperty("group", arm_group_name);
//   task.setProperty("eef", hand_group_name);
//   task.setProperty("ik_frame", hand_frame);

//   mtc::Stage* current_state_ptr = nullptr;
//   auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
//   current_state_ptr = stage_state_current.get();
//   task.add(std::move(stage_state_current));

//   auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
//   auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  
//   auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
//   cartesian_planner->setStepSize(node_->get_parameter("cartesian_step_size").as_double());
//   cartesian_planner->setJumpThreshold(node_->get_parameter("cartesian_jump_threshold").as_double()); 

//   auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
//   stage_open_hand->setGroup(hand_group_name);
//   stage_open_hand->setGoal(node_->get_parameter("hand_open_pose").as_string());
//   task.add(std::move(stage_open_hand));

//   auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
//     "move to pick", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
//   stage_move_to_pick->setTimeout(node_->get_parameter("connect_timeout").as_double());
//   stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
//   task.add(std::move(stage_move_to_pick));

//   // Pointer to pass the attached object forward to the Place stage
//   mtc::Stage* attach_object_stage = nullptr;

//   // ========================================================
//   // PICK PHASE
//   // ========================================================
//   {
//     auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
//     task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
//     grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
//       stage->properties().set("marker_ns", "approach_object");
//       stage->properties().set("link", hand_frame);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//           node_->get_parameter("approach_min_dist").as_double(),
//           node_->get_parameter("approach_max_dist").as_double()); 

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = hand_frame;
//       vec.vector.z = 1.0;
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     {
//       auto grasp_generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
//       grasp_generator->properties().set("eef", hand_group_name);
//       grasp_generator->properties().set("marker_ns", "grasp_pose");
//       grasp_generator->setPreGraspPose(node_->get_parameter("hand_open_pose").as_string());
//       grasp_generator->setObject("object");
//       grasp_generator->setAngleDelta(node_->get_parameter("grasp_angle_delta").as_double()); 
//       grasp_generator->setMonitoredStage(current_state_ptr);

//       double min_angle = node_->get_parameter("grasp_min_angle").as_double();
//       double max_angle = node_->get_parameter("grasp_max_angle").as_double();

//       auto filter = std::make_unique<mtc::stages::PredicateFilter>("filter grasp angles", std::move(grasp_generator));
//       filter->setPredicate([min_angle, max_angle](const mtc::SolutionBase& s, std::string& comment) {
//         const auto& target = s.start()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose");
//         double w = target.pose.orientation.w;
//         double x = target.pose.orientation.x;
//         double y = target.pose.orientation.y;
//         double z = target.pose.orientation.z;
//         double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

//         bool is_valid = false;
//         if (min_angle <= max_angle) is_valid = (yaw >= min_angle && yaw <= max_angle);
//         else is_valid = (yaw >= min_angle || yaw <= max_angle);

//         if (is_valid) return true;
//         else { comment = "Angle outside allowed range"; return false; }
//       });

//       double roll = node_->get_parameter("grasp_roll").as_double();
//       double pitch = node_->get_parameter("grasp_pitch").as_double();
//       double yaw_offset = node_->get_parameter("grasp_yaw").as_double();

//       Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
//       Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
//       Eigen::AngleAxisd yawAngle(yaw_offset, Eigen::Vector3d::UnitZ());

//       Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
//       grasp_frame_transform.linear() = (yawAngle * pitchAngle * rollAngle).matrix();
//       grasp_frame_transform.translation().z() = node_->get_parameter("grasp_offset_z").as_double(); 
//       grasp_frame_transform.translation().x() = node_->get_parameter("grasp_offset_x").as_double(); 

//       auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(filter));
//       wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
//       wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double()); 
//       wrapper->setIKFrame(grasp_frame_transform, hand_frame);
//       wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
//       wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
//       grasp->insert(std::move(wrapper));
//     }

//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
//       stage->allowCollisions("object",
//                              task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
//                              true);
//       grasp->insert(std::move(stage));
//     }

//     {
//       auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
//       stage->setGroup(hand_group_name);
//       stage->setGoal(node_->get_parameter("hand_close_pose").as_string());
//       grasp->insert(std::move(stage));
//     }

//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
//       stage->attachObject("object", hand_frame);
//       attach_object_stage = stage.get(); // Save pointer for place stage!
//       grasp->insert(std::move(stage));
//     }

//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//           node_->get_parameter("lift_min_dist").as_double(), 
//           node_->get_parameter("lift_max_dist").as_double());
//       stage->setIKFrame(hand_frame);
//       stage->properties().set("marker_ns", "lift_object");

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = "world"; 
//       vec.vector.z = 1.0; 
//       stage->setDirection(vec);
//       grasp->insert(std::move(stage));
//     }

//     task.add(std::move(grasp));
//   }

//   // ========================================================
//   // PLACE PHASE
//   // ========================================================

//   auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
//     "move to place", mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
//   stage_move_to_place->setTimeout(node_->get_parameter("connect_timeout").as_double());
//   stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
//   task.add(std::move(stage_move_to_place));

//   {
//     auto place = std::make_unique<mtc::SerialContainer>("place object");
//     task.properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
//     place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

//     // 5a. Lower Object
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
//       stage->properties().set("marker_ns", "lower_object");
//       stage->properties().set("link", hand_frame);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//         node_->get_parameter("lower_min_dist").as_double(),
//         node_->get_parameter("lower_max_dist").as_double()
//       );

//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = "world";
//       vec.vector.z = -1.0; // Move DOWN
//       stage->setDirection(vec);
//       place->insert(std::move(stage));
//     }

//     // 5b. Generate Place Pose
//     {
//       auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
//       stage->properties().configureInitFrom(mtc::Stage::PARENT);
//       stage->properties().set("marker_ns", "place_pose");
//       stage->setObject("object"); // Target the object, not the gripper!

//       geometry_msgs::msg::PoseStamped target_pose_msg;
//       target_pose_msg.header.frame_id = "world";
//       target_pose_msg.pose.position.x = node_->get_parameter("place_x").as_double();
//       target_pose_msg.pose.position.y = node_->get_parameter("place_y").as_double();
//       target_pose_msg.pose.position.z = node_->get_parameter("place_z").as_double();

//       double roll = node_->get_parameter("place_roll").as_double();
//       double pitch = node_->get_parameter("place_pitch").as_double();
//       double yaw = node_->get_parameter("place_yaw").as_double();
//       Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
//       Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
//       Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
//       Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
      
//       target_pose_msg.pose.orientation.w = q.w();
//       target_pose_msg.pose.orientation.x = q.x();
//       target_pose_msg.pose.orientation.y = q.y();
//       target_pose_msg.pose.orientation.z = q.z();

//       stage->setPose(target_pose_msg);
//       stage->setMonitoredStage(attach_object_stage); // Must link back to when we picked it up!

//       auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
//       wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
//       wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
      
//       // CRITICAL: When placing, the IK Frame is the object itself!
//       wrapper->setIKFrame("object");
//       wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
//       wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
//       place->insert(std::move(wrapper));
//     }

//     // 5c. Open Hand
//     {
//       auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
//       stage->setGroup(hand_group_name);
//       stage->setGoal(node_->get_parameter("hand_open_pose").as_string());
//       place->insert(std::move(stage));
//     }

//     // 5d. Forbid Collision (hand, object)
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
//       stage->allowCollisions("object",
//                              task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
//                              false);
//       place->insert(std::move(stage));
//     }

//     // 5e. Detach Object
//     {
//       auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
//       stage->detachObject("object", hand_frame);
//       place->insert(std::move(stage));
//     }

//     // 5f. Retreat
//     {
//       auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
//       stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
//       stage->setMinMaxDistance(
//         node_->get_parameter("retreat_min_dist").as_double(),
//         node_->get_parameter("retreat_max_dist").as_double()
//       );
//       stage->setIKFrame(hand_frame);
//       stage->properties().set("marker_ns", "retreat");

//       // Retreat moves backwards along the gripper's Z axis (-1.0)
//       geometry_msgs::msg::Vector3Stamped vec;
//       vec.header.frame_id = hand_frame;
//       vec.vector.z = -1.0; 
//       stage->setDirection(vec);
//       place->insert(std::move(stage));
//     }
    
//     task.add(std::move(place));
//   }

//   return task;
// }

// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::NodeOptions options;
//   options.automatically_declare_parameters_from_overrides(true);

//   auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
//   rclcpp::executors::MultiThreadedExecutor executor;

//   auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
//     executor.add_node(mtc_task_node->getNodeBaseInterface());
//     executor.spin();
//     executor.remove_node(mtc_task_node->getNodeBaseInterface());
//   });

//   mtc_task_node->setupPlanningScene();
//   mtc_task_node->doTask();

//   spin_thread->join();
//   return 0;
// }