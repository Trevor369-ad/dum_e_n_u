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

class DualArmAssemblyNode
{
public:
  DualArmAssemblyNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();
  void setupPlanningScene();

private:
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
};

DualArmAssemblyNode::DualArmAssemblyNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
  // --- OBJECT 1 (DUM-E) ---
  if (!node_->has_parameter("object1_radius")) node_->declare_parameter<double>("object1_radius", 0.02);
  if (!node_->has_parameter("object1_height")) node_->declare_parameter<double>("object1_height", 0.10);
  if (!node_->has_parameter("object1_x")) node_->declare_parameter<double>("object1_x", 0.35);
  if (!node_->has_parameter("object1_y")) node_->declare_parameter<double>("object1_y", 0.30); // Left side
  if (!node_->has_parameter("object1_z")) node_->declare_parameter<double>("object1_z", 0.05);

  if (!node_->has_parameter("object1_place_x")) node_->declare_parameter<double>("object1_place_x", 0.35);
  if (!node_->has_parameter("object1_place_y")) node_->declare_parameter<double>("object1_place_y", 0.00); // Center
  if (!node_->has_parameter("object1_place_z")) node_->declare_parameter<double>("object1_place_z", 0.05);

  // --- OBJECT 2 (DUM-U) ---
  if (!node_->has_parameter("object2_radius")) node_->declare_parameter<double>("object2_radius", 0.02);
  if (!node_->has_parameter("object2_height")) node_->declare_parameter<double>("object2_height", 0.10);
  if (!node_->has_parameter("object2_x")) node_->declare_parameter<double>("object2_x", 0.35);
  if (!node_->has_parameter("object2_y")) node_->declare_parameter<double>("object2_y", -0.30); // Right side
  if (!node_->has_parameter("object2_z")) node_->declare_parameter<double>("object2_z", 0.05);

  if (!node_->has_parameter("object2_place_x")) node_->declare_parameter<double>("object2_place_x", 0.35);
  if (!node_->has_parameter("object2_place_y")) node_->declare_parameter<double>("object2_place_y", 0.00); // Center
  if (!node_->has_parameter("object2_place_z")) node_->declare_parameter<double>("object2_place_z", 0.15); // On top of Object 1

  // --- ARM CONFIGS ---
  if (!node_->has_parameter("dum_e_hand_open_pose")) node_->declare_parameter<std::string>("dum_e_hand_open_pose", "open");
  if (!node_->has_parameter("dum_e_hand_close_pose")) node_->declare_parameter<std::string>("dum_e_hand_close_pose", "close");
  if (!node_->has_parameter("dum_e_manipulator_ready_pose")) node_->declare_parameter<std::string>("dum_e_manipulator_ready_pose", "ready");

  if (!node_->has_parameter("dum_u_hand_open_pose")) node_->declare_parameter<std::string>("dum_u_hand_open_pose", "open");
  if (!node_->has_parameter("dum_u_hand_close_pose")) node_->declare_parameter<std::string>("dum_u_hand_close_pose", "close");
  if (!node_->has_parameter("dum_u_manipulator_ready_pose")) node_->declare_parameter<std::string>("dum_u_manipulator_ready_pose", "ready");

  // --- STAGE MATH ---
  if (!node_->has_parameter("connect_timeout")) node_->declare_parameter<double>("connect_timeout", 15.0);
  if (!node_->has_parameter("cartesian_step_size")) node_->declare_parameter<double>("cartesian_step_size", 0.01);
  if (!node_->has_parameter("cartesian_jump_threshold")) node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);

  if (!node_->has_parameter("approach_min_dist")) node_->declare_parameter<double>("approach_min_dist", 0.02);
  if (!node_->has_parameter("approach_max_dist")) node_->declare_parameter<double>("approach_max_dist", 0.15);

  if (!node_->has_parameter("grasp_angle_delta")) node_->declare_parameter<double>("grasp_angle_delta", M_PI / 12.0);
  if (!node_->has_parameter("grasp_max_ik_solutions")) node_->declare_parameter<int>("grasp_max_ik_solutions", 12);
  if (!node_->has_parameter("grasp_min_ik_distance")) node_->declare_parameter<double>("grasp_min_ik_distance", 0.01);

  if (!node_->has_parameter("grasp_roll")) node_->declare_parameter<double>("grasp_roll", 0.0);
  if (!node_->has_parameter("grasp_pitch")) node_->declare_parameter<double>("grasp_pitch", 0.0);
  if (!node_->has_parameter("grasp_yaw")) node_->declare_parameter<double>("grasp_yaw", 0.0);
  if (!node_->has_parameter("grasp_offset_z")) node_->declare_parameter<double>("grasp_offset_z", 0.0);
  if (!node_->has_parameter("grasp_offset_x")) node_->declare_parameter<double>("grasp_offset_x", 0.0);
  if (!node_->has_parameter("grasp_yaw_auto")) node_->declare_parameter<bool>("grasp_yaw_auto", true);
  if (!node_->has_parameter("grasp_ik_timeout")) node_->declare_parameter<double>("grasp_ik_timeout", 0.1);

  if (!node_->has_parameter("place_roll")) node_->declare_parameter<double>("place_roll", 0.0);
  if (!node_->has_parameter("place_pitch")) node_->declare_parameter<double>("place_pitch", 0.0);
  if (!node_->has_parameter("place_yaw")) node_->declare_parameter<double>("place_yaw", 0.0);

  if (!node_->has_parameter("lift_min_dist")) node_->declare_parameter<double>("lift_min_dist", 0.05);
  if (!node_->has_parameter("lift_max_dist")) node_->declare_parameter<double>("lift_max_dist", 0.20);

  if (!node_->has_parameter("lower_min_dist")) node_->declare_parameter<double>("lower_min_dist", 0.02);
  if (!node_->has_parameter("lower_max_dist")) node_->declare_parameter<double>("lower_max_dist", 0.15);

  if (!node_->has_parameter("retreat_min_dist")) node_->declare_parameter<double>("retreat_min_dist", 0.05);
  if (!node_->has_parameter("retreat_max_dist")) node_->declare_parameter<double>("retreat_max_dist", 0.20);

  if (!node_->has_parameter("grasp_angle_tolerance")) node_->declare_parameter<double>("grasp_angle_tolerance", M_PI / 2.0);

  // Ground plane (collision box under the station). Its top sits slightly below z=0 so the
  // robot bases, which stand on z=0, are not reported as touching it.
  if (!node_->has_parameter("ground_enabled")) node_->declare_parameter<bool>("ground_enabled", true);
  if (!node_->has_parameter("ground_top_z")) node_->declare_parameter<double>("ground_top_z", -0.001);
  if (!node_->has_parameter("ground_size_xy")) node_->declare_parameter<double>("ground_size_xy", 2.0);
  if (!node_->has_parameter("ground_thickness")) node_->declare_parameter<double>("ground_thickness", 0.02);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr DualArmAssemblyNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

void DualArmAssemblyNode::setupPlanningScene()
{
  psi_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

  moveit_msgs::msg::CollisionObject remove_object1;
  remove_object1.id = "object1";
  remove_object1.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  psi_->applyCollisionObject(remove_object1);

  moveit_msgs::msg::CollisionObject remove_object2;
  remove_object2.id = "object2";
  remove_object2.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  psi_->applyCollisionObject(remove_object2);

  moveit_msgs::msg::CollisionObject object1;
  object1.id = "object1";
  object1.header.frame_id = "world";
  object1.primitives.resize(1);
  object1.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  object1.primitives[0].dimensions = {
    node_->get_parameter("object1_height").as_double(),
    node_->get_parameter("object1_radius").as_double()
  };

  moveit_msgs::msg::CollisionObject object2;
  object2.id = "object2";
  object2.header.frame_id = "world";
  object2.primitives.resize(1);
  object2.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  object2.primitives[0].dimensions = {
    node_->get_parameter("object2_height").as_double(),
    node_->get_parameter("object2_radius").as_double()
  };

  geometry_msgs::msg::Pose object1_pose;
  object1_pose.position.x = node_->get_parameter("object1_x").as_double();
  object1_pose.position.y = node_->get_parameter("object1_y").as_double();
  object1_pose.position.z = node_->get_parameter("object1_z").as_double();
  object1_pose.orientation.w = 1.0;
  object1.pose = object1_pose;

  geometry_msgs::msg::Pose object2_pose;
  object2_pose.position.x = node_->get_parameter("object2_x").as_double();
  object2_pose.position.y = node_->get_parameter("object2_y").as_double();
  object2_pose.position.z = node_->get_parameter("object2_z").as_double();
  object2_pose.orientation.w = 1.0;
  object2.pose = object2_pose;

  object1.operation = moveit_msgs::msg::CollisionObject::ADD;
  object2.operation = moveit_msgs::msg::CollisionObject::ADD;

  psi_->applyCollisionObject(object1);
  psi_->applyCollisionObject(object2);

  // --- Ground plane ---
  moveit_msgs::msg::CollisionObject ground;
  ground.id = "ground";
  ground.header.frame_id = "world";
  ground.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  psi_->applyCollisionObject(ground);
  if (node_->get_parameter("ground_enabled").as_bool()) {
    const double size = node_->get_parameter("ground_size_xy").as_double();
    const double thickness = node_->get_parameter("ground_thickness").as_double();
    ground.primitives.resize(1);
    ground.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    ground.primitives[0].dimensions = { size, size, thickness };
    geometry_msgs::msg::Pose ground_pose;
    ground_pose.position.z = node_->get_parameter("ground_top_z").as_double() - thickness / 2.0;
    ground_pose.orientation.w = 1.0;
    ground.primitive_poses.push_back(ground_pose);
    ground.operation = moveit_msgs::msg::CollisionObject::ADD;
    psi_->applyCollisionObject(ground);
  }
}

void DualArmAssemblyNode::doTask()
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
    task_.explainFailure(std::cerr);  // prints per-stage failure comments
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

mtc::Task DualArmAssemblyNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("dual arm assembly task");
  task.loadRobotModel(node_);

  // Log which IK solver each arm group actually got (a missing/wrong plugin shows up as "no IK found")
  for (const char* g : { "dum_e_manipulator", "dum_u_manipulator" }) {
    const auto* jmg = task.getRobotModel()->getJointModelGroup(g);
    if (!jmg) continue;
    const auto solver = jmg->getSolverInstance();
    RCLCPP_INFO(LOGGER, "IK for %s: %s, default timeout %.4f s", g,
                solver ? typeid(*solver).name() : "NO SOLVER LOADED", jmg->getDefaultIKTimeout());
  }

  // Start with ONE global current state
  mtc::Stage* current_state_ptr = nullptr;
  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
  current_state_ptr = stage_state_current.get();
  task.add(std::move(stage_state_current));

  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setStepSize(node_->get_parameter("cartesian_step_size").as_double());
  cartesian_planner->setJumpThreshold(node_->get_parameter("cartesian_jump_threshold").as_double());

  double r = node_->get_parameter("grasp_roll").as_double();
  double p = node_->get_parameter("grasp_pitch").as_double();
  double y = node_->get_parameter("grasp_yaw").as_double();
  Eigen::AngleAxisd rollAngle(r, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitchAngle(p, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yawAngle(y, Eigen::Vector3d::UnitZ());
  Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
  grasp_frame_transform.linear() = (yawAngle * pitchAngle * rollAngle).matrix();
  grasp_frame_transform.translation().z() = node_->get_parameter("grasp_offset_z").as_double();
  grasp_frame_transform.translation().x() = node_->get_parameter("grasp_offset_x").as_double();

  double pr = node_->get_parameter("place_roll").as_double();
  double pp = node_->get_parameter("place_pitch").as_double();
  double py = node_->get_parameter("place_yaw").as_double();
  Eigen::Quaterniond place_q = Eigen::AngleAxisd(py, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(pp, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(pr, Eigen::Vector3d::UnitX());

  // --- Arm-plane grasp yaw -------------------------------------------------------------
  // Dum-E/U have J2, J3, J4 and J6 all parallel. With the tool pointing straight down the
  // wrist roll (J5) has to stay at ~0 (the forearm-vertical alternative is out of reach for
  // most targets), so the whole arm sits in the vertical plane through base and target and the
  // tcp x-axis (= J6 axis) must be perpendicular to that plane. That leaves exactly one grasp
  // yaw (+180 deg); sampled angles (grasp_angle_delta) essentially never hit it, which is why
  // "grasp pose IK" reported "no IK found". With grasp_yaw_auto we compute that yaw and only
  // try it and its 180 deg twin, for both grasp and place. Assumes objects are upright with
  // zero yaw (as created in setupPlanningScene) and place_yaw = 0.
  // That pose is also a singular configuration (J5 = 0), so the solver converges slowly:
  // grasp/place IK get grasp_ik_timeout instead of the 5 ms kinematics.yaml default.
  const bool yaw_auto = node_->get_parameter("grasp_yaw_auto").as_bool();
  moveit::core::RobotState model_state(task.getRobotModel());
  model_state.setToDefaultValues();
  model_state.update();
  const Eigen::Vector3d tcp_x_in_grasp = grasp_frame_transform.linear().transpose() * Eigen::Vector3d::UnitX();
  if (yaw_auto && std::abs(tcp_x_in_grasp.z()) > 1e-3)
    RCLCPP_WARN(LOGGER, "grasp_yaw_auto: tcp x-axis is not horizontal for this grasp rotation; computed yaw may not be exact");
  // Rotation about the object's z that puts the tcp x-axis perpendicular to the base->(x,y) plane
  auto arm_plane_yaw = [&](const std::string& base, double x, double yy) {
    const Eigen::Vector3d b = model_state.getGlobalLinkTransform(base).translation();
    const double theta = std::atan2(yy - b.y(), x - b.x());
    return theta + M_PI / 2 - std::atan2(tcp_x_in_grasp.y(), tcp_x_in_grasp.x());
  };
  struct ArmGrasp { Eigen::Isometry3d ik_frame; double angle_delta; Eigen::Quaterniond place_q; };
  auto arm_grasp = [&](const std::string& arm, const std::string& obj, const std::string& place_prefix) {
    ArmGrasp g{ grasp_frame_transform, node_->get_parameter("grasp_angle_delta").as_double(), place_q };
    if (!yaw_auto) return g;
    const std::string base = arm + "_base_link";
    const double ag = arm_plane_yaw(base, node_->get_parameter(obj + "_x").as_double(), node_->get_parameter(obj + "_y").as_double());
    const double ap = arm_plane_yaw(base, node_->get_parameter(place_prefix + "_x").as_double(),
                                    node_->get_parameter(place_prefix + "_y").as_double());
    g.ik_frame = grasp_frame_transform * Eigen::AngleAxisd(-ag, Eigen::Vector3d::UnitZ());
    g.angle_delta = M_PI;  // the computed yaw and its 180 deg twin
    g.place_q = Eigen::AngleAxisd(ap - ag, Eigen::Vector3d::UnitZ()) * place_q;
    RCLCPP_INFO(LOGGER, "grasp_yaw_auto %s: grasp yaw %.1f deg, place yaw %.1f deg", arm.c_str(), ag * 180 / M_PI,
                (ap - ag) * 180 / M_PI);
    return g;
  };
  const ArmGrasp dum_e_grasp = arm_grasp("dum_e", "object1", "object1_place");
  const ArmGrasp dum_u_grasp = arm_grasp("dum_u", "object2", "object2_place");

  double min_angle = node_->get_parameter("grasp_min_angle").as_double();
  double max_angle = node_->get_parameter("grasp_max_angle").as_double();
  (void)min_angle;
  (void)max_angle;

  // Pointer to track the scene state after Dum-U finishes so Dum-E knows where Object 2 is!
  mtc::Stage* dum_u_done_state = nullptr;

  // ==============================================================================
  // ROBOT 1 (RUNS FIRST): DUM-U PIPELINE
  // ==============================================================================
  {
    auto dum_u_task = std::make_unique<mtc::SerialContainer>("Dum-U Subtask");
    dum_u_task->setProperty("group", "dum_u_manipulator");
    dum_u_task->setProperty("eef", "dum_u_hand");
    dum_u_task->setProperty("ik_frame", "dum_u_tcp_link");

    auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage_open_hand->setGroup("dum_u_hand");
    stage_open_hand->setGoal(node_->get_parameter("dum_u_hand_open_pose").as_string());
    dum_u_task->insert(std::move(stage_open_hand));

    auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
      "move to pick", mtc::stages::Connect::GroupPlannerVector{ { "dum_u_manipulator", sampling_planner } });
    stage_move_to_pick->setTimeout(node_->get_parameter("connect_timeout").as_double());
    stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
    dum_u_task->insert(std::move(stage_move_to_pick));

    mtc::Stage* attach_obj2_stage = nullptr;

    {
      auto grasp = std::make_unique<mtc::SerialContainer>("pick object2");
      dum_u_task->properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
      grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", "dum_u_tcp_link");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("approach_min_dist").as_double(), node_->get_parameter("approach_max_dist").as_double());
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "dum_u_tcp_link";
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }

      {
        auto grasp_generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        grasp_generator->properties().set("eef", "dum_u_hand");
        grasp_generator->properties().set("marker_ns", "grasp_pose");
        grasp_generator->setPreGraspPose(node_->get_parameter("dum_u_hand_open_pose").as_string());
        grasp_generator->setObject("object2");
        grasp_generator->setAngleDelta(dum_u_grasp.angle_delta);
        grasp_generator->setMonitoredStage(current_state_ptr); // Dum-U goes first: reads the initial world state

        // --- THE BOUNCER: DYNAMIC RELATIVE FILTER ---
        double angle_tolerance = node_->get_parameter("grasp_angle_tolerance").as_double();
        std::string dum_u_base = "dum_u_base_link";
        // Axis of the ik frame that points from the gripper INTO the object.
        // Change this if your approach axis isn't X (e.g. UnitZ()).
        Eigen::Vector3d approach_axis = -Eigen::Vector3d::UnitX();

        auto filter = std::make_unique<mtc::stages::PredicateFilter>("filter grasp angles", std::move(grasp_generator));
        filter->setPredicate([dum_u_base, angle_tolerance, approach_axis](const mtc::SolutionBase& s, std::string& comment) {
          const auto& target = s.start()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose");
          const auto scene = s.start()->scene();

          // Object frame in world (target_pose.header.frame_id is the object id)
          Eigen::Isometry3d obj_tf = scene->getFrameTransform(target.header.frame_id);

          // Grasp pose expressed in world
          Eigen::Isometry3d grasp_local;
          tf2::fromMsg(target.pose, grasp_local);
          Eigen::Isometry3d grasp_world = obj_tf * grasp_local;

          Eigen::Vector2d obj_pos_2d(obj_tf.translation().x(), obj_tf.translation().y());

          Eigen::Isometry3d base_tf = scene->getFrameTransform(dum_u_base);
          Eigen::Vector2d base_pos_2d(base_tf.translation().x(), base_tf.translation().y());

          Eigen::Vector2d vec_to_base = base_pos_2d - obj_pos_2d;
          if (vec_to_base.norm() < 1e-6) return true;   // object right above base: no preferred side
          vec_to_base.normalize();

          // Gripper sits on the opposite side of the object from where it points
          Eigen::Vector3d gripper_dir = -(grasp_world.rotation() * approach_axis);
          Eigen::Vector2d vec_to_gripper(gripper_dir.x(), gripper_dir.y());
          if (vec_to_gripper.norm() < 1e-6) return true;  // approaching straight down/up
          vec_to_gripper.normalize();

          double angle_diff = std::acos(std::clamp(vec_to_base.dot(vec_to_gripper), -1.0, 1.0));

          if (angle_diff <= angle_tolerance) return true;

          comment = "Grasp faces away from Dum-U (" + std::to_string(angle_diff) + " rad off)";
          return false;
        });

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(filter));
        wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
        wrapper->setTimeout(node_->get_parameter("grasp_ik_timeout").as_double());
        wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
        wrapper->setIKFrame(dum_u_grasp.ik_frame, "dum_u_tcp_link");
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        grasp->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object2)");
        stage->allowCollisions("object2", task.getRobotModel()->getJointModelGroup("dum_u_hand")->getLinkModelNamesWithCollisionGeometry(), true);
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
        stage->setGroup("dum_u_hand");
        stage->setGoal(node_->get_parameter("dum_u_hand_close_pose").as_string());
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object2");
        stage->attachObject("object2", "dum_u_tcp_link");
        attach_obj2_stage = stage.get();
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("lift_min_dist").as_double(), node_->get_parameter("lift_max_dist").as_double());
        stage->setIKFrame("dum_u_tcp_link");
        stage->properties().set("marker_ns", "lift_object");
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }
      dum_u_task->insert(std::move(grasp));
    }

    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
      "move to place", mtc::stages::Connect::GroupPlannerVector{ { "dum_u_manipulator", sampling_planner } });
    stage_move_to_place->setTimeout(node_->get_parameter("connect_timeout").as_double());
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    dum_u_task->insert(std::move(stage_move_to_place));

    {
      auto place = std::make_unique<mtc::SerialContainer>("place object2");
      dum_u_task->properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
      place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
        stage->properties().set("marker_ns", "lower_object");
        stage->properties().set("link", "dum_u_tcp_link");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("lower_min_dist").as_double(), node_->get_parameter("lower_max_dist").as_double());
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = -1.0;
        stage->setDirection(vec);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "place_pose");
        stage->setObject("object2");
        geometry_msgs::msg::PoseStamped target_pose_msg;
        target_pose_msg.header.frame_id = "world";
        target_pose_msg.pose.position.x = node_->get_parameter("object2_place_x").as_double();
        target_pose_msg.pose.position.y = node_->get_parameter("object2_place_y").as_double();
        target_pose_msg.pose.position.z = node_->get_parameter("object2_place_z").as_double();
        target_pose_msg.pose.orientation = tf2::toMsg(dum_u_grasp.place_q);
        stage->setPose(target_pose_msg);
        stage->setMonitoredStage(attach_obj2_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
        wrapper->setTimeout(node_->get_parameter("grasp_ik_timeout").as_double());
        wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
        wrapper->setIKFrame("object2");
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        place->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
        stage->setGroup("dum_u_hand");
        stage->setGoal(node_->get_parameter("dum_u_hand_open_pose").as_string());
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision");
        stage->allowCollisions("object2", task.getRobotModel()->getJointModelGroup("dum_u_hand")->getLinkModelNamesWithCollisionGeometry(), false);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object2");
        stage->detachObject("object2", "dum_u_tcp_link");
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("retreat_min_dist").as_double(), node_->get_parameter("retreat_max_dist").as_double());
        stage->setIKFrame("dum_u_tcp_link");
        stage->properties().set("marker_ns", "retreat");
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "dum_u_tcp_link";
        vec.vector.z = -1.0;
        stage->setDirection(vec);
        place->insert(std::move(stage));
      }
      dum_u_task->insert(std::move(place));
    }

    auto ready = std::make_unique<mtc::stages::MoveTo>("dum_u return home", interpolation_planner);
    ready->setGroup("dum_u_manipulator");
    ready->setGoal(node_->get_parameter("dum_u_manipulator_ready_pose").as_string());
    dum_u_done_state = ready.get(); // Save the state for Dum-E!
    dum_u_task->insert(std::move(ready));

    task.add(std::move(dum_u_task));
  }

  // ==============================================================================
  // ROBOT 2 (RUNS SECOND): DUM-E PIPELINE
  // ==============================================================================
  {
    auto dum_e_task = std::make_unique<mtc::SerialContainer>("Dum-E Subtask");
    dum_e_task->setProperty("group", "dum_e_manipulator");
    dum_e_task->setProperty("eef", "dum_e_hand");
    dum_e_task->setProperty("ik_frame", "dum_e_tcp_link");

    auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage_open_hand->setGroup("dum_e_hand");
    stage_open_hand->setGoal(node_->get_parameter("dum_e_hand_open_pose").as_string());
    dum_e_task->insert(std::move(stage_open_hand));

    auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
      "move to pick", mtc::stages::Connect::GroupPlannerVector{ { "dum_e_manipulator", sampling_planner } });
    stage_move_to_pick->setTimeout(node_->get_parameter("connect_timeout").as_double());
    stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
    dum_e_task->insert(std::move(stage_move_to_pick));

    mtc::Stage* attach_obj1_stage = nullptr;

    {
      auto grasp = std::make_unique<mtc::SerialContainer>("pick object1");
      dum_e_task->properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
      grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", "dum_e_tcp_link");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("approach_min_dist").as_double(), node_->get_parameter("approach_max_dist").as_double());
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "dum_e_tcp_link";
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }

      {
        auto grasp_generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        grasp_generator->properties().set("eef", "dum_e_hand");
        grasp_generator->properties().set("marker_ns", "grasp_pose");
        grasp_generator->setPreGraspPose(node_->get_parameter("dum_e_hand_open_pose").as_string());
        grasp_generator->setObject("object1");
        grasp_generator->setAngleDelta(dum_e_grasp.angle_delta);

        // Tell Dum-E to look at the world AFTER Dum-U has moved Object 2!
        grasp_generator->setMonitoredStage(dum_u_done_state);

        // --- THE BOUNCER: DYNAMIC RELATIVE FILTER ---
        double angle_tolerance = node_->get_parameter("grasp_angle_tolerance").as_double();
        std::string dum_e_base = "dum_e_base_link";
        // Axis of the ik frame that points from the gripper INTO the object.
        // Change this if your approach axis isn't X (e.g. UnitZ()).
        Eigen::Vector3d approach_axis = -Eigen::Vector3d::UnitX();

        auto filter = std::make_unique<mtc::stages::PredicateFilter>("filter grasp angles", std::move(grasp_generator));
        filter->setPredicate([dum_e_base, angle_tolerance, approach_axis](const mtc::SolutionBase& s, std::string& comment) {
          const auto& target = s.start()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose");
          const auto scene = s.start()->scene();

          // Object frame in world (target_pose.header.frame_id is the object id)
          Eigen::Isometry3d obj_tf = scene->getFrameTransform(target.header.frame_id);

          // Grasp pose expressed in world
          Eigen::Isometry3d grasp_local;
          tf2::fromMsg(target.pose, grasp_local);
          Eigen::Isometry3d grasp_world = obj_tf * grasp_local;

          Eigen::Vector2d obj_pos_2d(obj_tf.translation().x(), obj_tf.translation().y());

          Eigen::Isometry3d base_tf = scene->getFrameTransform(dum_e_base);
          Eigen::Vector2d base_pos_2d(base_tf.translation().x(), base_tf.translation().y());

          Eigen::Vector2d vec_to_base = base_pos_2d - obj_pos_2d;
          if (vec_to_base.norm() < 1e-6) return true;   // object right above base: no preferred side
          vec_to_base.normalize();

          // Gripper sits on the opposite side of the object from where it points
          Eigen::Vector3d gripper_dir = -(grasp_world.rotation() * approach_axis);
          Eigen::Vector2d vec_to_gripper(gripper_dir.x(), gripper_dir.y());
          if (vec_to_gripper.norm() < 1e-6) return true;  // approaching straight down/up
          vec_to_gripper.normalize();

          double angle_diff = std::acos(std::clamp(vec_to_base.dot(vec_to_gripper), -1.0, 1.0));

          if (angle_diff <= angle_tolerance) return true;

          comment = "Grasp faces away from Dum-E (" + std::to_string(angle_diff) + " rad off)";
          return false;
        });

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(filter));
        wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
        wrapper->setTimeout(node_->get_parameter("grasp_ik_timeout").as_double());
        wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
        wrapper->setIKFrame(dum_e_grasp.ik_frame, "dum_e_tcp_link");
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        grasp->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object1)");
        stage->allowCollisions("object1", task.getRobotModel()->getJointModelGroup("dum_e_hand")->getLinkModelNamesWithCollisionGeometry(), true);
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
        stage->setGroup("dum_e_hand");
        stage->setGoal(node_->get_parameter("dum_e_hand_close_pose").as_string());
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object1");
        stage->attachObject("object1", "dum_e_tcp_link");
        attach_obj1_stage = stage.get();
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("lift_min_dist").as_double(), node_->get_parameter("lift_max_dist").as_double());
        stage->setIKFrame("dum_e_tcp_link");
        stage->properties().set("marker_ns", "lift_object");
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }
      dum_e_task->insert(std::move(grasp));
    }

    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
      "move to place", mtc::stages::Connect::GroupPlannerVector{ { "dum_e_manipulator", sampling_planner } });
    stage_move_to_place->setTimeout(node_->get_parameter("connect_timeout").as_double());
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    dum_e_task->insert(std::move(stage_move_to_place));

    {
      auto place = std::make_unique<mtc::SerialContainer>("place object1");
      dum_e_task->properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
      place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
        stage->properties().set("marker_ns", "lower_object");
        stage->properties().set("link", "dum_e_tcp_link");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("lower_min_dist").as_double(), node_->get_parameter("lower_max_dist").as_double());
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = -1.0;
        stage->setDirection(vec);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "place_pose");
        stage->setObject("object1");
        geometry_msgs::msg::PoseStamped target_pose_msg;
        target_pose_msg.header.frame_id = "world";
        target_pose_msg.pose.position.x = node_->get_parameter("object1_place_x").as_double();
        target_pose_msg.pose.position.y = node_->get_parameter("object1_place_y").as_double();
        target_pose_msg.pose.position.z = node_->get_parameter("object1_place_z").as_double();
        target_pose_msg.pose.orientation = tf2::toMsg(dum_e_grasp.place_q);
        stage->setPose(target_pose_msg);
        stage->setMonitoredStage(attach_obj1_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
        wrapper->setTimeout(node_->get_parameter("grasp_ik_timeout").as_double());
        wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
        wrapper->setIKFrame("object1");
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        place->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
        stage->setGroup("dum_e_hand");
        stage->setGoal(node_->get_parameter("dum_e_hand_open_pose").as_string());
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision");
        stage->allowCollisions("object1", task.getRobotModel()->getJointModelGroup("dum_e_hand")->getLinkModelNamesWithCollisionGeometry(), false);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object1");
        stage->detachObject("object1", "dum_e_tcp_link");
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("retreat_min_dist").as_double(), node_->get_parameter("retreat_max_dist").as_double());
        stage->setIKFrame("dum_e_tcp_link");
        stage->properties().set("marker_ns", "retreat");
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "dum_e_tcp_link";
        vec.vector.z = -1.0;
        stage->setDirection(vec);
        place->insert(std::move(stage));
      }
      dum_e_task->insert(std::move(place));
    }

    auto ready = std::make_unique<mtc::stages::MoveTo>("dum_e return home", interpolation_planner);
    ready->setGroup("dum_e_manipulator");
    ready->setGoal(node_->get_parameter("dum_e_manipulator_ready_pose").as_string());
    dum_e_task->insert(std::move(ready));

    task.add(std::move(dum_e_task));
  }

  return task;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<DualArmAssemblyNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto spin = std::make_unique<std::thread>([&executor, &node]() {
    executor.add_node(node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(node->getNodeBaseInterface());
  });

  node->setupPlanningScene();
  node->doTask();

  spin->join();
  return 0;
}