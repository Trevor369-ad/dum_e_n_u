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

struct ArmConfig {
  std::string name;        // "dum_e"
  std::string group;       // "dum_e_manipulator"
  std::string hand;        // "dum_e_hand"
  std::string tcp;         // "dum_e_tcp_link"
  std::string base;        // "dum_e_base_link"
  std::string open_pose, close_pose, ready_pose;
};

struct PickPlaceJob {
  std::string object_id;
  std::string arm;                         // key into arms_ map
  geometry_msgs::msg::PoseStamped place_pose;  // world frame
};

struct Detection {                         // what your CV node gives you
  std::string id;
  geometry_msgs::msg::Pose pose;           // world frame
  double radius, height;
};


mtc::Task DualArmAssemblyNode::createPickPlaceTask(const PickPlaceJob& job)
{
  const ArmConfig& arm = arms_.at(job.arm);

  if (!node_->has_parameter("cartesian_step_size")) node_->declare_parameter<double>("cartesian_step_size", 0.01);
  if (!node_->has_parameter("cartesian_jump_threshold")) node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);

  double pr = node_->get_parameter("place_roll").as_double();
  double pp = node_->get_parameter("place_pitch").as_double();
  double py = node_->get_parameter("place_yaw").as_double();
  Eigen::Quaterniond place_q = Eigen::AngleAxisd(py, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(pp, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(pr, Eigen::Vector3d::UnitX());

  mtc::Task task;
  task.stages()->setName("pick place " + job.object_id + " with " + arm.name);
  task.loadRobotModel(node_);

  task.setProperty("group", arm.group);
  task.setProperty("eef", arm.hand);
  task.setProperty("ik_frame", arm.tcp);

  auto current = std::make_unique<mtc::stages::CurrentState>("current");
  auto* current_ptr = current.get();
  task.add(std::move(current));

  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setStepSize(node_->get_parameter("cartesian_step_size").as_double());
  cartesian_planner->setJumpThreshold(node_->get_parameter("cartesian_jump_threshold").as_double()); 

  // open hand, connect, then:
   {
        auto grasp = makeGraspContainer(task, arm, job.object_id, current_ptr, planners, grasp_tf);
        mtc::Stage* attach_stage = nullptr;   // filled by makeGraspContainer via out-param
        task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
        grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

        {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", arm.tcp);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("approach_min_dist").as_double(), node_->get_parameter("approach_max_dist").as_double()); 
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = arm.tcp;
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
        }

        {
        auto grasp_generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        grasp_generator->properties().set("eef", "eef");
        grasp_generator->properties().set("marker_ns", "grasp_pose");
        grasp_generator->setPreGraspPose(arm.open_pose);
        grasp_generator->setObject(job.object_id);
        grasp_generator->setAngleDelta(node_->get_parameter("grasp_angle_delta").as_double()); 
        grasp_generator->setMonitoredStage(current_state_ptr); // Reads the initial world state

        // --- THE BOUNCER: DYNAMIC RELATIVE FILTER ---
        double angle_tolerance = node_->get_parameter("grasp_angle_tolerance").as_double();
        std::string dum_e_base = arm.base;
        // Axis of the ik frame that points from the gripper INTO the object.
        // Change this if your approach axis isn't X (e.g. UnitZ()).
        Eigen::Vector3d approach_axis = -Eigen::Vector3d::UnitX();

        auto filter = std::make_unique<mtc::stages::PredicateFilter>("filter grasp angles", std::move(grasp_generator));
        filter->setPredicate([dum_e_base, angle_tolerance, approach_axis](const mtc::SolutionBase& s, std::string& comment) {
            const auto& target = s.start()->properties().get<geometry_msgs::msg::PoseStamped>(job.place_pose);
            const auto scene = s.start()->scene();

            // Object frame in world (target_pose.header.frame_id is the object id)
            Eigen::Isometry3d obj_tf = scene->getFrameTransform(target.header.frame_id);

            // Grasp pose expressed in world
            Eigen::Isometry3d grasp_local;
            tf2::fromMsg(target.pose, grasp_local);
            Eigen::Isometry3d grasp_world = obj_tf * grasp_local;

            Eigen::Vector2d obj_pos_2d(obj_tf.translation().x(), obj_tf.translation().y());

            Eigen::Isometry3d base_tf = scene->getFrameTransform(arm.base);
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
            wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double()); 
            wrapper->setIKFrame(grasp_frame_transform, arm.tcp);
            wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", arm.group });
            wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { job.place_pose });
            grasp->insert(std::move(wrapper));
        }

        {
            auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object1)");
            stage->allowCollisions(job.object_id, task.getRobotModel()->getJointModelGroup(arm.group)->getLinkModelNamesWithCollisionGeometry(), true);
            grasp->insert(std::move(stage));
        }

        {
            auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
            stage->setGroup(arm.group);
            stage->setGoal(node_->get_parameter(arm.close_pose).as_string());
            grasp->insert(std::move(stage));
        }

        {
            auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object1");
            stage->attachObject(job.object_id, arm.tcp);
            attach_stage = stage.get();
            grasp->insert(std::move(stage));
        }

        {
            auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
            stage->properties().configureInitFrom(mtc::Stage::PARENT, { arm.group });
            stage->setMinMaxDistance(node_->get_parameter("lift_min_dist").as_double(), node_->get_parameter("lift_max_dist").as_double());
            stage->setIKFrame(arm.tcp);
            stage->properties().set("marker_ns", "lift_object");
            geometry_msgs::msg::Vector3Stamped vec;
            vec.header.frame_id = "world"; 
            vec.vector.z = 1.0; 
            stage->setDirection(vec);
            grasp->insert(std::move(stage));
        }
        // task->insert(std::move(grasp));
        task.add(std::move(grasp));

    }

    //Connect
    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
      "move to place", mtc::stages::Connect::GroupPlannerVector{ { arm.group, sampling_planner } });
    stage_move_to_place->setTimeout(node_->get_parameter("connect_timeout").as_double());
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage_move_to_place));

    //then place:
    {
      auto place = makePlaceContainer(task, arm, job.object_id, job.place_pose, current_ptr, planners, place_tf);
      task->properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
      place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner);
        stage->properties().set("marker_ns", "lower_object");
        stage->properties().set("link", arm.tcp);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { arm.group });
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
        stage->setObject(job.object_id); 
        geometry_msgs::msg::PoseStamped target_pose_msg;
        target_pose_msg.header.frame_id = "world";

        Eigen::Isometry3d obj_tf = scene->getFrameTransform(job.place_pose.header.frame_id);
        target_pose_msg.pose.position.x = obj_tf.translation().x();
        target_pose_msg.pose.position.y = obj_tf.translation().y();
        target_pose_msg.pose.position.z = obj_tf.translation().z();
        target_pose_msg.pose.orientation.w = place_q.w();
        target_pose_msg.pose.orientation.x = place_q.x();
        target_pose_msg.pose.orientation.y = place_q.y();
        target_pose_msg.pose.orientation.z = place_q.z();
        stage->setPose(target_pose_msg);
        stage->setMonitoredStage(attach_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(node_->get_parameter("grasp_max_ik_solutions").as_int());
        wrapper->setMinSolutionDistance(node_->get_parameter("grasp_min_ik_distance").as_double());
        wrapper->setIKFrame(job.object_id);
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { job.place_pose });
        place->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
        stage->setGroup(arm.group);
        stage->setGoal(node_->get_parameter(arm.open_pose).as_string());
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision");
        stage->allowCollisions(job.object_id, task.getRobotModel()->getJointModelGroup(arm.hand)->getLinkModelNamesWithCollisionGeometry(), false);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object1");
        stage->detachObject(job.object_id, arm.tcp);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(node_->get_parameter("retreat_min_dist").as_double(), node_->get_parameter("retreat_max_dist").as_double());
        stage->setIKFrame("tcp");
        stage->properties().set("marker_ns", "retreat");
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "tcp";
        vec.vector.z = -1.0; 
        stage->setDirection(vec);
        place->insert(std::move(stage));
      }
      
      task.add(std::move(place));
    }

  // return home
  return task;
}


bool DualArmAssemblyNode::runJob(const PickPlaceJob& job)
{
  mtc::Task task = createPickPlaceTask(job);
  try { task.init(); } catch (mtc::InitStageException& e) { RCLCPP_ERROR_STREAM(LOGGER, e); return false; }

  if (!task.plan(5)) { RCLCPP_WARN(LOGGER, "No plan for %s", job.object_id.c_str()); return false; }

  auto res = task.execute(*task.solutions().front());
  return res.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
}

void DualArmAssemblyNode::runSequence(const std::vector<PickPlaceJob>& jobs)
{
  for (const auto& job : jobs) {
    // Optionally refresh perception here so the scene is current
    updateSceneFromVision();

    int attempts = 0;
    while (attempts++ < 3 && !runJob(job)) { updateSceneFromVision(); }
  }
}

void DualArmAssemblyNode::applyDetections(const std::vector<Detection>& dets)
{
  std::vector<moveit_msgs::msg::CollisionObject> objs;
  for (const auto& d : dets) {
    moveit_msgs::msg::CollisionObject o;
    o.id = d.id;
    o.header.frame_id = "world";
    o.primitives.resize(1);
    o.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    o.primitives[0].dimensions = { d.height, d.radius };
    o.pose = d.pose;
    o.operation = moveit_msgs::msg::CollisionObject::ADD;   // ADD on an existing id replaces it
    objs.push_back(o);
  }
  psi_->applyCollisionObjects(objs);
}