#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <visualization_msgs/msg/marker.hpp>
#include <Eigen/Geometry>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("workspace_analyzer", node_options);

  // --- DECLARE PARAMETERS ---
  node->declare_parameter<std::string>("arm_group_name", "dum_e_manipulator");
  node->declare_parameter<std::string>("tcp_link_name", "dum_e_tcp_link");
  
  node->declare_parameter<double>("grid_x_min", -0.6);
  node->declare_parameter<double>("grid_x_max", 0.6);
  node->declare_parameter<double>("grid_y_min", -0.6);
  node->declare_parameter<double>("grid_y_max", 0.6);
  node->declare_parameter<double>("grid_z_min", 0.0);
  node->declare_parameter<double>("grid_z_max", 0.15);
  node->declare_parameter<double>("grid_step_size", 0.03);

  node->declare_parameter<double>("tcp_roll", 0.0 );
  node->declare_parameter<double>("tcp_pitch", 3.14159);
  node->declare_parameter<double>("tcp_yaw", 0.0);

  // --- LOAD ROBOT MODEL ---
  robot_model_loader::RobotModelLoader robot_model_loader(node, "robot_description");
  const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader.getModel();
  
  if (!kinematic_model) {
    RCLCPP_ERROR(node->get_logger(), "Failed to load robot model! Is the robot_state_publisher running?");
    return -1;
  }

  moveit::core::RobotState kinematic_state(kinematic_model);
  
  std::string group_name = node->get_parameter("arm_group_name").as_string();
  std::string tcp_link = node->get_parameter("tcp_link_name").as_string();
  const moveit::core::JointModelGroup* joint_model_group = kinematic_model->getJointModelGroup(group_name);

  // --- SET UP MARKER ---
  auto marker_pub = node->create_publisher<visualization_msgs::msg::Marker>("reachable_workspace", 10);
  visualization_msgs::msg::Marker workspace_marker;
  workspace_marker.header.frame_id = "world";
  workspace_marker.ns = "workspace";
  workspace_marker.id = 0;
  workspace_marker.type = visualization_msgs::msg::Marker::CUBE_LIST; 
  workspace_marker.action = visualization_msgs::msg::Marker::ADD;
  
  double step_size = node->get_parameter("grid_step_size").as_double();
  workspace_marker.scale.x = step_size;
  workspace_marker.scale.y = step_size;
  workspace_marker.scale.z = step_size;
  
  // Set color (Translucent Cyan)
  workspace_marker.color.r = 0.0f;
  workspace_marker.color.g = 1.0f;
  workspace_marker.color.b = 1.0f;
  workspace_marker.color.a = 0.3f; 

  // --- CALCULATE ORIENTATION QUATERNION ---
  double r = node->get_parameter("tcp_roll").as_double();
  double p = node->get_parameter("tcp_pitch").as_double();
  double y = node->get_parameter("tcp_yaw").as_double();
  Eigen::AngleAxisd rollAngle(r, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitchAngle(p, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yawAngle(y, Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond q_target = yawAngle * pitchAngle * rollAngle;

  RCLCPP_INFO(node->get_logger(), "Evaluating Workspace for [%s] at R:%.2f, P:%.2f, Y:%.2f...", group_name.c_str(), r, p, y);

  int valid_points = 0;
  int total_points = 0;

  // --- SCAN GRID ---
  double x_min = node->get_parameter("grid_x_min").as_double();
  double x_max = node->get_parameter("grid_x_max").as_double();
  double y_min = node->get_parameter("grid_y_min").as_double();
  double y_max = node->get_parameter("grid_y_max").as_double();
  double z_min = node->get_parameter("grid_z_min").as_double();
  double z_max = node->get_parameter("grid_z_max").as_double();

  for (double x = x_min; x <= x_max; x += step_size) {
    for (double y = y_min; y <= y_max; y += step_size) {
      for (double z = z_min; z <= z_max; z += step_size) {
        total_points++;

        Eigen::Isometry3d target_pose = Eigen::Isometry3d::Identity();
        target_pose.translation() = Eigen::Vector3d(x, y, z);
        target_pose.linear() = q_target.toRotationMatrix();

        // 10ms timeout for blazing fast IK testing
        if (kinematic_state.setFromIK(joint_model_group, target_pose, tcp_link, 0.01)) {
          valid_points++;
          geometry_msgs::msg::Point pt;
          pt.x = x; pt.y = y; pt.z = z;
          workspace_marker.points.push_back(pt);
        }
      }
    }
  }

  RCLCPP_INFO(node->get_logger(), "Done! Found %d reachable points out of %d.", valid_points, total_points);

  // --- PUBLISH MARKER ---
  rclcpp::Rate rate(0.5);
  while (rclcpp::ok()) {
    workspace_marker.header.stamp = node->now();
    marker_pub->publish(workspace_marker);
    rclcpp::spin_some(node);
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}