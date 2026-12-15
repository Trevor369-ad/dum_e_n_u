#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char * argv[])
{
  // Initialize ROS and create the Node
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "moveit_test_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("moveit_test_node");

  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_interface = MoveGroupInterface(node, "dum_e_manipulator");

  // CRITICAL: Explicitly tell MoveIt which link to use as the tip of the arm
  move_group_interface.setEndEffectorLink("tcp_link");

  // CRITICAL: Give the IK solver a small amount of breathing room (rounding errors)
  move_group_interface.setGoalPositionTolerance(0.01);   // Allow 1 cm of position error
  move_group_interface.setGoalOrientationTolerance(0.1); // Allow ~5 degrees of rotation error

  // Set a target Pose using PoseStamped (so we can define the frame_id)
  auto const target_pose = []{
    geometry_msgs::msg::PoseStamped msg;
    
    // CRITICAL: Tell MoveIt what these coordinates are relative to
    msg.header.frame_id = "world"; 

    // Using the reachable coordinates from your MTC file
    msg.pose.orientation.w = 0.541; 
    msg.pose.orientation.x = -0.223;
    msg.pose.orientation.y = -0.270;
    msg.pose.orientation.z = -0.764;

    msg.pose.position.x = 0.004;
    msg.pose.position.y = 0.091;
    msg.pose.position.z = 0.479;
    return msg;
  }();
  
  move_group_interface.setPoseTarget(target_pose);

  RCLCPP_INFO(logger, "Planning path...");

  // Create a plan to that target pose
  auto const [success, plan] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    auto const ok = static_cast<bool>(move_group_interface.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // Execute the plan
  if(success) {
    RCLCPP_INFO(logger, "Plan found! Executing...");
    move_group_interface.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planning failed! Pose might be out of reach or in collision.");
  }

  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}