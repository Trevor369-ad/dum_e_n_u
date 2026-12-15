import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("dum_e", package_name="dum_e_moveit_config").to_moveit_configs()

    # 1. Start the Controller Manager (The brain talking to the U2D2)
    ros2_controllers_path = os.path.join(
        get_package_share_directory("dum_e_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        output="screen",
    )

    # 2. Publish Robot TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description]
    )

    # 3. Spawn the Controllers
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["dum_e_manipulator_controller", "--controller-manager", "/controller_manager"],
    )

    hand_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["dum_e_hand_controller", "--controller-manager", "/controller_manager"],
    )

    gripper_b_node = Node(
        package="dum_e_moveit_config",
        executable="gripper_bridge",
    )

    return LaunchDescription([
        ros2_control_node,
        robot_state_publisher,
        joint_state_broadcaster,
        arm_controller,
        hand_controller,
        gripper_b_node
    ])