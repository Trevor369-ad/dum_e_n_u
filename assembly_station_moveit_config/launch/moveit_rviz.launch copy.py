# from moveit_configs_utils import MoveItConfigsBuilder
# from moveit_configs_utils.launches import generate_moveit_rviz_launch


# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()
#     return generate_moveit_rviz_launch(moveit_config)


import os
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()
    
    # Get the path to your default rviz config
    rviz_config_file = os.path.join(
        get_package_share_directory("assembly_station_moveit_config"),
        "config",
        # "mtc0.rviz" 
        "moveit.rviz"
    )

    # We define the node explicitly to bypass the wrapper and force sim time
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            # {"use_sim_time": True},
        ],
    )
    
    return LaunchDescription([rviz_node])
