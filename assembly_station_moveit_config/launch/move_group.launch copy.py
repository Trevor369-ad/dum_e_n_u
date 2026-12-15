# from moveit_configs_utils import MoveItConfigsBuilder
# from moveit_configs_utils.launches import generate_move_group_launch


# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()
#     return generate_move_group_launch(moveit_config)

from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()
    
    # We define the node explicitly to bypass the wrapper and force sim time
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            # {"use_sim_time": True},
            {"publish_robot_description_semantic": True},
            {"allow_trajectory_execution": True},
            {"capabilities": "move_group/ExecuteTaskSolutionCapability"}
        ],
    )
    
    return LaunchDescription([move_group_node])
