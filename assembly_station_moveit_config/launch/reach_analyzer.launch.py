import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()

    # Get the path to your new params file
    params_file = os.path.join(
        get_package_share_directory("assembly_station_moveit_config"),
        "config",
        "mtc_params.yaml"
    )

    reach_analyzer_node = Node(
        package="assembly_station_moveit_config",
        executable="reach_analyzer",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            # {"use_sim_time": True},
            params_file,   
            {"trajectory_execution.allowed_goal_duration_margin": 2.0}
        ],
    )

    scene_updater_node = Node(
        package='assembly_station_moveit_config',
        executable='scene_updater',
        name='scene_updater_node',
        parameters=[
            moveit_config.to_dict(),
            # {"use_sim_time": True},
        ],
        output='screen'
    )

    return LaunchDescription([
        reach_analyzer_node,
        # scene_updater_node
    ])