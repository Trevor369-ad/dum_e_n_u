import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 1. Process Xacro
    pkg_name = 'assembly_station_description'
    xacro_file = os.path.join(get_package_share_directory('assembly_station_description'), 'urdf', 'assembly_station_description.urdf.xacro') 
    doc = xacro.process_file(xacro_file)
    robot_description = {'robot_description': doc.toxml()}

    # 2. Robot State Publisher (Ensures use_sim_time is true)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )



    return LaunchDescription([
        node_robot_state_publisher,
    ])