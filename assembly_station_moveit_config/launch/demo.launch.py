# from moveit_configs_utils import MoveItConfigsBuilder
# from moveit_configs_utils.launches import generate_demo_launch
# from launch import LaunchDescription
# from launch_ros.actions import Node

# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("assembly_station", package_name="assembly_station_moveit_config").to_moveit_configs()
#     return generate_demo_launch(moveit_config)

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node


def merger(name, a, b, out, msg_type='sensor_msgs/msg/JointState'):
    return Node(
        package='topic_merger',
        executable='topic_merger',
        name=name,
        output='screen',
        parameters=[{
            'topic_a': a,
            'topic_b': b,
            'output_topic': out,
            'msg_type': msg_type,
        }],
    )

ui = Node(package="assembly_station_moveit_config", executable="sequence_ui_server.py",
          output="screen", parameters=[{"port": 8080}])

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "assembly_station", package_name="assembly_station_moveit_config"
    ).to_moveit_configs()

    ld = generate_demo_launch(moveit_config)

    ld.add_action(merger(
        'joint_states_merger',
        '/dum_e_joint_states', '/dum_u_joint_states',
        '/assembly_station_joint_states'))
    ld.add_action(merger(
        'joint_commands_merger',
        '/dum_e_joint_commands', '/dum_u_joint_commands',
        '/assembly_station_joint_commands'))

    ld.add_action(ui)

    return ld