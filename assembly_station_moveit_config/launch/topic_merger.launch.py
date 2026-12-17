from launch import LaunchDescription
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


def generate_launch_description():
    return LaunchDescription([
        merger('joint_states_merger', '/dum_e_joint_states', '/dum_u_joint_states', '/assembly_station_joint_states'),
        merger('joint_commands_merger', '/dum_e_joint_commands', '/dum_u_joint_commands', '/assembly_station_joint_commands'),
    ])