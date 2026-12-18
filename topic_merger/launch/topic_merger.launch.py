from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('topic_a', default_value='/dum_e_joint_commands',
                              description='First input topic'),
        DeclareLaunchArgument('topic_b', default_value='/dum_u_joint_commands',
                              description='Second input topic'),
        DeclareLaunchArgument('output_topic', default_value='/assembly_station_dum_e_joint_commands',
                              description='Topic the merged messages are published on'),
        DeclareLaunchArgument('msg_type', default_value='sensor_msgs/msg/JointState',
                              description='Message type shared by all three topics'),
        DeclareLaunchArgument('queue_depth', default_value='10'),
        DeclareLaunchArgument('input_reliability', default_value='best_effort',
                              description='best_effort or reliable'),
        DeclareLaunchArgument('output_reliability', default_value='reliable',
                              description='best_effort or reliable'),
    ]

    node = Node(
        package='topic_merger',
        executable='topic_merger',
        name='topic_merger',
        output='screen',
        parameters=[{
            'topic_a': LaunchConfiguration('topic_a'),
            'topic_b': LaunchConfiguration('topic_b'),
            'output_topic': LaunchConfiguration('output_topic'),
            'msg_type': LaunchConfiguration('msg_type'),
            'queue_depth': ParameterValue(LaunchConfiguration('queue_depth'), value_type=int),
            'input_reliability': LaunchConfiguration('input_reliability'),
            'output_reliability': LaunchConfiguration('output_reliability'),
        }],
    )

    return LaunchDescription(args + [node])