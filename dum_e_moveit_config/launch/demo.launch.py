# from moveit_configs_utils import MoveItConfigsBuilder
# from moveit_configs_utils.launches import generate_demo_launch


# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("dum_e", package_name="dum_e_moveit_config").to_moveit_configs()
#     return generate_demo_launch(moveit_config)


from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description():
    
    # 1. DUM-E Controllers (Load instantly)
    dum_e_manipulator_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["dum_e_manipulator_controller", "-c", "/controller_manager"],
    )
    dum_e_hand_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["dum_e_hand_controller", "-c", "/controller_manager"],
    )

    # 2. DUM-U Controllers (Delay by 5 seconds to let CPU breathe)
    dum_u_manipulator_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["dum_u_manipulator_controller", "-c", "/controller_manager"],
    )
    dum_u_hand_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["dum_u_hand_controller", "-c", "/controller_manager"],
    )
    
    delayed_dum_u = TimerAction(
        period=5.0,
        actions=[dum_u_manipulator_spawner, dum_u_hand_spawner]
    )

    # 3. Joint State Broadcaster (Delay by 10 seconds, load last)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )
    
    delayed_broadcaster = TimerAction(
        period=10.0,
        actions=[joint_state_broadcaster_spawner]
    )

    return LaunchDescription([
        dum_e_manipulator_spawner,
        dum_e_hand_spawner,
        delayed_dum_u,
        delayed_broadcaster,
    ])