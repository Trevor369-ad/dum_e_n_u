"""
Re-check a workspace_viz.py result through MoveIt (assembly_station_moveit_config).

Starts a move_group with the assembly-station config (same URDF, SRDF collision
matrix, kinematics.yaml IK solver/timeout and joint limits that MTC uses) and
runs moveit_check.py against it. The checker writes <result>_moveit.npz/.csv/.html
and exits, which shuts the launch down.

  ros2 launch ~/workspaces/ws_moveit/src/workspace_viz/moveit_check.launch.py
  ros2 launch .../moveit_check.launch.py pose:=angled_45
  ros2 launch .../moveit_check.launch.py checker:=false     # only move_group
  ros2 launch .../moveit_check.launch.py kinematics_file:=kinematics_lma.yaml tag:=lma

Use a separate ROS_DOMAIN_ID if a real/simulated assembly station is running,
so this move_group does not clash with yours.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

HERE = os.path.dirname(os.path.realpath(__file__))


def setup(context):
    cfg = LaunchConfiguration("moveit_config").perform(context)
    builder = MoveItConfigsBuilder("assembly_station", package_name=cfg)
    kin = LaunchConfiguration("kinematics_file").perform(context)
    if kin:  # what-if: different IK solver/timeout without touching the moveit config
        builder = builder.robot_description_kinematics(file_path=os.path.abspath(kin))
    moveit_config = builder.to_moveit_configs()
    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="log",
        parameters=[moveit_config.to_dict(), {"use_sim_time": False},
                    {"publish_robot_description_semantic": True},
                    {"allow_trajectory_execution": False}],
    )
    actions = [move_group]
    if LaunchConfiguration("checker").perform(context).lower() == "true":
        args = []
        for k in ("params_file", "robot", "pose", "result", "tag"):
            v = LaunchConfiguration(k).perform(context)
            if v:
                args += [f"--{k.replace('_file', '')}", v]
        checker = Node(executable=os.path.join(HERE, "moveit_check.py"), name="moveit_check",
                       output="screen", arguments=args, emulate_tty=True)
        actions += [checker, RegisterEventHandler(OnProcessExit(target_action=checker,
                                                                on_exit=[EmitEvent(event=Shutdown())]))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("moveit_config", default_value="assembly_station_moveit_config"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(HERE, "workspace_params.yaml")),
        DeclareLaunchArgument("robot", default_value=""),
        DeclareLaunchArgument("pose", default_value=""),
        DeclareLaunchArgument("result", default_value=""),
        DeclareLaunchArgument("checker", default_value="true"),
        DeclareLaunchArgument("kinematics_file", default_value="",
                              description="alternative kinematics.yaml (what-if solver comparison)"),
        DeclareLaunchArgument("tag", default_value="",
                              description="suffix for output files, e.g. the solver name"),
        # Keep DDS on loopback: on this machine large replies (e.g. state-validity results with
        # contacts) get lost over the LAN interface, which silently stalled earlier runs.
        DeclareLaunchArgument("localhost_only", default_value="1"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", LaunchConfiguration("localhost_only")),
        OpaqueFunction(function=setup),
    ])
