"""
MoveIt check of a saved arm_workspace.py run.

Starts move_group for the run's MoveIt config package (same URDF, SRDF collision matrix,
kinematics.yaml IK solver and joint limits that MTC uses), runs arm_moveit_check.py and
shuts down when it is done. The result is added to the run's report and design history.

  ros2 launch arm_workspace_moveit.launch.py                  # newest run of the config's group/pose
  ros2 launch arm_workspace_moveit.launch.py label:=v2.2
  ros2 launch arm_workspace_moveit.launch.py kinematics_file:=/path/kinematics_pick_ik.yaml label:=v2.2

Use a separate ROS_DOMAIN_ID if a real/simulated robot is running, so this move_group doesn't clash.
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

HERE = os.path.dirname(os.path.realpath(__file__))


def setup(context):
    import sys
    sys.path.insert(0, HERE)
    from arm_workspace import load_moveit_config

    cfg_file = os.path.abspath(LaunchConfiguration("config").perform(context))
    P = yaml.safe_load(open(cfg_file))
    pkg = LaunchConfiguration("moveit_config").perform(context) or P["moveit_config"]
    robot_name = load_moveit_config(pkg, P.get("robot_name", "auto"))["robot_name"]
    builder = MoveItConfigsBuilder(robot_name, package_name=pkg)
    kin = LaunchConfiguration("kinematics_file").perform(context)
    ik_timeout = float((P.get("moveit_check") or {}).get("ik_timeout", 0) or 0)
    if not kin and ik_timeout > 0:
        # /compute_ik in Humble only uses the whole seconds of the request timeout, so a
        # sub-second timeout (e.g. MTC's grasp_ik_timeout) has to be set in kinematics.yaml.
        import tempfile
        k = load_moveit_config(pkg, P.get("robot_name", "auto"))["kinematics"]
        k = {g: dict(v, kinematics_solver_timeout=ik_timeout) for g, v in k.items()}
        kin = os.path.join(tempfile.mkdtemp(prefix="arm_ws_"), "kinematics.yaml")
        yaml.safe_dump(k, open(kin, "w"))
    if kin:  # what-if: another IK solver/timeout without editing the MoveIt config
        builder = builder.robot_description_kinematics(file_path=os.path.abspath(kin))
    mc = builder.to_moveit_configs()
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="log",
                      parameters=[mc.to_dict(), {"use_sim_time": False}, {"allow_trajectory_execution": False}])
    args = ["--config", cfg_file]
    for k in ("label", "group", "pose"):
        v = LaunchConfiguration(k).perform(context)
        if v:
            args += [f"--{k}", v]
    checker = Node(executable=os.path.join(HERE, "arm_moveit_check.py"), name="arm_moveit_check",
                   output="screen", arguments=args, emulate_tty=True)
    return [move_group, checker,
            RegisterEventHandler(OnProcessExit(target_action=checker, on_exit=[EmitEvent(event=Shutdown())]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(HERE, "arm_workspace.yaml")),
        DeclareLaunchArgument("moveit_config", default_value="", description="override the config's moveit_config"),
        DeclareLaunchArgument("label", default_value=""),
        DeclareLaunchArgument("group", default_value=""),
        DeclareLaunchArgument("pose", default_value=""),
        DeclareLaunchArgument("kinematics_file", default_value="", description="alternative kinematics.yaml"),
        # On this PC large DDS replies get lost over the LAN interface; keep the check on loopback.
        DeclareLaunchArgument("localhost_only", default_value="1"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", LaunchConfiguration("localhost_only")),
        OpaqueFunction(function=setup),
    ])
