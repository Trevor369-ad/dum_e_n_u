"""
Show a workspace_viz.py result in RViz together with the robot model.

  ros2 launch ~/workspaces/ws_moveit/src/workspace_viz/workspace_rviz.launch.py
  ros2 launch .../workspace_rviz.launch.py pose:=angled_45
  ros2 launch .../workspace_rviz.launch.py result:=/abs/path/dum_e_top_down_10mm.npz

Arguments (defaults come from workspace_params.yaml):
  robot, pose   which result to load (newest results/<robot>_<pose>_*mm.npz)
  result        explicit .npz path (overrides robot/pose lookup)
  prefix        TF/joint name prefix for the robot model (default "<robot>_",
                matching the assembly station)
  rviz          start rviz2 (true/false)
  params_file   alternative params yaml

The robot model is built from the SAME xacro file and base pose that the
analysis used, so the markers and the robot line up exactly.
"""
import os
import tempfile

import xacro
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))


def build_urdf(params_file, robot, prefix):
    P = yaml.safe_load(open(params_file))
    R = P["robots"][robot]
    urdf = os.path.normpath(os.path.join(os.path.dirname(params_file), R["urdf"]))
    bp = R.get("base_pose", {"xyz": [0, 0, 0], "rpy": [0, 0, 0]})
    xyz, rpy = " ".join(map(str, bp["xyz"])), " ".join(map(str, bp["rpy"]))
    wrapper = f"""<?xml version="1.0"?>
<robot name="{robot}" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="world"/>
  <xacro:include filename="{urdf}"/>
  <xacro:{R['xacro_macro']} prefix="{prefix}" parent="world">
    <origin xyz="{xyz}" rpy="{rpy}"/>
  </xacro:{R['xacro_macro']}>
</robot>"""
    with tempfile.NamedTemporaryFile("w", suffix=".urdf.xacro", delete=False) as f:
        f.write(wrapper)
    return xacro.process_file(f.name).toxml()


def setup(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    P = yaml.safe_load(open(params_file))
    robot = LaunchConfiguration("robot").perform(context) or P["robot"]
    pose = LaunchConfiguration("pose").perform(context) or P["pose"]
    prefix = LaunchConfiguration("prefix").perform(context) or f"{robot}_"
    result = LaunchConfiguration("result").perform(context)

    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": build_urdf(params_file, robot, prefix)}]),
        Node(executable=os.path.join(HERE, "workspace_rviz.py"), name="workspace_viz", output="screen",
             parameters=[{"robot": robot, "pose": pose, "result": result, "joint_prefix": prefix}]),
    ]
    if LaunchConfiguration("rviz").perform(context).lower() == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="log",
                          arguments=["-d", os.path.join(HERE, "workspace.rviz")]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=os.path.join(HERE, "workspace_params.yaml")),
        DeclareLaunchArgument("robot", default_value=""),
        DeclareLaunchArgument("pose", default_value=""),
        DeclareLaunchArgument("result", default_value=""),
        DeclareLaunchArgument("prefix", default_value=""),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=setup),
    ])
