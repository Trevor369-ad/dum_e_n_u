#!/usr/bin/env python3
"""
RViz publisher for results produced by workspace_viz.py.

Publishes (frame `world`, latched):
  /workspace_viz/markers  MarkerArray: reachable cells (cubes, coloured),
                          optional any-orientation reference, info text
  /workspace_viz/selection MarkerArray: selected cell + its coordinates
  /workspace_viz/cloud    PointCloud2 (x, y, z, intensity=manipulability)
  /joint_states           IK solution of the selected point, so the robot model
                          (robot_state_publisher) is drawn in that pose

Interaction
  * RViz "Publish Point" tool (toolbar) -> click near the workspace: the robot
    jumps to the IK solution of the nearest reachable cell.
  * Live slicing / styling via ROS parameters, e.g.
        ros2 param set /workspace_viz slice_axis z
        ros2 param set /workspace_viz slice_min 0.10
        ros2 param set /workspace_viz slice_max 0.12
        ros2 param set /workspace_viz color_by z
        ros2 param set /workspace_viz show_reference true
        ros2 param set /workspace_viz status_filter collision   # MoveIt-checked results

Normally started by workspace_rviz.launch.py, but can be run on its own:
  python3 workspace_rviz.py --ros-args -p result:=results/dum_e_top_down_15mm.npz
"""
import glob
import json
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointField
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
VIRIDIS = np.array([[68, 1, 84], [72, 40, 120], [62, 74, 137], [49, 104, 142], [38, 130, 142],
                    [31, 158, 137], [53, 183, 121], [109, 205, 89], [180, 222, 44], [253, 231, 37]]) / 255.0


def viridis(v):
    v = np.clip(v, 0, 1) * (len(VIRIDIS) - 1)
    i = np.minimum(v.astype(int), len(VIRIDIS) - 2)
    f = (v - i)[:, None]
    return VIRIDIS[i] * (1 - f) + VIRIDIS[i + 1] * f


def find_result(robot, pose):
    pat = os.path.join(HERE, "results", f"{robot}_{pose}_*mm.npz")
    files = [f for f in sorted(glob.glob(pat), key=os.path.getmtime) if "_moveit" not in os.path.basename(f)]
    return files[-1] if files else None


STATUS_NAMES = ["moveit_ok", "solver_fail", "collision"]
STATUS_COLORS = np.array([[0.16, 0.62, 0.56], [0.96, 0.64, 0.38], [0.90, 0.22, 0.27]])


class WorkspaceRviz(Node):
    def __init__(self):
        super().__init__("workspace_viz")
        P = lambda n, v: self.declare_parameter(n, v).value
        self.result = P("result", "")
        robot, pose = P("robot", "dum_e"), P("pose", "top_down")
        self.frame = P("frame", "world")
        self.prefix = P("joint_prefix", "dum_e_")
        P("color_by", "auto")                # auto | status | manipulability | z | uniform
        P("status_filter", "all")            # all | moveit_ok | solver_fail | collision
        use_check = P("use_moveit_check", True)  # load <result>_moveit.npz if it exists
        P("alpha", 0.6)
        P("cell_scale", 0.8)                 # cube size as a fraction of grid resolution
        P("show_reference", False)           # any-orientation workspace (grey)
        P("slice_axis", "none")              # none | x | y | z
        P("slice_min", -10.0)
        P("slice_max", 10.0)

        path = self.result or find_result(robot, pose)
        if not path or not os.path.exists(path):
            raise SystemExit(f"[workspace_viz] no result for robot={robot} pose={pose}. "
                             f"Run first:  python3 workspace_viz.py --robot {robot} --pose {pose}")
        chk = path[:-4] + "_moveit.npz"
        if use_check and not path.endswith("_moveit.npz") and os.path.exists(chk):
            path = chk
        d = np.load(path, allow_pickle=False)
        self.pts = d["points_world"]
        if "status" in d:  # MoveIt-checked result
            self.status, self.contact = d["status"], [str(c) for c in d["contact"]]
            self.q = np.where(np.isnan(d["q_moveit"]), d["q_geometric"], d["q_moveit"])
        else:
            self.status, self.contact, self.q = None, None, d["q"]
        self.names = [str(n) for n in d["joint_names"]]
        m = d["manipulability"]
        self.manip = m / m.max() if len(m) and m.max() > 0 else m
        self.ref, self.res = d["reference_points_world"], float(d["resolution"])
        self.label = f"{d['robot']} / {d['pose']}" if "robot" in d else os.path.basename(path)
        self.get_logger().info(f"loaded {path}: {len(self.pts)} cells" + (
            "" if self.status is None else " | " + ", ".join(
                f"{n} {int((self.status == k).sum())}" for k, n in enumerate(STATUS_NAMES))))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_m = self.create_publisher(MarkerArray, "/workspace_viz/markers", latched)
        self.pub_s = self.create_publisher(MarkerArray, "/workspace_viz/selection", latched)
        self.pub_c = self.create_publisher(PointCloud2, "/workspace_viz/cloud", latched)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.add_on_set_parameters_callback(self.on_params)

        self.extra_joints = []  # movable joints not in the IK chain (fingers), held at 0
        self.sel = len(self.pts) // 2 if len(self.pts) else None
        self.dirty = False
        self.publish_workspace()
        self.publish_selection()
        self.create_timer(0.1, self.tick)

    def tick(self):
        if self.dirty:
            self.dirty = False
            self.publish_workspace()
        self.publish_joint_state()

    # ------------------------------------------------------------------
    def on_description(self, msg):
        root = ET.fromstring(msg.data)
        chain = {self.prefix + n for n in self.names}
        self.extra_joints = [j.get("name") for j in root.iter("joint")
                             if j.get("type") not in (None, "fixed") and j.find("mimic") is None
                             and j.get("name") not in chain]

    def on_params(self, params):
        for p in params:
            if p.name == "slice_axis" and p.value not in ("none", "x", "y", "z"):
                return SetParametersResult(successful=False, reason="slice_axis must be none|x|y|z")
            if p.name == "status_filter" and p.value not in ["all"] + STATUS_NAMES:
                return SetParametersResult(successful=False, reason="status_filter must be all|" + "|".join(STATUS_NAMES))
        self.dirty = True  # values are applied after this returns; republish on next tick
        return SetParametersResult(successful=True)

    def gp(self, n):
        return self.get_parameter(n).value

    def mask(self, pts, reachable=False):
        m = np.ones(len(pts), bool)
        sf = self.gp("status_filter")
        if reachable and self.status is not None and sf != "all":
            m &= self.status == STATUS_NAMES.index(sf)
        ax = self.gp("slice_axis")
        if ax == "none" or len(pts) == 0:
            return m
        c = pts[:, "xyz".index(ax)]
        return m & (c >= self.gp("slice_min") - 1e-6) & (c <= self.gp("slice_max") + 1e-6)

    # ------------------------------------------------------------------
    def publish_workspace(self):
        now = self.get_clock().now().to_msg()
        hdr = Header(frame_id=self.frame, stamp=now)
        s = self.res * float(self.gp("cell_scale"))
        alpha = float(self.gp("alpha"))
        arr = MarkerArray()
        arr.markers.append(Marker(action=Marker.DELETEALL))

        m = self.mask(self.pts, reachable=True)
        pts = self.pts[m]
        by = self.gp("color_by")
        if by == "auto":
            by = "manipulability" if self.status is None else "status"
        if by == "status" and self.status is not None:
            cols = STATUS_COLORS[self.status[m]]
        elif by == "z" and len(pts):
            z = pts[:, 2]
            cols = viridis((z - self.pts[:, 2].min()) / max(1e-9, np.ptp(self.pts[:, 2])))
        elif by == "uniform":
            cols = np.tile([0.15, 0.55, 0.85], (len(pts), 1))
        else:
            cols = viridis(self.manip[m])
        mk = Marker(header=hdr, ns="reachable", id=0, type=Marker.CUBE_LIST, action=Marker.ADD)
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = s
        mk.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in pts]
        mk.colors = [ColorRGBA(r=float(r), g=float(g), b=float(b), a=alpha) for r, g, b in cols]
        arr.markers.append(mk)

        if self.gp("show_reference"):
            rp = self.ref[self.mask(self.ref)]
            rk = Marker(header=hdr, ns="reference_any_orientation", id=1, type=Marker.CUBE_LIST, action=Marker.ADD)
            rk.pose.orientation.w = 1.0
            rk.scale.x = rk.scale.y = rk.scale.z = s * 0.6
            rk.color = ColorRGBA(r=0.6, g=0.6, b=0.65, a=0.08)
            rk.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in rp]
            arr.markers.append(rk)

        if len(self.pts):
            top = self.pts.max(0)
            tx = Marker(header=hdr, ns="info", id=2, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            tx.pose.position = Point(x=float(self.pts[:, 0].mean()), y=float(self.pts[:, 1].mean()), z=float(top[2] + 0.08))
            tx.pose.orientation.w = 1.0
            tx.scale.z = 0.03
            tx.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            sl = "" if self.gp("slice_axis") == "none" else \
                f"  [slice {self.gp('slice_axis')} {self.gp('slice_min'):.3f}..{self.gp('slice_max'):.3f}]"
            if self.status is None:
                tx.text = f"{self.label}: {len(self.pts)} cells, {len(self.pts) * self.res ** 3 * 1000:.1f} L{sl}"
            else:
                c = np.bincount(self.status, minlength=3)
                tx.text = (f"{self.label} (MoveIt check): ok {c[0]} | solver fail {c[1]} | collision {c[2]}"
                           f"  [filter {self.gp('status_filter')}]{sl}")
            arr.markers.append(tx)
        self.pub_m.publish(arr)

        cloud = np.column_stack([pts, self.manip[m]]).astype(np.float32)
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(["x", "y", "z", "intensity"])]
        self.pub_c.publish(point_cloud2.create_cloud(hdr, fields, cloud.tolist()))

    def selection_markers(self, hdr):
        if self.sel is None:
            return []
        p = self.pts[self.sel]
        sp = Marker(header=hdr, ns="selected", id=3, type=Marker.SPHERE, action=Marker.ADD)
        sp.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
        sp.pose.orientation.w = 1.0
        sp.scale.x = sp.scale.y = sp.scale.z = self.res * 1.6
        sp.color = ColorRGBA(r=0.9, g=0.2, b=0.2, a=1.0)
        tx = Marker(header=hdr, ns="selected", id=4, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        tx.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2] + 0.04))
        tx.pose.orientation.w = 1.0
        tx.scale.z = 0.018
        tx.color = ColorRGBA(r=1.0, g=0.85, b=0.3, a=1.0)
        tx.text = f"({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})  m={self.manip[self.sel]:.2f}"
        if self.status is not None:
            tx.text += f"  {STATUS_NAMES[self.status[self.sel]]}"
            if self.contact[self.sel]:
                tx.text += f"\n{self.contact[self.sel]}"
        return [sp, tx]

    # ------------------------------------------------------------------
    def on_click(self, msg):
        if not len(self.pts):
            return
        c = np.array([msg.point.x, msg.point.y, msg.point.z])
        cand = np.nonzero(self.mask(self.pts, reachable=True))[0]
        if len(cand) == 0:
            cand = np.arange(len(self.pts))
        self.sel = int(cand[np.argmin(np.linalg.norm(self.pts[cand] - c, axis=1))])
        q = self.q[self.sel]
        st = "" if self.status is None else f" [{STATUS_NAMES[self.status[self.sel]]}{' ' + self.contact[self.sel] if self.contact[self.sel] else ''}]"
        self.get_logger().info(
            f"selected {np.round(self.pts[self.sel], 3).tolist()}{st} (clicked {np.round(c, 3).tolist()}) -> "
            + json.dumps({n: round(float(np.degrees(v)), 1) for n, v in zip(self.names, q)}) + " deg")
        self.publish_selection()

    def publish_selection(self):
        arr = MarkerArray()
        arr.markers = self.selection_markers(Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg()))
        self.pub_s.publish(arr)

    def publish_joint_state(self):
        if self.sel is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.prefix + n for n in self.names] + self.extra_joints
        js.position = [float(v) for v in self.q[self.sel]] + [0.0] * len(self.extra_joints)
        self.pub_js.publish(js)


def main():
    rclpy.init()
    try:
        rclpy.spin(WorkspaceRviz())
    except (KeyboardInterrupt, SystemExit) as e:
        if isinstance(e, SystemExit) and e.code:
            print(e.code)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
