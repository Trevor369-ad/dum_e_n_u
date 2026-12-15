#!/usr/bin/env python3
"""
Re-check a workspace_viz.py result with MoveIt.

For every cell the geometric analysis found reachable, ask move_group's
/compute_ik (avoid_collisions=true) for the same TCP pose. That uses exactly
what an MTC ComputeIK stage uses: the kinematics.yaml solver and timeout, the
SRDF collision matrix, joint limits and the planning scene (incl. the other
robot). Each cell gets a status:

  0 moveit_ok     MoveIt found a collision-free solution
  1 solver_fail   a valid, collision-free solution exists (ours), but MoveIt's
                  IK solver did not find one in its timeout -> IK-solver bias
  2 collision     MoveIt found nothing and our solution is in collision
                  (self-collision or with the scene); contact pair recorded

For axis-mode poses (spin about the approach axis free) several spins are
tried, like MTC's GenerateGraspPose. Results: <stem>_moveit.npz/.csv/.html.

Needs a running move_group (moveit_check.launch.py starts one).
  python3 moveit_check.py [--params ...] [--robot dum_e] [--pose top_down] [--result file.npz]
"""
import argparse
import collections
import glob
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from workspace_viz import Chain, make_T, write_html  # noqa: E402

import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import Pose, PoseStamped  # noqa: E402
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, PlanningScene  # noqa: E402
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK, GetStateValidity  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from shape_msgs.msg import SolidPrimitive  # noqa: E402

STATUS = ["moveit_ok", "solver_fail", "collision"]


def axis_angle_R(axis, ang):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def R_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return q


def srdf_named_states(path):
    out = collections.defaultdict(dict)
    for gs in ET.parse(path).getroot().iter("group_state"):
        out[(gs.get("group"), gs.get("name"))] = {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", default=os.path.join(HERE, "workspace_params.yaml"))
    ap.add_argument("--robot")
    ap.add_argument("--pose")
    ap.add_argument("--result", help="npz from workspace_viz.py (default: newest for robot/pose)")
    ap.add_argument("--html-only", metavar="MOVEIT_NPZ", help="rebuild the HTML from an existing *_moveit.npz and exit")
    ap.add_argument("--tag", default="", help="output suffix, e.g. solver name -> <stem>_moveit_<tag>.*")
    args, _ = ap.parse_known_args()  # tolerate --ros-args from launch

    pdir = os.path.dirname(os.path.abspath(args.params))
    P = yaml.safe_load(open(args.params))
    if args.html_only:
        return rebuild_html(args.html_only, P, pdir)
    robot, pose_name = args.robot or P["robot"], args.pose or P["pose"]
    C = {k: (v.replace("{robot}", robot) if isinstance(v, str) else v) for k, v in P["moveit_check"].items()}
    path = args.result
    if not path:
        files = sorted(glob.glob(os.path.join(pdir, P["output"]["dir"], f"{robot}_{pose_name}_*mm.npz")), key=os.path.getmtime)
        files = [f for f in files if "_moveit" not in os.path.basename(f)]
        if not files:
            sys.exit(f"[error] no result for {robot}/{pose_name}; run workspace_viz.py --robot {robot} --pose {pose_name} first")
        path = files[-1]
    d = np.load(path)
    pose = json.loads(str(d["pose_cfg"])) if "pose_cfg" in d else P["poses"][pose_name]
    pts, q_ours, names = d["points_world"], d["q"], [str(n) for n in d["joint_names"]]
    res, T_wb = float(d["resolution"]), d["T_world_base"]
    print(f"[check] {path}: {len(pts)} cells, pose {pose_name} ({pose.get('mode')})")

    # --- geometry: our solution's TCP orientation per cell -------------------------
    R_cfg = P["robots"][robot]
    chain = Chain(os.path.normpath(os.path.join(pdir, R_cfg["urdf"])), R_cfg.get("prefix", ""),
                  R_cfg["base_link"], R_cfg["tip_link"], R_cfg.get("joint_limits_override"))
    approach = np.array(R_cfg.get("approach_axis", [0, 0, 1]), float)
    approach /= np.linalg.norm(approach)
    R_tool = T_wb[:3, :3][None] @ chain.fk(q_ours)[:, :3, :3]  # world frame
    mode = pose.get("mode", "axis")
    nspin = int(C.get("spin_samples", 24)) if mode == "axis" else 1
    spin_mode = C.get("spin_mode", "own_first")
    rng = np.random.default_rng(0)

    # --- named states -------------------------------------------------------------------
    share = get_package_share_directory(C["moveit_config"])
    named = srdf_named_states(os.path.join(share, C["srdf"]))
    pre = C["joint_prefix"]
    jn = [pre + n for n in names]

    def state_of(group, spec, joint_names=None):
        if isinstance(spec, str):
            if (group, spec) not in named:
                sys.exit(f"[error] SRDF has no state '{spec}' for group '{group}'")
            return named[(group, spec)]
        return dict(zip(joint_names, spec))

    seed = state_of(C["group"], C.get("seed_state", "home"), jn)
    scene = {}
    for g, s in (C.get("scene_states") or {}).items():
        scene.update(state_of(g, s))
    base_js = dict(scene)
    base_js.update(seed)
    print(f"[check] seed {C['group']}={C.get('seed_state')}, scene {C.get('scene_states')}, "
          f"ik_timeout={C.get('ik_timeout', 0)} (0=kinematics.yaml), spins/cell={nspin}")

    # --- ROS ------------------------------------------------------------------------
    rclpy.init()
    node = rclpy.create_node("moveit_check")
    ik = node.create_client(GetPositionIK, "/compute_ik")
    val = node.create_client(GetStateValidity, "/check_state_validity")
    aps = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    for c in (ik, val, aps):
        if not c.wait_for_service(timeout_sec=60):
            sys.exit(f"[error] service {c.srv_name} not available - is move_group running?")

    def call(client, req, tries=5, wait=30.0):
        # A missing reply must never be read as "no IK" / "in collision": retry, then abort.
        for k in range(tries):
            f = client.call_async(req)
            rclpy.spin_until_future_complete(node, f, timeout_sec=wait)
            if f.done() and f.result() is not None:
                return f.result()
            client.remove_pending_request(f)
            print(f"[warn] no reply from {client.srv_name} (attempt {k + 1}/{tries}), retrying", flush=True)
        sys.exit(f"[error] {client.srv_name} did not answer after {tries} attempts - is move_group overloaded or gone?")

    if C.get("add_floor"):
        co = CollisionObject(id="workspace_check_floor", operation=CollisionObject.ADD)
        co.header.frame_id = C["frame"]
        co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[3.0, 3.0, 0.02])]
        p = Pose()
        p.position.z = float(C.get("floor_z", -0.002)) - 0.01
        p.orientation.w = 1.0
        co.primitive_poses = [p]
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [co]
        call(aps, ApplyPlanningScene.Request(scene=ps))
        print("[check] added floor collision object")

    def js(values):
        m = dict(base_js)
        m.update(values)
        return JointState(name=list(m), position=[float(v) for v in m.values()])

    seed_js = js({})
    timeout = float(C.get("ik_timeout", 0.0))

    def ik_req(p, R):
        r = GetPositionIK.Request()
        q = r.ik_request
        q.group_name, q.ik_link_name, q.avoid_collisions = C["group"], C["ik_link"], True
        q.robot_state.joint_state = seed_js
        q.timeout.sec, q.timeout.nanosec = int(timeout), int((timeout % 1) * 1e9)
        ps = PoseStamped()
        ps.header.frame_id = C["frame"]
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
        x, y, z, w = R_to_quat(R)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = x, y, z, w
        q.pose_stamped = ps
        return r

    status = np.zeros(len(pts), np.int8)
    q_mi = np.full((len(pts), len(names)), np.nan)
    spin_used = np.full(len(pts), np.nan)
    contact = [""] * len(pts)
    pair_count = collections.Counter()
    t0, calls = time.time(), 0
    for i in range(len(pts)):
        R0 = R_tool[i]
        a = R0 @ approach
        if spin_mode == "grid":  # MTC-like: fixed angle grid at an arbitrary phase, our spin not privileged
            ph = rng.uniform(0, 2 * math.pi / nspin)
            spins = [ph + 2 * math.pi * k / nspin for k in range(nspin)]
        else:  # own_first: our solution's spin first, then evenly spaced
            spins = [0.0] + [2 * math.pi * k / nspin for k in range(1, nspin)]
        ok = False
        for s in spins:
            R = axis_angle_R(a, s) @ R0 if s else R0
            r = call(ik, ik_req(pts[i], R))
            calls += 1
            if r is not None and r.error_code.val == MoveItErrorCodes.SUCCESS:
                sol = dict(zip(r.solution.joint_state.name, r.solution.joint_state.position))
                q_mi[i] = [sol[n] for n in jn]
                spin_used[i] = s
                ok = True
                break
        if not ok:
            v = GetStateValidity.Request(group_name=C["group"])
            v.robot_state.joint_state = js(dict(zip(jn, q_ours[i])))
            vr = call(val, v)
            if vr is not None and vr.valid:
                status[i] = 1
            else:
                status[i] = 2
                if vr is not None and vr.contacts:
                    c = vr.contacts[0]
                    pair = " <-> ".join(sorted([c.contact_body_1, c.contact_body_2]))
                    contact[i] = pair
                    pair_count[pair] += 1
        if (i + 1) % int(os.environ.get("MC_PROGRESS_EVERY", 250)) == 0 or i + 1 == len(pts):
            cnt = np.bincount(status[: i + 1], minlength=3)
            el = time.time() - t0
            print(f"  {i + 1:>6d}/{len(pts)}  ok {cnt[0]}  solver_fail {cnt[1]}  collision {cnt[2]}  "
                  f"({el:.0f}s, {1000 * el / calls:.1f} ms/IK call, eta {el / (i + 1) * (len(pts) - i - 1):.0f}s)", flush=True)

    cnt = np.bincount(status, minlength=3)
    summary = {"cells_checked": int(len(pts)), **{STATUS[k]: int(cnt[k]) for k in range(3)},
               "moveit_volume_litres": float(cnt[0] * res ** 3 * 1000),
               "top_collision_pairs": pair_count.most_common(8)}
    print("[check] " + json.dumps(summary))

    stem = path[:-4] + "_moveit" + (f"_{args.tag}" if args.tag else "")
    np.savez_compressed(stem + ".npz", points_world=pts, status=status, q_moveit=q_mi, q_geometric=q_ours,
                        spin_used=spin_used, contact=np.array(contact), joint_names=names,
                        manipulability=d["manipulability"], reference_points_world=d["reference_points_world"],
                        T_world_base=T_wb, resolution=res, robot=robot, pose=pose_name,
                        pose_cfg=json.dumps(pose), summary=json.dumps(summary))
    with open(stem + ".csv", "w") as f:
        f.write("x,y,z,status," + ",".join(f"moveit_{n}" for n in names) + ",contact\n")
        for i in range(len(pts)):
            f.write(",".join(f"{v:.5f}" for v in pts[i]) + f",{STATUS[status[i]]}," +
                    ",".join("" if np.isnan(v) else f"{v:.5f}" for v in q_mi[i]) + f",{contact[i]}\n")
    q_show = np.where(np.isnan(q_mi), q_ours, q_mi)
    stats = {"robot": robot, "pose": pose_name + " (MoveIt check)", "pose_cfg": pose, "resolution_m": res,
             "reachable_points": int(cnt[0]), "volume_m3": cnt[0] * res ** 3, "volume_litres": cnt[0] * res ** 3 * 1000,
             "reference_volume_litres": len(pts) * res ** 3 * 1000, "fraction_of_reference": cnt[0] / max(1, len(pts)),
             "moveit": summary}
    write_html(stem + ".html", chain, T_wb, pts, q_show, d["manipulability"], d["reference_points_world"], stats,
               names, "status", res, status=status, contact=contact)
    print(f"[out]   {stem}.npz / .csv / .html")
    node.destroy_node()
    rclpy.shutdown()


def rebuild_html(npz, P, pdir):
    d = np.load(npz)
    robot, pose = str(d["robot"]), json.loads(str(d["pose_cfg"]))
    R_cfg = P["robots"][robot]
    chain = Chain(os.path.normpath(os.path.join(pdir, R_cfg["urdf"])), R_cfg.get("prefix", ""),
                  R_cfg["base_link"], R_cfg["tip_link"], R_cfg.get("joint_limits_override"))
    status, res, summary = d["status"], float(d["resolution"]), json.loads(str(d["summary"]))
    cnt = np.bincount(status, minlength=3)
    q_show = np.where(np.isnan(d["q_moveit"]), d["q_geometric"], d["q_moveit"])
    stats = {"robot": robot, "pose": str(d["pose"]) + " (MoveIt check)", "pose_cfg": pose, "resolution_m": res,
             "reachable_points": int(cnt[0]), "volume_m3": cnt[0] * res ** 3, "volume_litres": cnt[0] * res ** 3 * 1000,
             "reference_volume_litres": len(status) * res ** 3 * 1000, "fraction_of_reference": cnt[0] / max(1, len(status)),
             "moveit": summary}
    out = npz[:-4] + ".html"
    write_html(out, chain, d["T_world_base"], d["points_world"], q_show, d["manipulability"],
               d["reference_points_world"], stats, [str(n) for n in d["joint_names"]], "status", res,
               status=status, contact=[str(c) for c in d["contact"]])
    print(f"[out]   {out}")


if __name__ == "__main__":
    main()
