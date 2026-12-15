#!/usr/bin/env python3
"""
arm_moveit_check.py - re-check a saved arm_workspace.py run through MoveIt.

For each (sampled) reachable cell, ask move_group's /compute_ik for the pose
with avoid_collisions=true - the same solver/timeout (kinematics.yaml), SRDF
collision matrix, joint limits and planning scene that MTC's ComputeIK uses.

  0 MoveIt OK     collision-free IK found
  1 IK-solver fail  our geometric solution is valid and collision-free, but MoveIt's
                    solver did not find one in its timeout (solver bias / singularity)
  2 collision     no IK, and our solution collides (contact pair recorded)
  3 not checked   (cell outside the random subset)

Results are added to <label>.json (metrics.moveit_ok_fraction, findings) and the
report <label>.html is rebuilt. Start it with the launch file, which brings up a
move_group for the same MoveIt config:

  ros2 launch arm_workspace_moveit.launch.py [label:=v2.1] [config:=arm_workspace.yaml]
"""
import argparse
import collections
import glob
import json
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from arm_workspace import axis_rot, load_history, load_moveit_config, parse_srdf, render_saved  # noqa: E402
from workspace_viz import Chain  # noqa: E402

STATUS = ["moveit_ok", "solver_fail", "collision", "not_checked"]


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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "arm_workspace.yaml"))
    ap.add_argument("--label", help="saved run to check (default: newest for the config's group/pose)")
    ap.add_argument("--group")
    ap.add_argument("--pose")
    args, _ = ap.parse_known_args()  # tolerate --ros-args

    P = yaml.safe_load(open(args.config))
    cdir = os.path.dirname(os.path.abspath(args.config))
    out_root = os.path.normpath(os.path.join(cdir, P.get("output", {}).get("dir", "results/arm_workspace")))
    C = dict(P.get("moveit_check") or {})
    pose_name = args.pose or P["pose"]
    group = args.group or P.get("group")
    dirs = glob.glob(os.path.join(out_root, f"{group}__{pose_name}")) if group and group != "auto" else \
        glob.glob(os.path.join(out_root, f"*__{pose_name}"))
    if len(dirs) != 1:
        sys.exit(f"[error] no unique saved runs for group {group} / pose {pose_name} under {out_root}: {dirs}")
    hist_dir = dirs[0]
    hist = load_history(hist_dir)
    label = args.label or (P.get("label") if any(h["label"] == P.get("label") for h in hist) else None) or \
        (hist[-1]["label"] if hist else None)
    if not label or not os.path.exists(os.path.join(hist_dir, label + ".npz")):
        sys.exit(f"[error] no saved run '{label}' in {hist_dir} - run arm_workspace.py first")
    stem = os.path.join(hist_dir, label)
    d = np.load(stem + ".npz")
    S = json.load(open(stem + ".json"))
    if S.get("overrides"):
        sys.exit(f"[error] '{label}' is a what-if run (design_overrides); MoveIt only knows the real URDF")

    mc = load_moveit_config(S["moveit_config"], S.get("robot_name", "auto"))
    if mc["urdf"] != str(d["urdf"]):
        print("[warn]  the installed URDF differs from the one this run used - re-run arm_workspace.py first?")
    srdf = parse_srdf(mc["srdf"])
    grp, ik_link, frame = S["group"], S["tip_link"], S["frame"]
    pose = S["pose_cfg"]
    names = S["joint_names"]
    pts, q_ours, T_wb = d["points_world"], d["q"], d["T_world_base"]
    chain = Chain(None, "", S["base_link"], ik_link, text=str(d["urdf"]))
    approach = np.array(S["approach_axis"], float)
    R_tool = T_wb[:3, :3][None] @ chain.fk(q_ours)[:, :3, :3] if len(q_ours) else np.zeros((0, 3, 3))
    # Target = the exact pose our geometric solution reaches (within tolerance_deg / position_tolerance
    # of the cell). It is guaranteed feasible, so a failure means MoveIt's solver or a collision. (Cell
    # centre + exact orientation can be infeasible: e.g. a straight-down tool on an arm that then only
    # allows one yaw per point.)
    tgt = (T_wb[None] @ chain.fk(q_ours))[:, :3, 3] if len(q_ours) else pts

    rng = np.random.default_rng(0)
    nmax = int(C.get("max_cells", 1500))
    check = np.arange(len(pts)) if nmax <= 0 or nmax >= len(pts) else np.sort(rng.choice(len(pts), nmax, replace=False))
    mode = pose.get("mode", "axis")
    nspin = int(C.get("spin_samples", 24)) if mode == "axis" else 1
    spin_mode = C.get("spin_mode", "own_first")

    def state(g, name):
        if (g, name) not in srdf["states"]:
            sys.exit(f"[error] SRDF has no state '{name}' for group '{g}'. States: {[k for k in srdf['states'] if k[0] == g]}")
        return srdf["states"][(g, name)]

    base_js = {}
    for g, sname in (C.get("scene_states") or {}).items():
        base_js.update(state(g, sname))
    seed_name = C.get("seed_state", "home")
    seed = state(grp, seed_name) if seed_name else dict(zip(names, [0.0] * len(names)))
    base_js.update(seed)
    timeout = float(C.get("ik_timeout", 0.0))
    print(f"[check] {label}: {len(check)} of {len(pts)} cells, group {grp}, seed '{seed_name}', scene {C.get('scene_states')}, "
          f"IK {mc['kinematics'].get(grp, {}).get('kinematics_solver', '?')} timeout "
          f"{timeout or mc['kinematics'].get(grp, {}).get('kinematics_solver_timeout', '?')} s, spins/cell {nspin} ({spin_mode})", flush=True)

    import rclpy
    from geometry_msgs.msg import Pose, PoseStamped
    from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK, GetStateValidity
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive

    rclpy.init()
    node = rclpy.create_node("arm_moveit_check")
    ik = node.create_client(GetPositionIK, "/compute_ik")
    val = node.create_client(GetStateValidity, "/check_state_validity")
    aps = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    for c in (ik, val, aps):
        if not c.wait_for_service(timeout_sec=90):
            sys.exit(f"[error] service {c.srv_name} not available - is move_group running?")

    def call(client, req, tries=5, wait=30.0):
        # a missing reply must never be read as "no IK" / "collision": retry, then abort
        for k in range(tries):
            f = client.call_async(req)
            rclpy.spin_until_future_complete(node, f, timeout_sec=wait)
            if f.done() and f.result() is not None:
                return f.result()
            client.remove_pending_request(f)
            print(f"[warn] no reply from {client.srv_name} (attempt {k + 1}/{tries})", flush=True)
        sys.exit(f"[error] {client.srv_name} did not answer - is move_group overloaded? (ROS_LOCALHOST_ONLY=1 helps on this PC)")

    if C.get("add_floor", True):
        co = CollisionObject(id="arm_workspace_floor", operation=CollisionObject.ADD)
        co.header.frame_id = frame
        co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[3.0, 3.0, 0.02])]
        p = Pose()
        p.position.z = float(C.get("floor_z", -0.001)) - 0.01
        p.orientation.w = 1.0
        co.primitive_poses = [p]
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [co]
        call(aps, ApplyPlanningScene.Request(scene=ps))

    def js(values):
        m = dict(base_js)
        m.update(values)
        return JointState(name=list(m), position=[float(v) for v in m.values()])

    seed_js = js({})

    def ik_req(p, R):
        r = GetPositionIK.Request()
        q = r.ik_request
        q.group_name, q.ik_link_name, q.avoid_collisions = grp, ik_link, True
        q.robot_state.joint_state = seed_js
        # no request timeout: Humble's /compute_ik ignores the sub-second part, so the launch file
        # puts moveit_check.ik_timeout into move_group's kinematics.yaml instead

        ps = PoseStamped()
        ps.header.frame_id = frame
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
        x, y, z, w = R_to_quat(R)  # all four set explicitly (a ROS 2 Quaternion defaults to w=1)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = x, y, z, w
        q.pose_stamped = ps
        return r

    status = np.full(len(pts), 3, np.int8)
    q_mi = np.full((len(pts), len(names)), np.nan)
    contact = [""] * len(pts)
    pairs = collections.Counter()
    t0, calls = time.time(), 0
    for n_done, i in enumerate(check, 1):
        R0 = R_tool[i]
        a = R0 @ approach
        if spin_mode == "grid":  # MTC-like: fixed angle grid at an arbitrary phase
            ph = rng.uniform(0, 2 * math.pi / nspin)
            spins = [ph + 2 * math.pi * k / nspin for k in range(nspin)]
        else:  # our solution's rotation first (separates solver/collision issues from angle sampling)
            spins = [0.0] + [2 * math.pi * k / nspin for k in range(1, nspin)]
        ok = False
        for sp in spins:
            R = axis_rot(a[None], np.array([sp]))[0] @ R0 if sp else R0
            r = call(ik, ik_req(tgt[i], R))
            calls += 1
            if r.error_code.val == MoveItErrorCodes.SUCCESS:
                sol = dict(zip(r.solution.joint_state.name, r.solution.joint_state.position))
                q_mi[i] = [sol[nm] for nm in names]
                status[i] = 0
                ok = True
                break
        if not ok:
            v = GetStateValidity.Request(group_name=grp)
            v.robot_state.joint_state = js(dict(zip(names, q_ours[i])))
            vr = call(val, v)
            if vr.valid:
                status[i] = 1
            else:
                status[i] = 2
                if vr.contacts:
                    c = vr.contacts[0]
                    pair = " <-> ".join(sorted([c.contact_body_1, c.contact_body_2]))
                    contact[i] = pair
                    pairs[pair] += 1
        if n_done % int(os.environ.get("MC_PROGRESS_EVERY", 100)) == 0 or n_done == len(check):
            cnt = np.bincount(status[check[:n_done]], minlength=4)
            el = time.time() - t0
            print(f"  {n_done:>6d}/{len(check)}  ok {cnt[0]}  solver_fail {cnt[1]}  collision {cnt[2]}  "
                  f"({el:.0f}s, {1000 * el / calls:.1f} ms/IK, eta {el / n_done * (len(check) - n_done):.0f}s)", flush=True)

    cnt = np.bincount(status[check], minlength=4)
    nck = max(1, len(check))
    summary = {"cells_checked": int(len(check)), "moveit_ok": int(cnt[0]), "solver_fail": int(cnt[1]),
               "collision": int(cnt[2]), "spin_mode": spin_mode, "spins_per_cell": nspin,
               "seed_state": seed_name, "scene_states": C.get("scene_states"), "ik_timeout": timeout,
               "ik_solver": mc["kinematics"].get(grp, {}), "top_collision_pairs": pairs.most_common(8)}
    np.savez_compressed(stem + "_moveit.npz", status=status, q_moveit=q_mi, contact=np.array(contact),
                        checked=check, summary=json.dumps(summary))
    S["moveit"] = summary
    S["metrics"]["moveit_ok_fraction"] = cnt[0] / nck
    S["findings"] = [f for f in S["findings"] if not f["title"].startswith("MoveIt check")]
    fo, fs, fc = cnt[0] / nck, cnt[1] / nck, cnt[2] / nck
    txt = (f"Of {len(check)} sampled cells, MoveIt found collision-free IK for {100 * fo:.0f}%. "
           f"{100 * fs:.0f}%: a valid, collision-free solution exists but {summary['ik_solver'].get('kinematics_solver', 'the solver')} "
           f"did not find it (raise the IK timeout or try another solver). {100 * fc:.0f}%: the arm collides")
    txt += (" (most often " + ", ".join(f"{p} ({n})" for p, n in pairs.most_common(3)) + ")." if pairs else ".")
    S["findings"].append({"severity": "good" if fo > 0.8 else "warn" if fo > 0.4 else "critical",
                          "title": f"MoveIt check: {100 * fo:.0f}% OK", "text": txt})
    with open(stem + ".json", "w") as f:
        json.dump(S, f, indent=1)
    print("[check] " + json.dumps({k: v for k, v in summary.items() if k != "ik_solver"}))
    print(f"[out]   {render_saved(hist_dir, label)}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
