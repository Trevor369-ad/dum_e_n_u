#!/usr/bin/env python3
"""
arm_workspace.py - grasp-pose workspace evaluation for any MoveIt-configured arm.

Give it a MoveIt config package and a planning group; it loads the same URDF,
SRDF, joint limits and kinematics that move_group/MTC load (MoveItConfigsBuilder),
then answers, for a chosen tool pose (e.g. pointing straight down):

  * where can the TCP go while holding that pose?              (reachable volume)
  * how well-conditioned is the arm there?                      (singularity map)
  * how much tool rotation about the approach axis is possible? (spin freedom ->
    predicts how many MTC GenerateGraspPose angles can succeed)
  * are my task points (pick/place spots) reachable, and with what margin?
  * what in the joint layout limits it?                         (axis structure)
  * did the last CAD change make it better or worse?            (design history)

Every run is saved under a design label (e.g. "v2.1", "v2.2-longer-link3"),
so after exporting a new URDF from CAD and rebuilding, re-run with a new label
and the report shows deltas, gained/lost regions and updated recommendations.
"design_overrides" lets you try a change (joint axis, link offset, joint range)
before modelling it in CAD.

Usage (source your ROS workspace first):
  python3 arm_workspace.py                         # uses arm_workspace.yaml
  python3 arm_workspace.py --label v2.2 --open
  python3 arm_workspace.py --moveit-config my_arm_moveit_config --group arm --pose top_down
  python3 arm_workspace.py --list                  # groups, poses and saved labels
  python3 arm_workspace.py --history               # comparison table only

MoveIt check of a saved run (IK solver + collisions, like MTC sees it):
  ros2 launch arm_workspace_moveit.launch.py label:=v2.2
"""
import argparse
import datetime
import glob
import hashlib
import json
import math
import os
import sys
import time
import webbrowser
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from workspace_viz import Chain, _ik_batch, axis_error_batch, rot_batch, rpy_to_R, solve_ik  # noqa: E402


# =============================================================================
#  MoveIt config loading
# =============================================================================
def load_moveit_config(pkg, robot_name="auto"):
    """Same loader the launch files use -> URDF/SRDF strings, kinematics and joint limits."""
    try:
        from ament_index_python.packages import get_package_share_directory
        from moveit_configs_utils import MoveItConfigsBuilder
    except ImportError:
        sys.exit("[error] moveit_configs_utils not found - source /opt/ros/<distro>/setup.bash and your workspace")
    try:
        share = get_package_share_directory(pkg)
    except Exception:
        sys.exit(f"[error] package '{pkg}' not found - is it built and is the workspace sourced?")
    if robot_name in (None, "", "auto"):
        robot_name = None
        sa = os.path.join(share, ".setup_assistant")
        if os.path.exists(sa):
            try:
                rel = yaml.safe_load(open(sa))["moveit_setup_assistant_config"]["srdf"]["relative_path"]
                robot_name = os.path.splitext(os.path.basename(rel))[0]
            except Exception:
                pass
        if not robot_name:
            srdfs = glob.glob(os.path.join(share, "config", "*.srdf"))
            if len(srdfs) != 1:
                sys.exit(f"[error] cannot tell the robot name of {pkg}; set robot_name in the config")
            robot_name = os.path.splitext(os.path.basename(srdfs[0]))[0]
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        d = MoveItConfigsBuilder(robot_name, package_name=pkg).to_moveit_configs().to_dict()
    return {"package": pkg, "share": share, "robot_name": robot_name,
            "urdf": d["robot_description"], "srdf": d["robot_description_semantic"],
            "kinematics": d.get("robot_description_kinematics", {}) or {},
            "limits": (d.get("robot_description_planning", {}) or {}).get("joint_limits", {}) or {}}


def parse_srdf(text):
    r = ET.fromstring(text)
    groups = {}
    for g in r.findall("group"):
        ch = g.find("chain")
        groups[g.get("name")] = {"chain": (ch.get("base_link"), ch.get("tip_link")) if ch is not None else None,
                                 "joints": [j.get("name") for j in g.findall("joint")]}
    states = {}
    for gs in r.findall("group_state"):
        states[(gs.get("group"), gs.get("name"))] = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
    eefs = [{"name": e.get("name"), "group": e.get("group"), "parent_link": e.get("parent_link")} for e in r.findall("end_effector")]
    return {"groups": groups, "states": states, "eefs": eefs,
            "disabled_pairs": len(r.findall("disable_collisions"))}


def root_to_base(chain, base):
    """Transform URDF root -> group base link (joints in between taken at zero)."""
    T, moving, link = np.eye(4), [], base
    while link in chain.by_child:
        par, j = chain.by_child[link]
        T = j.origin @ T
        if j.active:
            moving.append(j.name)
        link = par
    return T, link, moving


# =============================================================================
#  Analyses
# =============================================================================
def rot_between(a, d):
    """Rotations R (N,3,3) with R @ a = d[i] (a: (3,), d: (N,3) unit vectors)."""
    v = np.cross(a[None], d)
    c = d @ a
    K = np.zeros((len(d), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0] = -v[:, 2], v[:, 1], v[:, 2]
    K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -v[:, 0], -v[:, 1], v[:, 0]
    R = np.eye(3)[None] + K + K @ K / (1 + c)[:, None, None].clip(1e-9)
    anti = c < -1 + 1e-9
    if np.any(anti):
        p = np.cross(a, [1.0, 0, 0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(a, [0, 1.0, 0])
        p /= np.linalg.norm(p)
        R[anti] = 2 * np.outer(p, p) - np.eye(3)
    return R


def axis_rot(d, ang):
    """Rotation about unit vectors d (N,3) by angles ang (N,)."""
    K = np.zeros((len(d), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0] = -d[:, 2], d[:, 1], d[:, 2]
    K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -d[:, 0], -d[:, 1], d[:, 0]
    s, c = np.sin(ang)[:, None, None], np.cos(ang)[:, None, None]
    return np.eye(3)[None] + s * K + (1 - c) * K @ K


def scaled_sv(chain, q, L):
    _, J = chain.fk(q, jacobian=True)
    J = J.copy()
    J[:, :3] /= L  # translation in units of the arm's reach, rotation in rad
    return np.linalg.svd(J, compute_uv=False)


def structural_rank(chain, rng, L, n=200):
    """Largest Jacobian rank over random configurations = the arm's effective DOF (<= 6)."""
    s = scaled_sv(chain, chain.random_q(n, rng), L)
    return int(np.max(np.sum(s > 1e-6 * s[:, :1], axis=1)))


def conditioning(chain, q, L, rank):
    """sigma_rank / sigma_max of the scaled Jacobian: 0 = loses a direction it normally has, 1 = isotropic."""
    if len(q) == 0:
        return np.zeros(0)
    s = scaled_sv(chain, q, L)
    return s[:, rank - 1] / np.maximum(s[:, 0], 1e-12)


def spin_analysis(chain, p_b, q0, d_b, approach, K, ikc, tol, floor_fn, rng):
    """For each point: which of K tool rotations about the approach axis have an exact (tol) IK solution."""
    M = len(p_b)
    if M == 0:
        return np.zeros((0, K), bool), np.zeros((0, K, chain.n))
    R0 = rot_between(approach, d_b)
    ang = np.tile(2 * math.pi * np.arange(K) / K, M)
    dd = np.repeat(d_b, K, 0)
    R_t = axis_rot(dd, ang) @ np.repeat(R0, K, 0)
    p_t = np.repeat(p_b, K, 0)
    N = M * K
    found, q_sol = np.zeros(N, bool), np.full((N, chain.n), np.nan)
    run = lambda idx, q, it: _ik_batch(chain, p_t, R_t, None, approach, "full", ikc, tol, floor_fn,
                                       idx, q, it, found, q_sol)
    it = int(ikc["iterations"])
    run(np.arange(N), np.repeat(q0, K, 0), it)
    for _ in range(K // 2 + 1):  # walk around the circle from solved neighbouring spins
        F = found.reshape(M, K)
        cand = []
        for sh in (1, -1):
            nb = np.roll(F, sh, 1) & ~F
            ii, kk = np.nonzero(nb)
            cand.append((ii * K + kk, ii * K + (kk - sh) % K))
        tgt = np.concatenate([c[0] for c in cand])
        if len(tgt) == 0:
            break
        src = np.concatenate([c[1] for c in cand])
        tgt, first = np.unique(tgt, return_index=True)
        before = found.sum()
        run(tgt, q_sol[src[first]].copy(), max(30, it // 2))
        if found.sum() == before:
            break
    for _ in range(int(ikc.get("spin_random_restarts", 2))):
        idx = np.nonzero(~found)[0]
        if len(idx):
            run(idx, chain.random_q(len(idx), rng), it)
    return found.reshape(M, K), q_sol.reshape(M, K, chain.n)


def spin_window_deg(F):
    """Largest contiguous run of solvable spins (circular), in degrees."""
    M, K = F.shape
    out = np.zeros(M)
    for i in range(M):
        f = F[i]
        if f.all():
            out[i] = 360.0
            continue
        if not f.any():
            continue
        g = np.roll(f, -int(np.argmin(f)))  # start at a gap
        best = run = 0
        for v in g:
            run = run + 1 if v else 0
            best = max(best, run)
        out[i] = best * 360.0 / K
    return out


def joint_axes(chain, Q):
    """World-of-base joint axes and anchor points for configurations Q -> (N,n,3), (N,n,3)."""
    axes, pts = [], []
    for q in Q:
        T, k, A, P = np.eye(4), 0, [], []
        for j in chain.joints:
            T = T @ j.origin
            if j.active:
                A.append(T[:3, :3] @ j.axis)
                P.append(T[:3, 3].copy())
                M = np.eye(4)
                if j.type == "prismatic":
                    M[:3, 3] = j.axis * q[k]
                else:
                    M[:3, :3] = rot_batch(j.axis, np.array([q[k]]))[0]
                T = T @ M
                k += 1
        axes.append(A)
        pts.append(P)
    return np.array(axes), np.array(pts)


def parallel_groups(axes, idx, tol=1e-3, frac=1.0):
    """Groups of joints (from idx) whose axes are parallel in (a fraction `frac` of) the configurations axes (N,n,3)."""
    par = lambda a, b: np.mean(np.linalg.norm(np.cross(axes[:, a], axes[:, b]), axis=1) < tol) >= frac
    groups, seen = [], set()
    for a in idx:
        if a in seen:
            continue
        g = [a] + [b for b in idx if b > a and b not in seen and par(a, b)]
        seen.update(g)
        if len(g) > 1:
            groups.append(g)
    return groups


def singular_cause(chain, q_sing):
    """Why are these configurations singular? Joints pinned at 0/180 deg and axes that line up there."""
    if len(q_sing) == 0:
        return None
    rev = [i for i, j in enumerate(chain.active) if j.type in ("revolute", "continuous")]
    s = np.abs(np.sin(q_sing))
    pinned = [(i, float(np.mean(s[:, i] < math.sin(math.radians(3))))) for i in rev]
    pinned = [(i, f) for i, f in pinned if f > 0.6]
    axes, _ = joint_axes(chain, q_sing)
    groups = parallel_groups(axes, rev, tol=0.1, frac=0.8)
    return {"pinned": pinned, "parallel_when_singular": groups}


def axis_structure(chain, rng, n_cfg=24):
    """Joint-axis relations that hold in every configuration (structural, not accidental)."""
    rev = [i for i, j in enumerate(chain.active) if j.type in ("revolute", "continuous")]
    Q = chain.random_q(n_cfg, rng)
    axes, pts = joint_axes(chain, Q)
    par = lambda a, b: np.all(np.linalg.norm(np.cross(axes[:, a], axes[:, b]), axis=1) < 1e-6)
    groups = parallel_groups(axes, rev, tol=1e-6)

    def line_dist(i, a, b):
        n = np.cross(axes[i, a], axes[i, b])
        if np.linalg.norm(n) < 1e-9:
            return np.linalg.norm(np.cross(pts[i, b] - pts[i, a], axes[i, a]))
        return abs(np.dot(pts[i, b] - pts[i, a], n / np.linalg.norm(n)))

    wrist = None
    if len(rev) >= 3:
        a, b, c = rev[-3:]
        d = max(max(line_dist(i, a, b), line_dist(i, b, c), line_dist(i, a, c)) for i in range(n_cfg))
        wrist = {"joints": [a, b, c], "max_axis_distance_m": float(d), "spherical": bool(d < 1e-4) and not par(a, b) and not par(b, c)}
    return {"parallel_groups": groups, "wrist": wrist, "n_revolute": len(rev), "n": chain.n}


# =============================================================================
#  Findings (the "guidance")
# =============================================================================
def jlabel(chain, i):
    return f"J{i + 1}"


def make_findings(chain, struct, metrics, tasks, pose, spin_k, angle_hint, prev, cause=None):
    F = []
    add = lambda sev, title, text: F.append({"severity": sev, "title": title, "text": text})
    names = lambda g: ", ".join(jlabel(chain, i) for i in g)
    big = [g for g in struct["parallel_groups"] if len(g) >= 4]
    for g in big:
        others = [i for i in range(chain.n) if i not in g]
        add("warn", f"{len(g)} parallel joint axes ({names(g)}): effectively {struct['effective_dof']}-DOF",
            f"{names(g)} always rotate about parallel axes. Three parallel axes already cover the arm's plane "
            f"(two positions + one angle); the extra one adds no new direction, so only {names(others)} act out of that "
            f"plane and the arm can never reach arbitrary orientations. That is fine if your tool poses only need the "
            f"remaining freedoms - check the tool-rotation freedom and task points below.")
    for g in struct["parallel_groups"]:
        if len(g) == 3:
            add("info", f"Planar 3R section ({names(g)})", "Three parallel axes: normal for an elbow-type arm.")
    w = struct.get("wrist")
    if w and not w["spherical"] and struct["n_revolute"] >= 6:
        add("info", "No spherical wrist",
            f"The last three axes ({names(w['joints'])}) do not meet in one point (up to {w['max_axis_distance_m'] * 1000:.0f} mm apart), "
            "so there is no closed-form IK. MoveIt has to use a numerical solver (LMA, pick_ik or TRAC-IK; KDL struggles).")

    if metrics["reachable_cells"] == 0:
        add("critical", "Pose not reachable anywhere in the region",
            "No grid cell could be reached with this tool pose. Check the approach_axis, the pose direction and the region.")
        return F
    frac = metrics["fraction_of_any_orientation"]
    add("good" if frac > 0.5 else "warn" if frac > 0.2 else "critical", f"{100 * frac:.0f}% of the reachable volume works with this pose",
        f"{metrics['volume_litres']:.2f} L of {metrics['any_orientation_volume_litres']:.2f} L (any orientation) in the evaluated region.")
    sing = metrics["near_singular_fraction"]
    if sing > 0.25:
        why = ""
        if cause:
            pin = ", ".join(f"{jlabel(chain, i)} at 0/180 deg in {100 * f:.0f}%" for i, f in cause["pinned"])
            lined = [g for g in cause["parallel_when_singular"] if len(g) >= 4 or any(i in g for i, _ in cause["pinned"])]
            if pin:
                why += f" In those cells {pin} of the cases."
            for g in lined:
                outp = [i for i in range(chain.n) if i not in g]
                why += (f" There {names(g)} have parallel axes ({len(g)} of them), so only {names(outp)} can move the tool "
                        f"out of the arm's plane: one direction of motion is lost.")
            if pin and pose.get("mode", "axis") == "axis":
                why += (" The pose forces this, so it cannot be avoided by IK settings - it is a property of the joint layout. "
                        "Typical fixes: a wrist that ends in a roll joint about the tool axis (e.g. roll-pitch-roll), or "
                        "turn one of the parallel joints into a roll joint. Try it with design_overrides before CAD.")
        add("critical" if sing > 0.6 else "warn", f"{100 * sing:.0f}% of the pose workspace is (near-)singular",
            "There the arm loses a direction of motion. MoveIt's IK converges slowly or not at all (raise the IK "
            "timeout), and Cartesian moves (approach/lift) may stall." + why)
    if pose.get("mode", "axis") == "axis" and metrics.get("spin_median_coverage") is not None:
        cov, win = metrics["spin_median_coverage"], metrics["spin_median_window_deg"]
        hit = metrics["spin_cells_with_any"]
        sev = "critical" if cov < 0.1 else "warn" if cov < 0.4 else "good"
        txt = (f"Of {spin_k} tool rotations about the approach axis, a typical point allows {100 * cov:.0f}% "
               f"(largest continuous window {win:.0f} deg; {100 * hit:.0f}% of sampled points allow at least one). ")
        if cov < 0.4:
            txt += ("MTC's GenerateGraspPose samples fixed angles, so most of them fail IK. Compute the grasp angle "
                    "instead of sampling (see grasp_yaw_auto in mtc_node), or change the design.")
            if angle_hint:
                txt += " " + angle_hint
        add(sev, f"Tool-rotation freedom: {100 * cov:.0f}% of angles", txt)
    if tasks:
        bad = [t for t in tasks if not t["reachable"]]
        for t in bad:
            add("critical", f"Task point '{t['name']}' not reachable", t["hint"])
        for t in tasks:
            if t["reachable"]:
                notes = []
                if t["margin_m"] is not None and t["margin_m"] < 0.02:
                    notes.append(f"only {t['margin_m'] * 1000:.0f} mm from the edge of the pose workspace")
                if t["conditioning"] < metrics["singular_threshold"]:
                    notes.append("near-singular there")
                if t.get("spin_coverage") is not None and t["spin_coverage"] < 0.1:
                    notes.append(f"only {100 * t['spin_coverage']:.0f}% of tool rotations work"
                                 + (f" (best yaw {t['best_spin_deg']:.0f} deg)" if t.get("best_spin_deg") is not None else ""))
                add("warn" if notes else "good", f"Task point '{t['name']}' reachable",
                    ("; ".join(notes) + ".") if notes else
                    f"Margin {t['margin_m'] * 1000:.0f} mm, {100 * (t.get('spin_coverage') or 1):.0f}% of tool rotations work.")
    if prev:
        p = prev["metrics"]
        dv = metrics["volume_litres"] - p["volume_litres"]
        add("good" if dv >= 0 else "warn", f"vs '{prev['label']}': volume {dv:+.2f} L",
            f"{p['volume_litres']:.2f} L -> {metrics['volume_litres']:.2f} L; effective DOF {p.get('effective_dof', '?')} -> "
            f"{metrics['effective_dof']}; near-singular "
            f"{100 * p['near_singular_fraction']:.0f}% -> {100 * sing:.0f}%"
            + (f"; tool-rotation freedom {100 * (p.get('spin_median_coverage') or 0):.0f}% -> {100 * (metrics.get('spin_median_coverage') or 0):.0f}%"
               if metrics.get("spin_median_coverage") is not None else "")
            + (f"; task points {p.get('task_points_ok', 0)}/{p.get('task_points_total', 0)} -> {metrics['task_points_ok']}/{metrics['task_points_total']}"
               if metrics["task_points_total"] else "") + ".")
        if prev.get("urdf_sha1") == metrics.get("urdf_sha1") and prev.get("overrides") == metrics.get("overrides"):
            add("warn", f"Same robot model as '{prev['label']}'",
                "The URDF is byte-identical to the previous run. If you changed the CAD, re-export the URDF, rebuild/install "
                "the description package and source the workspace again.")
    return F


# =============================================================================
#  Main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "arm_workspace.yaml"))
    ap.add_argument("--moveit-config", help="override moveit_config (package name)")
    ap.add_argument("--group", help="override group (SRDF planning group)")
    ap.add_argument("--pose", help="override pose")
    ap.add_argument("--label", help="override label (design iteration name)")
    ap.add_argument("--res", type=float, help="override region.resolution [m]")
    ap.add_argument("--override", action="append", default=[], metavar="JOINT.KEY=VALUE",
                    help="what-if design edit, e.g. arm_joint6.axis=[0,0,1] (repeatable; adds to design_overrides)")
    ap.add_argument("--open", action="store_true", help="open the report in a browser")
    ap.add_argument("--list", action="store_true", help="list groups, poses and saved labels, then exit")
    ap.add_argument("--history", action="store_true", help="print the design-history table, then exit")
    args = ap.parse_args()

    cdir = os.path.dirname(os.path.abspath(args.config))
    P = yaml.safe_load(open(args.config))
    pkg = args.moveit_config or P["moveit_config"]
    pose_name = args.pose or P["pose"]
    label = str(args.label or P.get("label") or datetime.datetime.now().strftime("%Y%m%d-%H%M"))
    reg, ikc, an = dict(P.get("region", {})), dict(P["ik"]), dict(P.get("analysis", {}))
    if args.res:
        reg["resolution"] = args.res
    res = float(reg.get("resolution", 0.015))
    out_root = os.path.normpath(os.path.join(cdir, P.get("output", {}).get("dir", "results/arm_workspace")))

    t_start = time.time()
    mc = load_moveit_config(pkg, P.get("robot_name", "auto"))
    S = parse_srdf(mc["srdf"])
    chains = {g: v["chain"] for g, v in S["groups"].items() if v["chain"]}
    group = args.group or P.get("group", "auto")
    if group in (None, "", "auto"):
        if len(chains) != 1:
            sys.exit(f"[error] set `group` - chain groups in {pkg}: {list(chains)}")
        group = next(iter(chains))
    hist_dir = os.path.join(out_root, f"{group}__{pose_name}")

    if args.list:
        print(f"[{pkg}] robot '{mc['robot_name']}', chain groups:")
        for g, (b, t) in chains.items():
            print(f"   {g:28s} {b} -> {t}   states: {[n for (gg, n) in S['states'] if gg == g]}")
        print("poses:", ", ".join(P["poses"]))
        for d in sorted(glob.glob(os.path.join(out_root, "*__*"))):
            print(f"saved: {os.path.basename(d)}: {[os.path.basename(f)[:-5] for f in sorted(glob.glob(d + '/*.json'))]}")
        return
    if args.history:
        print_history(load_history(hist_dir), None)
        return
    if group not in chains:
        sys.exit(f"[error] group '{group}' is not a chain group in {pkg}. Options: {list(chains)}")
    if pose_name not in P["poses"]:
        sys.exit(f"[error] unknown pose '{pose_name}'. Options: {list(P['poses'])}")
    pose = dict(P["poses"][pose_name])
    base_link, tip_auto = chains[group]
    tip = P.get("tip_link", "auto")
    tip = tip_auto if tip in (None, "", "auto") else tip
    overrides = dict(P.get("design_overrides") or {})
    for o in args.override:
        try:
            lhs, val = o.split("=", 1)
            jn, key = lhs.rsplit(".", 1)
        except ValueError:
            sys.exit(f"[error] --override expects JOINT.KEY=VALUE, got '{o}'")
        if key not in ("axis", "xyz", "rpy", "lower", "upper"):
            sys.exit(f"[error] --override key must be axis/xyz/rpy/lower/upper, got '{key}'")
        overrides.setdefault(jn, {})[key] = yaml.safe_load(val)

    chain = Chain(None, "", base_link, tip, text=mc["urdf"], overrides=overrides)
    unknown = set(overrides) - {j.name for j in chain.joints}
    if unknown:
        sys.exit(f"[error] design_overrides name joints not in the {base_link} -> {tip} chain: {sorted(unknown)}")
    lim_src = []
    for j in chain.active:
        L = mc["limits"].get(j.name, {})
        if L.get("has_position_limits") and "min_position" in L and "max_position" in L:
            if j.name not in overrides or not ({"lower", "upper"} & set(overrides[j.name])):
                j.lower, j.upper = float(L["min_position"]), float(L["max_position"])
                lim_src.append(j.name)
    chain.lo = np.array([j.lower for j in chain.active])
    chain.hi = np.array([j.upper for j in chain.active])
    T_wb, root, moving = root_to_base(chain, base_link)
    if moving:
        print(f"[warn]  joints between {root} and {base_link} taken at 0: {moving}")
    R_wb, t_wb = T_wb[:3, :3], T_wb[:3, 3]
    to_world = lambda p: p @ R_wb.T + t_wb
    to_base = lambda p: (np.asarray(p) - t_wb) @ R_wb
    approach = np.array(P.get("approach_axis", [0, 0, 1]), float)
    approach /= np.linalg.norm(approach)
    urdf_sha = hashlib.sha1(mc["urdf"].encode()).hexdigest()
    names = [j.name for j in chain.active]
    kin = mc["kinematics"].get(group, {})

    print(f"[arm]   {pkg} / {group}: {base_link} -> {tip}, frame '{root}', label '{label}'")
    print("        " + ", ".join(f"J{i + 1}={j.name}[{math.degrees(j.lower):.0f},{math.degrees(j.upper):.0f}]" for i, j in enumerate(chain.active)))
    print(f"        IK solver: {kin.get('kinematics_solver', '?')}, timeout {kin.get('kinematics_solver_timeout', '?')} s"
          + (f"; design_overrides: {list(overrides)}" if overrides else ""))
    print(f"[pose]  {pose_name}: {pose}")
    rng = np.random.default_rng(ikc.get("random_seed", 0))

    # --- reference (any orientation) -----------------------------------------------------
    nref = int(an.get("reference_samples", 300000))
    p_ref = np.concatenate([chain.fk(chain.random_q(min(100000, nref - i), rng))[:, :3, 3] for i in range(0, nref, 100000)])
    reach_L = float(np.max(np.linalg.norm(p_ref, axis=1))) or 1.0
    eff_dof = structural_rank(chain, rng, reach_L)
    if eff_dof < min(6, chain.n):
        print(f"[arm]   effective DOF {eff_dof} (Jacobian rank is never above {eff_dof})")

    # --- grid (base frame, snapped to base axes) ----------------------------------------
    if reg.get("bounds", "auto") == "auto":
        lo, hi = p_ref.min(0) - 2 * res, p_ref.max(0) + 2 * res
    else:  # world-frame box -> base-frame bounding box
        b = reg["bounds"]
        corners = np.array([[x, y, z] for x in b["x"] for y in b["y"] for z in b["z"]])
        cb = to_base(corners)
        lo, hi = cb.min(0), cb.max(0)
    lo = np.floor(lo / res) * res
    shape = np.ceil((hi - lo) / res).astype(int) + 1
    occ = np.zeros(shape, bool)
    vi = np.round((p_ref - lo) / res).astype(int)
    vi = vi[np.all((vi >= 0) & (vi < shape), 1)]
    occ[vi[:, 0], vi[:, 1], vi[:, 2]] = True
    ref_occ = occ.copy()
    for _ in range(2):
        d = occ.copy()
        for ax in range(3):
            d |= np.roll(occ, 1, ax) | np.roll(occ, -1, ax)
        occ = d
    z_min, z_max = reg.get("z_min"), reg.get("z_max")

    def in_region(pw):
        k = np.ones(len(pw), bool)
        if z_min is not None:
            k &= pw[:, 2] >= z_min - 1e-9
        if z_max is not None:
            k &= pw[:, 2] <= z_max + 1e-9
        if reg.get("bounds", "auto") != "auto":
            b = reg["bounds"]
            for a, key in enumerate("xyz"):
                k &= (pw[:, a] >= b[key][0] - 1e-9) & (pw[:, a] <= b[key][1] + 1e-9)
        return k

    cand_idx = np.argwhere(occ)
    cand = lo + cand_idx * res
    keep = in_region(to_world(cand))
    cand, cand_idx = cand[keep], cand_idx[keep]
    print(f"[grid]  {res * 1000:.0f} mm, {len(cand)} candidate cells (z {z_min} .. {z_max} m)")

    # --- targets ------------------------------------------------------------------------
    tol = math.radians(float(pose.get("tolerance_deg", 1.0)))
    mode = pose.get("mode", "axis")
    R_fb = R_wb.T if pose.get("frame", "world") == "world" else np.eye(3)

    def targets(pb):
        if mode == "full":
            return np.broadcast_to(R_fb @ rpy_to_R(*[math.radians(v) for v in pose["rpy_deg"]]), (len(pb), 3, 3)), None
        dsp = pose["direction"]
        if isinstance(dsp, str) and dsp == "radial_out":
            pitch = math.radians(float(pose.get("pitch_down_deg", 0)))
            rad = pb[:, :2] / (np.linalg.norm(pb[:, :2], axis=1, keepdims=True) + 1e-12)
            return None, np.column_stack([rad * math.cos(pitch), np.full(len(pb), -math.sin(pitch))])
        dv = np.array(dsp, float)
        return None, np.broadcast_to(R_fb @ (dv / np.linalg.norm(dv)), (len(pb), 3)).copy()

    if mode not in ("axis", "full"):
        sys.exit(f"[error] pose mode must be 'axis' or 'full', got {mode}")
    R_t, d_t = targets(cand)

    floor_fn = None
    fc = P.get("floor_check", {})
    if fc.get("enabled"):
        skip, zf = int(fc.get("ignore_first_n_frames", 2)), float(fc.get("z_world", 0.0))

        def floor_fn(q):
            _, fr = chain.fk(q, frames=True)
            return np.all(to_world(fr)[:, skip:, 2] >= zf - 1e-6, axis=1)

    # --- 1. reachable with the pose -----------------------------------------------------
    t0 = time.time()
    print(f"[ik]    pose workspace (tolerance {math.degrees(tol):.2f} deg / {ikc['position_tolerance'] * 1000:.1f} mm)")
    found, q_sol = solve_ik(chain, cand, R_t, d_t, approach, mode, ikc, tol, floor_fn, cand_idx, lo, res,
                            log=lambda s: print(s, flush=True))
    pts_b, q_ok = cand[found], q_sol[found]
    pts_w = to_world(pts_b)
    print(f"[ik]    {len(pts_b)} reachable cells ({time.time() - t0:.0f}s)")

    # --- 2. per-cell quality ---------------------------------------------------------------
    if len(q_ok):
        _, J = chain.fk(q_ok, jacobian=True)
        Jv = J[:, :3]
        manip = np.sqrt(np.clip(np.linalg.det(Jv @ np.transpose(Jv, (0, 2, 1))), 0, None))
    else:
        manip = np.zeros(0)
    cond = conditioning(chain, q_ok, reach_L, eff_dof)
    sing_thr = float(an.get("singular_threshold", 0.01))

    # --- 3. spin freedom (axis poses) ---------------------------------------------------
    K = int(an.get("spin_samples", 24))
    spin_tol = math.radians(float(an.get("spin_tolerance_deg", 0.5)))
    spin_cov = np.full(len(pts_b), np.nan)
    spin_win = np.full(len(pts_b), np.nan)
    sub = np.zeros(0, int)
    if mode == "axis" and len(pts_b):
        nsub = min(len(pts_b), int(an.get("spin_cells", 600)))
        sub = np.sort(rng.choice(len(pts_b), nsub, replace=False))
        t0 = time.time()
        _, d_sub = targets(pts_b[sub])
        Fs, _ = spin_analysis(chain, pts_b[sub], q_ok[sub], d_sub, approach, K, ikc, spin_tol, floor_fn, rng)
        spin_cov[sub] = Fs.mean(1)
        spin_win[sub] = spin_window_deg(Fs)
        print(f"[spin]  {nsub} cells x {K} tool rotations (tol {math.degrees(spin_tol):.2f} deg): median "
              f"{100 * np.median(Fs.mean(1)):.0f}% solvable ({time.time() - t0:.0f}s)")

    # --- 4. task points -----------------------------------------------------------------
    tasks = []
    reach_set = set(map(tuple, np.round(pts_b / res).astype(int)))
    unreach_b = cand[~found]
    for name, spec in (P.get("task_points") or {}).items():
        pw = np.array(spec["xyz"] if isinstance(spec, dict) else spec, float)
        pb = to_base(pw[None])
        Rt1, dt1 = targets(pb)
        S_n = int(an.get("task_point_seeds", 64))
        near = np.argsort(np.linalg.norm(pts_b - pb, axis=1))[:8] if len(pts_b) else np.zeros(0, int)
        seeds = np.vstack([q_ok[near], chain.random_q(S_n, rng)]) if len(near) else chain.random_q(S_n, rng)
        ns = len(seeds)
        pt_rep = np.repeat(pb, ns, 0)
        Rr = None if Rt1 is None else np.repeat(Rt1, ns, 0)
        dr = None if dt1 is None else np.repeat(dt1, ns, 0)
        fnd, qs = np.zeros(ns, bool), np.full((ns, chain.n), np.nan)
        _ik_batch(chain, pt_rep, Rr, dr, approach, mode, ikc, tol, floor_fn, np.arange(ns), seeds.copy(),
                  int(ikc["iterations"]) * 2, fnd, qs)
        t = {"name": name, "xyz": pw.tolist(), "reachable": bool(fnd.any()), "q": None, "conditioning": None,
             "spin_coverage": None, "spin_window_deg": None, "best_spin_deg": None, "margin_m": None, "hint": ""}
        if fnd.any():
            cs = conditioning(chain, qs[fnd], reach_L, eff_dof)
            q1 = qs[fnd][int(np.argmax(cs))]
            t.update(q=q1.tolist(), conditioning=float(cs.max()))
            if len(unreach_b):
                t["margin_m"] = float(np.min(np.linalg.norm(unreach_b - pb, axis=1)))
            if mode == "axis":
                F1, _ = spin_analysis(chain, pb, q1[None], dt1, approach, K, ikc, spin_tol, floor_fn, rng)
                t["spin_coverage"] = float(F1.mean())
                t["spin_window_deg"] = float(spin_window_deg(F1)[0])
                T1 = chain.fk(q1[None])[0]
                xw = R_wb @ T1[:3, 0]
                t["best_spin_deg"] = float(math.degrees(math.atan2(xw[1], xw[0])))  # tool x-axis heading (world)
        else:
            if len(pts_b):
                j = int(np.argmin(np.linalg.norm(pts_b - pb, axis=1)))
                nb = pts_b[j]
                dr_ = np.linalg.norm(nb[:2]) - np.linalg.norm(pb[0, :2])
                dz = (to_world(nb[None])[0, 2] - pw[2])
                parts = [f"{abs(dr_) * 1000:.0f} mm {'further from' if dr_ > 0 else 'closer to'} the base axis" if abs(dr_) > res / 2 else "",
                         f"{abs(dz) * 1000:.0f} mm {'higher' if dz > 0 else 'lower'}" if abs(dz) > res / 2 else ""]
                parts = [p for p in parts if p]
                t["hint"] = (f"Nearest reachable spot with this pose is {np.linalg.norm(nb - pb) * 1000:.0f} mm away"
                             + (f" ({', '.join(parts)})" if parts else "") + ". Move the point or change link lengths/joint ranges.")
            else:
                t["hint"] = "Nothing is reachable with this pose in the region."
        tasks.append(t)
        print(f"[task]  {name} {pw.tolist()}: " + ("reachable" if t["reachable"] else "NOT reachable")
              + (f", cond {t['conditioning']:.3f}" if t["conditioning"] is not None else "")
              + (f", {100 * t['spin_coverage']:.0f}% of rotations" if t["spin_coverage"] is not None else "")
              + (f", margin {t['margin_m'] * 1000:.0f} mm" if t["margin_m"] is not None else ""))

    # --- 5. structure, metrics, history, findings ---------------------------------------
    struct = axis_structure(chain, rng)
    struct["effective_dof"] = eff_dof
    ref_w = to_world(lo + np.argwhere(ref_occ) * res)
    ref_w = ref_w[in_region(ref_w)]
    vol, ref_vol = len(pts_w) * res ** 3 * 1000, len(ref_w) * res ** 3 * 1000
    sc = spin_cov[sub] if len(sub) else np.zeros(0)
    metrics = {
        "reachable_cells": int(len(pts_w)), "volume_litres": vol, "any_orientation_volume_litres": ref_vol,
        "fraction_of_any_orientation": vol / ref_vol if ref_vol else 0.0,
        "near_singular_fraction": float(np.mean(cond < sing_thr)) if len(cond) else 0.0,
        "median_conditioning": float(np.median(cond)) if len(cond) else 0.0, "singular_threshold": sing_thr,
        "effective_dof": eff_dof,
        "mean_manipulability": float(np.mean(manip)) if len(manip) else 0.0,
        "spin_median_coverage": float(np.median(sc)) if len(sc) else None,
        "spin_median_window_deg": float(np.median(spin_win[sub])) if len(sub) else None,
        "spin_cells_with_any": float(np.mean(sc > 0)) if len(sc) else None,
        "task_points_ok": sum(t["reachable"] for t in tasks), "task_points_total": len(tasks),
        "urdf_sha1": urdf_sha, "overrides": overrides,
    }
    if len(pts_w):
        r = np.linalg.norm(pts_b[:, :2], axis=1)
        metrics.update(radial_reach_m=[float(r.min()), float(r.max())],
                       z_range_m=[float(pts_w[:, 2].min()), float(pts_w[:, 2].max())])
    history = [h for h in load_history(hist_dir) if h["label"] != label]
    prev = history[-1] if history else None
    angle_hint = ""
    if mode == "axis" and metrics["spin_median_coverage"] is not None and metrics["spin_median_coverage"] < 0.4:
        angle_hint = ("The task-point entries give the tool heading that works (best_spin_deg).")
    sing_idx = np.nonzero(cond < sing_thr)[0]
    cause = singular_cause(chain, q_ok[rng.choice(sing_idx, min(300, len(sing_idx)), replace=False)]) if len(sing_idx) else None
    findings = make_findings(chain, struct, metrics, tasks, pose, K, angle_hint, prev, cause)

    summary = {"label": label, "time": datetime.datetime.now().isoformat(timespec="seconds"),
               "moveit_config": pkg, "robot_name": mc["robot_name"], "group": group, "base_link": base_link,
               "tip_link": tip, "frame": root, "pose": pose_name, "pose_cfg": pose, "approach_axis": approach.tolist(),
               "resolution_m": res, "region": reg, "ik_solver": kin, "urdf_sha1": urdf_sha, "overrides": overrides,
               "joint_names": names, "joint_limits_from_moveit": lim_src, "metrics": metrics, "task_points": tasks,
               "structure": {"parallel_groups": [[f"J{i + 1}" for i in g] for g in struct["parallel_groups"]],
                             "wrist": struct["wrist"],
                             "singular_cause": None if not cause else {
                                 "pinned": [[f"J{i + 1}", f] for i, f in cause["pinned"]],
                                 "parallel_when_singular": [[f"J{i + 1}" for i in g] for g in cause["parallel_when_singular"]]}},
               "findings": findings, "runtime_s": round(time.time() - t_start, 1)}

    os.makedirs(hist_dir, exist_ok=True)
    stem = os.path.join(hist_dir, label)
    if prev and os.path.exists(os.path.join(hist_dir, prev["label"] + ".npz")):
        g_, l_ = gained_lost(os.path.join(hist_dir, prev["label"] + ".npz"), pts_w, res)
        if g_ is not None:
            metrics["cells_gained_vs_prev"], metrics["cells_lost_vs_prev"] = len(g_), len(l_)
    for stale in (stem + "_moveit.npz",):  # a new geometric run invalidates an old MoveIt check
        if os.path.exists(stale):
            os.remove(stale)
    np.savez_compressed(stem + ".npz", points_world=pts_w, points_base=pts_b, q=q_ok, joint_names=names,
                        manipulability=manip, conditioning=cond, spin_coverage=spin_cov, spin_window_deg=spin_win,
                        reference_points_world=ref_w, T_world_base=T_wb, resolution=res, label=label,
                        summary=json.dumps(summary), urdf=mc["urdf"], chain=json.dumps(chain.to_json()))
    with open(stem + ".json", "w") as f:
        json.dump(summary, f, indent=1)
    with open(stem + ".csv", "w") as f:
        f.write("x,y,z," + ",".join(names) + ",manipulability,conditioning,spin_coverage\n")
        for i in range(len(pts_w)):
            f.write(",".join(f"{v:.5f}" for v in pts_w[i]) + "," + ",".join(f"{v:.5f}" for v in q_ok[i])
                    + f",{manip[i]:.6f},{cond[i]:.5f}," + ("" if np.isnan(spin_cov[i]) else f"{spin_cov[i]:.3f}") + "\n")
    history_all = history + [summary]
    render_saved(hist_dir, label)

    print()
    print_history(history_all, label)
    print()
    for f_ in findings:
        print(f"  [{f_['severity'].upper():8s}] {f_['title']}\n             {f_['text']}")
    print(f"\n[out]   {stem}.html  (+ .json .npz .csv)   total {time.time() - t_start:.0f}s")
    if args.open or P.get("output", {}).get("open_browser"):
        webbrowser.open("file://" + stem + ".html")


def gained_lost(prev_npz, pts_w, res):
    pd = np.load(prev_npz)
    if abs(float(pd["resolution"]) - res) > 1e-9:
        return None, None
    pk = set(map(tuple, np.round(pd["points_world"] / res).astype(int)))
    ck = set(map(tuple, np.round(pts_w / res).astype(int)))
    return (np.array(sorted(ck - pk), float).reshape(-1, 3) * res, np.array(sorted(pk - ck), float).reshape(-1, 3) * res)


def render_saved(hist_dir, label):
    """(Re)build <label>.html from the saved run (+ its MoveIt check, if any)."""
    stem = os.path.join(hist_dir, label)
    d = np.load(stem + ".npz")
    summary = json.load(open(stem + ".json"))
    history = load_history(hist_dir)
    older = [h for h in history if h["time"] < summary["time"] and h["label"] != label]
    prev = older[-1]["label"] if older else None
    res = float(d["resolution"])
    gained = lost = np.zeros((0, 3))
    if prev and os.path.exists(os.path.join(hist_dir, prev + ".npz")):
        g_, l_ = gained_lost(os.path.join(hist_dir, prev + ".npz"), d["points_world"], res)
        if g_ is not None:
            gained, lost = g_, l_
    status = contact = None
    q = d["q"]
    if os.path.exists(stem + "_moveit.npz"):
        m = np.load(stem + "_moveit.npz")
        status, contact = m["status"], [str(c) for c in m["contact"]]
        q = np.where(np.isnan(m["q_moveit"]), q, m["q_moveit"])
    chain_json = json.loads(str(d["chain"]))
    write_report(stem + ".html", summary, chain_json, d["T_world_base"], d["points_world"], q, d["manipulability"],
                 d["conditioning"], d["spin_coverage"], d["reference_points_world"], gained, lost,
                 [h for h in history if h["time"] <= summary["time"] or h["label"] == label], prev, status, contact)
    return stem + ".html"


def load_history(d):
    hs = []
    for f in glob.glob(os.path.join(d, "*.json")):
        try:
            hs.append(json.load(open(f)))
        except Exception:
            pass
    return sorted(hs, key=lambda h: h.get("time", ""))


def print_history(hs, current):
    if not hs:
        print("(no saved runs)")
        return
    cols = [("label", 18), ("date", 16), ("volume L", 9), ("% any-or.", 9), ("singular", 9), ("spin free", 9),
            ("task pts", 8), ("manip", 8), ("MoveIt ok", 9)]
    print("design history: " + f"{hs[-1]['group']} / pose '{hs[-1]['pose']}'")
    print("  " + " ".join(f"{c:>{w}s}" for c, w in cols))
    for h in hs:
        m = h["metrics"]
        sp = m.get("spin_median_coverage")
        row = [h["label"][:18], h["time"][:16].replace("T", " "), f"{m['volume_litres']:.2f}",
               f"{100 * m['fraction_of_any_orientation']:.0f}%", f"{100 * m['near_singular_fraction']:.0f}%",
               "-" if sp is None else f"{100 * sp:.0f}%", f"{m['task_points_ok']}/{m['task_points_total']}",
               f"{m['mean_manipulability']:.4f}",
               "-" if m.get("moveit_ok_fraction") is None else f"{100 * m['moveit_ok_fraction']:.0f}%"]
        mark = "*" if h["label"] == current else " "
        print(mark + " " + " ".join(f"{v:>{w}s}" for v, (_, w) in zip(row, cols)))


# =============================================================================
#  HTML report
# =============================================================================
def write_report(path, summary, chain_json, T_wb, pts, q, manip, cond, spin, ref, gained, lost, history, prev_label,
                 status=None, contact=None):
    nz = lambda a: [None if not np.isfinite(v) else round(float(v), 4) for v in a]
    data = {
        "summary": summary, "pts": np.round(pts, 4).tolist(), "q": np.round(q, 4).tolist(),
        "manip": nz(manip / (manip.max() if len(manip) and manip.max() > 0 else 1)), "cond": nz(cond), "spin": nz(spin),
        "ref": np.round(ref, 4).tolist(), "gained": np.round(gained, 4).tolist(), "lost": np.round(lost, 4).tolist(),
        "prev": prev_label, "chain": chain_json, "Twb": np.asarray(T_wb).round(6).tolist(),
        "history": [{"label": h["label"], "time": h["time"], "metrics": h["metrics"]} for h in history],
        "moveit": summary.get("moveit"), "status": None if status is None else [int(v) for v in status],
        "contact": contact,
    }
    vend = os.path.join(HERE, "vendor", "plotly.min.js")
    lib = ("<script>" + open(vend).read().replace("</script", "<\\/script") + "</script>") if os.path.exists(vend) else \
        '<script src="https://cdn.jsdelivr.net/npm/plotly.js-dist-min@2.35.2/plotly.min.js"></script>'
    html = REPORT.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":"))).replace("/*__PLOTLY__*/", lib, 1)
    with open(path, "w") as f:
        f.write(html)


REPORT = r"""<!doctype html>
<html><head><meta charset="utf-8"><title>Arm workspace report</title>
/*__PLOTLY__*/
<style>
 :root{--bg:#f5f6f8;--card:#fff;--ink:#1c2230;--mute:#667085;--line:#e3e6ec;--crit:#c0392b;--warn:#c27c0e;--good:#2e7d4f;--info:#3b5b8c}
 body{font-family:system-ui,-apple-system,Segoe UI,sans-serif;margin:0;background:var(--bg);color:var(--ink)}
 header{padding:14px 20px;background:#1c2230;color:#fff}
 header h1{font-size:18px;margin:0} header p{margin:4px 0 0;font-size:13px;opacity:.75}
 .wrap{display:grid;grid-template-columns:minmax(0,3fr) minmax(0,2fr);gap:12px;padding:12px 16px}
 .card{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px;margin-bottom:12px}
 .card h2{font-size:14px;margin:0 0 8px;color:var(--mute);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
 #p3d{height:68vh} #p2d{height:44vh}
 .ctl{display:flex;gap:12px;align-items:center;flex-wrap:wrap;font-size:13px;margin-bottom:6px}
 table{border-collapse:collapse;font-size:13px;width:100%} td,th{padding:4px 6px;border-bottom:1px solid var(--line);text-align:left}
 th{color:var(--mute);font-weight:600} td.num,th.num{text-align:right;font-variant-numeric:tabular-nums}
 .f{border-left:4px solid var(--info);padding:6px 10px;margin:0 0 8px;background:#fafbfc;border-radius:0 6px 6px 0}
 .f b{display:block;font-size:13px;margin-bottom:2px} .f span{font-size:12.5px;color:#3a4255;line-height:1.4}
 .f.critical{border-color:var(--crit)} .f.warn{border-color:var(--warn)} .f.good{border-color:var(--good)}
 .tag{font-size:11px;font-weight:700;text-transform:uppercase;margin-right:6px}
 .critical .tag{color:var(--crit)} .warn .tag{color:var(--warn)} .good .tag{color:var(--good)} .info .tag{color:var(--info)}
 .up{color:var(--good)} .down{color:var(--crit)} code{font-size:12px}
 @media(max-width:1000px){.wrap{grid-template-columns:1fr}}
</style></head><body>
<header><h1 id="title"></h1><p id="sub"></p></header>
<div class="wrap">
 <div>
  <div class="card"><div class="ctl">
    <label>colour <select id="metric">
      <option value="cond">conditioning (0 = singular)</option><option value="spin">tool-rotation freedom (sampled cells)</option>
      <option value="manip">manipulability</option><option value="z">height</option><option value="status">MoveIt check</option></select></label>
    <label><input type="checkbox" id="showRef"> any-orientation volume</label>
    <label id="cmpLab"><input type="checkbox" id="showCmp"> gained / lost vs <span id="prevName"></span></label>
    <label>size <input type="range" id="psize" min="1" max="8" value="3"></label></div>
   <div id="p3d"></div><div style="font-size:12px;color:var(--mute)">Click a point or task point to pose the arm there.</div></div>
  <div class="card"><h2>Slice</h2><div class="ctl"><label>height z = <b id="lvlVal"></b> m <input type="range" id="lvl"></label></div><div id="p2d"></div></div>
 </div>
 <div>
  <div class="card"><h2>Findings &amp; guidance</h2><div id="findings"></div></div>
  <div class="card"><h2>Task points</h2><table id="tasks"></table></div>
  <div class="card"><h2>Design history</h2><div style="overflow-x:auto"><table id="hist"></table></div></div>
  <div class="card"><h2>Selected configuration</h2><div id="joints" style="font-size:13px"></div></div>
  <div class="card"><h2>Run details</h2><table id="details"></table></div>
 </div>
</div>
<script>
const D=/*__DATA__*/null, S=D.summary, M=S.metrics;
const pct=v=>v==null?'-':(100*v).toFixed(0)+'%';
document.getElementById('title').textContent=`${S.group} - pose "${S.pose}" - design "${S.label}"`;
document.getElementById('sub').textContent=`${S.moveit_config}  |  ${S.base_link} -> ${S.tip_link}  |  ${JSON.stringify(S.pose_cfg)}  |  grid ${(S.resolution_m*1000).toFixed(0)} mm  |  frame ${S.frame}`;
document.getElementById('findings').innerHTML=S.findings.map(f=>`<div class="f ${f.severity}"><b><span class="tag">${f.severity}</span>${f.title}</b><span>${f.text}</span></div>`).join('');
// task points
const TP=S.task_points;
document.getElementById('tasks').innerHTML=TP.length?('<tr><th>point</th><th>reach</th><th class=num>margin</th><th class=num>cond.</th><th class=num>rotations</th><th class=num>tool x heading</th></tr>'+
 TP.map(t=>`<tr><td>${t.name}<br><code>${t.xyz.map(v=>v.toFixed(3)).join(', ')}</code></td><td>${t.reachable?'<span class=up>yes</span>':'<span class=down>no</span>'}</td>
 <td class=num>${t.margin_m==null?'-':(t.margin_m*1000).toFixed(0)+' mm'}</td><td class=num>${t.conditioning==null?'-':t.conditioning.toFixed(3)}</td>
 <td class=num>${pct(t.spin_coverage)}${t.spin_window_deg!=null?'<br><small>window '+t.spin_window_deg.toFixed(0)+'&deg;</small>':''}</td>
 <td class=num>${t.best_spin_deg==null?'-':t.best_spin_deg.toFixed(1)+'&deg;'}</td></tr>`).join('')):'<tr><td>No task_points in the config.</td></tr>';
// history
const H=D.history,cols=[['volume L',m=>m.volume_litres,v=>v.toFixed(2),1],['% of any-or.',m=>m.fraction_of_any_orientation,pct,1],
 ['near-singular',m=>m.near_singular_fraction,pct,-1],['rotation freedom',m=>m.spin_median_coverage,pct,1],
 ['task pts',m=>m.task_points_ok,(v,m)=>`${v}/${m.task_points_total}`,1],['manipulability',m=>m.mean_manipulability,v=>v.toFixed(4),1],
 ['MoveIt OK',m=>m.moveit_ok_fraction,pct,1]];
document.getElementById('hist').innerHTML='<tr><th>design</th>'+cols.map(c=>`<th class=num>${c[0]}</th>`).join('')+'</tr>'+H.map((h,i)=>{
 const p=i?H[i-1].metrics:null;return `<tr${h.label===S.label?' style="font-weight:700"':''}><td>${h.label}<br><small style="color:var(--mute)">${h.time.replace('T',' ').slice(0,16)}</small></td>`+
 cols.map(c=>{const v=c[1](h.metrics);if(v==null)return '<td class=num>-</td>';let d='';if(p&&c[1](p)!=null){const dv=v-c[1](p);
  if(Math.abs(dv)>1e-9)d=` <small class="${dv*c[3]>0?'up':'down'}">${dv>0?'&#9650;':'&#9660;'}</small>`}
  return `<td class=num>${c[2](v,h.metrics)}${d}</td>`}).join('')+'</tr>'}).join('');
// details
const det=[['reachable cells',M.reachable_cells],['volume',M.volume_litres.toFixed(2)+' L of '+M.any_orientation_volume_litres.toFixed(2)+' L'],
 ['median conditioning',M.median_conditioning.toFixed(3)+' (singular below '+M.singular_threshold+')'],
 ['radial reach',M.radial_reach_m?M.radial_reach_m.map(v=>v.toFixed(3)).join(' .. ')+' m':'-'],
 ['IK solver (kinematics.yaml)',(S.ik_solver.kinematics_solver||'?')+', '+(S.ik_solver.kinematics_solver_timeout||'?')+' s'],
 ['parallel axes',S.structure.parallel_groups.map(g=>g.join(' ')).join('; ')||'none'],
 ['design overrides',Object.keys(S.overrides||{}).length?'<code>'+JSON.stringify(S.overrides)+'</code>':'none'],['URDF sha1',`<code>${S.urdf_sha1.slice(0,12)}</code>`],
 ['runtime',S.runtime_s+' s']];
if(D.moveit){const m=D.moveit;det.unshift(['MoveIt check',`${m.moveit_ok} ok / ${m.solver_fail} IK-solver fail / ${m.collision} collision (of ${m.cells_checked})`]);}
document.getElementById('details').innerHTML=det.map(r=>`<tr><td style="color:var(--mute)">${r[0]}</td><td>${r[1]}</td></tr>`).join('');

// ---- kinematics for the skeleton
const mm=(A,B)=>A.map((r,i)=>B[0].map((_,j)=>r.reduce((s,_,k)=>s+A[i][k]*B[k][j],0)));
function jT(j,v){const T=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];if(j.type==='prismatic'){for(let i=0;i<3;i++)T[i][3]=j.axis[i]*v;return T}
 const [x,y,z]=j.axis,c=Math.cos(v),s=Math.sin(v),C=1-c;return [[c+x*x*C,x*y*C-z*s,x*z*C+y*s,0],[y*x*C+z*s,c+y*y*C,y*z*C-x*s,0],[z*x*C-y*s,z*y*C+x*s,c+z*z*C,0],[0,0,0,1]]}
function skel(q){let T=D.Twb,k=0;const P=[[T[0][3],T[1][3],T[2][3]]];for(const j of D.chain){T=mm(T,j.origin);if(j.type!=='fixed')T=mm(T,jT(j,q[k++]));P.push([T[0][3],T[1][3],T[2][3]])}return {P,T}}
function robot(q){const {P,T}=skel(q),a=0.04,t=P[P.length-1];
 return [{type:'scatter3d',mode:'lines+markers',x:P.map(p=>p[0]),y:P.map(p=>p[1]),z:P.map(p=>p[2]),line:{width:8,color:'#2b3a55'},marker:{size:4,color:'#2b3a55'},name:'arm',hoverinfo:'skip'},
  {type:'scatter3d',mode:'lines',x:[t[0],t[0]+a*T[0][2]],y:[t[1],t[1]+a*T[1][2]],z:[t[2],t[2]+a*T[2][2]],line:{width:8,color:'#e4572e'},name:'tool axis',hoverinfo:'skip'},
  {type:'scatter3d',mode:'lines',x:[t[0],t[0]+a*T[0][0]],y:[t[1],t[1]+a*T[1][0]],z:[t[2],t[2]+a*T[2][0]],line:{width:5,color:'#2a9d8f'},name:'tool x',hoverinfo:'skip'}]}
const names=S.joint_names;
function showQ(q,label){document.getElementById('joints').innerHTML=`<b>${label}</b><br>`+names.map((n,i)=>`J${i+1} <code>${n}</code>: ${(q[i]*180/Math.PI).toFixed(1)}&deg;`).join('<br>')}

// ---- 3D
const SC=['#2a9d8f','#f4a261','#e63946','#d5d9e0'],SN=['MoveIt OK','IK solver fail','collision','not checked'];
const metricSel=document.getElementById('metric');if(!D.status)metricSel.querySelector('[value=status]').remove();else metricSel.value='status';
if(!D.spin.some(v=>v!=null))metricSel.querySelector('[value=spin]').remove();
function sel(metric){const idx=[];D.pts.forEach((p,i)=>{if(metric!=='spin'||D.spin[i]!=null)idx.push(i)});
 const col=idx.map(i=>metric==='z'?D.pts[i][2]:metric==='status'?SC[D.status[i]]:D[metric][i]);return {idx,col}}
const ctitle={cond:'conditioning',spin:'fraction of<br>tool rotations',manip:'manipulability<br>(normalised)',z:'z [m]'};
function mainTrace(metric){const {idx,col}=sel(metric);const st=metric==='status';
 const cs=metric==='cond'?[[0,'#b2182b'],[0.15,'#ef8a62'],[0.4,'#fddbc7'],[1,'#2166ac']]:'Viridis';
 return {type:'scatter3d',mode:'markers',x:idx.map(i=>D.pts[i][0]),y:idx.map(i=>D.pts[i][1]),z:idx.map(i=>D.pts[i][2]),customdata:idx,name:'reachable with pose',
  marker:st?{size:+psize.value,color:col,opacity:.85}:{size:+psize.value,color:col,colorscale:cs,cmin:metric==='cond'?0:undefined,cmax:metric==='cond'?Math.max(...col.filter(v=>v!=null)):undefined,
   opacity:.85,colorbar:{title:{text:ctitle[metric]},len:.6}},
  hovertemplate:'x %{x:.3f} y %{y:.3f} z %{z:.3f}'+(st?'':'<br>%{marker.color:.3f}')+'<extra></extra>'}}
const psize=document.getElementById('psize');
const refT={type:'scatter3d',mode:'markers',x:D.ref.map(p=>p[0]),y:D.ref.map(p=>p[1]),z:D.ref.map(p=>p[2]),name:'any orientation',marker:{size:2,color:'#9aa3b2',opacity:.08},hoverinfo:'skip',visible:false};
const gT={type:'scatter3d',mode:'markers',x:D.gained.map(p=>p[0]),y:D.gained.map(p=>p[1]),z:D.gained.map(p=>p[2]),name:'gained vs '+D.prev,marker:{size:4,color:'#1a9850'},visible:false,hoverinfo:'skip'};
const lT={type:'scatter3d',mode:'markers',x:D.lost.map(p=>p[0]),y:D.lost.map(p=>p[1]),z:D.lost.map(p=>p[2]),name:'lost vs '+D.prev,marker:{size:4,color:'#d73027'},visible:false,hoverinfo:'skip'};
const tT={type:'scatter3d',mode:'markers+text',x:TP.map(t=>t.xyz[0]),y:TP.map(t=>t.xyz[1]),z:TP.map(t=>t.xyz[2]),text:TP.map(t=>t.name),textposition:'top center',
 name:'task points',marker:{size:7,symbol:'diamond',color:TP.map(t=>t.reachable?'#1a9850':'#d73027'),line:{color:'#000',width:1}},customdata:TP.map((t,i)=>i)};
const B=D.Twb;const floor={type:'mesh3d',x:[-1,1,1,-1].map(v=>v*.6+B[0][3]),y:[-1,-1,1,1].map(v=>v*.6+B[1][3]),z:[0,0,0,0],i:[0,0],j:[1,2],k:[2,3],color:'#cfd5df',opacity:.25,hoverinfo:'skip',name:'z=0'};
if(!D.prev||(!D.gained.length&&!D.lost.length))document.getElementById('cmpLab').style.display='none';else document.getElementById('prevName').textContent=`"${D.prev}" (+${D.gained.length} / -${D.lost.length} cells)`;
let q0=D.q.length?D.q[Math.floor(D.q.length/2)]:names.map(()=>0);
const tpq=TP.find(t=>t.q);if(tpq)q0=tpq.q;
Plotly.newPlot('p3d',[mainTrace(metricSel.value),refT,gT,lT,tT,floor,...robot(q0)],{margin:{l:0,r:0,t:0,b:0},legend:{x:0,y:1},
 scene:{aspectmode:'data',xaxis:{title:'x [m]'},yaxis:{title:'y [m]'},zaxis:{title:'z [m]'}}},{responsive:true});
showQ(q0,tpq?`Task point "${tpq.name}"`:'Example configuration');
function pose(q,label){Plotly.deleteTraces('p3d',[6,7,8]);Plotly.addTraces('p3d',robot(q));showQ(q,label)}
document.getElementById('p3d').on('plotly_click',ev=>{const p=ev.points[0];if(p.curveNumber===0){const i=p.customdata;
  let lab=`Cell (${D.pts[i].map(v=>v.toFixed(3)).join(', ')})`;if(D.status)lab+=' - '+SN[D.status[i]]+(D.contact&&D.contact[i]?': '+D.contact[i]:'');pose(D.q[i],lab)}
 else if(p.curveNumber===4){const t=TP[p.customdata];if(t.q)pose(t.q,`Task point "${t.name}"`)}});
metricSel.onchange=()=>{Plotly.deleteTraces('p3d',0);Plotly.addTraces('p3d',mainTrace(metricSel.value),0);draw2d()};
document.getElementById('showRef').onchange=e=>Plotly.restyle('p3d',{visible:e.target.checked},[1]);
document.getElementById('showCmp').onchange=e=>Plotly.restyle('p3d',{visible:e.target.checked},[2,3]);
psize.oninput=()=>Plotly.restyle('p3d',{'marker.size':+psize.value},[0]);

// ---- 2D slice
const r=S.resolution_m,key=v=>Math.round(v/r),zs=[...new Set(D.pts.map(p=>key(p[2])))].sort((a,b)=>a-b);
const lvl=document.getElementById('lvl');lvl.min=0;lvl.max=Math.max(0,zs.length-1);lvl.value=0;
function draw2d(){const L=zs[+lvl.value],m=metricSel.value;document.getElementById('lvlVal').textContent=((L||0)*r).toFixed(3);
 const {idx,col}=sel(m);const k=idx.map((i,n)=>[i,col[n]]).filter(a=>key(D.pts[a[0]][2])===L);const ms=Math.max(3,Math.min(14,380*r/0.6));
 const rs=D.ref.filter(p=>key(p[2])===L);const st=m==='status';
 const tr=[{type:'scatter',mode:'markers',x:rs.map(p=>p[0]),y:rs.map(p=>p[1]),name:'any orientation',marker:{symbol:'square',size:ms,color:'#e4e7ed'},hoverinfo:'skip'},
  {type:'scatter',mode:'markers',x:k.map(a=>D.pts[a[0]][0]),y:k.map(a=>D.pts[a[0]][1]),customdata:k.map(a=>a[0]),name:'reachable with pose',
   marker:st?{symbol:'square',size:ms,color:k.map(a=>a[1])}:{symbol:'square',size:ms,color:k.map(a=>a[1]),colorscale:m==='cond'?[[0,'#b2182b'],[0.15,'#ef8a62'],[0.4,'#fddbc7'],[1,'#2166ac']]:'Viridis'},
   hovertemplate:'x %{x:.3f} y %{y:.3f}<extra></extra>'},
  {type:'scatter',mode:'markers+text',x:TP.map(t=>t.xyz[0]),y:TP.map(t=>t.xyz[1]),text:TP.map(t=>t.name),textposition:'top center',name:'task points',
   marker:{size:10,symbol:'diamond',color:TP.map(t=>t.reachable?'#1a9850':'#d73027')}},
  {type:'scatter',mode:'markers',x:[B[0][3]],y:[B[1][3]],name:'base',marker:{symbol:'x',size:12,color:'#e4572e'}}];
 Plotly.react('p2d',tr,{margin:{l:50,r:10,t:10,b:40},legend:{orientation:'h',y:-0.15},xaxis:{title:'x [m]',scaleanchor:'y'},yaxis:{title:'y [m]'}},{responsive:true})}
lvl.oninput=draw2d;draw2d();
document.getElementById('p2d').on('plotly_click',ev=>{const p=ev.points.find(p=>p.curveNumber===1);if(p)pose(D.q[p.customdata],`Cell (${D.pts[p.customdata].map(v=>v.toFixed(3)).join(', ')})`)});
</script></body></html>
"""

if __name__ == "__main__":
    main()
