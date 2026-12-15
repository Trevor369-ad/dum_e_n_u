#!/usr/bin/env python3
"""
Orientation-constrained workspace visualiser for DUM-E / DUM-U.

For a chosen end-effector orientation (e.g. gripper pointing straight down),
this tool finds every position the TCP can reach *while holding that
orientation*, and writes an interactive HTML viewer plus CSV/NPZ data.

How it works
  1. Parse the URDF / xacro macro and extract the base_link -> tip_link chain.
  2. Randomly sample joint space to get the ordinary (any-orientation)
     reachable volume. This sets the grid bounds and serves as a reference.
  3. For every grid point inside that volume, solve batched numerical IK
     (damped least squares, several random restarts, joint limits enforced)
     for "TCP at this point with the requested orientation".
  4. Points with a converged solution form the constrained workspace.

Only numpy + PyYAML are required. The HTML viewer loads plotly.js from a CDN.

Usage
  python3 workspace_viz.py [--params workspace_params.yaml]
                           [--robot dum_e|dum_u] [--pose top_down] [--res 0.01]
                           [--open] [--list]
"""
import argparse
import json
import math
import os
import sys
import time
import webbrowser
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


# =============================================================================
#  Small math helpers
# =============================================================================
def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def make_T(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = xyz
    return T


def rot_batch(axis, ang):
    """Rodrigues rotation about a fixed unit axis by N angles -> (N,3,3)."""
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
    s, c = np.sin(ang)[:, None, None], np.cos(ang)[:, None, None]
    return np.eye(3)[None] + s * K[None] + (1 - c) * (K @ K)[None]


def log_SO3_batch(R):
    """Rotation matrices (N,3,3) -> rotation vectors (N,3) and angles (N,)."""
    tr = np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1.0, 1.0)
    th = np.arccos(tr)
    v = 0.5 * np.stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], 1)
    s = np.sin(th)
    out = np.zeros_like(v)
    reg = s > 1e-6
    out[reg] = v[reg] * (th[reg] / s[reg])[:, None]
    small = (~reg) & (th < 1.0)
    out[small] = v[small]
    near_pi = (~reg) & (th >= 1.0)
    if np.any(near_pi):
        Rp = R[near_pi]
        d = np.clip((np.diagonal(Rp, axis1=1, axis2=2) + 1) / 2, 0, None)
        ax = np.sqrt(d)
        k = np.argmax(ax, 1)
        for i in range(len(Rp)):  # fix signs relative to the largest component
            kk = k[i]
            for j in range(3):
                if j != kk and (Rp[i, kk, j] + Rp[i, j, kk]) < 0:
                    ax[i, j] = -ax[i, j]
        ax /= np.linalg.norm(ax, axis=1, keepdims=True) + 1e-12
        out[near_pi] = ax * th[near_pi][:, None]
    return out, th


def axis_error_batch(a, d):
    """Rotation vector turning unit vectors a -> d, and the angle between them."""
    c = np.clip(np.sum(a * d, 1), -1.0, 1.0)
    cr = np.cross(a, d)
    s = np.linalg.norm(cr, axis=1)
    ang = np.arctan2(s, c)
    out = np.zeros_like(a)
    ok = s > 1e-9
    out[ok] = cr[ok] / s[ok, None] * ang[ok, None]
    flip = (~ok) & (c < 0)  # anti-parallel: rotate about any perpendicular
    if np.any(flip):
        perp = np.cross(a[flip], np.array([1.0, 0, 0]))
        bad = np.linalg.norm(perp, axis=1) < 1e-6
        perp[bad] = np.cross(a[flip][bad], np.array([0, 1.0, 0]))
        perp /= np.linalg.norm(perp, axis=1, keepdims=True)
        out[flip] = perp * math.pi
    return out, ang


# =============================================================================
#  URDF chain
# =============================================================================
class Joint:
    def __init__(self, name, jtype, origin, axis, lower, upper):
        self.name, self.type, self.origin = name, jtype, origin
        self.axis = axis / (np.linalg.norm(axis) or 1.0)
        self.lower, self.upper = lower, upper

    @property
    def active(self):
        return self.type in ("revolute", "continuous", "prismatic")


class Chain:
    def __init__(self, urdf_path, prefix, base_link, tip_link, limits_override=None, text=None, overrides=None):
        """urdf_path: URDF/xacro-macro file, or None when `text` (a full URDF string) is given.
        overrides: {joint_name: {axis, xyz, rpy, lower, upper (rad)}} what-if design edits."""
        text = (text if text is not None else open(urdf_path).read()).replace("${prefix}", prefix)
        urdf_path = urdf_path or "<urdf text>"
        root = ET.fromstring(text)
        by_child = {}
        for j in root.iter("joint"):
            par, chi = j.find("parent"), j.find("child")
            if j.get("type") is None or par is None or chi is None:
                continue  # e.g. <transmission><joint .../>
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz", "1 0 0") if ax is not None else "1 0 0").split()])
            lim = j.find("limit")
            lo = float(lim.get("lower", -math.pi)) if lim is not None else -math.pi
            hi = float(lim.get("upper", math.pi)) if lim is not None else math.pi
            if j.get("type") == "continuous":
                lo, hi = -math.pi, math.pi
            ov = (overrides or {}).get(j.get("name"))
            if ov:
                xyz, rpy = ov.get("xyz", xyz), ov.get("rpy", rpy)
                axis = np.array(ov.get("axis", axis), float)
                lo, hi = float(ov.get("lower", lo)), float(ov.get("upper", hi))
            by_child[chi.get("link")] = (par.get("link"), Joint(j.get("name"), j.get("type"), make_T(xyz, rpy), axis, lo, hi))
        self.by_child = by_child

        base, tip = prefix + base_link, prefix + tip_link
        joints, link = [], tip
        while link != base:
            if link not in by_child:
                sys.exit(f"[error] no chain from '{base}' to '{tip}' in {urdf_path}")
            par, j = by_child[link]
            joints.append(j)
            link = par
        self.joints = joints[::-1]
        self.active = [j for j in self.joints if j.active]
        for name, (lo, hi) in (limits_override or {}).items():
            for j in self.active:
                if j.name in (name, prefix + name):
                    j.lower, j.upper = float(lo), float(hi)
        self.lo = np.array([j.lower for j in self.active])
        self.hi = np.array([j.upper for j in self.active])
        self.n = len(self.active)

    def fk(self, q, jacobian=False, frames=False):
        """q (N,n) -> T_tip (N,4,4) [, J (N,6,n)] [, frame origins (N,F,3)]."""
        N = q.shape[0]
        T = np.broadcast_to(np.eye(4), (N, 4, 4)).copy()
        axes, origins, types, pts = [], [], [], [T[:, :3, 3].copy()]
        k = 0
        for j in self.joints:
            T = T @ j.origin
            if j.active:
                a = T[:, :3, :3] @ j.axis
                axes.append(a)
                origins.append(T[:, :3, 3].copy())
                types.append(j.type)
                M = np.broadcast_to(np.eye(4), (N, 4, 4)).copy()
                if j.type == "prismatic":
                    M[:, :3, 3] = j.axis[None] * q[:, k:k + 1]
                else:
                    M[:, :3, :3] = rot_batch(j.axis, q[:, k])
                T = T @ M
                k += 1
            pts.append(T[:, :3, 3].copy())
        out = [T]
        if jacobian:
            J = np.zeros((N, 6, self.n))
            p = T[:, :3, 3]
            for i, (a, o, t) in enumerate(zip(axes, origins, types)):
                if t == "prismatic":
                    J[:, :3, i] = a
                else:
                    J[:, :3, i] = np.cross(a, p - o)
                    J[:, 3:, i] = a
            out.append(J)
        if frames:
            out.append(np.stack(pts, 1))
        return out if len(out) > 1 else out[0]

    def random_q(self, N, rng):
        return self.lo + rng.random((N, self.n)) * (self.hi - self.lo)

    def to_json(self):
        return [{"name": j.name, "type": j.type, "origin": j.origin.round(6).tolist(),
                 "axis": j.axis.tolist(), "lower": j.lower, "upper": j.upper} for j in self.joints]


# =============================================================================
#  Batched IK
# =============================================================================
def solve_ik(chain, p_t, R_t, d_t, approach, mode, cfg, ang_tol, floor_fn, grid_idx, lo, res, log=print):
    """Solve "TCP at p_t[i] with the target orientation" for every grid cell.

    Phase A  sample seeding : random joint configs whose orientation is already
                              close to the target warm-start the cell they land in.
    Phase B  propagation    : unsolved cells are warm-started from an adjacent
                              solved cell's solution (flood fill).
    Phase C  random restarts: on unsolved cells near the found region, then B again.
    """
    N = len(p_t)
    rng = np.random.default_rng(cfg["random_seed"])
    found = np.zeros(N, bool)
    q_sol = np.full((N, chain.n), np.nan)
    shape = grid_idx.max(0) + 3
    lut = np.full(shape, -1, np.int64)
    g = grid_idx + 1
    lut[g[:, 0], g[:, 1], g[:, 2]] = np.arange(N)
    offs = np.array([(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)])
    run = lambda idx, q0, iters: _ik_batch(chain, p_t, R_t, d_t, approach, mode, cfg, ang_tol, floor_fn,
                                           idx, q0, iters, found, q_sol)

    # --- A. seeding from oriented random samples --------------------------------
    t0 = time.time()
    n_s, cone = int(cfg.get("seed_samples", 2000000)), math.radians(float(cfg.get("seed_cone_deg", 25)))
    best_err, best_q = np.full(N, np.inf), np.full((N, chain.n), np.nan)
    for i in range(0, n_s, 200000):
        q = chain.random_q(min(200000, n_s - i), rng)
        T = chain.fk(q)
        c = np.round((T[:, :3, 3] - lo) / res).astype(int) + 1
        inb = np.all((c >= 0) & (c < shape), 1)
        cell = np.full(len(q), -1)
        cell[inb] = lut[c[inb, 0], c[inb, 1], c[inb, 2]]
        m = cell >= 0
        q, T, cell = q[m], T[m], cell[m]
        if mode == "full":
            _, ang = log_SO3_batch(R_t[cell] @ np.transpose(T[:, :3, :3], (0, 2, 1)))
        else:
            _, ang = axis_error_batch(T[:, :3, :3] @ approach, d_t[cell])
        m = ang < cone
        cell, ang, q = cell[m], ang[m], q[m]
        o = np.lexsort((ang, cell))  # best sample per cell
        cell, ang, q = cell[o], ang[o], q[o]
        u, first = np.unique(cell, return_index=True)
        better = ang[first] < best_err[u]
        best_err[u[better]], best_q[u[better]] = ang[first][better], q[first][better]
    idx = np.nonzero(np.isfinite(best_err))[0]
    run(idx, best_q[idx].copy(), cfg["iterations"])
    log(f"    sample seeding: {len(idx):>7d} cells seeded, reachable {found.sum():>7d}  ({time.time() - t0:.1f}s)")

    def propagate():
        t0, rounds, new = time.time(), 0, np.nonzero(found)[0]
        while len(new) and rounds < int(cfg.get("propagation_rounds", 400)):
            rounds += 1
            nb = (g[new][:, None, :] + offs[None]).reshape(-1, 3)
            src = np.repeat(new, len(offs))
            tgt = lut[nb[:, 0], nb[:, 1], nb[:, 2]]
            m = tgt >= 0
            tgt, src = tgt[m], src[m]
            m = ~found[tgt]
            tgt, src = tgt[m], src[m]
            if len(tgt) == 0:
                break
            tgt, first = np.unique(tgt, return_index=True)
            before = found.copy()
            run(tgt, q_sol[src[first]].copy(), max(30, cfg["iterations"] // 2))
            new = np.nonzero(found & ~before)[0]
        log(f"    propagation: {rounds} rounds, reachable {found.sum():>7d}  ({time.time() - t0:.1f}s)")

    propagate()

    # --- C. random restarts near the found region --------------------------------
    band = int(cfg.get("restart_band_cells", 3))
    for s in range(cfg["seeds"]):
        near = found.copy()
        for _ in range(band):  # dilate the found set on the lookup grid
            nb = (g[near][:, None, :] + offs[None]).reshape(-1, 3)
            t = lut[nb[:, 0], nb[:, 1], nb[:, 2]]
            near[t[t >= 0]] = True
        idx = np.nonzero(near & ~found)[0] if found.any() else np.nonzero(~found)[0]
        if len(idx) == 0:
            break
        t0, before = time.time(), found.sum()
        run(idx, chain.random_q(len(idx), rng), cfg["iterations"])
        log(f"    restart {s + 1}/{cfg['seeds']}: tried {len(idx):>7d}, reachable {found.sum():>7d}  ({time.time() - t0:.1f}s)")
        if found.sum() > before:
            propagate()
    return found, q_sol


def _ik_batch(chain, p_t, R_t, d_t, approach, mode, cfg, ang_tol, floor_fn, idx, q, iters, found, q_sol):
    pos_tol, lam, step = cfg["position_tolerance"], cfg["damping"], cfg["max_step_rad"]
    w = 0.2  # rotation-error weight (m per rad)
    live = np.ones(len(idx), bool)
    for it in range(iters + 1):
        li = np.nonzero(live)[0]
        if len(li) == 0:
            break
        gi = idx[li]
        T, J = chain.fk(q[li], jacobian=True)
        e_p = p_t[gi] - T[:, :3, 3]
        if mode == "full":
            e_r, ang = log_SO3_batch(R_t[gi] @ np.transpose(T[:, :3, :3], (0, 2, 1)))
        else:
            e_r, ang = axis_error_batch(T[:, :3, :3] @ approach, d_t[gi])
        ok = (np.linalg.norm(e_p, axis=1) < pos_tol) & (ang < ang_tol)
        if np.any(ok):
            good = ok.copy()
            if floor_fn is not None:
                good[ok] = floor_fn(q[li[ok]])
            q_sol[gi[good]] = q[li[good]]
            found[gi[good]] = True
            live[li[ok]] = False  # floor-violating solutions: retry with next seed
        if it == iters:
            break
        keep = ~ok
        li, e_p, e_r, J = li[keep], e_p[keep], e_r[keep], J[keep]
        if len(li) == 0:
            break
        e = np.concatenate([e_p, w * e_r], 1)
        Jw = J.copy()
        Jw[:, 3:] *= w
        A = Jw @ np.transpose(Jw, (0, 2, 1)) + (lam ** 2) * np.eye(6)[None]
        dq = np.einsum("nji,nj->ni", Jw, np.linalg.solve(A, e[..., None])[..., 0])
        nrm = np.abs(dq).max(1, keepdims=True)
        dq *= np.minimum(1.0, step / (nrm + 1e-12))
        q[li] = np.clip(q[li] + dq, chain.lo, chain.hi)


# =============================================================================
#  Main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", default=os.path.join(HERE, "workspace_params.yaml"))
    ap.add_argument("--robot", help="override `robot` from params")
    ap.add_argument("--pose", help="override `pose` from params")
    ap.add_argument("--res", type=float, help="override grid.resolution [m]")
    ap.add_argument("--tol", type=float, help="override the pose's tolerance_deg")
    ap.add_argument("--seeds", type=int, help="override ik.seeds")
    ap.add_argument("--open", action="store_true", help="open the HTML in a browser")
    ap.add_argument("--list", action="store_true", help="list robots and poses, then exit")
    args = ap.parse_args()

    pdir = os.path.dirname(os.path.abspath(args.params))
    P = yaml.safe_load(open(args.params))
    if args.list:
        print("robots:", ", ".join(P["robots"]))
        for k, v in P["poses"].items():
            print(f"pose {k:22s} {v}")
        return
    robot = args.robot or P["robot"]
    pose_name = args.pose or P["pose"]
    if robot not in P["robots"]:
        sys.exit(f"[error] unknown robot '{robot}'. Options: {list(P['robots'])}")
    if pose_name not in P["poses"]:
        sys.exit(f"[error] unknown pose '{pose_name}'. Options: {list(P['poses'])}")
    R_cfg, pose = P["robots"][robot], dict(P["poses"][pose_name])
    grid, ikc = dict(P["grid"]), dict(P["ik"])
    if args.res:
        grid["resolution"] = args.res
    if args.tol:
        pose["tolerance_deg"] = args.tol
    if args.seeds:
        ikc["seeds"] = args.seeds
    res = float(grid["resolution"])

    urdf = os.path.normpath(os.path.join(pdir, R_cfg["urdf"]))
    chain = Chain(urdf, R_cfg.get("prefix", ""), R_cfg["base_link"], R_cfg["tip_link"], R_cfg.get("joint_limits_override"))
    approach = np.array(R_cfg.get("approach_axis", [0, 0, 1]), float)
    approach /= np.linalg.norm(approach)
    bp = R_cfg.get("base_pose", {"xyz": [0, 0, 0], "rpy": [0, 0, 0]})
    T_wb = make_T(bp["xyz"], bp["rpy"])
    R_wb, t_wb = T_wb[:3, :3], T_wb[:3, 3]
    to_world = lambda p: p @ R_wb.T + t_wb

    print(f"[robot] {robot}  ({os.path.relpath(urdf, pdir)})")
    print(f"        chain {R_cfg['base_link']} -> {R_cfg['tip_link']}: " + ", ".join(
        f"{j.name}[{math.degrees(j.lower):.0f},{math.degrees(j.upper):.0f}]" for j in chain.active))
    print(f"[pose]  {pose_name}: {pose}")
    rng = np.random.default_rng(ikc.get("random_seed", 0))

    # --- 1. reference (any-orientation) workspace by random sampling -------------------
    nref = int(P.get("reference_workspace", {}).get("samples", 300000))
    t0 = time.time()
    p_ref = np.concatenate([chain.fk(chain.random_q(min(100000, nref - i), rng))[:, :3, 3]
                            for i in range(0, nref, 100000)])
    print(f"[ref]   sampled {nref} random configurations ({time.time() - t0:.1f}s)")

    # --- 2. candidate grid (robot base frame) ------------------------------------------
    if grid.get("bounds", "auto") == "auto":
        lo, hi = p_ref.min(0) - 2 * res, p_ref.max(0) + 2 * res
    else:
        b = grid["bounds"]
        lo, hi = np.array([b["x"][0], b["y"][0], b["z"][0]]), np.array([b["x"][1], b["y"][1], b["z"][1]])
    lo = np.floor(lo / res) * res  # snap so the base axes lie on grid lines
    shape = np.ceil((hi - lo) / res).astype(int) + 1
    occ = np.zeros(shape, bool)
    vi = np.round((p_ref - lo) / res).astype(int)
    vi = vi[np.all((vi >= 0) & (vi < shape), 1)]  # drop samples outside explicit bounds
    occ[vi[:, 0], vi[:, 1], vi[:, 2]] = True
    ref_occ = occ.copy()
    for _ in range(2):  # dilate so sparse sampling doesn't hide reachable cells
        d = occ.copy()
        for ax in range(3):
            d |= np.roll(occ, 1, ax) | np.roll(occ, -1, ax)
        occ = d
    cand_idx = np.argwhere(occ)
    cand = lo + cand_idx * res
    z_min, z_max = grid.get("z_min_world"), grid.get("z_max_world")

    def in_z(pw):
        k = np.ones(len(pw), bool)
        if z_min is not None:
            k &= pw[:, 2] >= z_min - 1e-9
        if z_max is not None:
            k &= pw[:, 2] <= z_max + 1e-9
        return k

    keep = in_z(to_world(cand))
    cand, cand_idx = cand[keep], cand_idx[keep]
    print(f"[grid]  resolution {res * 1000:.0f} mm, {len(cand)} candidate positions")

    # --- 3. target orientations (in base frame) ----------------------------------------
    tol = math.radians(float(pose.get("tolerance_deg", 2.0)))
    mode = pose.get("mode", "axis")
    frame = pose.get("frame", "world")
    R_fb = R_wb.T if frame == "world" else np.eye(3)  # world->base rotation if needed
    R_t = d_t = None
    if mode == "full":
        R_target = R_fb @ rpy_to_R(*[math.radians(v) for v in pose["rpy_deg"]])
        R_t = np.broadcast_to(R_target, (len(cand), 3, 3))
    elif mode == "axis":
        d = pose["direction"]
        if isinstance(d, str) and d == "radial_out":
            pitch = math.radians(float(pose.get("pitch_down_deg", 0)))
            rad = cand[:, :2] / (np.linalg.norm(cand[:, :2], axis=1, keepdims=True) + 1e-12)
            d_t = np.column_stack([rad * math.cos(pitch), np.full(len(cand), -math.sin(pitch))])
            if frame == "world":
                print("        note: radial_out is always evaluated about the robot base")
        else:
            dv = np.array(d, float)
            d_t = np.broadcast_to(R_fb @ (dv / np.linalg.norm(dv)), (len(cand), 3))
    else:
        sys.exit(f"[error] pose mode must be 'axis' or 'full', got {mode}")

    floor_fn = None
    fc = P.get("floor_check", {})
    if fc.get("enabled"):
        skip, zf = int(fc.get("ignore_first_n_frames", 2)), float(fc.get("z_world", 0.0))

        def floor_fn(q):
            _, fr = chain.fk(q, frames=True)
            zw = (fr @ R_wb.T + t_wb)[:, skip:, 2]
            return np.all(zw >= zf - 1e-6, axis=1)

    # --- 4. IK ---------------------------------------------------------------------------
    print(f"[ik]    solving ({ikc['iterations']} iters/attempt, tol {math.degrees(tol):.1f} deg / {ikc['position_tolerance'] * 1000:.1f} mm)")
    t0 = time.time()
    found, q_sol = solve_ik(chain, cand, R_t, d_t, approach, mode, ikc, tol, floor_fn, cand_idx, lo, res)
    print(f"[ik]    done in {time.time() - t0:.1f}s")

    pts_b, q_ok = cand[found], q_sol[found]
    pts_w = to_world(pts_b)
    if len(q_ok):
        _, J = chain.fk(q_ok, jacobian=True)
        Jv = J[:, :3]
        manip = np.sqrt(np.clip(np.linalg.det(Jv @ np.transpose(Jv, (0, 2, 1))), 0, None))
    else:
        manip = np.zeros(0)

    # reference voxels (world), restricted to the same height band for a fair comparison
    ref_pts_w = to_world(lo + np.argwhere(ref_occ) * res)
    ref_pts_w = ref_pts_w[in_z(ref_pts_w)]

    vol = len(pts_w) * res ** 3
    ref_vol = len(ref_pts_w) * res ** 3
    stats = {
        "robot": robot, "pose": pose_name, "pose_cfg": pose, "resolution_m": res,
        "reachable_points": int(len(pts_w)), "volume_m3": vol, "volume_litres": vol * 1000,
        "reference_volume_litres": ref_vol * 1000,
        "fraction_of_reference": (vol / ref_vol) if ref_vol else 0.0,
    }
    if len(pts_w):
        r = np.linalg.norm(pts_b[:, :2], axis=1)
        stats.update({
            "x_range_world": [float(pts_w[:, 0].min()), float(pts_w[:, 0].max())],
            "y_range_world": [float(pts_w[:, 1].min()), float(pts_w[:, 1].max())],
            "z_range_world": [float(pts_w[:, 2].min()), float(pts_w[:, 2].max())],
            "radial_reach_from_base_m": [float(r.min()), float(r.max())],
        })
    print("[stats] " + json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in stats.items() if k != "pose_cfg"}))

    # --- 5. output -------------------------------------------------------------------------
    out = P.get("output", {})
    odir = os.path.normpath(os.path.join(pdir, out.get("dir", "./results")))
    os.makedirs(odir, exist_ok=True)
    stem = os.path.join(odir, f"{robot}_{pose_name}_{int(round(res * 1000))}mm")
    names = [j.name for j in chain.active]
    if out.get("csv", True):
        hdr = "x,y,z," + ",".join(names) + ",manipulability"
        np.savetxt(stem + ".csv", np.column_stack([pts_w, q_ok, manip]), delimiter=",", header=hdr, comments="", fmt="%.5f")
        print(f"[out]   {stem}.csv")
    if out.get("npz", True):
        np.savez_compressed(stem + ".npz", points_world=pts_w, points_base=pts_b, q=q_ok, joint_names=names,
                            manipulability=manip, reference_points_world=ref_pts_w, T_world_base=T_wb, resolution=res,
                            robot=robot, pose=pose_name, pose_cfg=json.dumps(pose))
        print(f"[out]   {stem}.npz")
    if out.get("html", True):
        write_html(stem + ".html", chain, T_wb, pts_w, q_ok, manip, ref_pts_w, stats, names,
                   out.get("color_by", "manipulability"), res)
        print(f"[out]   {stem}.html")
        if args.open or out.get("open_browser"):
            webbrowser.open("file://" + stem + ".html")


# =============================================================================
#  HTML viewer
# =============================================================================
def write_html(path, chain, T_wb, pts, q, manip, ref, stats, names, color_by, res, status=None, contact=None):
    data = {
        "status": None if status is None else [int(v) for v in status],
        "contact": contact,
        "pts": np.round(pts, 4).tolist(), "q": np.round(q, 4).tolist(),
        "m": np.round(manip / (manip.max() if len(manip) and manip.max() > 0 else 1), 3).tolist(),
        "ref": np.round(ref, 4).tolist(), "chain": chain.to_json(), "Twb": T_wb.round(6).tolist(),
        "stats": stats, "names": names, "colorBy": color_by, "res": res,
    }
    vend = os.path.join(HERE, "vendor", "plotly.min.js")
    if os.path.exists(vend):  # inline -> the HTML works offline
        lib = "<script>" + open(vend).read().replace("</script", "<\\/script") + "</script>"
    else:
        lib = '<script src="https://cdn.jsdelivr.net/npm/plotly.js-dist-min@2.35.2/plotly.min.js"></script>'
    html = HTML_TEMPLATE.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":")))
    html = html.replace("/*__PLOTLY__*/", lib, 1)
    with open(path, "w") as f:
        f.write(html)


HTML_TEMPLATE = r"""<!doctype html>
<html><head><meta charset="utf-8"><title>Workspace viewer</title>
/*__PLOTLY__*/
<style>
 body{font-family:system-ui,sans-serif;margin:0;background:#f6f7f9;color:#1d2330}
 header{padding:12px 20px;background:#1d2330;color:#fff}
 header h1{font-size:18px;margin:0}
 header p{margin:4px 0 0;font-size:13px;opacity:.8}
 .wrap{display:grid;grid-template-columns:minmax(0,3fr) minmax(0,2fr);gap:12px;padding:12px}
 .card{background:#fff;border:1px solid #e1e4ea;border-radius:8px;padding:10px}
 #p3d{height:72vh} #p2d{height:52vh}
 .ctl{display:flex;gap:10px;align-items:center;flex-wrap:wrap;font-size:13px;margin-bottom:6px}
 table{border-collapse:collapse;font-size:13px;width:100%} td{padding:3px 6px;border-bottom:1px solid #eee}
 td:first-child{color:#667} code{font-size:12px}
 @media(max-width:900px){.wrap{grid-template-columns:1fr}}
</style></head><body>
<header><h1 id="title"></h1><p id="sub"></p></header>
<div class="wrap">
 <div class="card"><div class="ctl">
   <label><input type="checkbox" id="showRef"> show any-orientation workspace</label>
   <label>point size <input type="range" id="psize" min="1" max="8" value="3"></label>
   <span>Click a point to pose the robot there.</span></div>
   <div id="p3d"></div></div>
 <div>
  <div class="card"><div class="ctl">
    <label>view <select id="view"><option value="slice">XY slice at height</option><option value="proj">top projection (count of heights)</option><option value="side">XZ side slice at y</option></select></label>
    <label id="lvlLab">z = <b id="lvlVal"></b> m <input type="range" id="lvl"></label></div>
    <div id="p2d"></div></div>
  <div class="card" style="margin-top:12px"><table id="stats"></table><div id="joints" style="margin-top:8px;font-size:13px"></div></div>
 </div>
</div>
<script>
const D=/*__DATA__*/null;
const S=D.stats;
const SC=['#2a9d8f','#f4a261','#e63946'],SN=['MoveIt OK','IK solver fail (valid solution exists)','collision'];
const isS=!!D.status;
document.getElementById('title').textContent=`${S.robot.toUpperCase()} workspace - pose "${S.pose}"`;
document.getElementById('sub').textContent=JSON.stringify(S.pose_cfg)+`  |  grid ${(S.resolution_m*1000).toFixed(0)} mm  |  world frame`;
const st=[["reachable points",S.reachable_points],["volume",S.volume_litres.toFixed(2)+" L"],
 ["any-orientation volume",S.reference_volume_litres.toFixed(2)+" L"],["fraction",(100*S.fraction_of_reference).toFixed(1)+" %"]];
if(S.z_range_world){st.push(["x range",S.x_range_world.map(v=>v.toFixed(3)).join(" .. ")+" m"],["y range",S.y_range_world.map(v=>v.toFixed(3)).join(" .. ")+" m"],
 ["z range",S.z_range_world.map(v=>v.toFixed(3)).join(" .. ")+" m"],["radial reach from base",S.radial_reach_from_base_m.map(v=>v.toFixed(3)).join(" .. ")+" m"]);}
if(S.moveit){const M=S.moveit;st.splice(1,0,...[0,1,2].map(k=>[`<span style="display:inline-block;width:10px;height:10px;background:${SC[k]};margin-right:6px"></span>${SN[k]}`,M[['moveit_ok','solver_fail','collision'][k]]]));
 st[0][0]='MoveIt-reachable cells';st[4][0]='MoveIt-reachable volume';st[5]=['geometric workspace (checked)',M.cells_checked+' cells'];st[6][0]='fraction MoveIt / geometric';
 if(M.top_collision_pairs.length)st.push(['most common contacts',M.top_collision_pairs.map(p=>`${p[0]} (${p[1]})`).join('<br>')]);}
document.getElementById('stats').innerHTML=st.map(r=>`<tr><td>${r[0]}</td><td><b>${r[1]}</b></td></tr>`).join('');

// ---------- forward kinematics (for the robot skeleton) ----------
const mm=(A,B)=>A.map((r,i)=>B[0].map((_,j)=>r.reduce((s,_,k)=>s+A[i][k]*B[k][j],0)));
function jointT(j,v){const T=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
 if(j.type==='prismatic'){for(let i=0;i<3;i++)T[i][3]=j.axis[i]*v;return T}
 const [x,y,z]=j.axis,c=Math.cos(v),s=Math.sin(v),C=1-c;
 return [[c+x*x*C,x*y*C-z*s,x*z*C+y*s,0],[y*x*C+z*s,c+y*y*C,y*z*C-x*s,0],[z*x*C-y*s,z*y*C+x*s,c+z*z*C,0],[0,0,0,1]]}
function skel(q){let T=D.Twb,k=0;const P=[[T[0][3],T[1][3],T[2][3]]];
 for(const j of D.chain){T=mm(T,j.origin);if(j.type!=='fixed'){T=mm(T,jointT(j,q[k++]))}P.push([T[0][3],T[1][3],T[2][3]])}
 return {P,T}}
function robotTraces(q){const {P,T}=skel(q);const a=0.04;
 const tip=P[P.length-1],z=[T[0][2],T[1][2],T[2][2]];
 return [{type:'scatter3d',mode:'lines+markers',x:P.map(p=>p[0]),y:P.map(p=>p[1]),z:P.map(p=>p[2]),
   line:{width:8,color:'#2b3a55'},marker:{size:4,color:'#2b3a55'},name:'robot',hoverinfo:'skip'},
  {type:'scatter3d',mode:'lines',x:[tip[0],tip[0]+a*z[0]],y:[tip[1],tip[1]+a*z[1]],z:[tip[2],tip[2]+a*z[2]],
   line:{width:8,color:'#e4572e'},name:'tool z',hoverinfo:'skip'}]}

// ---------- 3D plot ----------
const X=D.pts.map(p=>p[0]),Y=D.pts.map(p=>p[1]),Z=D.pts.map(p=>p[2]);
const C=isS?D.status.map(s=>SC[s]):(D.colorBy==='z'?Z:D.m);
const cTitle=D.colorBy==='z'?'z [m]':'manipulability<br>(normalised)';
const nq=D.names.length;
let qShow=D.q.length?D.q[Math.floor(D.q.length/2)]:new Array(nq).fill(0);
const reach={type:'scatter3d',mode:'markers',x:X,y:Y,z:Z,name:'reachable with pose',
 marker:isS?{size:3,color:C,opacity:0.85}:{size:3,color:C,colorscale:'Viridis',opacity:0.85,colorbar:{title:{text:cTitle},len:0.6}},
 hovertemplate:'x %{x:.3f}<br>y %{y:.3f}<br>z %{z:.3f}<extra></extra>'};
const refT={type:'scatter3d',mode:'markers',x:D.ref.map(p=>p[0]),y:D.ref.map(p=>p[1]),z:D.ref.map(p=>p[2]),
 name:'any orientation',marker:{size:2,color:'#9aa3b2',opacity:0.08},hoverinfo:'skip',visible:false};
const base=D.Twb;
const floor={type:'mesh3d',x:[-1,1,1,-1].map(v=>v*0.7+base[0][3]),y:[-1,-1,1,1].map(v=>v*0.7+base[1][3]),z:[0,0,0,0],
 i:[0,0],j:[1,2],k:[2,3],color:'#cfd5df',opacity:0.25,hoverinfo:'skip',name:'floor z=0'};
const layout3={margin:{l:0,r:0,t:0,b:0},legend:{x:0,y:1},scene:{aspectmode:'data',
 xaxis:{title:'x [m]'},yaxis:{title:'y [m]'},zaxis:{title:'z [m]'}}};
Plotly.newPlot('p3d',[reach,refT,floor,...robotTraces(qShow)],layout3,{responsive:true});
function showJoints(q,p,i){let h='';if(isS&&i!==undefined){h=`<b style="color:${SC[D.status[i]]}">${SN[D.status[i]]}</b>`+(D.contact&&D.contact[i]?` &mdash; ${D.contact[i]}`:'')+'<br>'+(D.status[i]===0?'MoveIt solution:':'our (geometric) solution:')+'<br>'}
 document.getElementById('joints').innerHTML=h+(p?`<b>IK solution at (${p.map(v=>v.toFixed(3)).join(', ')})</b><br>`:'<b>Example configuration</b><br>')+
 D.names.map((n,i)=>`<code>${n}</code>: ${(q[i]*180/Math.PI).toFixed(1)}&deg;`).join('<br>')}
showJoints(qShow);
document.getElementById('p3d').on('plotly_click',ev=>{const pt=ev.points.find(p=>p.curveNumber===0);if(!pt)return;
 const i=pt.pointNumber;qShow=D.q[i];Plotly.deleteTraces('p3d',[3,4]);Plotly.addTraces('p3d',robotTraces(qShow));showJoints(qShow,D.pts[i],i)});
document.getElementById('showRef').onchange=e=>Plotly.restyle('p3d',{visible:e.target.checked},[1]);
document.getElementById('psize').oninput=e=>Plotly.restyle('p3d',{'marker.size':+e.target.value},[0]);

// ---------- 2D views ----------
const r=D.res,key=v=>Math.round(v/r);
const zs=[...new Set(Z.map(key))].sort((a,b)=>a-b), ys=[...new Set(Y.map(key))].sort((a,b)=>a-b);
const lvl=document.getElementById('lvl'),view=document.getElementById('view');
function draw2d(){
 const v=view.value;let tr=[],lay;
 const msize=Math.max(3,Math.min(14,380*r/0.6));
 if(v==='proj'){document.getElementById('lvlLab').style.display='none';
  const m=new Map();D.pts.forEach(p=>{const k=key(p[0])+','+key(p[1]);m.set(k,(m.get(k)||0)+1)});
  const xs=[],yy=[],cc=[];m.forEach((c,k)=>{const [a,b]=k.split(',');xs.push(a*r);yy.push(b*r);cc.push(c*r)});
  tr=[{type:'scatter',mode:'markers',x:xs,y:yy,marker:{symbol:'square',size:msize,color:cc,colorscale:'Viridis',colorbar:{title:{text:'reachable<br>height span [m]'}}},
   hovertemplate:'x %{x:.3f} y %{y:.3f}<br>%{marker.color:.3f} m of heights<extra></extra>'}];
  lay={xaxis:{title:'x [m]',scaleanchor:'y'},yaxis:{title:'y [m]'}};
 }else{document.getElementById('lvlLab').style.display='';
  const levels=v==='slice'?zs:ys; lvl.min=0;lvl.max=Math.max(0,levels.length-1);
  if(+lvl.value>lvl.max)lvl.value=Math.floor(lvl.max/2);
  const L=levels[+lvl.value]; document.getElementById('lvlLab').firstChild.textContent=(v==='slice'?'z':'y')+' = ';
  document.getElementById('lvlVal').textContent=((L||0)*r).toFixed(3);
  const ax=v==='slice'?2:1, h=v==='slice'?1:2;
  const sel=D.pts.map((p,i)=>i).filter(i=>key(D.pts[i][ax])===L);
  const rsel=D.ref.filter(p=>key(p[ax])===L);
  tr=[{type:'scatter',mode:'markers',x:rsel.map(p=>p[0]),y:rsel.map(p=>p[h]),name:'any orientation',marker:{symbol:'square',size:msize,color:'#e1e5ec'},hoverinfo:'skip'},
      {type:'scatter',mode:'markers',x:sel.map(i=>D.pts[i][0]),y:sel.map(i=>D.pts[i][h]),name:'reachable with pose',
       marker:isS?{symbol:'square',size:msize,color:sel.map(i=>C[i])}:{symbol:'square',size:msize,color:sel.map(i=>C[i]),colorscale:'Viridis',cmin:Math.min(...C),cmax:Math.max(...C)},
       customdata:sel,hovertemplate:'x %{x:.3f}, '+(h===1?'y':'z')+' %{y:.3f}<extra></extra>'},
      {type:'scatter',mode:'markers',x:[base[0][3]],y:[base[h][3]],name:'base',marker:{symbol:'x',size:12,color:'#e4572e'}}];
  lay={xaxis:{title:'x [m]',scaleanchor:'y'},yaxis:{title:(h===1?'y':'z')+' [m]'}};
 }
 Plotly.react('p2d',tr,Object.assign({margin:{l:50,r:10,t:30,b:40},legend:{orientation:'h',x:0,y:1.08}},lay),{responsive:true});
}
document.getElementById('p2d');
lvl.value=Math.floor(zs.length/2);lvl.oninput=draw2d;view.onchange=()=>{lvl.value=Math.floor((view.value==='slice'?zs:ys).length/2);draw2d()};
draw2d();
document.getElementById('p2d').on('plotly_click',ev=>{const pt=ev.points.find(p=>p.data.customdata);if(!pt)return;const i=pt.customdata;
 qShow=D.q[i];Plotly.deleteTraces('p3d',[3,4]);Plotly.addTraces('p3d',robotTraces(qShow));showJoints(qShow,D.pts[i],i)});
</script></body></html>
"""

if __name__ == "__main__":
    main()
