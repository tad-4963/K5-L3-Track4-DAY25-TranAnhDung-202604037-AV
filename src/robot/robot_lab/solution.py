"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    return np.array([
        l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
        l1 * math.sin(q1) + l2 * math.sin(q1 + q2),
    ], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = float(x) ** 2 + float(y) ** 2
    r = math.sqrt(r2)
    if r > l1 + l2 + 1e-12 or r < abs(l1 - l2) - 1e-12:
        return None
    cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2 = -math.acos(cos_q2) if elbow_up else math.acos(cos_q2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, dtype=bool)
    out = g.copy()
    if radius <= 0.0:
        return out
    r_cells = int(math.floor(radius / res + 1e-9))
    r2_lim = (radius / res) ** 2 + 1e-9
    nx, ny = g.shape
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if (di == 0 and dj == 0) or (di * di + dj * dj > r2_lim):
                continue
            src = g[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    for r, ang in zip(ranges, angles):
        if float(r) < max_range - 1e-9:
            ex = x + float(r) * math.cos(yaw + float(ang))
            ey = y + float(r) * math.sin(yaw + float(ang))
            cell = (int(math.floor((ex - spec.x0) / spec.res + 1e-12)),
                    int(math.floor((ey - spec.y0) / spec.res + 1e-12)))
            if spec.inside(cell):
                hits[cell] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    g = np.asarray(occ, dtype=bool)
    nx, ny = g.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if g[si, sj] or g[gi, gj]:
        return None, 0
    if (si, sj) == (gi, gj):
        return [(si, sj)], 1

    sqrt2 = math.sqrt(2.0)
    d_diag = sqrt2 - 1.0

    def _h(i, j):
        di, dj = abs(gi - i), abs(gj - j)
        return max(di, dj) + d_diag * min(di, dj)

    g_score = {(si, sj): 0.0}
    parent = {}
    pq = [(_h(si, sj), 0.0, si, sj)]
    n_expanded = 0
    while pq:
        _, cost, i, j = heapq.heappop(pq)
        if cost > g_score.get((i, j), math.inf):
            continue
        n_expanded += 1
        if (i, j) == (gi, gj):
            path = [(i, j)]
            while (i, j) in parent:
                i, j = parent[(i, j)]
                path.append((i, j))
            path.reverse()
            return path, n_expanded
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = i + di, j + dj
                if not (0 <= ni < nx and 0 <= nj < ny) or g[ni, nj]:
                    continue
                if di != 0 and dj != 0 and (g[i + di, j] or g[i, j + dj]):
                    continue
                ncost = cost + (sqrt2 if (di != 0 and dj != 0) else 1.0)
                if ncost < g_score.get((ni, nj), math.inf):
                    g_score[(ni, nj)] = ncost
                    parent[(ni, nj)] = (i, j)
                    heapq.heappush(pq, (ncost + _h(ni, nj), ncost, ni, nj))
    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)
    start_xy = np.asarray(start, dtype=float)[:2]
    goal_xy = np.asarray(goal, dtype=float)[:2]

    max_nodes = int(n_iter) + 2
    pts = np.empty((max_nodes, 2), dtype=float)
    pts[0] = start_xy
    parent = [-1]
    costs = [0.0]
    children = [[]]
    n = 1

    goal_nodes = []
    first_iter = None
    d0 = float(np.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]))
    if d0 <= goal_tol and is_free(start_xy, goal_xy):
        goal_nodes.append((0, d0))
        first_iter = 0

    for it in range(int(n_iter)):
        if rng.random() < goal_bias:
            sample = goal_xy
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diff_all = pts[:n] - sample
        d2 = diff_all[:, 0] ** 2 + diff_all[:, 1] ** 2
        ni = int(np.argmin(d2))
        nearest = pts[ni]
        vec = sample - nearest
        dist = float(math.hypot(vec[0], vec[1]))
        if dist < 1e-12:
            continue
        new_pt = sample.copy() if dist <= step else nearest + (step / dist) * vec
        if not is_free(nearest, new_pt):
            continue

        ndists = np.hypot(pts[:n, 0] - new_pt[0], pts[:n, 1] - new_pt[1])
        nbrs = np.flatnonzero(ndists <= radius)

        best_p = ni
        best_c = costs[ni] + float(math.hypot(new_pt[0] - nearest[0], new_pt[1] - nearest[1]))
        for k in nbrs:
            k = int(k)
            cand_c = costs[k] + float(ndists[k])
            if cand_c < best_c and is_free(pts[k], new_pt):
                best_c = cand_c
                best_p = k

        idx = n
        pts[idx] = new_pt
        parent.append(best_p)
        costs.append(best_c)
        children.append([])
        children[best_p].append(idx)
        n += 1

        for k in nbrs:
            k = int(k)
            if k == best_p:
                continue
            cand_c = best_c + float(ndists[k])
            if cand_c < costs[k] and is_free(new_pt, pts[k]):
                delta = costs[k] - cand_c
                old_p = parent[k]
                if old_p >= 0:
                    children[old_p].remove(k)
                parent[k] = idx
                children[idx].append(k)
                stack = [k]
                while stack:
                    u = stack.pop()
                    costs[u] -= delta
                    stack.extend(children[u])

        dg = float(math.hypot(goal_xy[0] - new_pt[0], goal_xy[1] - new_pt[1]))
        if dg <= goal_tol and is_free(new_pt, goal_xy):
            goal_nodes.append((idx, dg))
            if first_iter is None:
                first_iter = it

    if not goal_nodes:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}

    best_g, best_dg = min(goal_nodes, key=lambda pair: costs[pair[0]] + pair[1])
    path_pts = []
    cur = best_g
    while cur >= 0:
        path_pts.append(pts[cur].copy())
        cur = parent[cur]
    path_pts.reverse()
    if best_dg > 1e-12:
        path_pts.append(goal_xy.copy())
    path_arr = np.array(path_pts, dtype=float)
    total_cost = float(np.sum(np.hypot(*np.diff(path_arr, axis=0).T))) if len(path_arr) > 1 else 0.0
    return path_arr, {"n_nodes": n, "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [np.asarray(p, dtype=float)[:2].copy() for p in path]
    if len(pts) <= 2:
        return np.array(pts, dtype=float)
    for _ in range(int(n_iter)):
        m = len(pts)
        if m <= 2:
            break
        i = int(rng.integers(0, m - 2))
        j = int(rng.integers(i + 2, m))
        if is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]
    return np.array(pts, dtype=float)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(np.asarray(path, dtype=float), spacing)
    if len(p) < 3:
        return np.array([], dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0).astype(float)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    pts = np.asarray(path, dtype=float)
    n = len(pts)
    idx = max(0, min(int(idx), n - 1))

    acc = 0.0
    end_k = idx
    max_win = 2.0 * float(lookahead)
    while end_k < n - 1:
        acc += float(math.hypot(pts[end_k + 1, 0] - pts[end_k, 0], pts[end_k + 1, 1] - pts[end_k, 1]))
        end_k += 1
        if acc >= max_win:
            break

    win = pts[idx:end_k + 1]
    d2 = (win[:, 0] - x) ** 2 + (win[:, 1] - y) ** 2
    idx = idx + int(np.argmin(d2))

    target = pts[-1]
    la2 = float(lookahead) ** 2
    for j in range(idx, n):
        if (pts[j, 0] - x) ** 2 + (pts[j, 1] - y) ** 2 >= la2:
            target = pts[j]
            break

    dx, dy = float(target[0]) - x, float(target[1]) - y
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max if alpha >= 0.0 else -w_max)
    elif L < 1e-9:
        v, w = 0.0, 0.0
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            scale = w_max / abs(w)
            w = math.copysign(w_max, w)
            v *= scale
    return float(v), float(w), int(idx), target.copy()
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(np.asarray(path, dtype=float), 0.05)
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    goal_xy = p[-1]
    n_steps = int(round(max_time / DT))
    status = "timeout"

    if float(np.linalg.norm(state[:2] - goal_xy)) <= goal_tol:
        status = "goal"
    else:
        for _ in range(n_steps):
            dist_goal = float(np.linalg.norm(state[:2] - goal_xy))
            v_cmd_ref = max(0.1, float(v_ref) * dist_goal / float(lookahead)) if dist_goal < lookahead else float(v_ref)
            v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_ref=v_cmd_ref)
            state = unicycle_step(state, v_cmd, w_cmd, DT)
            traj.append(state.copy())
            if world.collides(state[:2]):
                status = "collision"
                break
            if float(np.linalg.norm(state[:2] - goal_xy)) <= goal_tol:
                status = "goal"
                break

    traj_arr = np.array(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
