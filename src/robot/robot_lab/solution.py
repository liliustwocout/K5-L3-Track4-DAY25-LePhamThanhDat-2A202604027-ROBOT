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
    r = math.hypot(x, y)
    if r < abs(l1 - l2) - 1e-9 or r > l1 + l2 + 1e-9:
        return None
    if r < 1e-12:
        q2 = -math.pi if elbow_up else 0.0
        return np.array([0.0, q2], dtype=float)
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2 = -math.acos(cos_q2) if elbow_up else math.acos(cos_q2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    q1 = float(wrap(q1))
    if q2 < -math.pi or q2 >= math.pi:
        q2 = float(wrap(q2))
    return np.array([q1, float(q2)], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, dtype=bool)
    out = g.copy()
    if radius <= 0.0 or not g.any():
        return out
    r_cells = radius / res
    rmax = int(math.floor(r_cells + 1e-9))
    r2 = r_cells * r_cells + 1e-9
    nx, ny = g.shape
    for di in range(-rmax, rmax + 1):
        for dj in range(-rmax, rmax + 1):
            if (di == 0 and dj == 0) or (di * di + dj * dj > r2):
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
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    r = np.asarray(ranges, dtype=float)
    ang = np.asarray(angles, dtype=float)
    hit = r < max_range
    if np.any(hit):
        theta = float(pose[2]) + ang[hit]
        hx = float(pose[0]) + r[hit] * np.cos(theta)
        hy = float(pose[1]) + r[hit] * np.sin(theta)
        ii = np.floor((hx - spec.x0) / spec.res).astype(int)
        jj = np.floor((hy - spec.y0) / spec.res).astype(int)
        valid = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[valid], jj[valid]] = True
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
    grid = np.asarray(occ, dtype=bool)
    nx, ny = grid.shape
    sx, sy = int(start[0]), int(start[1])
    gx, gy = int(goal[0]), int(goal[1])
    if not (0 <= sx < nx and 0 <= sy < ny and 0 <= gx < nx and 0 <= gy < ny):
        return None, 0
    if grid[sx, sy] or grid[gx, gy]:
        return None, 0
    if (sx, sy) == (gx, gy):
        return [(sx, sy)], 1

    sqrt2 = math.sqrt(2.0)
    octile_c = sqrt2 - 1.0
    moves = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, sqrt2), (-1, 1, sqrt2), (1, -1, sqrt2), (1, 1, sqrt2),
    )

    def heuristic(i: int, j: int) -> float:
        dx = abs(i - gx)
        dy = abs(j - gy)
        return max(dx, dy) + octile_c * min(dx, dy)

    g_score = np.full((nx, ny), math.inf, dtype=float)
    closed = np.zeros((nx, ny), dtype=bool)
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    g_score[sx, sy] = 0.0
    pq = [(heuristic(sx, sy), 0.0, sx, sy)]
    n_expanded = 0

    while pq:
        _, g_cur, i, j = heapq.heappop(pq)
        if closed[i, j]:
            continue
        closed[i, j] = True
        n_expanded += 1
        if (i, j) == (gx, gy):
            path = [(gx, gy)]
            cur = (gx, gy)
            while cur != (sx, sy):
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded

        for di, dj, step_cost in moves:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or closed[ni, nj] or grid[ni, nj]:
                continue
            if di != 0 and dj != 0 and (grid[i, nj] or grid[ni, j]):
                continue
            ng = g_cur + step_cost
            if ng < g_score[ni, nj] - 1e-12:
                g_score[ni, nj] = ng
                parent[(ni, nj)] = (i, j)
                heapq.heappush(pq, (ng + heuristic(ni, nj), ng, ni, nj))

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
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)

    pts = np.empty((n_iter + 1, 2), dtype=float)
    parent = np.full(n_iter + 1, -1, dtype=int)
    cost = np.zeros(n_iter + 1, dtype=float)
    children: list[list[int]] = [[] for _ in range(n_iter + 1)]

    pts[0] = start_pt
    n = 1
    first_iter = None
    goal_cands: list[tuple[int, float]] = []

    d0 = float(math.hypot(goal_pt[0] - start_pt[0], goal_pt[1] - start_pt[1]))
    if d0 <= goal_tol and is_free(start_pt, goal_pt):
        goal_cands.append((0, d0))
        first_iter = 0

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diffs = pts[:n] - sample
        d2 = diffs[:, 0] * diffs[:, 0] + diffs[:, 1] * diffs[:, 1]
        near_idx = int(np.argmin(d2))
        near_pt = pts[near_idx]
        vx = float(sample[0] - near_pt[0])
        vy = float(sample[1] - near_pt[1])
        dist = math.hypot(vx, vy)
        if dist < 1e-9:
            continue
        scale = min(step, dist) / dist
        new_pt = np.array([near_pt[0] + vx * scale, near_pt[1] + vy * scale], dtype=float)
        if not is_free(near_pt, new_pt):
            continue

        ndists = np.hypot(pts[:n, 0] - new_pt[0], pts[:n, 1] - new_pt[1])
        nbrs = np.flatnonzero(ndists <= radius)

        best_parent = near_idx
        best_cost = float(cost[near_idx] + ndists[near_idx])
        for j_raw in nbrs:
            j = int(j_raw)
            if j == near_idx:
                continue
            cand_cost = float(cost[j] + ndists[j])
            if cand_cost < best_cost - 1e-12 and is_free(pts[j], new_pt):
                best_parent = j
                best_cost = cand_cost

        new_idx = n
        n += 1
        pts[new_idx] = new_pt
        parent[new_idx] = best_parent
        cost[new_idx] = best_cost
        children[best_parent].append(new_idx)

        for j_raw in nbrs:
            j = int(j_raw)
            if j == best_parent or j == 0:
                continue
            cand_cost = best_cost + float(ndists[j])
            if cand_cost < cost[j] - 1e-12 and is_free(new_pt, pts[j]):
                old_p = int(parent[j])
                if old_p >= 0:
                    children[old_p].remove(j)
                parent[j] = new_idx
                children[new_idx].append(j)
                delta = cand_cost - cost[j]
                stack = [j]
                while stack:
                    u = stack.pop()
                    cost[u] += delta
                    stack.extend(children[u])

        dg = float(math.hypot(goal_pt[0] - new_pt[0], goal_pt[1] - new_pt[1]))
        if dg <= goal_tol and is_free(new_pt, goal_pt):
            goal_cands.append((new_idx, dg))
            if first_iter is None:
                first_iter = it

    if not goal_cands:
        return None, {"n_nodes": int(n), "cost": math.inf, "first_iter": None}

    best_idx, best_dg = min(goal_cands, key=lambda item: float(cost[item[0]]) + item[1])
    chain = []
    cur = best_idx
    while cur != -1:
        chain.append(cur)
        cur = int(parent[cur])
    chain.reverse()

    path_pts = [pts[idx].copy() for idx in chain]
    if best_dg > 1e-9:
        path_pts.append(goal_pt.copy())
    else:
        path_pts[-1] = goal_pt.copy()
    path = np.asarray(path_pts, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": int(n), "cost": total_cost, "first_iter": int(first_iter)}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, dtype=float).copy()
    for _ in range(n_iter):
        if len(p) <= 2:
            break
        u = int(rng.integers(0, len(p) - 2))
        v = int(rng.integers(0, len(p) - 2))
        i, j = (u, v + 2) if u <= v else (v, u + 2)
        if is_free(p[i], p[j]):
            p = np.vstack([p[:i + 1], p[j:]])
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    pts = resample(path, spacing)
    if len(pts) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = pts[:-2], pts[1:-1], pts[2:]
    ab = b - a
    bc = c - b
    ac = c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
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
    p = np.asarray(path, dtype=float)
    n_pts = len(p)
    idx = max(0, min(int(idx), n_pts - 1))

    s_win = 0.0
    end_idx = idx
    max_win = 2.0 * float(lookahead)
    while end_idx + 1 < n_pts:
        seg = math.hypot(p[end_idx + 1, 0] - p[end_idx, 0], p[end_idx + 1, 1] - p[end_idx, 1])
        if s_win + seg > max_win + 1e-9:
            break
        s_win += seg
        end_idx += 1

    win_pts = p[idx:end_idx + 1]
    d2 = (win_pts[:, 0] - x) ** 2 + (win_pts[:, 1] - y) ** 2
    idx = idx + int(np.argmin(d2))

    target_idx = n_pts - 1
    for k in range(idx, n_pts):
        if math.hypot(p[k, 0] - x, p[k, 1] - y) >= lookahead:
            target_idx = k
            break
    target = p[target_idx].copy()

    L = math.hypot(target[0] - x, target[1] - y)
    if L < 1e-9:
        return 0.0, 0.0, int(idx), target

    alpha = float(wrap(math.atan2(target[1] - y, target[0] - x) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = math.copysign(float(w_max), alpha)
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            v *= float(w_max) / abs(w)
            w = math.copysign(float(w_max), w)
    return float(v), float(w), int(idx), target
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
    pts = resample(path, 0.05)
    goal = pts[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    status = "timeout"
    max_steps = int(round(max_time / DT))

    for _ in range(max_steps):
        dist_goal = math.hypot(state[0] - goal[0], state[1] - goal[1])
        if dist_goal <= goal_tol:
            status = "goal"
            break
        v_step = max(0.1, float(v_ref) * (dist_goal / lookahead)) if (dist_goal < lookahead and lookahead > 1e-9) else float(v_ref)
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_ref=v_step)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(state[0] - goal[0], state[1] - goal[1]) <= goal_tol:
            status = "goal"
            break

    return {"status": status, "time": float((len(traj) - 1) * DT), "traj": np.asarray(traj, dtype=float)}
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
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    rng = np.random.default_rng(int(seed))
    hits = np.zeros(spec.shape, dtype=bool)
    goal = np.asarray(world.goal, dtype=float)[:2]
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]

    replan_steps = max(1, int(round(replan_every / DT)))
    max_steps = int(round(max_time / DT))
    n_replans = 0
    pts = None
    idx = 0
    status = "timeout"

    def _clear_disc(grid: np.ndarray, xy, rad: float) -> None:
        ci, cj = spec.to_cell(xy)
        if not spec.inside((ci, cj)) or not grid[ci, cj]:
            return
        rc = int(math.ceil(rad / spec.res))
        i_lo, i_hi = max(0, ci - rc), min(spec.nx, ci + rc + 1)
        j_lo, j_hi = max(0, cj - rc), min(spec.ny, cj + rc + 1)
        ii, jj = np.meshgrid(np.arange(i_lo, i_hi), np.arange(j_lo, j_hi), indexing="ij")
        cx = spec.x0 + (ii + 0.5) * spec.res
        cy = spec.y0 + (jj + 0.5) * spec.res
        mask = (cx - float(xy[0])) ** 2 + (cy - float(xy[1])) ** 2 <= rad * rad + 1e-9
        sub = grid[i_lo:i_hi, j_lo:j_hi]
        sub[mask] = False
        grid[ci, cj] = False

    for step in range(max_steps):
        dist_goal = math.hypot(state[0] - goal[0], state[1] - goal[1])
        if dist_goal <= goal_tol:
            status = "goal"
            break

        if step % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            plan_occ = occ_inf.copy()
            _clear_disc(plan_occ, state[:2], inflate)
            _clear_disc(plan_occ, goal, inflate)
            cells, _ = astar(plan_occ, spec.to_cell(state[:2]), spec.to_cell(goal))
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            raw_path = spec.to_xy(np.array(cells))
            if len(raw_path) == 1:
                raw_path = np.vstack([state[:2], goal])
            else:
                raw_path[0] = state[:2]
                raw_path[-1] = goal
            pts = resample(raw_path, 0.05)
            idx = 0

        v_step = max(0.1, float(v_ref) * (dist_goal / lookahead)) if (dist_goal < lookahead and lookahead > 1e-9) else float(v_ref)
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_ref=v_step)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(state[0] - goal[0], state[1] - goal[1]) <= goal_tol:
            status = "goal"
            break

    return {
        "status": status,
        "time": float((len(traj) - 1) * DT),
        "traj": np.asarray(traj, dtype=float),
        "n_replans": int(n_replans),
        "map_hits": int(hits.sum()),
    }
    # END BONUS
