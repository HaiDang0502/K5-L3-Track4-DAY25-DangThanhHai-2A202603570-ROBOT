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
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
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
    if r > l1 + l2 + 1e-9 or r < abs(l1 - l2) - 1e-9:
        return None                                        # outside the reachable ring
    # law of cosines; the clip only absorbs rounding on the edge of the ring
    c2 = min(1.0, max(-1.0, (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)))
    q2 = -math.acos(c2) if elbow_up else math.acos(c2)
    # bearing of the target minus the angle between link 1 and the target line
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    out = occ.copy()
    if radius <= 0:
        return out
    nx, ny = occ.shape
    rc = radius / res                                      # radius in cells
    n = int(math.floor(rc + 1e-9))
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if di * di + dj * dj > rc * rc + 1e-9 or abs(di) >= nx or abs(dj) >= ny:
                continue
            # OR the grid shifted by (di, dj) into the result; slices drop what falls outside
            out[max(0, di):nx + min(0, di), max(0, dj):ny + min(0, dj)] |= \
                occ[max(0, -di):nx + min(0, -di), max(0, -dj):ny + min(0, -dj)]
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, bool)   # always a new array
    ranges, angles = np.asarray(ranges, float), np.asarray(angles, float)
    hit = ranges < max_range                               # range == max_range means "no return"
    th = pose[2] + angles[hit]                             # beam direction in the world frame
    for xy in zip(pose[0] + ranges[hit] * np.cos(th), pose[1] + ranges[hit] * np.sin(th)):
        # floor of the quotient, not `//`: in floating point 1.5 // 0.1 == 14, one cell too low
        cell = (int(math.floor((xy[0] - spec.x0) / spec.res + 1e-9)), int(math.floor((xy[1] - spec.y0) / spec.res + 1e-9)))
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
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))

    def blocked(i, j):
        return not (0 <= i < nx and 0 <= j < ny) or occ[i, j]

    if blocked(*start) or blocked(*goal):
        return None, 0

    def h(i, j):                                           # octile distance: exact cost on an empty grid
        dx, dy = abs(i - goal[0]), abs(j - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    g, parent, closed = {start: 0.0}, {start: None}, set()
    heap = [(h(*start), start)]
    n_expanded = 0
    while heap:
        _, cur = heapq.heappop(heap)
        if cur in closed:
            continue                                       # stale entry: a cheaper copy was popped before
        closed.add(cur)
        n_expanded += 1
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1], n_expanded
        i, j = cur
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                nb = (i + di, j + dj)
                if nb == cur or nb in closed or blocked(*nb):
                    continue
                diagonal = di != 0 and dj != 0
                if diagonal and (blocked(i + di, j) or blocked(i, j + dj)):
                    continue                               # no corner cutting
                cost = g[cur] + (math.sqrt(2) if diagonal else 1.0)
                if cost < g.get(nb, math.inf) - 1e-12:
                    g[nb], parent[nb] = cost, cur
                    heapq.heappush(heap, (cost + h(*nb), nb))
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
    start, goal = np.asarray(start, float)[:2], np.asarray(goal, float)[:2]
    lo, hi = np.array(bounds[:2], float), np.array(bounds[2:], float)
    pts = np.empty((n_iter + 1, 2))                        # node positions, filled up to n
    cost = np.zeros(n_iter + 1)                            # cost-to-come
    pts[0], n = start, 1
    parent, children = [-1], [[]]
    ends, first_iter = [], None                            # nodes that can finish the path
    if np.linalg.norm(goal - start) <= goal_tol and is_free(start, goal):
        ends, first_iter = [0], 0

    for it in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform(lo, hi)
        d = np.linalg.norm(pts[:n] - sample, axis=1)
        near = int(np.argmin(d))
        if d[near] < 1e-9:
            continue                                       # already have a node exactly there
        new = pts[near] + (sample - pts[near]) * min(1.0, step / d[near])
        if not is_free(pts[near], new):
            continue

        # choose parent: cheapest cost-to-come through a free segment (cheapest first, so stop at the first)
        dn = np.linalg.norm(pts[:n] - new, axis=1)
        nbrs = np.flatnonzero(dn <= radius)
        through = cost[nbrs] + dn[nbrs]
        par, c_new = near, cost[near] + dn[near]
        for k in np.argsort(through, kind="stable"):
            if through[k] >= c_new:
                break
            if is_free(pts[nbrs[k]], new):
                par, c_new = int(nbrs[k]), through[k]
                break
        pts[n], cost[n] = new, c_new
        parent.append(par)
        children.append([])
        children[par].append(n)

        # rewire: neighbours that get cheaper through the new node; their whole subtree gets cheaper too
        for q in nbrs:
            q = int(q)
            c = c_new + dn[q]
            if c < cost[q] - 1e-12 and is_free(new, pts[q]):
                children[parent[q]].remove(q)
                parent[q] = n
                children[n].append(q)
                gain, stack = cost[q] - c, [q]
                while stack:
                    m = stack.pop()
                    cost[m] -= gain
                    stack.extend(children[m])

        if np.linalg.norm(goal - new) <= goal_tol and is_free(new, goal):
            ends.append(n)
            if first_iter is None:
                first_iter = it
        n += 1                                             # no early exit: later samples keep improving the path

    if not ends:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}
    k = min(ends, key=lambda m: cost[m] + np.linalg.norm(goal - pts[m]))
    path = []
    while k != -1:
        path.append(pts[k].copy())
        k = parent[k]
    path = path[::-1]
    if np.linalg.norm(path[-1] - goal) > 1e-9 or len(path) == 1:
        path.append(goal.copy())
    else:
        path[-1] = goal.copy()
    path = np.array(path)
    length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": n, "cost": length, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [np.array(p, float) for p in path]
    for _ in range(n_iter):
        if len(pts) < 3:
            break
        i, j = sorted(int(k) for k in rng.integers(0, len(pts), 2))
        if j - i >= 2 and is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]                    # triangle inequality: never longer
    return np.array(pts)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0)
    ab, bc, ac = p[1:-1] - p[:-2], p[2:] - p[1:-1], p[2:] - p[:-2]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]      # 2 * signed area, > 0 for a left turn
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.where(den > 1e-9, 2 * cross / np.maximum(den, 1e-9), 0.0)   # 0 for (near-)duplicate points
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
    path = np.asarray(path, float)
    xy = np.array([pose[0], pose[1]], float)
    idx = min(max(int(idx), 0), len(path) - 1)

    # 1. closest point, only among the next 2 * lookahead metres of path
    ahead = path[idx:]
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(ahead, axis=0), axis=1))]
    dist = np.linalg.norm(ahead - xy, axis=1)
    n_win = int(np.searchsorted(arc, 2 * lookahead + 1e-9, side="right"))
    k = int(np.argmin(dist[:n_win]))
    idx += k

    # 2. first point at least `lookahead` away (1e-9: rounding of the resampled points), else the last one
    far = np.flatnonzero(dist[k:] >= lookahead - 1e-9)
    target = path[idx + int(far[0])] if len(far) else path[-1]

    # 3. steering law
    dx, dy = target - xy
    L = max(math.hypot(dx, dy), 1e-6)
    alpha = float(wrap(math.atan2(dy, dx) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    v, w = float(v_ref), 2 * v_ref * math.sin(alpha) / L
    if abs(w) > w_max:
        v *= w_max / abs(w)                                # same radius v / w
        w = math.copysign(w_max, w)
    return v, w, idx, target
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
    pts = resample(np.asarray(path, float)[:, :2], 0.05)
    goal = pts[-1]
    x, y, yaw = world.start if start_pose is None else start_pose[:3]
    state = np.array([x, y, yaw, 0.0, 0.0], float)
    traj, idx, status = [state], 0, "timeout"
    if np.linalg.norm(state[:2] - goal) <= goal_tol:
        status = "goal"
    else:
        for _ in range(int(round(max_time / DT))):
            dist = float(np.linalg.norm(state[:2] - goal))
            v_now = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)
            v, w, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_now)
            state = unicycle_step(state, v, w)
            traj.append(state)
            if world.collides(state[:2]):
                status = "collision"
                break
            if np.linalg.norm(state[:2] - goal) <= goal_tol:
                status = "goal"
                break
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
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
    pad = 0.5                                              # keeps hits on the outer walls inside the grid
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0 - pad, y0 - pad, res, int(math.ceil((x1 - x0 + 2 * pad) / res)),
                    int(math.ceil((y1 - y0 + 2 * pad) / res)))
    ii, jj = np.meshgrid(np.arange(spec.nx), np.arange(spec.ny), indexing="ij")
    rng = np.random.default_rng(seed)
    goal = np.asarray(world.goal, float)
    goal_cell = spec.to_cell(goal)

    def make_plan(pose, hits, occ):
        """A* from the robot to the goal on the inflated grid; frees a blocked start/goal cell first."""
        occ, cell = occ.copy(), spec.to_cell(pose)
        for c in (cell, goal_cell):
            if occ[c]:
                disc = (ii - c[0]) ** 2 + (jj - c[1]) ** 2 <= (inflate / res) ** 2 + 1e-9
                occ[disc] = hits[disc]                     # drop the inflation there, keep measured hits
                occ[c] = False
        cells, _ = astar(occ, cell, goal_cell)
        if cells is None:
            return None
        p = spec.to_xy(np.array(cells))
        p[0], p[-1] = pose[:2], goal
        return resample(np.vstack([p, goal]) if len(p) == 1 else p, 0.05)

    state = np.array([*world.start, 0.0, 0.0], float)
    traj, status = [state], "timeout"
    hits, path, idx, n_replans, fails = None, None, 0, 0, 0
    every = max(1, int(round(replan_every / DT)))
    for step_no in range(int(round(max_time / DT))):
        dist = float(np.linalg.norm(state[:2] - goal))
        if dist <= goal_tol:
            status = "goal"
            break
        if step_no % every == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            path = make_plan(state[:3], hits, occ)
            if path is None:
                # range noise only ever adds hits, so old false hits can close a gap: keep this scan only
                hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate)
                path = make_plan(state[:3], hits, occ)
            idx, n_replans = 0, n_replans + 1
            fails = fails + 1 if path is None else 0
            if fails >= 5:
                status = "no_path"
                break
        if path is None:
            v, w = 0.0, 0.0                                # wait for the next scan
        else:
            v_now = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)
            v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_now)
        state = unicycle_step(state, v, w)
        traj.append(state)
        if world.collides(state[:2]):
            status = "collision"
            break
    if status == "timeout" and np.linalg.norm(state[:2] - goal) <= goal_tol:
        status = "goal"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj), "n_replans": n_replans,
            "map_hits": 0 if hits is None else int(hits.sum())}
    # END BONUS
