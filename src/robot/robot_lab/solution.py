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

_SQRT2 = math.sqrt(2.0)


def _polyline_length(pts) -> float:
    p = np.asarray(pts, float)
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))) if len(p) > 1 else 0.0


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
    cos2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)   # law of cosines
    if cos2 < -1.0 or cos2 > 1.0:                                  # outside the annulus |l1-l2| .. l1+l2
        return None
    q2 = math.acos(max(-1.0, min(1.0, cos2)))                      # in [0, pi]
    q2 = -q2 if elbow_up else q2                                   # elbow_up picks q2 <= 0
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
    if res <= 0:
        raise ValueError("res must be positive")
    n = int(math.floor(radius / res + 1e-12))
    di = np.arange(-n, n + 1)
    DI, DJ = np.meshgrid(di, di, indexing="ij")                    # offsets with centre distance di*res <= radius
    keep = (DI * res) ** 2 + (DJ * res) ** 2 <= radius * radius + 1e-12
    nx, ny = occ.shape
    for a, b in zip(DI[keep].tolist(), DJ[keep].tolist()):
        # out[i + a, j + b] |= occ[i, j], clipped at the border (no wrap-around)
        si0, si1 = max(0, -a), min(nx, nx - a)
        sj0, sj1 = max(0, -b), min(ny, ny - b)
        if si1 > si0 and sj1 > sj0:
            out[si0 + a:si1 + a, sj0 + b:sj1 + b] |= occ[si0:si1, sj0:sj1]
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
    ranges = np.asarray(ranges, float)
    angles = np.asarray(angles, float)
    hit = ranges < max_range
    xs = pose[0] + ranges[hit] * np.cos(pose[2] + angles[hit])     # beam end point in the world frame
    ys = pose[1] + ranges[hit] * np.sin(pose[2] + angles[hit])
    new = np.zeros(spec.shape, bool)
    ii = np.floor((xs - spec.x0) / spec.res).astype(int)
    jj = np.floor((ys - spec.y0) / spec.res).astype(int)
    ok = (ii >= 0) & (jj >= 0) & (ii < spec.nx) & (jj < spec.ny)
    new[ii[ok], jj[ok]] = True
    hits = new if occ is None else (np.asarray(occ, bool) | new)   # accumulated raw grid, input untouched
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
    start = (int(start[0]), int(start[1]))
    goal = (int(goal[0]), int(goal[1]))
    if not (0 <= start[0] < nx and 0 <= start[1] < ny and 0 <= goal[0] < nx and 0 <= goal[1] < ny):
        return None, 0
    if occ[start] or occ[goal]:
        return None, 0
    occ_l = occ.ravel().tolist()                     # fast Python list lookups
    n = nx * ny
    s_idx = start[0] * ny + start[1]
    g_idx = goal[0] * ny + goal[1]
    inf = math.inf
    g = [inf] * n
    parent = [-1] * n
    closed = bytearray(n)
    gi, gj = goal
    moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2))

    def heur(i: int, j: int) -> float:
        dx = i - gi if i > gi else gi - i
        dy = j - gj if j > gj else gj - j
        return (dx + (_SQRT2 - 1.0) * dy) if dx > dy else (dy + (_SQRT2 - 1.0) * dx)   # octile, admissible

    open_heap = [(heur(*start), 0.0, s_idx)]
    g[s_idx] = 0.0
    n_expanded = 0
    while open_heap:
        _, _, cur = heapq.heappop(open_heap)
        if closed[cur]:
            continue
        closed[cur] = 1
        n_expanded += 1
        if cur == g_idx:
            cells = []
            k = cur
            while k != -1:
                cells.append(divmod(k, ny))
                k = parent[k]
            cells.reverse()
            return cells, n_expanded
        ci, cj = divmod(cur, ny)
        gc = g[cur]
        for di, dj, cost in moves:
            ni, nj = ci + di, cj + dj
            if ni < 0 or nj < 0 or ni >= nx or nj >= ny:
                continue
            n_idx = ni * ny + nj
            if occ_l[n_idx] or closed[n_idx]:
                continue
            if di and dj and (occ_l[(ci + di) * ny + cj] or occ_l[ci * ny + cj + dj]):
                continue                             # no corner cutting through a blocked side cell
            ng = gc + cost
            if ng < g[n_idx] - 1e-12:
                g[n_idx] = ng
                parent[n_idx] = cur
                heapq.heappush(open_heap, (ng + heur(ni, nj), ng, n_idx))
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
    xmin, ymin, xmax, ymax = bounds
    start = np.asarray(start, float)
    goal = np.asarray(goal, float)
    nodes = [start.copy()]
    parent = [-1]
    cost = [0.0]                                     # cost-to-come of each node
    first_iter = None
    goal_node = None

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal.copy()
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        d = np.array([math.hypot(sample[0] - p[0], sample[1] - p[1]) for p in nodes])
        near = int(np.argmin(d))
        vec = sample - nodes[near]
        dist = float(np.linalg.norm(vec))
        if dist < 1e-12:
            continue
        new = sample.copy() if dist <= step else nodes[near] + vec * (step / dist)     # steer at most `step`
        if not is_free(nodes[near], new):
            continue
        dists = np.array([math.hypot(new[0] - p[0], new[1] - p[1]) for p in nodes])
        cand = np.flatnonzero(dists <= radius)
        best_i, best_c = -1, math.inf
        for i in cand:                               # choose parent: lowest cost-to-come through a free segment
            if not is_free(nodes[i], new):
                continue
            c = cost[i] + float(dists[i])
            if c < best_c - 1e-12:
                best_i, best_c = int(i), c
        if best_i < 0:
            continue
        nodes.append(new)
        parent.append(best_i)
        cost.append(best_c)
        me = len(nodes) - 1
        for i in cand:                               # rewire neighbours through the new node when cheaper
            if i == best_i:
                continue
            c = cost[me] + float(dists[i])
            if c < cost[i] - 1e-12 and is_free(nodes[me], nodes[i]):
                parent[i] = me
                cost[i] = c
        if goal_node is None and math.hypot(new[0] - goal[0], new[1] - goal[1]) <= goal_tol and is_free(new, goal):
            goal_node = len(nodes)                   # keep iterating after the goal is first reached
            first_iter = it
            nodes.append(goal.copy())
            parent.append(me)
            cost.append(cost[me] + float(np.linalg.norm(goal - new)))
    if goal_node is None:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": None}
    path = []
    k = goal_node
    while k != -1:
        path.append(nodes[k])
        k = parent[k]
    path = np.array(path[::-1])
    return path, {"n_nodes": len(nodes), "cost": _polyline_length(path), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, float).copy()
    for _ in range(n_iter):
        if len(p) < 3:
            break
        i = int(rng.integers(0, len(p) - 1))
        j = int(rng.integers(i + 1, len(p)))
        if j - i < 2:
            continue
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
    p = resample(np.asarray(path, float), spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc = b - a, c - b
    la = np.linalg.norm(ab, axis=1)                  # |ab|
    lb = np.linalg.norm(bc, axis=1)                  # |bc|
    lc = np.linalg.norm(a - c, axis=1)               # |ca|
    area2 = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]  # twice the signed area: positive = left turn
    k = np.zeros(len(a))
    good = (la > 1e-12) & (lb > 1e-12) & (lc > 1e-12)
    k[good] = 2.0 * area2[good] / (la[good] * lb[good] * lc[good])   # 4*area/(|ab||bc||ca|), signed
    return k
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
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    pos = np.array([x, y])
    idx = min(max(int(idx), 0), len(path) - 1)
    # 1. closest point within a window of at most 2*lookahead m of path ahead (idx never moves backward)
    seg = path[idx:]
    if len(seg) > 1:
        cum = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(seg, axis=0), axis=1))]
    else:
        cum = np.zeros(1)
    d = np.linalg.norm(seg - pos, axis=1)
    d_far = np.where(cum <= 2.0 * lookahead + 1e-9, d, np.inf)
    k = int(np.argmin(d_far))
    if math.isfinite(d_far[k]):
        idx = idx + k
    # 2. first path point at least lookahead m away, searching forward from idx
    dists = np.linalg.norm(path[idx:] - pos, axis=1)
    far = np.flatnonzero(dists >= lookahead)
    target = path[idx + int(far[0])] if len(far) else path[-1]
    # 3. bearing of the target in the robot frame
    dx, dy = float(target[0]) - x, float(target[1]) - y
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    L = math.hypot(dx, dy)
    if abs(alpha) > math.pi / 2:
        return 0.0, float(w_max * (1.0 if alpha > 0 else -1.0)), idx, target
    w = 2.0 * v_ref * math.sin(alpha) / max(L, 1e-9)
    v = v_ref
    if abs(w) > w_max:                               # clip w, keep the turning radius L / (2|sin alpha|)
        v = abs(w_max * L / (2.0 * math.sin(alpha))) if abs(math.sin(alpha)) > 1e-9 else 0.0
        v = min(v, v_ref)
        w = math.copysign(w_max, w)
    return float(v), float(w), idx, target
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
    ref = resample(np.asarray(path, float), 0.05)
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0])
    traj = [state.copy()]
    goal = np.asarray(ref[-1], float)
    elapsed = 0.0
    idx = 0
    while elapsed < max_time - 1e-9:
        dist_goal = float(np.linalg.norm(state[:2] - goal))
        if dist_goal <= goal_tol:
            break
        v_eff = max(0.1, v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v, w, idx, _ = pure_pursuit(state[:3], ref, idx, lookahead, v_eff)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        elapsed += DT
        if world.collides(state[:2]):
            return {"status": "collision", "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
    status = "goal" if float(np.linalg.norm(state[:2] - goal)) <= goal_tol else "timeout"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def _clear_disc(occ, spec: GridSpec, xy, radius: float) -> np.ndarray:
    """Clear a disc of ``radius`` metres around ``xy`` in a raw hit grid (returns a new array)."""
    out = np.asarray(occ, bool).copy()
    i, j = spec.to_cell(xy)
    n = int(math.ceil(radius / spec.res))
    for a in range(max(0, i - n), min(spec.nx, i + n + 1)):
        for b in range(max(0, j - n), min(spec.ny, j + n + 1)):
            if (a - i) ** 2 + (b - j) ** 2 <= (radius / spec.res) ** 2:
                out[a, b] = False
    return out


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
    rng = np.random.default_rng([int(seed) % 2 ** 63, 99])
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    occ_hits = np.zeros(spec.shape, bool)            # raw hit grid, unknown = free
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0])
    traj = [state.copy()]
    goal = np.asarray(world.goal, float)
    elapsed, idx, n_replans, map_hits = 0.0, 0, 0, 0
    next_replan, ref = 0.0, None
    status = "timeout"
    while elapsed < max_time - 1e-9:
        dist_goal = float(np.linalg.norm(state[:2] - goal))
        if dist_goal <= goal_tol:
            status = "goal"
            break
        if n_replans == 0 or elapsed >= next_replan:  # scan + replan every `replan_every` seconds
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            occ_hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=occ_hits)
            s_cell, g_cell = spec.to_cell(state[:2]), spec.to_cell(goal)
            if spec.inside(s_cell) and occ_inf[s_cell]:   # robot buried in its own inflated hits -> clear
                occ_hits = _clear_disc(occ_hits, spec, state[:2], inflate)
            if spec.inside(g_cell) and occ_inf[g_cell]:
                occ_hits = _clear_disc(occ_hits, spec, goal, inflate)
            occ_inf = inflate_grid(occ_hits, res, inflate)
            n_replans += 1
            next_replan = elapsed + replan_every
            map_hits = int(occ_hits.sum())
            cells, _ = astar(occ_inf, s_cell, g_cell)
            if cells is None:
                status = "no_path"
                break
            path = spec.to_xy(np.array(cells))
            path[0], path[-1] = state[:2].copy(), goal
            ref = resample(path, 0.05)
            idx = 0
        v_eff = max(0.1, v_ref * dist_goal / lookahead) if dist_goal < lookahead else v_ref
        v, w, idx, _ = pure_pursuit(state[:3], ref, idx, lookahead, v_eff)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        elapsed += DT
        if world.collides(state[:2]):
            status = "collision"
            break
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj),
            "n_replans": n_replans, "map_hits": int(map_hits)}
    # END BONUS
