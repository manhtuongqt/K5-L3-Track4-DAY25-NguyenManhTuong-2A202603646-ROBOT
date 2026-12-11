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
    q1, q2 = q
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
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if abs(c2) > 1.0 + 1e-12:
        return None
    q2 = math.acos(max(-1.0, min(1.0, c2)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array(wrap([q1, q2]))
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    source = np.asarray(occ)
    out = source.copy()
    if radius <= 0:
        return out
    nx, ny = source.shape
    r2 = (radius / res) ** 2 + 1e-9
    reach = int(math.floor(math.sqrt(r2)))
    for di in range(-min(reach, nx - 1), min(reach, nx - 1) + 1):
        for dj in range(-min(reach, ny - 1), min(reach, ny - 1) + 1):
            if di * di + dj * dj <= r2:
                i0, i1 = max(0, di), min(nx, nx + di)
                j0, j1 = max(0, dj), min(ny, ny + dj)
                out[i0:i1, j0:j1] |= source[i0 - di:i1 - di, j0 - dj:j1 - dj]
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, copy=True)
    ranges, angles = np.asarray(ranges), np.asarray(angles)
    keep = ranges < max_range
    headings = pose[2] + angles[keep]
    x = pose[0] + ranges[keep] * np.cos(headings)
    y = pose[1] + ranges[keep] * np.sin(headings)
    ii = np.floor((x - spec.x0) / spec.res).astype(int)
    jj = np.floor((y - spec.y0) / spec.res).astype(int)
    inside = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
    hits[ii[inside], jj[inside]] = True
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
    nx, ny = occ.shape
    si, sj = (int(v) for v in start)
    gi, gj = (int(v) for v in goal)
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if occ[si, sj] or occ[gi, gj]:
        return None, 0
    blocked = np.asarray(occ, bool).ravel().tolist()
    size = nx * ny
    costs = [math.inf] * size
    parents = [-1] * size
    closed = [False] * size
    source, dest = si * ny + sj, gi * ny + gj
    costs[source] = 0.0
    diagonal = math.sqrt(2.0)
    extra = diagonal - 1.0

    def heuristic(i, j):
        dx, dy = abs(i - gi), abs(j - gj)
        return max(dx, dy) + extra * min(dx, dy)

    h = heuristic(si, sj)
    queue = [(h, h, source)]
    moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, diagonal), (1, -1, diagonal), (-1, 1, diagonal), (-1, -1, diagonal))
    expanded = 0
    while queue:
        _, _, cell = heapq.heappop(queue)
        if closed[cell]:
            continue
        closed[cell] = True
        expanded += 1
        if cell == dest:
            path = []
            while cell != -1:
                path.append(divmod(cell, ny))
                cell = parents[cell]
            path.reverse()
            return path, expanded
        i, j = divmod(cell, ny)
        current = costs[cell]
        for di, dj, length in moves:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny):
                continue
            nb = ni * ny + nj
            if blocked[nb] or closed[nb]:
                continue
            if di and dj and (blocked[cell + di * ny] or blocked[cell + dj]):
                continue
            cost = current + length
            if cost < costs[nb]:
                costs[nb] = cost
                parents[nb] = cell
                h = heuristic(ni, nj)
                heapq.heappush(queue, (cost + h, h, nb))
    return None, expanded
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
    nodes = np.empty((n_iter + 1, 2), float)
    parents = np.full(n_iter + 1, -1, int)
    costs = np.full(n_iter + 1, math.inf)
    children = [[] for _ in range(n_iter + 1)]
    nodes[0], costs[0] = start, 0.0
    goal = np.asarray(goal, float)
    xmin, ymin, xmax, ymax = bounds
    n_nodes = 1
    candidates = []
    first_iter = None
    if np.linalg.norm(nodes[0] - goal) <= goal_tol and is_free(nodes[0], goal):
        candidates.append(0)
        first_iter = 0 if n_iter else None
    for iteration in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform([xmin, ymin], [xmax, ymax])
        delta = nodes[:n_nodes] - sample
        distances2 = np.einsum('ij,ij->i', delta, delta)
        nearest = int(np.argmin(distances2))
        distance = math.sqrt(float(distances2[nearest]))
        new = nodes[nearest] + (sample - nodes[nearest]) * (min(1.0, step / distance) if distance else 0.0)
        if not is_free(nodes[nearest], new):
            continue
        delta = nodes[:n_nodes] - new
        distances = np.sqrt(np.einsum('ij,ij->i', delta, delta))
        neighbours = np.flatnonzero(distances <= radius)
        parent = nearest
        cost = costs[nearest] + distances[nearest]
        # Test promising parents in cost order; the nearest edge is already free.
        totals = costs[neighbours] + distances[neighbours]
        for k in np.argsort(totals, kind='stable'):
            if totals[k] >= cost:
                break
            nb = int(neighbours[k])
            if nb == nearest or is_free(nodes[nb], new):
                parent, cost = nb, float(totals[k])
                break
        node = n_nodes
        nodes[node], parents[node], costs[node] = new, parent, cost
        children[parent].append(node)
        n_nodes += 1
        for neighbour in neighbours:
            nb = int(neighbour)
            new_cost = costs[node] + distances[nb]
            if new_cost < costs[nb] and is_free(new, nodes[nb]):
                children[parents[nb]].remove(nb)
                parents[nb] = node
                children[node].append(nb)
                change = new_cost - costs[nb]
                costs[nb] = new_cost
                pending = children[nb].copy()
                while pending:
                    descendant = pending.pop()
                    costs[descendant] += change
                    pending.extend(children[descendant])
        if np.linalg.norm(new - goal) <= goal_tol and is_free(new, goal):
            candidates.append(node)
            if first_iter is None:
                first_iter = iteration
    info = {'n_nodes': n_nodes, 'cost': math.inf, 'first_iter': first_iter}
    if not candidates:
        return None, info
    node = min(candidates, key=lambda k: costs[k] + float(np.linalg.norm(nodes[k] - goal)))
    chain = []
    while node != -1:
        chain.append(nodes[node].copy())
        node = int(parents[node])
    chain.reverse()
    if not np.array_equal(chain[-1], goal):
        chain.append(goal.copy())
    path = np.array(chain)
    info['cost'] = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.array(path, copy=True)
    for _ in range(n_iter):
        if len(p) <= 2:
            break
        i, j = (int(v) for v in rng.integers(0, len(p), size=2))
        while j == i:
            j = int(rng.integers(0, len(p)))
        i, j = sorted((i, j))
        if j - i > 1 and is_free(p[i], p[j]):
            p = np.concatenate((p[:i + 1], p[j:]))
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    q = resample(path, spacing)
    if len(q) < 3:
        return np.empty(0)
    ab, bc, ac = q[1:-1] - q[:-2], q[2:] - q[1:-1], q[2:] - q[:-2]
    denominator = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    return np.divide(2.0 * cross, denominator, out=np.zeros_like(cross), where=denominator >= 1e-12)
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
    p = np.asarray(path)
    xy = np.asarray(pose[:2])
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(p[idx:], axis=0), axis=1))]
    count = int(np.searchsorted(arc, 2.0 * lookahead, side='right'))
    offset = p[idx:idx + count] - xy
    idx += int(np.argmin(np.einsum('ij,ij->i', offset, offset)))
    delta = p[idx:] - xy
    distance2 = np.einsum('ij,ij->i', delta, delta)
    far = np.flatnonzero(distance2 >= lookahead * lookahead)
    target_idx = idx + int(far[0]) if len(far) else len(p) - 1
    target = np.array(p[target_idx], copy=True)
    dx, dy = target - xy
    alpha = float(wrap(math.atan2(dy, dx) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, float(math.copysign(w_max, alpha)), int(idx), target
    v = float(v_ref)
    length = math.hypot(dx, dy)
    w = 2.0 * v * math.sin(alpha) / length if length >= 1e-9 else 0.0
    if abs(w) > w_max:
        v *= w_max / abs(w)
        w = math.copysign(w_max, w)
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
    path = resample(path, 0.05)
    pose = world.start if start_pose is None else start_pose
    state = np.array([pose[0], pose[1], pose[2], 0.0, 0.0], float)
    traj = [state]
    idx = 0
    status = 'timeout'
    n_max = int(round(max_time / DT))
    d = float(np.linalg.norm(state[:2] - path[-1]))
    if d <= goal_tol:
        status = 'goal'
    else:
        for _ in range(n_max):
            v_cmd = v_ref if d >= lookahead else max(0.1, v_ref * d / lookahead)
            v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd)
            state = unicycle_step(state, v, w)
            traj.append(state)
            if world.collides(state[:2]):
                status = 'collision'
                break
            d = float(np.linalg.norm(state[:2] - path[-1]))
            if d <= goal_tol:
                status = 'goal'
                break
    return {'status': status, 'time': (len(traj) - 1) * DT, 'traj': np.array(traj)}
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
    rng = np.random.default_rng(seed)
    hits = np.zeros(spec.shape, bool)
    state = np.array([*world.start, 0.0, 0.0], float)
    goal = np.asarray(world.goal, float)
    traj = [state]
    path, idx = None, 0
    n_replans = 0
    next_replan = 0.0
    status = 'timeout'
    d = float(np.linalg.norm(state[:2] - goal))

    def cell(xy):
        return (int(np.floor((xy[0] - x0) / res)), int(np.floor((xy[1] - y0) / res)))

    for tick in range(int(round(max_time / DT))):
        if d <= goal_tol:
            status = 'goal'
            break
        if tick * DT + 1e-12 >= next_replan:
            next_replan += replan_every
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            occ_plan = occ.copy()
            start_cell, goal_cell = cell(state[:2]), cell(goal)
            reach = int(math.ceil(max(0.0, inflate) / res))
            for ci, cj in (start_cell, goal_cell):
                if spec.inside((ci, cj)) and occ_plan[ci, cj]:
                    i0, i1 = max(0, ci - reach), min(spec.nx, ci + reach + 1)
                    j0, j1 = max(0, cj - reach), min(spec.ny, cj + reach + 1)
                    di = np.arange(i0, i1)[:, None] - ci
                    dj = np.arange(j0, j1)[None, :] - cj
                    disc = di * di + dj * dj <= (inflate / res) ** 2 + 1e-9
                    occ_plan[i0:i1, j0:j1][disc] = False
            cells, _ = astar(occ_plan, start_cell, goal_cell)
            if cells is not None:
                path = spec.to_xy(cells)
                if len(path) == 1:
                    path = np.array([state[:2], goal])
                else:
                    path[0], path[-1] = state[:2], goal
                path = shortcut(path, lambda a, b: grid_segment_free(spec, occ_plan, a, b), rng)
                path = resample(path, 0.05)
                idx = 0
                n_replans += 1
            elif path is None:
                status = 'no_path'
                break
        v_cmd = v_ref if d >= lookahead else max(0.1, v_ref * d / lookahead)
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w)
        traj.append(state)
        if world.collides(state[:2]):
            status = 'collision'
            break
        d = float(np.linalg.norm(state[:2] - goal))
        if d <= goal_tol:
            status = 'goal'
            break
    return {'status': status, 'time': (len(traj) - 1) * DT, 'traj': np.array(traj),
            'n_replans': n_replans, 'map_hits': int(hits.sum())}
    # END BONUS
