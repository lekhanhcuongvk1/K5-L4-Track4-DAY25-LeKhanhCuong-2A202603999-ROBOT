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
    r = math.hypot(x, y)
    if r < abs(l1 - l2) - 1e-12 or r > l1 + l2 + 1e-12:
        return None
    c2 = np.clip((x*x + y*y - l1*l1 - l2*l2) / (2*l1*l2), -1.0, 1.0)
    q2 = (-1 if elbow_up else 1) * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return wrap(np.array([q1, q2]))
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    source = np.asarray(occ, dtype=bool)
    out = source.copy()
    if radius <= 0:
        return out
    n = int(math.ceil(radius / res))
    nx, ny = source.shape
    for di in range(-min(n, nx - 1), min(n, nx - 1) + 1):
        for dj in range(-min(n, ny - 1), min(n, ny - 1) + 1):
            if (di*di + dj*dj) * res*res <= radius*radius + 1e-12:
                si = slice(max(0, -di), min(nx, nx - di))
                sj = slice(max(0, -dj), min(ny, ny - dj))
                ti = slice(max(0, di), min(nx, nx + di))
                tj = slice(max(0, dj), min(ny, ny + dj))
                out[ti, tj] |= source[si, sj]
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
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    for distance, angle in zip(ranges, angles):
        if not math.isfinite(distance) or distance < 0 or distance >= max_range:
            continue
        heading = pose[2] + angle
        x = pose[0] + distance * math.cos(heading)
        y = pose[1] + distance * math.sin(heading)
        # Stabilize exact cell boundaries against floating-point roundoff.
        cell = (math.floor((x - spec.x0) / spec.res + 1e-12),
                math.floor((y - spec.y0) / spec.res + 1e-12))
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
    occ = np.asarray(occ, dtype=bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = occ.shape
    def inside(c):
        return 0 <= c[0] < nx and 0 <= c[1] < ny
    if not inside(start) or not inside(goal) or occ[start] or occ[goal]:
        return None, 0
    def heuristic(c):
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)
    queue = [(heuristic(start), 0.0, start)]
    costs, parents, closed = {start: 0.0}, {}, set()
    n_expanded = 0
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cell in closed or cost > costs[cell]:
            continue
        closed.add(cell)
        n_expanded += 1
        if cell == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return path[::-1], n_expanded
        i, j = cell
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (i + di, j + dj)
            if not inside(nxt) or occ[nxt] or nxt in closed:
                continue
            if di and dj and (occ[i + di, j] or occ[i, j + dj]):
                continue
            candidate = cost + (math.sqrt(2) if di and dj else 1.0)
            if candidate < costs.get(nxt, math.inf):
                costs[nxt], parents[nxt] = candidate, cell
                heapq.heappush(queue, (candidate + heuristic(nxt), candidate, nxt))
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
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    xmin, ymin, xmax, ymax = bounds
    nodes = np.empty((n_iter + 1, 2), float)
    nodes[0] = start
    costs = np.zeros(n_iter + 1)
    parents = [-1]
    children = [set()]
    n, first_iter, finish = 1, None, []
    if not is_free(start, start) or not is_free(goal, goal):
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}
    if np.linalg.norm(start - goal) <= goal_tol and is_free(start, goal):
        finish.append(0)
        first_iter = 0
    for iteration in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform((xmin, ymin), (xmax, ymax))
        distances = np.linalg.norm(nodes[:n] - sample, axis=1)
        nearest = int(np.argmin(distances))
        if distances[nearest] < 1e-12:
            continue
        point = nodes[nearest] + (sample - nodes[nearest]) * min(1.0, step / distances[nearest])
        if not is_free(nodes[nearest], point):
            continue
        lengths = np.linalg.norm(nodes[:n] - point, axis=1)
        near = np.flatnonzero(lengths <= radius)
        parent, best = nearest, costs[nearest] + lengths[nearest]
        # Choose the cheapest collision-free parent, including the steered-from node.
        for j in near:
            candidate = costs[j] + lengths[j]
            if candidate < best - 1e-12 and is_free(nodes[j], point):
                parent, best = int(j), candidate
        nodes[n], costs[n] = point, best
        parents.append(parent)
        children.append(set())
        children[parent].add(n)
        # Rewiring changes every descendant's cost by the same amount.
        for j in near:
            j = int(j)
            candidate = best + lengths[j]
            if j == 0 or candidate >= costs[j] - 1e-12 or not is_free(point, nodes[j]):
                continue
            children[parents[j]].remove(j)
            parents[j] = n
            children[n].add(j)
            delta = candidate - costs[j]
            pending = [j]
            while pending:
                descendant = pending.pop()
                costs[descendant] += delta
                pending.extend(sorted(children[descendant]))
        if np.linalg.norm(point - goal) <= goal_tol and is_free(point, goal):
            finish.append(n)
            if first_iter is None:
                first_iter = iteration
        n += 1
    if not finish:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": first_iter}
    last = min(finish, key=lambda j: (costs[j] + np.linalg.norm(nodes[j] - goal), j))
    chain = []
    while last != -1:
        chain.append(nodes[last].copy())
        last = parents[last]
    path = np.array(chain[::-1])
    if np.linalg.norm(path[-1] - goal) > 1e-12:
        path = np.vstack((path, goal))
    else:
        path[-1] = goal
    cost = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return path, {"n_nodes": n, "cost": cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    out = np.array(path, dtype=float, copy=True)
    for _ in range(n_iter):
        if len(out) <= 2:
            break
        i, j = sorted(rng.choice(len(out), 2, replace=False))
        if j > i + 1 and is_free(out[i], out[j]):
            out = np.concatenate((out[:i + 1], out[j:]))
    return out
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = np.asarray(path, float)
    if len(p) < 2:
        return np.zeros(0)
    p = resample(p, spacing)
    if len(p) < 3:
        return np.zeros(0)
    ab, bc, ac = p[1:-1] - p[:-2], p[2:] - p[1:-1], p[2:] - p[:-2]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denominator = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    return np.divide(2 * cross, denominator, out=np.zeros_like(cross), where=denominator > 1e-15)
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
    xy = np.asarray(pose[:2], float)
    idx = max(0, min(int(idx), len(path) - 1))
    end, travelled = idx, 0.0
    while end + 1 < len(path):
        length = float(np.linalg.norm(path[end + 1] - path[end]))
        if travelled + length > 2 * lookahead + 1e-12:
            break
        travelled += length
        end += 1
    idx += int(np.argmin(np.linalg.norm(path[idx:end + 1] - xy, axis=1)))
    distances = np.linalg.norm(path[idx:] - xy, axis=1)
    ahead = np.flatnonzero(distances >= lookahead)
    target = path[idx + int(ahead[0])] if len(ahead) else path[-1]
    displacement = target - xy
    L = float(np.linalg.norm(displacement))
    if L < 1e-12:
        return 0.0, 0.0, idx, target.copy()
    alpha = float(wrap(math.atan2(displacement[1], displacement[0]) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target.copy()
    v = min(V_MAX, max(0.0, v_ref))
    w = 2 * v * math.sin(alpha) / L
    if abs(w) > w_max:
        v *= w_max / abs(w)
        w = math.copysign(w_max, w)
    return v, w, idx, target.copy()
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
    state = np.r_[np.asarray(pose[:3], float), 0.0, 0.0]
    traj, idx, status = [state.copy()], 0, "timeout"
    for _ in range(int(math.floor(max_time / DT + 1e-9))):
        distance = float(np.linalg.norm(state[:2] - path[-1]))
        if world.collides(state[:2]):
            status = "collision"
            break
        if distance <= goal_tol:
            status = "goal"
            break
        speed = max(0.1, v_ref * distance / lookahead) if distance < lookahead else v_ref
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
    if world.collides(state[:2]):
        status = "collision"
    elif np.linalg.norm(state[:2] - path[-1]) <= goal_tol:
        status = "goal"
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
    xmin, ymin, xmax, ymax = world.bounds
    spec = GridSpec(xmin, ymin, res, int(math.ceil((xmax - xmin) / res)),
                    int(math.ceil((ymax - ymin) / res)))
    hits = np.zeros(spec.shape, bool)
    rng = np.random.default_rng(seed)
    state = np.r_[np.asarray(world.start, float), 0.0, 0.0]
    goal = np.asarray(world.goal, float)
    traj, path, idx, n_replans = [state.copy()], None, 0, 0
    period = max(1, int(round(replan_every / DT)))
    ii, jj = np.indices(spec.shape)
    status = "timeout"
    for tick in range(int(math.floor(max_time / DT + 1e-9))):
        distance = float(np.linalg.norm(state[:2] - goal))
        if world.collides(state[:2]):
            status = "collision"
            break
        if distance <= goal_tol:
            status = "goal"
            break
        if tick % period == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            start_cell, goal_cell = spec.to_cell(state[:2]), spec.to_cell(goal)
            for cell in (start_cell, goal_cell):
                if spec.inside(cell) and occ[cell]:
                    # Clear only the planning grid; retain raw observations for the next scan.
                    occ[((ii - cell[0])**2 + (jj - cell[1])**2) * res**2 <= inflate**2 + 1e-12] = False
            cells, _ = astar(occ, start_cell, goal_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            planned = spec.to_xy(np.asarray(cells))
            if len(planned) == 1:
                planned = np.vstack((state[:2], goal))
            else:
                planned[0], planned[-1] = state[:2], goal
            path, idx = resample(planned, 0.05), 0
        speed = max(0.1, v_ref * distance / lookahead) if distance < lookahead else v_ref
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
    if world.collides(state[:2]):
        status = "collision"
    elif np.linalg.norm(state[:2] - goal) <= goal_tol:
        status = "goal"
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
