# A* search on a grid around circular obstacles. Obstacles are (x, y, radius) in the odom frame.

import heapq
import math

RESOLUTION = 0.03  # grid cell size, m
PADDING = 0.3  # extra search area around everything, m
SPACING = 0.08  # max distance between returned points, m


def segment_is_free(a, b, circles):
    """True if the straight segment a-b stays outside every (x, y, radius) circle."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    for ox, oy, r in circles:
        t = 0.0
        if length_sq > 0.0:
            t = max(0.0, min(1.0, ((ox - a[0]) * dx + (oy - a[1]) * dy) / length_sq))
        if math.hypot(a[0] + t * dx - ox, a[1] + t * dy - oy) < r:
            return False
    return True


def _astar(start, goal, circles):
    pad = PADDING + max(r for _, _, r in circles)
    xs = [start[0], goal[0]] + [c[0] for c in circles]
    ys = [start[1], goal[1]] + [c[1] for c in circles]
    x0, y0 = min(xs) - pad, min(ys) - pad
    nx = int((max(xs) + pad - x0) / RESOLUTION) + 1
    ny = int((max(ys) + pad - y0) / RESOLUTION) + 1

    def to_cell(p):
        return (round((p[0] - x0) / RESOLUTION), round((p[1] - y0) / RESOLUTION))

    def to_point(c):
        return (x0 + c[0] * RESOLUTION, y0 + c[1] * RESOLUTION)

    start_cell, goal_cell = to_cell(start), to_cell(goal)
    frontier = [(0.0, start_cell)]
    cost = {start_cell: 0.0}
    parent = {start_cell: None}
    while frontier:
        _, cell = heapq.heappop(frontier)
        if cell == goal_cell:
            cells = []
            while cell is not None:
                cells.append(to_point(cell))
                cell = parent[cell]
            # use the exact start and goal rather than their cell centers
            return [start] + cells[::-1][1:-1] + [goal]
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                nxt = (cell[0] + di, cell[1] + dj)
                if nxt == cell or not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                    continue
                p = to_point(nxt)
                if nxt != goal_cell and not segment_is_free(p, p, circles):
                    continue
                new_cost = cost[cell] + math.hypot(di, dj)
                if new_cost < cost.get(nxt, math.inf):
                    cost[nxt] = new_cost
                    parent[nxt] = cell
                    heuristic = math.dist(nxt, goal_cell)
                    heapq.heappush(frontier, (new_cost + heuristic, nxt))
    return None


def plan_path(start, goal, obstacles, clearance):
    """Return points from start to goal (excluding start), or None if there is no path."""
    circles = []
    for ox, oy, r in obstacles:
        if math.dist(goal, (ox, oy)) < r + clearance:
            return None
        # if the robot is already inside the safety margin, let it drive back out
        circles.append((ox, oy, min(r + clearance, math.dist(start, (ox, oy)) - 1e-3)))

    if segment_is_free(start, goal, circles):
        route = [start, goal]
    else:
        raw = _astar(start, goal, circles)
        if raw is None:
            return None
        # skip grid points wherever a straight line is clear
        route, i = [raw[0]], 0
        while i < len(raw) - 1:
            j = len(raw) - 1
            while j > i + 1 and not segment_is_free(raw[i], raw[j], circles):
                j -= 1
            route.append(raw[j])
            i = j

    # add intermediate points so the cubic spline cannot bulge far into an obstacle
    points = []
    for a, b in zip(route[:-1], route[1:]):
        n = max(1, math.ceil(math.dist(a, b) / SPACING))
        for k in range(1, n + 1):
            points.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return points
