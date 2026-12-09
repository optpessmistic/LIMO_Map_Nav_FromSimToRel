"""Reachable-component exploration for a four-wheel differential LIMO (Python 2.7+)."""
from __future__ import division

import math
from collections import deque


def finite(value):
    return not math.isinf(value) and not math.isnan(value)


def yaw(quaternion):
    parts = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(finite(v) for v in parts) or abs(sum(v*v for v in parts) - 1.0) > 0.01:
        raise ValueError("invalid orientation quaternion")
    x, y, z, w = parts
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class Grid(object):
    def __init__(self, width, height, resolution, origin, data):
        if (width < 1 or height < 1 or width*height != len(data) or
                not all(finite(v) for v in tuple(origin) + (resolution,)) or
                not 0.01 <= resolution <= 1.0):
            raise ValueError("invalid occupancy grid geometry")
        self.width, self.height = width, height
        self.resolution, self.data = resolution, data
        self.x, self.y, theta = origin
        self.c, self.s = math.cos(theta), math.sin(theta)

    def cell(self, point):
        x, y = point[0]-self.x, point[1]-self.y
        return (int(math.floor((x*self.c+y*self.s)/self.resolution)),
                int(math.floor((-x*self.s+y*self.c)/self.resolution)))

    def world(self, cell):
        x, y = [(v+0.5)*self.resolution for v in cell]
        return self.x+self.c*x-self.s*y, self.y+self.s*x+self.c*y

    def value(self, x, y):
        if 0 <= x < self.width and 0 <= y < self.height:
            return self.data[y*self.width+x]
        return -1

    @staticmethod
    def adjacent(p):
        x, y = p
        return ((x-1, y), (x+1, y), (x, y-1), (x, y+1))

    def line_free(self, start, end):
        """Supercover line, including both neighbors of a diagonal corner."""
        x, y = start
        dx, dy = end[0]-x, end[1]-y
        nx, ny = abs(dx), abs(dy)
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        ix = iy = 0
        while ix < nx or iy < ny:
            decision = (1+2*ix)*ny - (1+2*iy)*nx
            if decision == 0:
                if self.value(x+sx, y) != 0 or self.value(x, y+sy) != 0:
                    return False
            if decision <= 0:
                x, ix = x+sx, ix+1
            if decision >= 0:
                y, iy = y+sy, iy+1
            if self.value(x, y) != 0:
                return False
        return True


def choose_frontier(grid, position, attempted, radius=0.25, standoff=0.65,
                    max_cells=40000, checkpoint=lambda: None, heading=None):
    """Return (decision, stats, goal). 'closed' describes observed geometry only.

    Inflate non-free cells by a square enclosing the footprint disk. Compute
    clearance only up to the required radius and within actual free space;
    GMapping's surrounding unknown rectangle can contain millions of cells.
    """
    if heading is not None and not finite(heading):
        raise ValueError("invalid base heading")
    start = grid.cell(position)
    if grid.value(*start) != 0:
        return "base_not_in_free_space", {}, None
    connected, queue = set([start]), deque([start])
    frontier, boundary = [], []
    while queue:
        p = queue.popleft()
        if len(connected) > max_cells:
            return "planning_cell_budget", {}, None
        outside = []
        for q in grid.adjacent(p):
            value = grid.value(*q)
            if value != 0:
                outside.append(value)
            elif q not in connected:
                connected.add(q)
                queue.append(q)
        if outside:
            boundary.append(p)
            if any(value < 65 for value in outside):
                frontier.append(p)
        if len(connected) % 128 == 0:
            checkpoint()

    stats = {"free_cells": len(connected), "frontier_cells": len(frontier),
             "free_area_m2": len(connected)*grid.resolution**2}
    # Peel one cell for every occupied/unknown square the footprint can touch.
    # Include diagonal boundary seeds even when all four cardinal neighbors are free.
    layers = int(math.floor(radius/grid.resolution + 0.5 + 1e-9))
    safe = connected.copy()
    if layers:
        edge = set(boundary)
        for i, p in enumerate(connected):
            if i % 256 == 0:
                checkpoint()
            if any(grid.value(p[0]+dx, p[1]+dy) != 0
                   for dx, dy in ((-1,-1), (-1,1), (1,-1), (1,1))):
                edge.add(p)
        for layer in range(layers):
            safe.difference_update(edge)
            if layer+1 < layers:
                next_edge = set()
                for i, (x, y) in enumerate(edge):
                    if i % 256 == 0:
                        checkpoint()
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            if (x+dx, y+dy) in safe:
                                next_edge.add((x+dx, y+dy))
                edge = next_edge
    if start not in safe:
        return "base_footprint_not_clear", stats, None
    if not frontier:
        return "closed", stats, None

    distance, queue = {start: 0}, deque([start])
    parents = {}
    first_leg = {}
    leg_cells = max(1, int(round(0.15 / grid.resolution)))
    while queue:
        p = queue.popleft()
        for q in grid.adjacent(p):
            if q in safe and q not in distance:
                distance[q] = distance[p]+1
                if heading is not None:
                    parents[q] = p
                    first_leg[q] = q if distance[q] <= leg_cells else first_leg[p]
                queue.append(q)
        if len(distance) % 128 == 0:
            checkpoint()
    # A reached goal may be offset from its requested cell. Reserve the
    # 4 cm XY arrival tolerance around endpoints, then favor another ring
    # of free cells for turning. Transit uses the original footprint mask.
    goals = safe
    preferred = set()
    if heading is not None:
        for _ in range(int(math.ceil(.04 / grid.resolution)) + 1):
            interior = set()
            for idx, (x, y) in enumerate(goals):
                if idx % 256 == 0:
                    checkpoint()
                if all((x+dx, y+dy) in goals for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
                    interior.add((x, y))
            preferred, goals = goals, interior
        goals, preferred = preferred, goals
    reach = int(math.ceil(standoff/grid.resolution))
    offsets = [(dx, dy) for dx in range(-reach, reach+1) for dy in range(-reach, reach+1)
               if 0 < math.hypot(dx, dy)*grid.resolution <= standoff]
    frontier.sort(key=lambda p: ((p[0]-start[0])**2 + (p[1]-start[1])**2, p))
    routes = {}
    best_goal = None
    for i, anchor in enumerate(frontier):
        if i % 8 == 0:
            checkpoint()
        ax, ay = grid.world(anchor)
        if any(math.hypot(ax-x, ay-y) <= max(grid.resolution, 0.18) for x, y in attempted):
            continue
        best = None
        for dx, dy in offsets:
            p = anchor[0]+dx, anchor[1]+dy
            if p not in distance or p not in goals or p == start:
                continue
            x, y = grid.world(p)
            if math.hypot(x-position[0], y-position[1]) < 0.20 or not grid.line_free(p, anchor):
                continue
            # Prefer observing the frontier up close, with a reachable short path.
            score = math.hypot(dx, dy) + 0.20*distance[p]
            if heading is not None:
                # Use the first/last sections of a footprint-clear grid route.
                # A straight start-to-goal bearing can point through a corner.
                if p not in routes:
                    before = p
                    for _ in range(min(leg_cells, distance[p])):
                        before = parents[before]
                    bx, by = grid.world(before)
                    fx, fy = grid.world(first_leg[p])
                    sx, sy = grid.world(start)
                    departure = math.atan2(fy-sy, fx-sx)
                    arrival = math.atan2(y-by, x-bx)
                    turn = abs(math.atan2(math.sin(departure-heading), math.cos(departure-heading)))
                    routes[p] = arrival, turn
                arrival, turn = routes[p]
                view = math.atan2(ay-y, ax-x)
                view_error = abs(math.atan2(math.sin(view-arrival), math.cos(view-arrival)))
                # Express turns as arc length (metres), then convert to grid cells.
                score += radius * (turn + view_error) / grid.resolution
                if p not in preferred:
                    score += 4.0
            candidate = (score, p)
            if best is None or candidate < best:
                best = candidate
        if best is not None:
            x, y = grid.world(best[1])
            if heading is None:
                return "goal", stats, (x, y, math.atan2(ay-y, ax-x), ax, ay)
            ranked = (best[0], x, y, routes[best[1]][0], ax, ay)
            if best_goal is None or ranked < best_goal:
                best_goal = ranked
    if best_goal is not None:
        return "goal", stats, best_goal[1:]
    return "frontiers_without_new_safe_goal", stats, None
