"""A* path planning on the warehouse grid (4-connected, unit step cost, obstacle-aware).

Path cost is the true number of steps found by search; Euclidean distance is never used as
a stand-in for it (Manhattan distance is only the admissible search heuristic).
"""
from __future__ import annotations

import heapq
import itertools

from .grid import Cell, Grid


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid: Grid, start: Cell, goal: Cell) -> list | None:
    """Shortest path including both endpoints, or None if the goal is unreachable/blocked."""
    if not grid.passable(start) or not grid.passable(goal):
        return None
    if start == goal:
        return [start]
    tie = itertools.count()
    open_heap = [(manhattan(start, goal), next(tie), 0, start)]
    best_g = {start: 0}
    parent: dict = {}
    while open_heap:
        _, _, g, cur = heapq.heappop(open_heap)
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        if g > best_g[cur]:
            continue
        for nb in grid.neighbors(cur):
            ng = g + 1
            if ng < best_g.get(nb, 1 << 30):
                best_g[nb] = ng
                parent[nb] = cur
                heapq.heappush(open_heap, (ng + manhattan(nb, goal), next(tie), ng, nb))
    return None


class AStarPlanner:
    """A* with memoisation; obstacles are static so results never go stale."""

    def __init__(self, grid: Grid):
        self.grid = grid
        self._cache: dict = {}

    def path(self, start: Cell, goal: Cell) -> list | None:
        key = (start, goal)
        if key not in self._cache:
            self._cache[key] = astar(self.grid, start, goal)
        return self._cache[key]

    def length(self, start: Cell, goal: Cell) -> int | None:
        p = self.path(start, goal)
        return None if p is None else len(p) - 1
