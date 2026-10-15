"""Warehouse grid, the fixed shared layout, and seeded task generation."""
from __future__ import annotations

import logging
import random
from collections import deque
from dataclasses import dataclass
from functools import lru_cache

from .config import DeadlineConfig, GridConfig, TaskConfig

log = logging.getLogger(__name__)

Cell = tuple


class ConfigError(ValueError):
    """Invalid configuration (grid size, charger placement, counts...)."""


class ObstacleConflictError(ConfigError):
    """An obstacle sits on the charging station or on a task location."""


class UnreachableTaskError(ConfigError):
    """A task location cannot be reached from the charging station."""


class Grid:
    def __init__(self, width: int, height: int, obstacles, charger: Cell):
        if width < 1 or height < 1:
            raise ConfigError(f"grid dimensions must be positive, got {width}x{height}")
        self.width, self.height = width, height
        self.obstacles = frozenset(obstacles)
        self.charger = tuple(charger)
        if not self.in_bounds(self.charger):
            raise ConfigError(f"charger {self.charger} is outside the {width}x{height} grid")
        if self.charger in self.obstacles:
            raise ObstacleConflictError(f"obstacle placed on charging station {self.charger}")
        for c in self.obstacles:
            if not self.in_bounds(c):
                raise ConfigError(f"obstacle {c} is outside the grid")
        self._nbrs: dict = {}

    def in_bounds(self, c: Cell) -> bool:
        return 0 <= c[0] < self.width and 0 <= c[1] < self.height

    def passable(self, c: Cell) -> bool:
        return self.in_bounds(c) and c not in self.obstacles

    def neighbors(self, c: Cell) -> tuple:
        out = self._nbrs.get(c)
        if out is None:
            x, y = c
            out = tuple(n for n in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
                        if self.passable(n))
            self._nbrs[c] = out
        return out

    def free_cells(self) -> list:
        return [(x, y) for y in range(self.height) for x in range(self.width)
                if (x, y) not in self.obstacles]

    def reachable_from(self, start: Cell) -> set:
        seen, queue = {start}, deque([start])
        while queue:
            cur = queue.popleft()
            for n in self.neighbors(cur):
                if n not in seen:
                    seen.add(n)
                    queue.append(n)
        return seen

    def ascii(self) -> str:
        return "\n".join(
            "".join("C" if (x, y) == self.charger else "#" if (x, y) in self.obstacles else "."
                    for x in range(self.width))
            for y in range(self.height - 1, -1, -1))


def build_warehouse(cfg: GridConfig = GridConfig()) -> Grid:
    """Generate the single shared layout from `cfg` (deterministic: depends on layout_seed only).

    Constraints enforced: charger on a free in-bounds cell, obstacle count inside the configured
    block range, every free cell reachable from the charger. Obstacles are static.
    """
    if cfg.min_blocks > cfg.max_blocks or cfg.min_blocks < 0:
        raise ConfigError("block range must satisfy 0 <= min_blocks <= max_blocks")
    slots = [(x0, y0)
             for x0 in range(cfg.margin, cfg.width - cfg.block_w, cfg.pitch_x)
             for y0 in range(cfg.margin, cfg.height - cfg.block_h, cfg.pitch_y)]
    if len(slots) < cfg.min_blocks:
        raise ConfigError(f"grid {cfg.width}x{cfg.height} has only {len(slots)} shelf slots, "
                          f"need at least {cfg.min_blocks}")
    rng = random.Random(cfg.layout_seed)
    for _ in range(100):
        n = rng.randint(cfg.min_blocks, min(cfg.max_blocks, len(slots)))
        chosen = rng.sample(slots, n)
        cells = {(x0 + dx, y0 + dy) for x0, y0 in chosen
                 for dx in range(cfg.block_w) for dy in range(cfg.block_h)}
        if tuple(cfg.charger) in cells:
            continue
        grid = Grid(cfg.width, cfg.height, cells, cfg.charger)
        if len(grid.reachable_from(grid.charger)) == len(grid.free_cells()):
            return grid
    raise ConfigError("could not generate a connected layout within 100 attempts")


@lru_cache(maxsize=None)
def shared_warehouse(cfg: GridConfig = GridConfig()) -> Grid:
    """The one warehouse map used by every scenario and policy."""
    return build_warehouse(cfg)


@dataclass
class Task:
    id: int
    pos: Cell
    priority: int
    service: int
    deadline: int
    release: int = 0                 # EXTENSION POINT: dynamic arrivals (fixed at 0 in this version)
    status: str = "pending"          # pending | done
    assigned_to: int | None = None
    completed_at: int | None = None


def validate_tasks(grid: Grid, tasks: list) -> None:
    """Explicit errors for tasks that cannot be served (used by `simulate` for any task list)."""
    reachable = grid.reachable_from(grid.charger)
    seen = set()
    for t in tasks:
        if t.id in seen:
            raise ConfigError(f"duplicate task id {t.id}")
        seen.add(t.id)
        if not grid.in_bounds(t.pos):
            raise ConfigError(f"task {t.id} at {t.pos} is outside the grid")
        if t.pos in grid.obstacles:
            raise ObstacleConflictError(f"task {t.id} is located on an obstacle at {t.pos}")
        if t.pos not in reachable:
            raise UnreachableTaskError(f"task {t.id} at {t.pos} is unreachable from {grid.charger}")
        if t.service < 1 or t.deadline < 0:
            raise ConfigError(f"task {t.id}: service must be >= 1 and deadline >= 0")


def generate_tasks(grid: Grid, seed: int, tcfg: TaskConfig = TaskConfig(),
                   dcfg: DeadlineConfig = DeadlineConfig()) -> list:
    """Randomise task attributes for one scenario. The map is NOT regenerated.

    Locations are drawn without replacement from free cells reachable from the charger, so a
    task can never sit on an obstacle or on the charger. Unreachable free cells (none in the
    default layout) are logged and skipped.
    """
    from .astar import AStarPlanner  # local import: astar imports Grid

    if tcfg.n_tasks < 1 or tcfg.min_priority > tcfg.max_priority or tcfg.min_service < 1:
        raise ConfigError(f"invalid task config: {tcfg}")
    reachable = grid.reachable_from(grid.charger)
    skipped = [c for c in grid.free_cells() if c not in reachable]
    if skipped:
        log.warning("skipping %d free cells unreachable from the charger", len(skipped))
    candidates = sorted(c for c in reachable if c != grid.charger)
    if len(candidates) < tcfg.n_tasks:
        raise ConfigError(f"only {len(candidates)} candidate cells for {tcfg.n_tasks} tasks")
    rng = random.Random(seed)
    planner = AStarPlanner(grid)
    tasks = []
    for tid, pos in enumerate(rng.sample(candidates, tcfg.n_tasks)):
        priority = rng.randint(tcfg.min_priority, tcfg.max_priority)
        service = rng.randint(tcfg.min_service, tcfg.max_service)
        dist = planner.length(grid.charger, pos)
        if dist is None:
            raise UnreachableTaskError(f"task {tid} at {pos} unreachable from {grid.charger}")
        slack = round(dcfg.slack(priority) * rng.uniform(*dcfg.jitter))
        tasks.append(Task(tid, pos, priority, service, dist + service + slack))
    return tasks
