"""Feasibility checks run before a task may be assigned to a robot."""
from __future__ import annotations

from dataclasses import dataclass

from .astar import AStarPlanner
from .config import RobotConfig
from .grid import Cell, Task


@dataclass(frozen=True)
class Feasibility:
    ok: bool
    reason: str              # ok | unreachable | battery | deadline
    path_len: int = 0        # A* steps robot -> task
    return_len: int = 0      # A* steps task -> charger
    energy: float = 0.0      # % battery for path + service + return
    battery_after: float = 0.0
    finish: int = 0          # tick at which service would end
    slack: int = 0           # deadline - finish


def check(planner: AStarPlanner, rcfg: RobotConfig, pos: Cell, battery: float, task: Task,
          now: int) -> Feasibility:
    """Can a robot at `pos` with `battery` % take `task` at tick `now`?

    1. battery covers A* path to the task + service + A* path back to the charger (keeping
       `reserve` % in hand), and
    2. the deadline holds: now + path_len + service <= task.deadline.
    A failure on either check means the task is not assigned to this robot.
    """
    to_task = planner.length(pos, task.pos)
    to_home = planner.length(task.pos, planner.grid.charger)
    if to_task is None or to_home is None:
        return Feasibility(False, "unreachable")
    energy = (to_task + to_home) * rcfg.move_cost + task.service * rcfg.service_cost
    after = battery - energy
    finish = now + to_task + task.service
    slack = task.deadline - finish
    if after < rcfg.reserve:
        reason = "battery"
    elif slack < 0:
        reason = "deadline"
    else:
        reason = "ok"
    return Feasibility(reason == "ok", reason, to_task, to_home, energy, after, finish, slack)
