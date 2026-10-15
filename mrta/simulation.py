"""Headless discrete-time simulator (1 tick = one grid-cell move). No ROS imports.

Each tick: (1) free robots get tasks from the policy, restricted to feasible pairs;
(2) robots with nothing to do return to charge, or retire once full with nothing feasible;
(3) every robot advances one tick. The ROS 2 / Gazebo layer replays `Result.legs`.

EXTENSION POINT: robot-robot collision avoidance and dynamic arrivals would hook into step (3)
and into the pending-task filter in `_dispatch`; neither is implemented.
"""
from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass, field

from .astar import AStarPlanner
from .config import SimConfig
from .feasibility import check
from .grid import ConfigError, Grid, Task, validate_tasks
from .policies import Candidate, Policy
from .scoring import make_context


class SimulationError(RuntimeError):
    """The run hit max_ticks or an internal invariant (e.g. negative battery) broke."""


@dataclass
class Robot:
    id: int
    pos: tuple
    battery: float
    state: str = "idle"      # idle | travel | service | return | charge | retired
    path: deque = field(default_factory=deque)
    task: Task | None = None
    service_left: int = 0
    distance: int = 0


@dataclass
class Assignment:
    tick: int
    robot: int
    task: int
    priority: int
    path_len: int
    battery_after: float
    slack: int
    score: float | None      # utility total (Normalized Utility only)
    terms: dict | None       # normalised P,U,B,D,C terms
    weighted: dict | None    # weight * term
    explanation: str


@dataclass
class Leg:
    """One movement segment, used by the Gazebo replay."""
    robot: int
    kind: str                # task | return
    tick: int
    cells: list
    task: int | None = None
    service: int = 0


@dataclass
class Result:
    policy: str
    seed: int | None
    tasks: list
    assignments: list
    legs: list
    log: list                # (tick, robot, x, y, state, battery, task_id)
    metrics: dict


def validate_config(cfg: SimConfig) -> None:
    r, t, s = cfg.robots, cfg.tasks, cfg.scoring
    problems = []
    if r.n_robots < 1:
        problems.append("n_robots must be >= 1")
    if not 0 < r.start_battery <= 100:
        problems.append("start_battery must be in (0, 100]")
    if min(r.move_cost, r.service_cost, r.idle_cost) < 0 or r.move_cost == 0:
        problems.append("move_cost must be > 0 and service/idle costs >= 0")
    if r.charge_rate <= 0:
        problems.append("charge_rate must be > 0 (robots could never recharge)")
    if not 0 <= r.reserve < 100:
        problems.append("reserve must be in [0, 100)")
    if t.n_tasks < 1 or t.min_priority > t.max_priority or t.min_service < 1:
        problems.append("invalid task config")
    if abs(sum(s.weights().values()) - 1.0) > 1e-9 or min(s.weights().values()) < 0:
        problems.append("scoring weights must be non-negative and sum to 1")
    if s.urgency_tau <= 0 or cfg.deadlines.scale <= 0 or cfg.max_ticks < 1:
        problems.append("urgency_tau, deadline scale and max_ticks must be positive")
    if problems:
        raise ConfigError("invalid configuration: " + "; ".join(problems))


def simulate(grid: Grid, tasks: list, policy: Policy, cfg: SimConfig = SimConfig(),
             seed: int | None = None) -> Result:
    validate_config(cfg)
    validate_tasks(grid, tasks)
    tasks = copy.deepcopy(tasks)
    planner = AStarPlanner(grid)
    rcfg = cfg.robots
    ctx = make_context(planner, cfg.tasks, rcfg)
    robots = [Robot(i, grid.charger, rcfg.start_battery) for i in range(rcfg.n_robots)]
    assignments: list = []
    legs: list = []
    rows: list = []

    def record(t: int) -> None:
        for r in robots:
            rows.append((t, r.id, r.pos[0], r.pos[1], r.state, round(r.battery, 3),
                         r.task.id if r.task else -1))

    def start_move(r: Robot, kind: str, t: int, goal: tuple, task: Task | None) -> None:
        cells = planner.path(r.pos, goal)
        r.path = deque(cells[1:])
        r.state = "travel" if kind == "task" else "return"
        legs.append(Leg(r.id, kind, t, list(cells), task.id if task else None,
                        task.service if task else 0))

    def dispatch(t: int) -> None:
        free = [r for r in robots if r.state == "idle"]
        pending = [k for k in tasks if k.status == "pending" and k.assigned_to is None]
        cands = []
        for r in free:
            for k in pending:
                f = check(planner, rcfg, r.pos, r.battery, k, t)
                if f.ok:
                    cands.append(Candidate(r.id, k, f))
        while cands:
            best, bd = policy.select(cands, ctx)
            r, k = robots[best.robot_id], best.task
            k.assigned_to = r.id
            r.task, r.service_left = k, k.service
            start_move(r, "task", t, k.pos, k)
            assignments.append(Assignment(
                t, r.id, k.id, k.priority, best.feas.path_len, best.feas.battery_after,
                best.feas.slack, bd.total if bd else None, bd.terms if bd else None,
                bd.weighted if bd else None,
                bd.explain() if bd else f"{policy.name}: path {best.feas.path_len}, "
                                        f"priority {k.priority}"))
            cands = [c for c in cands if c.robot_id != r.id and c.task.id != k.id]

    def idle_housekeeping(t: int) -> None:
        for r in robots:
            if r.state != "idle":
                continue
            if r.pos != grid.charger:
                start_move(r, "return", t, grid.charger, None)
            elif r.battery < 100.0 - 1e-9:
                r.state = "charge"
            else:
                # Full battery on the charger and nothing was feasible this tick. Deadlines only
                # get tighter and the battery cannot be fuller, so nothing ever will be.
                r.state = "retired"

    def step(t: int) -> None:
        for r in robots:
            if r.state in ("travel", "return") and r.path:
                r.pos = r.path.popleft()
                r.distance += 1
                r.battery -= rcfg.move_cost
                if not r.path and r.state == "return":
                    r.state = "charge" if r.battery < 100.0 - 1e-9 else "idle"
                elif not r.path:
                    r.state = "service"
                continue
            if r.state == "travel":      # task is on the robot's current cell
                r.state = "service"
            if r.state == "service":
                r.service_left -= 1
                r.battery -= rcfg.service_cost
                if r.service_left == 0:
                    r.task.status, r.task.completed_at = "done", t + 1
                    r.task, r.state = None, "idle"
            elif r.state == "charge":
                r.battery = min(100.0, r.battery + rcfg.charge_rate)
                if r.battery >= 100.0:
                    r.state = "idle"
            else:
                r.battery -= rcfg.idle_cost
            if r.battery < -1e-9:
                raise SimulationError(f"robot {r.id} battery went negative at tick {t}")

    t = 0
    record(0)
    while True:
        dispatch(t)
        idle_housekeeping(t)
        if all(r.state == "retired" for r in robots):
            break
        step(t)
        t += 1
        record(t)
        if t > cfg.max_ticks:
            raise SimulationError(f"{policy.name}/seed {seed}: exceeded {cfg.max_ticks} ticks")

    return Result(policy.name, seed, tasks, assignments, legs, rows,
                  _metrics(tasks, robots, cfg, t))


def _metrics(tasks: list, robots: list, cfg: SimConfig, ticks: int) -> dict:
    done = [k for k in tasks if k.status == "done"]
    high = [k for k in tasks if k.priority >= cfg.tasks.high_priority_from]
    return {
        "tasks": len(tasks),
        "completed": len(done),
        "completion_rate": 100.0 * len(done) / len(tasks),
        "high_priority_total": len(high),
        "high_priority_done": sum(k.status == "done" for k in high),
        "high_priority_rate": 100.0 * sum(k.status == "done" for k in high) / max(len(high), 1),
        "makespan": max((k.completed_at for k in done), default=0),
        "total_distance": sum(r.distance for r in robots),
        "missed_deadlines": sum(1 for k in done if k.completed_at > k.deadline),
        "unassigned": sum(k.status != "done" for k in tasks),
        "ticks": ticks,
    }
