"""All tunable parameters. The PDF does not fix these values; each default below is a
documented choice (see README, "Chosen parameters")."""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class GridConfig:
    width: int = 20            # 20x20 gives ~14-cell mean trips: long enough for battery/deadlines to bind
    height: int = 20
    charger: tuple = (0, 0)    # rule: a free corner cell, so shelves never need to avoid it
    block_w: int = 4           # a shelf block is 4x2 cells, like a pallet rack
    block_h: int = 2
    pitch_x: int = 6           # block pitch; leaves 2-cell aisles so the free space stays connected
    pitch_y: int = 4
    margin: int = 3            # blocks start 3 cells in, keeping a perimeter aisle
    min_blocks: int = 8        # obstacle-count range: 8..12 blocks = 64..96 shelf cells (16-24% density)
    max_blocks: int = 12
    layout_seed: int = 7       # fixes the ONE shared warehouse map; independent of scenario seeds


@dataclass(frozen=True)
class RobotConfig:
    n_robots: int = 3
    start_battery: float = 100.0   # % at the start of every run
    move_cost: float = 1.0         # % battery per cell moved; ~5 tasks per charge, so energy limits matter
    service_cost: float = 0.5      # % battery per service tick (lifting is cheaper than driving)
    idle_cost: float = 0.0         # idle on the charger or between decisions costs nothing
    charge_rate: float = 5.0       # % per tick on the charger (full recharge in 20 ticks)
    reserve: float = 5.0           # % that must remain after task + return trip (safety floor)


@dataclass(frozen=True)
class TaskConfig:
    n_tasks: int = 18              # fixed by the specification
    min_priority: int = 1
    max_priority: int = 5
    min_service: int = 2           # service duration in ticks
    max_service: int = 8
    high_priority_from: int = 4    # priorities >= 4 count as "high priority" in the metrics


@dataclass(frozen=True)
class DeadlineConfig:
    """deadline = A*(charger -> task) + service + slack(priority) * jitter.

    A robot dispatched from the charger at tick 0 therefore meets the deadline iff it has
    started within `slack` ticks of the minimum. Slack shrinks with priority so that
    critical tasks are the time-pressured ones ("critical tasks are missed due to pathing").
    """
    slack_by_priority: tuple = ((1, 90), (2, 75), (3, 60), (4, 45), (5, 30))
    jitter: tuple = (0.7, 1.3)     # multiplicative randomisation per task
    # Global tightness knob. 1.0 left completion at 86-92%, so the constraints barely bound;
    # 0.3 puts every policy in the 46-64% range where deadlines clearly bind. Chosen after
    # seeing the sweep (README), not fitted to the reference numbers.
    scale: float = 0.3

    def slack(self, priority: int) -> float:
        return dict(self.slack_by_priority)[priority] * self.scale


@dataclass(frozen=True)
class ScoringConfig:
    # Weights from the PDF: U = .30 P + .25 U + .20 B + .15 D + .10 C (sum to 1).
    w_priority: float = 0.30
    w_urgency: float = 0.25
    w_battery: float = 0.20
    w_path: float = 0.15
    w_completion: float = 0.10
    urgency_tau: float = 20.0      # slack (ticks) at which urgency has decayed to 1/e

    def weights(self) -> dict:
        return {"P": self.w_priority, "U": self.w_urgency, "B": self.w_battery,
                "D": self.w_path, "C": self.w_completion}


@dataclass(frozen=True)
class SimConfig:
    grid: GridConfig = field(default_factory=GridConfig)
    robots: RobotConfig = field(default_factory=RobotConfig)
    tasks: TaskConfig = field(default_factory=TaskConfig)
    deadlines: DeadlineConfig = field(default_factory=DeadlineConfig)
    scoring: ScoringConfig = field(default_factory=ScoringConfig)
    max_ticks: int = 3000          # safety guard; a run that reaches it raises SimulationError
