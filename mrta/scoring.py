"""Normalised utility U(r,t) = .30 P + .25 U + .20 B + .15 D + .10 C.

Every term is mapped to [0, 1] (1 = most attractive) and the weights sum to 1, so U is also in
[0, 1] and each weight is the maximum share of the score that term can contribute.

  P  priority          (priority - min) / (max - min)
  U  urgency           exp(-slack / tau), slack = deadline - finish; no slack -> 1, loose -> 0
  B  battery reserve   (battery_after - reserve) / (100 - reserve), after path + service + return
  D  path preference   1 - A*_len_to_task / max_path   (max_path = longest A* trip from the charger)
  C  faster completion 1 - (A*_len + service) / (max_path + max_service)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .config import RobotConfig, ScoringConfig, TaskConfig
from .feasibility import Feasibility
from .grid import Task


@dataclass(frozen=True)
class ScoreContext:
    """Scenario-wide constants used for normalisation."""
    max_path: int
    max_service: int
    min_priority: int
    max_priority: int
    reserve: float


def make_context(planner, tcfg: TaskConfig, rcfg: RobotConfig) -> ScoreContext:
    grid = planner.grid
    max_path = max(planner.length(grid.charger, c) for c in grid.reachable_from(grid.charger))
    return ScoreContext(max(max_path, 1), tcfg.max_service, tcfg.min_priority,
                        tcfg.max_priority, rcfg.reserve)


def _clip(x: float) -> float:
    return max(0.0, min(1.0, x))


@dataclass(frozen=True)
class ScoreBreakdown:
    terms: dict          # normalised terms in [0,1]: P, U, B, D, C
    weighted: dict       # weight * term
    total: float

    def explain(self) -> str:
        return " + ".join(f"{k}={self.terms[k]:.2f}*{self.weighted[k] / self.terms[k]:.2f}"
                          if self.terms[k] else f"{k}=0.00" for k in self.terms) \
            + f" = {self.total:.3f}"


def utility(feas: Feasibility, task: Task, ctx: ScoreContext,
            cfg: ScoringConfig = ScoringConfig()) -> ScoreBreakdown:
    span = max(ctx.max_priority - ctx.min_priority, 1)
    terms = {
        "P": _clip((task.priority - ctx.min_priority) / span),
        "U": _clip(math.exp(-max(feas.slack, 0) / cfg.urgency_tau)),
        "B": _clip((feas.battery_after - ctx.reserve) / (100.0 - ctx.reserve)),
        "D": _clip(1.0 - feas.path_len / ctx.max_path),
        "C": _clip(1.0 - (feas.path_len + task.service) / (ctx.max_path + ctx.max_service)),
    }
    w = cfg.weights()
    weighted = {k: w[k] * terms[k] for k in terms}
    return ScoreBreakdown(terms, weighted, sum(weighted.values()))
