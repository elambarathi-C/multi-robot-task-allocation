"""Allocation policies. Each picks ONE feasible (robot, task) pair from the candidates the
simulator offers; the simulator repeats until no robot is left or no pair remains.

EXTENSION POINT: decentralized auctions would be another `Policy` subclass (not implemented;
out of scope for this submission).
"""
from __future__ import annotations

from dataclasses import dataclass

from .config import ScoringConfig
from .feasibility import Feasibility
from .grid import Task
from .scoring import ScoreBreakdown, ScoreContext, utility


@dataclass(frozen=True)
class Candidate:
    robot_id: int
    task: Task
    feas: Feasibility


class Policy:
    name = "policy"

    def select(self, candidates: list, ctx: ScoreContext) -> tuple:
        """Return (chosen candidate, ScoreBreakdown or None). `candidates` is non-empty and
        contains only feasible pairs."""
        raise NotImplementedError


class NearestTask(Policy):
    """Baseline: shortest A* path to the task."""
    name = "nearest"

    def select(self, candidates, ctx):
        best = min(candidates, key=lambda c: (c.feas.path_len, c.task.id, c.robot_id))
        return best, None


class PriorityOnly(Policy):
    """Baseline: highest priority first; ties broken by shortest A* path."""
    name = "priority"

    def select(self, candidates, ctx):
        best = min(candidates, key=lambda c: (-c.task.priority, c.feas.path_len,
                                              c.task.id, c.robot_id))
        return best, None


class NormalizedUtility(Policy):
    """Proposed: highest normalised utility U(r,t); ties broken by task then robot id."""
    name = "utility"

    def __init__(self, scoring: ScoringConfig = ScoringConfig()):
        self.scoring = scoring

    def select(self, candidates, ctx):
        scored = [(utility(c.feas, c.task, ctx, self.scoring), c) for c in candidates]
        bd, best = min(scored, key=lambda s: (-s[0].total, s[1].task.id, s[1].robot_id))
        return best, bd


POLICIES = {"nearest": NearestTask, "priority": PriorityOnly, "utility": NormalizedUtility}


def make_policy(name: str, scoring: ScoringConfig = ScoringConfig()) -> Policy:
    if name not in POLICIES:
        raise ValueError(f"unknown policy {name!r}; choose from {sorted(POLICIES)}")
    return NormalizedUtility(scoring) if name == "utility" else POLICIES[name]()
