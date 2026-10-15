"""Argument validation shared by the launch file and the node (pure Python, testable anywhere).

Failing here, before Gazebo starts, gives a one-line error instead of a half-started simulation.
"""
from __future__ import annotations

from ._path import ensure_mrta_importable


def parse_run_args(seed, policy, tick_sec, gui="true") -> tuple:
    """Validate raw launch values (strings or numbers). Returns (seed, policy, tick_sec, gui)
    with proper types, or raises ValueError naming the offending argument."""
    ensure_mrta_importable()
    from mrta.policies import POLICIES

    try:
        seed = int(seed)
    except (TypeError, ValueError):
        raise ValueError(f"seed must be an integer, got {seed!r}") from None
    if policy not in POLICIES:
        raise ValueError(f"policy must be one of {sorted(POLICIES)}, got {policy!r}")
    try:
        tick_sec = float(tick_sec)
    except (TypeError, ValueError):
        raise ValueError(f"tick_sec must be a number, got {tick_sec!r}") from None
    if not tick_sec > 0.0 or tick_sec != tick_sec or tick_sec == float("inf"):
        raise ValueError(f"tick_sec must be a positive, finite number of seconds, got {tick_sec}")
    gui = str(gui).lower()
    if gui not in ("true", "false"):
        raise ValueError(f"gui must be 'true' or 'false', got {gui!r}")
    return seed, policy, tick_sec, gui
