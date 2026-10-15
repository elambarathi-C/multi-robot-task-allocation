"""Multi-seed evaluation: run every policy on seeds 10..100, aggregate, log, plot."""
from __future__ import annotations

import csv
import logging
import statistics
from dataclasses import replace
from pathlib import Path

from .config import DeadlineConfig, SimConfig
from .grid import generate_tasks, shared_warehouse
from .policies import make_policy
from .simulation import Result, simulate

log = logging.getLogger(__name__)

SEEDS = tuple(range(10, 101, 10))        # 10 randomised scenarios
POLICY_NAMES = ("nearest", "priority", "utility")   # x 10 seeds = 30 simulations
# Completion rates reported in the PDF (mean over seeds 10-100).
REFERENCE = {"nearest": 53.89, "priority": 53.89, "utility": 54.45}


def run_experiment(cfg: SimConfig = SimConfig(), seeds=SEEDS, policies=POLICY_NAMES) -> list:
    """Same map and same tasks for every policy on a given seed (paired comparison)."""
    grid = shared_warehouse(cfg.grid)
    results = []
    for seed in seeds:
        tasks = generate_tasks(grid, seed, cfg.tasks, cfg.deadlines)
        for name in policies:
            results.append(simulate(grid, tasks, make_policy(name, cfg.scoring), cfg, seed))
    return results


def summarize(results: list) -> dict:
    out: dict = {}
    for name in dict.fromkeys(r.policy for r in results):
        ms = [r.metrics for r in results if r.policy == name]
        total = sum(m["tasks"] for m in ms)
        hp_total = sum(m["high_priority_total"] for m in ms)
        out[name] = {
            "runs": len(ms),
            "completed": sum(m["completed"] for m in ms),
            "tasks": total,
            "completion_mean": statistics.mean(m["completion_rate"] for m in ms),
            "completion_std": statistics.pstdev(m["completion_rate"] for m in ms),
            "high_priority_mean": statistics.mean(m["high_priority_rate"] for m in ms),
            "high_priority_done": sum(m["high_priority_done"] for m in ms),
            "high_priority_total": hp_total,
            "makespan_mean": statistics.mean(m["makespan"] for m in ms),
            "distance_mean": statistics.mean(m["total_distance"] for m in ms),
            "missed_deadlines": sum(m["missed_deadlines"] for m in ms),
        }
    return out


def format_table(summary: dict) -> str:
    head = (f"{'policy':10s}{'runs':>5s}{'completion %':>14s}{'std':>7s}{'tasks done':>12s}"
            f"{'high-prio %':>13s}{'makespan':>10s}{'distance':>10s}")
    lines = [head, "-" * len(head)]
    for n, s in summary.items():
        lines.append(f"{n:10s}{s['runs']:>5d}{s['completion_mean']:>14.2f}{s['completion_std']:>7.2f}"
                     f"{s['completed']:>7d}/{s['tasks']:<4d}{s['high_priority_mean']:>13.2f}"
                     f"{s['makespan_mean']:>10.1f}{s['distance_mean']:>10.1f}")
    return "\n".join(lines)


def compare_with_reference(summary: dict) -> str:
    """Measured vs the PDF's figures, plus a check of the two claims (not restated blindly)."""
    lines = ["measured vs reference (mean completion %):"]
    for n, ref in REFERENCE.items():
        if n in summary:
            m = summary[n]["completion_mean"]
            lines.append(f"  {n:9s} measured {m:6.2f}   reference {ref:6.2f}   diff {m - ref:+6.2f}")
    if all(n in summary for n in REFERENCE):
        base = max(summary["nearest"]["completion_mean"], summary["priority"]["completion_mean"])
        gain = summary["utility"]["completion_mean"] - base
        lines.append(f"claim 1, utility beats the best baseline by +0.56 points (= 1 task of 180): "
                     f"measured {gain:+.2f} points ({gain * 1.8:+.1f} tasks of 180) -> "
                     f"{'holds' if gain >= 0.5 else 'NOT reproduced'}")
        hp = {n: summary[n]["high_priority_mean"] for n in REFERENCE}
        best_hp = max(hp["nearest"], hp["priority"])
        lines.append(f"claim 2, utility matches the best baseline on high-priority completion: "
                     f"utility {hp['utility']:.2f}% vs best baseline {best_hp:.2f}% -> "
                     f"{'matches or exceeds' if hp['utility'] >= best_hp - 0.01 else 'does NOT match'}")
    return "\n".join(lines)


def deadline_sweep(cfg: SimConfig = SimConfig(), scales=(1.0, 0.6, 0.4, 0.3, 0.2, 0.1)) -> str:
    """Sensitivity of the result to deadline tightness (the one parameter the PDF leaves open)."""
    lines = [f"{'scale':>6s}" + "".join(f"{n:>12s}" for n in POLICY_NAMES)
             + f"{'utility-best baseline':>24s}"]
    for sc in scales:
        c = replace(cfg, deadlines=replace(cfg.deadlines, scale=sc))
        s = summarize(run_experiment(c))
        base = max(s["nearest"]["completion_mean"], s["priority"]["completion_mean"])
        lines.append(f"{sc:>6.2f}" + "".join(f"{s[n]['completion_mean']:>12.2f}" for n in POLICY_NAMES)
                     + f"{s['utility']['completion_mean'] - base:>+24.2f}")
    return "\n".join(lines)


def save_outputs(results: list, summary: dict, out: str | Path = "outputs", plots: bool = True) -> list:
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    written = []

    def write(name: str, header: list, rows) -> None:
        with open(out / name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
        written.append(str(out / name))

    write("runs.csv", ["policy", "seed", "completed", "completion_rate", "high_priority_rate",
                       "makespan", "total_distance", "missed_deadlines", "unassigned"],
          [(r.policy, r.seed, r.metrics["completed"], round(r.metrics["completion_rate"], 2),
            round(r.metrics["high_priority_rate"], 2), r.metrics["makespan"],
            r.metrics["total_distance"], r.metrics["missed_deadlines"], r.metrics["unassigned"])
           for r in results])
    write("summary.csv", ["policy", *next(iter(summary.values())).keys()],
          [(n, *[round(v, 3) if isinstance(v, float) else v for v in s.values()])
           for n, s in summary.items()])
    write("execution_log.csv", ["policy", "seed", "tick", "robot", "x", "y", "state", "battery",
                                "task"], [(r.policy, r.seed, *row) for r in results for row in r.log])
    write("assignments.csv", ["policy", "seed", "tick", "robot", "task", "priority", "path_len",
                              "battery_after", "slack", "utility", "P", "U", "B", "D", "C",
                              "explanation"],
          [(r.policy, r.seed, a.tick, a.robot, a.task, a.priority, a.path_len,
            round(a.battery_after, 2), a.slack,
            "" if a.score is None else round(a.score, 4),
            *[("" if a.terms is None else round(a.terms[k], 4)) for k in "PUBDC"], a.explanation)
           for r in results for a in r.assignments])
    if plots:
        written += _plot(results, summary, out)
    return written


def _plot(results: list, summary: dict, out: Path) -> list:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"nearest": "#8896ab", "priority": "#c9a227", "utility": "#1f9d8a"}
    names = list(summary)
    fig, axes = plt.subplots(1, 2, figsize=(9, 4))
    for ax, key, title in ((axes[0], "completion_mean", "Mean completion rate (%)"),
                           (axes[1], "high_priority_mean", "High-priority completion (%)")):
        ax.bar(names, [summary[n][key] for n in names], color=[colors[n] for n in names])
        if key == "completion_mean":
            ax.errorbar(names, [summary[n][key] for n in names],
                        yerr=[summary[n]["completion_std"] for n in names], fmt="none",
                        ecolor="black", capsize=4)
            ax.plot(names, [REFERENCE[n] for n in names], "k--o", ms=4, label="PDF reference")
            ax.legend(fontsize=8)
        ax.set_title(title, fontsize=10)
        ax.set_ylim(0, 105)
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "comparison.png", dpi=140)
    plt.close(fig)

    seed = results[0].seed
    sample = [r for r in results if r.seed == seed]
    fig, axes = plt.subplots(len(sample), 1, figsize=(8, 2.6 * len(sample)), sharex=True)
    for ax, r in zip(axes if len(sample) > 1 else [axes], sample):
        by_robot: dict = {}
        for tick, rid, _x, _y, _st, bat, _t in r.log:
            by_robot.setdefault(rid, ([], []))
            by_robot[rid][0].append(tick)
            by_robot[rid][1].append(bat)
        for rid, (xs, ys) in by_robot.items():
            ax.plot(xs, ys, label=f"robot {rid}")
        ax.set_ylabel("battery %")
        ax.set_title(f"{r.policy}, seed {seed}", fontsize=9, loc="left")
        ax.legend(fontsize=7, ncol=3, loc="lower right")
        ax.spines[["top", "right"]].set_visible(False)
    axes[-1].set_xlabel("tick")
    fig.tight_layout()
    fig.savefig(out / "battery.png", dpi=140)
    plt.close(fig)
    return [str(out / "comparison.png"), str(out / "battery.png")]
