"""`python -m mrta` reproduces the seed 10-100 experiment and prints the results."""
from __future__ import annotations

import argparse
import logging

from . import evaluation as ev
from .config import SimConfig


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(prog="mrta", description=__doc__)
    ap.add_argument("--out", default="outputs", help="directory for CSVs and plots")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--sweep", action="store_true",
                    help="also print completion vs deadline-tightness sensitivity")
    ap.add_argument("--seeds", type=int, nargs="+", default=list(ev.SEEDS))
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(name)s: %(message)s")

    cfg = SimConfig()
    results = ev.run_experiment(cfg, args.seeds)
    summary = ev.summarize(results)
    print(f"{len(results)} simulations ({len(args.seeds)} seeds x {len(summary)} policies)\n")
    print(ev.format_table(summary))
    print()
    print(ev.compare_with_reference(summary))
    if args.sweep:
        print("\nmean completion % vs deadline-slack scale:")
        print(ev.deadline_sweep(cfg))
    files = ev.save_outputs(results, summary, args.out, plots=not args.no_plots)
    print("\nwrote:\n  " + "\n  ".join(files))


main()
