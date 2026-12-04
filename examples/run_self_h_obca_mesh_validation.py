#!/usr/bin/env python3
"""Compare held-bicycle H-OBCA meshes on the official TPCAP2022 tasks."""
import argparse
import csv
import os
from pathlib import Path

from run_self_h_obca_validation import DATA, MESH_FIELDS, ROOT, ROUND_FIELDS, run_one


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/self_h_obca_benchmark")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--budget", type=float, default=5.0)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpu", type=int, default=min(os.sched_getaffinity(0)))
    parser.add_argument("--cases", type=int, nargs="+", default=range(1, 21))
    parser.add_argument("--clearance", type=float, default=0.0)
    parser.add_argument("--tpcap-competition-limits", action="store_true")
    parser.add_argument("--a0", action="store_true", help="Include the frozen CDC/RK2 baseline.")
    args = parser.parse_args()
    args.cdc2018_limits = False
    args.trajectories = True
    args.export_every_run = True
    os.sched_setaffinity(0, {args.cpu})
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               MKL_NUM_THREADS="1", BLIS_NUM_THREADS="1")
    args.output.mkdir(parents=True, exist_ok=True)
    modes = ("mesh_coarse", "mesh_diagnose", "mesh_fine", "mesh_adaptive")
    if args.a0:
        modes += ("a0",)
    with (args.output / "attempts.csv").open("w", newline="") as attempts, \
         (args.output / "rounds.csv").open("w", newline="") as rounds:
        summary = csv.DictWriter(attempts, MESH_FIELDS)
        detail = csv.DictWriter(rounds, [*MESH_FIELDS[:5], *ROUND_FIELDS])
        summary.writeheader()
        detail.writeheader()
        for run in range(args.repeat):
            for number in args.cases:
                case = DATA / f"Case{number}.csv"
                shift = (number + run) % len(modes)
                for mode in modes[shift:] + modes[:shift]:
                    row, stats = run_one(args, env, "official", case, 0, 0, run, mode)
                    summary.writerow(row)
                    for stat in stats:
                        detail.writerow({**{key: row[key] for key in MESH_FIELDS[:5]}, **stat})
                    attempts.flush()
                    rounds.flush()
                print(f"{run + 1}/{args.repeat} {case.name}", flush=True)


if __name__ == "__main__":
    main()
