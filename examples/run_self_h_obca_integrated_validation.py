#!/usr/bin/env python3
"""Run TPCAP2022 ablations with the other Self H-OBCA improvements enabled."""
import argparse
import csv
import math
import os
from pathlib import Path

from audit_self_h_obca_mesh import Geos, audit, read_case, read_trajectory
from run_self_h_obca_validation import (DATA, INTEGRATED_ROUND_FIELDS, MESH_FIELDS, ROOT,
                                        experiments, run_one)

ADAPTIVE = "integrated_adaptive"
LOCAL_CONFLICT_CASES = (1, 2, 3, 4, 9, 10, 14, 15, 16, 18, 20)
KEY = ("group", "case", "remote", "layout", "run", "mode")
AUDIT_FIELDS = ("independent_status", "strict_paired")


def tasks(group):
    if group == "scale":
        for number in (4, 5, 6):
            yield DATA / f"Case{number}.csv", 0, 0, ("integrated_diagnose",)
        for pressure in ("stress", "stress_holdout"):
            for _, case, remote, layout, _ in experiments(pressure):
                yield case, remote, layout, ("integrated_diagnose",)
    elif group in ("stress", "stress_holdout"):
        for _, case, remote, layout, _ in experiments(group):
            yield case, remote, layout, ("integrated_full", "integrated_fixed", ADAPTIVE)
    elif group == "mesh":
        for number in LOCAL_CONFLICT_CASES:
            yield DATA / f"Case{number}.csv", 0, 0, ("integrated_diagnose", "integrated_fine", ADAPTIVE)
    elif group == "ordinary":
        for number in range(1, 21):
            if number not in (4, 5, 6):
                yield DATA / f"Case{number}.csv", 0, 0, ("a0", ADAPTIVE)
    elif group == "pairs":
        for number in (4, 5, 6):
            yield DATA / f"Case{number}.csv", 0, 0, ("integrated_full", ADAPTIVE)
    else:
        for number in range(1, 5):
            yield f"thin{number}", 0, 0, (ADAPTIVE, "integrated_probe", "tpckc", "tpckc_probe")


def box(xmin, xmax, ymin, ymax):
    return [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]


def task_geometry(case, remote, layout):
    # Reconstruct the benchmark's deterministic fixtures and untranslated obstacles.
    if isinstance(case, Path):
        start, goal, polygons = read_case(case)
        xmin, xmax = min(0, goal[0]) - 12, max(0, goal[0]) + 12
        ymin, ymax = min(0, goal[1]) - 12, max(0, goal[1]) + 12
    elif case.startswith("open"):
        variant = int(case[4:])
        start, goal, polygons = (0, 0, 0), ((-1 if variant == 2 else 1) * (4 + variant), 0, 0), []
        xmin, xmax, ymin, ymax = -12, 20, -12, 12
    else:
        variant = int(case[4:])
        angle = (variant - 1) * 0.21
        length, width = (2.0, 0.04) if variant % 2 == 0 else (1.35, 0.005)

        def rotate(x, y):
            return (x * math.cos(angle) - y * math.sin(angle),
                    x * math.sin(angle) + y * math.cos(angle))

        start = (*rotate(-9, length + 1.40), angle)
        goal = (*rotate(6, length + 1.40), angle)
        polygons = [[rotate(x, y) for x, y in box(-width, width, -length, length)]]
        xmin, xmax, ymin, ymax = -21, 21, -21, 21
    for i in range(remote):
        stagger = 0.15 + 0.2 * (layout - 2) + 0.1 * (i % 2) if layout >= 2 else 0.5
        fraction = (i // 2 + stagger) / ((remote + 1) // 2)
        x = xmin + fraction * (xmax - xmin)
        y = ymax + 8 + (i + layout) % 3 if i % 2 == 0 else ymin - 8 - (i + layout) % 3
        polygons.append(box(x - 0.25, x + 0.25, y - 0.4, y + 0.4))
    return start, goal, polygons


def verify(args, geos, case, remote, layout, run, mode, row):
    trace = (args.output / "trajectories" / args.group / f"run{run}" /
             f"{Path(case).stem}_{remote}_{layout}_{mode}.csv")
    guide = ()
    if row.get("guide") == "1":
        with trace.open(newline="") as stream:
            guide = tuple((r["x"], r["y"], r["theta"], r["direction"])
                          for r in csv.DictReader(stream) if r["kind"] == "guide")
    if row["strict"] != "1":
        return guide, "not_delivered", 0
    if mode.startswith("tpckc"):
        # TPCKC integrates a steering rate, which its continuous verifier replays.
        return guide, "tpckc_rate_replay", 1
    start, goal, polygons = task_geometry(case, remote, layout)
    with geos.obstacle_map(polygons) as obstacles:
        state, *_ = audit(geos, obstacles, read_trajectory(trace), start, goal, 0.0, True, mode != "a0")
    return guide, state, int(state == "clear")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", choices=("scale", "pairs", "stress", "stress_holdout",
                                            "ordinary", "thin", "mesh"),
                        required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/self_h_obca_benchmark")
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpu", type=int, default=min(os.sched_getaffinity(0)))
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    args.budget = 15.0
    args.tpcap_competition_limits = True
    args.cdc2018_limits = False
    args.trajectories = args.export_every_run = True
    os.sched_setaffinity(0, {args.cpu})
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               MKL_NUM_THREADS="1", BLIS_NUM_THREADS="1")
    args.output.mkdir(parents=True, exist_ok=True)
    geos = Geos()
    selection = list(tasks(args.group))
    with (args.output / "attempts.csv").open("w", newline="") as attempts, \
         (args.output / "rounds.csv").open("w", newline="") as rounds:
        summary = csv.DictWriter(attempts, ["group", *MESH_FIELDS, *AUDIT_FIELDS])
        detail = csv.DictWriter(rounds, [*KEY, *INTEGRATED_ROUND_FIELDS])
        summary.writeheader()
        detail.writeheader()
        for run in range(args.repeat):
            for index, (case, remote, layout, modes) in enumerate(selection):
                offset = (index + run) % len(modes)
                expected_guide = None
                for mode in modes[offset:] + modes[:offset]:
                    row, stats = run_one(args, env, args.group, case, remote, layout, run, mode)
                    guide, status, strict = verify(args, geos, case, remote, layout, run, mode, row)
                    if guide and mode != "tpckc_probe":
                        if expected_guide is not None and guide != expected_guide:
                            raise RuntimeError(f"Unpaired reference path for {case} {remote} {layout}")
                        expected_guide = guide
                    row.update(group=args.group, independent_status=status, strict_paired=strict)
                    summary.writerow(row)
                    for stat in stats:
                        detail.writerow({**{key: row[key] for key in KEY}, **stat})
                    attempts.flush()
                    rounds.flush()
                print(f"{args.group} {run+1}/{args.repeat} {Path(case).stem} {remote}/{layout}", flush=True)


if __name__ == "__main__":
    main()
