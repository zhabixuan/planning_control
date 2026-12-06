#!/usr/bin/env python3
"""Compare guide policies over fixed TPCAP2022 tasks and independently audit deliveries."""

import argparse
import csv
import math
import os
from pathlib import Path

from audit_self_h_obca_mesh import Geos, audit, read_case
from run_self_h_obca_validation import (
    DATA, GUIDE_CANDIDATE_FIELDS, GUIDE_FIELDS, ROOT, run_one,
)

MODES = ("guide_legacy", "guide_labeled", "guide_geometry", "guide_feedback")
DIFFICULT = (7, 8, 9, 10, 11, 12, 19)
KEY = ("group", "case", "layout", "run", "mode")
AUDIT = ("independent_sweep", "audit_subdivisions", "audit_first_interval_s",
         "audit_max_knot_deviation", "switch_speed_mps", "strict_verified")


def audit_delivery(args, geos, case, group, layout, run, mode, row):
    if row.get("strict") != "1":
        return {"strict_verified": 0}
    trace = (args.output / "trajectories" / group / f"run{run}" /
             f"{case.stem}_0_{layout}_{mode}.csv")
    with trace.open(newline="") as stream:
        states = [record for record in csv.DictReader(stream) if record["kind"] == "optimized"]
    trajectory = [tuple(float(record[k]) for k in ("x", "y", "theta", "v", "phi", "a", "t"))
                  for record in states]
    start, goal, polygons = read_case(case)
    if layout:
        start = (start[0] + 0.1 * layout * math.cos(start[2]),
                 start[1] + 0.1 * layout * math.sin(start[2]), start[2])
    with geos.obstacle_map(polygons) as obstacles:
        status, subdivisions, first, deviation = audit(
            geos, obstacles, trajectory, start, goal, 0.0, True, True)

    speed = switch_speed = 0.0
    for i, (p, q) in enumerate(zip(trajectory, trajectory[1:])):
        if states[i]["gear_switch"] == "1":
            switch_speed = max(switch_speed, abs(speed))
        speed += (q[-1] - p[-1]) * p[-2]
    return dict(zip(AUDIT, (status, subdivisions, first, deviation, switch_speed,
                            int(status == "clear" and switch_speed <= 0.02))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/self_h_obca_benchmark")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpu", type=int, default=min(os.sched_getaffinity(0)))
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    args.budget = 15
    args.tpcap_competition_limits = True
    args.cdc2018_limits = False
    args.trajectories = args.export_every_run = True
    os.sched_setaffinity(0, {args.cpu})
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               MKL_NUM_THREADS="1", BLIS_NUM_THREADS="1")
    args.output.mkdir(parents=True, exist_ok=True)

    # The competition paper identifies these tight bays and multi-route cases.
    # Apply the previous stage's ±0.10 m start offset to the entire fixed set.
    tasks = [("official", case, 0) for case in range(1, 21)]
    tasks += [("guide_pressure", case, offset) for case in DIFFICULT for offset in (-1, 1)]
    geos = Geos()
    with (args.output / "attempts.csv").open("w", newline="") as attempts, \
         (args.output / "candidates.csv").open("w", newline="") as guides:
        attempt_writer = csv.DictWriter(attempts, ["group", *GUIDE_FIELDS, *AUDIT])
        guide_writer = csv.DictWriter(guides, [*KEY, *GUIDE_CANDIDATE_FIELDS])
        attempt_writer.writeheader()
        guide_writer.writeheader()
        for run in range(args.repeat):
            for group, number, layout in tasks:
                case = DATA / f"Case{number}.csv"
                shift = (number + run + layout) % len(MODES)
                for mode in MODES[shift:] + MODES[:shift]:
                    row, candidates = run_one(args, env, group, case, 0, layout, run, mode)
                    independent = audit_delivery(args, geos, case, group, layout, run, mode, row)
                    row = {"group": group, **row, **independent}
                    attempt_writer.writerow(row)
                    key = {field: row[field] for field in KEY}
                    guide_writer.writerows({**key, **report} for report in candidates)
                    attempts.flush()
                    guides.flush()
                print(f"run {run + 1}/{args.repeat} {group} {case.name} {layout:+d}", flush=True)


if __name__ == "__main__":
    main()
