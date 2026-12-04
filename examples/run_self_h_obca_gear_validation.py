#!/usr/bin/env python3
"""Paired TPCAP2022 gear warm-start ablation with independent GEOS replay."""

import argparse
import bisect
import csv
import math
import os
from pathlib import Path

from audit_self_h_obca_mesh import Geos, audit, read_case
from run_self_h_obca_validation import DATA, GEAR_FIELDS, GEAR_ROUND_FIELDS, ROOT, run_one

MODES = ("gear_legacy", "gear_trapezoidal", "gear_jerk", "gear_hard", "gear_tdr")
KEY = ("group", "case", "remote", "layout", "run", "mode")
AUDIT = ("independent_sweep", "switch_speed_mps", "executed_switches", "jerk_max_mps3",
         "jerk_rms_mps3", "steering_rate_max_radps")


def check_trace(args, geos, case, group, layout, run, mode, row):
    path = args.output / "trajectories" / group / f"run{run}" / f"{case.stem}_0_{layout}_{mode}.csv"
    if not path.exists():
        return (), {}
    with path.open(newline="") as stream:
        records = list(csv.DictReader(stream))
    guide = tuple((r["x"], r["y"], r["theta"], r["direction"]) for r in records
                  if r["kind"] == "guide")
    if row["strict"] != "1":
        return guide, {}

    states = [r for r in records if r["kind"] == "optimized"]
    trajectory = [tuple(float(r[k]) for k in ("x", "y", "theta", "v", "phi", "a", "t"))
                  for r in states]
    start, goal, polygons = read_case(case)
    if group == "gear_pressure":
        start = (start[0] + 0.1 * layout * math.cos(start[2]),
                 start[1] + 0.1 * layout * math.sin(start[2]), start[2])
    with geos.obstacle_map(polygons) as obstacles:
        status, *_ = audit(geos, obstacles, trajectory, start, goal, 0.0, True,
                           mode != "gear_tdr")

    switch_speed = 0.0
    directions = []
    velocity = 0.0
    for k, (p, q) in enumerate(zip(trajectory, trajectory[1:])):
        if states[k]["gear_switch"] == "1":
            switch_speed = max(switch_speed, abs(velocity))
        next_velocity = velocity + (q[-1] - p[-1]) * p[-2]
        # Speed is affine, so ordered endpoint signs describe motion over
        # the entire interval, including a baseline's interior reversal.
        for speed in (velocity, next_velocity):
            direction = math.copysign(1, speed)
            if abs(speed) > 1e-7 and (not directions or direction != directions[-1]):
                directions.append(direction)
        velocity = next_velocity
    # Use the replayed speed signs at nodes for motion-quality reporting.
    # For hard gears, reject a missing event or a gear run that collapsed to zero travel.
    executed = len(directions) - 1
    if mode == "gear_hard" and (switch_speed > 0.02 or
            int(row["mapped_switches"]) != int(row["guide_switches"]) or
            executed != int(row["guide_switches"])):
        status = "gear_events"

    # Sample the held acceleration at the same 0.1 s intervals for every method.
    # First differences exclude the previous command and omit a partial final sample.
    times = [p[-1] for p in trajectory]
    step = 0.10
    acceleration = [trajectory[bisect.bisect_right(times, k * step) - 1][-2]
                    for k in range(math.ceil(times[-1] / step))]
    jerk = [(q - p) / step for p, q in zip(acceleration, acceleration[1:])]
    steering_rate = max(abs(float(r["omega"])) for r in states[:-1])
    values = (status, switch_speed, executed, max(map(abs, jerk), default=0),
              math.sqrt(sum(j*j for j in jerk) / max(1, len(jerk))), steering_rate)
    return guide, dict(zip(AUDIT, values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/self_h_obca_benchmark")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=1)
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

    # Predetermined start offsets along the initial heading, with the same obstacles and goal.
    tasks = [("official", number, 0) for number in range(1, 21)]
    tasks += [("gear_pressure", number, offset)
              for number in (8, 19, 20) for offset in (-1, 1)]
    geos = Geos()
    with (args.output / "attempts.csv").open("w", newline="") as attempts, \
         (args.output / "rounds.csv").open("w", newline="") as rounds:
        attempt_writer = csv.DictWriter(attempts, ["group", *GEAR_FIELDS, *AUDIT])
        round_writer = csv.DictWriter(rounds, [*KEY, *GEAR_ROUND_FIELDS])
        attempt_writer.writeheader()
        round_writer.writeheader()
        for run in range(args.repeat):
            for group, number, layout in tasks:
                case = DATA / f"Case{number}.csv"
                shift = (number + run + layout) % len(MODES)
                fixed_guide = None
                for mode in MODES[shift:] + MODES[:shift]:
                    row, stats = run_one(args, env, group, case, 0, layout, run, mode)
                    guide, independent = check_trace(args, geos, case, group, layout, run, mode, row)
                    if row.get("guide") == "1":
                        if fixed_guide is not None and fixed_guide != guide:
                            raise RuntimeError(f"Different guide for {case.name} offset {layout}")
                        fixed_guide = guide
                    row = {"group": group, **row, **independent}
                    attempt_writer.writerow(row)
                    for report in stats:
                        round_writer.writerow({**{key: row[key] for key in KEY}, **report})
                    attempts.flush()
                    rounds.flush()
                print(f"run {run + 1}/{args.repeat} {group} {case.name} {layout:+d}", flush=True)


if __name__ == "__main__":
    main()
