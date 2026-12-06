#!/usr/bin/env python3
"""Run the Self H-OBCA TPCAP2022 benchmark with a single CPU."""
import argparse
import csv
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "datasets/TPCAP2022/cases"
FIELDS = (
    "case remote layout run mode guide native knot_clear strict timeout sweep limits expanded "
    "guide_points obstacles full_pairs peak_pairs added_pairs fallbacks status nlp_defect node_clearance "
    "load_s search_s solve_s replay_s total_s screening_s node_check_s goal_m goal_rad goal_speed "
    "swept_lower_m replay_deviation_m maneuver_s probe_full probe_v2p tp_overlaps tp_constraints tp_stages"
).split()
PLANNER_FIELDS = [*FIELDS, "resampled_retry"]
MESH_FIELDS = FIELDS + (
    "initial_knots final_knots refinement_rounds sweep_subdivisions collision_intervals "
    "uncertified_intervals first_delivery_s replay_heading_deviation replay_speed_deviation "
    "initial_witnesses message"
).split()
ROUND_FIELDS = (
    "round active_pairs reference_conflicts geometric_duals jacobian_nnz hessian_nnz "
    "assembly_s ipopt_s status fallback"
).split()
GEAR_FIELDS = PLANNER_FIELDS + (
    "guide_switches mapped_switches temporal_retries initial_knots final_knots "
    "seed_defect_m seed_defect_rad seed_defect_mps native_goal_m native_goal_rad "
    "native_goal_speed seed_durations_s message"
).split()
GEAR_ROUND_FIELDS = [*ROUND_FIELDS, "iterations"]
GUIDE_FIELDS = PLANNER_FIELDS + (
    "first_delivery_s candidates delivered_candidate delivered_attempt first_failure search_message message"
).split()
GUIDE_CANDIDATE_FIELDS = (
    "candidate attempt expanded reverse_entry guide_s clearance_m budget_s solve_s accepted "
    "failure obstacle reason gears corridor switches message"
).split()
INTEGRATED_ROUND_FIELDS = [*ROUND_FIELDS, "full_pairs"]


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/self_h_obca_benchmark")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--budget", type=float, default=5.0)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpu", type=int, default=min(os.sched_getaffinity(0)))
    parser.add_argument("--group", choices=["all", "official", "planner", "adaptive_planner",
                                           "stress", "stress_holdout", "thin", "angles"], default="all")
    parser.add_argument("--acceptance", action="store_true",
                        help="Use the production planner for the paired improvement-1 checks.")
    limits = parser.add_mutually_exclusive_group()
    limits.add_argument("--cdc2018-limits", action="store_true",
                        help="Use CDC 2018 limits with the official TPCAP body geometry.")
    limits.add_argument("--tpcap-competition-limits", action="store_true",
                        help="Use the TPCAP limits reported in TPCKC Table I.")
    parser.add_argument("--resume", action="store_true",
                        help="Continue the same experiment without repeating recorded attempts.")
    parser.add_argument("--trajectories", action="store_true",
                        help="Export guide and optimized state/control samples from the first run.")
    parser.add_argument("--export-every-run", action="store_true",
                        help="Export guide and optimized samples for every run.")
    args = parser.parse_args()
    if args.export_every_run:
        args.trajectories = True
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if args.acceptance and args.group not in ("official", "stress", "stress_holdout", "thin"):
        parser.error("--acceptance requires --group official, stress, stress_holdout, or thin")
    return args


def experiments(group, acceptance=False):
    candidate = "planner" if acceptance else "cumulative"
    obca = ("a0", "full", "fixed", candidate)
    if group in ("planner", "adaptive_planner"):
        for i in range(1, 21):
            yield "official", DATA / f"Case{i}.csv", 0, 0, (group,)
    if group in ("all", "official"):
        for i in range(1, 21):
            methods = (*obca, "tpckc")
            if acceptance:
                methods = obca if 4 <= i <= 6 else ("a0", candidate)
            yield "official", DATA / f"Case{i}.csv", 0, 0, methods
    if group in ("all", "stress", "stress_holdout"):
        families = [DATA / f"Case{i}.csv" for i in (4, 5, 6)] + ["open1", "open2", "open3"]
        for base in families:
            if group != "stress_holdout":
                for count in (16, 32):
                    for layout in (0, 1):
                        yield "stress", base, count, layout, obca[1:]
            if group != "stress":
                for layout in (2, 3):
                    yield "stress_holdout", base, 24, layout, obca[1:]
    if group in ("all", "thin"):
        for i in range(1, 5):
            yield "thin", f"thin{i}", 0, 0, ("cumulative_probe", "tpckc_probe", candidate, "tpckc")
    if group in ("all", "angles"):
        for i in (4, 14, 19):
            for layout in (1, -1):
                yield "angles", DATA / f"Case{i}.csv", 0, layout, ("full", "cumulative")


def run_one(args, env, group, case, remote, layout, run, mode):
    cmd = [str(args.binary.resolve()), mode, str(case), str(args.budget), str(remote),
           str(layout), str(run), group]
    if args.cdc2018_limits:
        cmd.append("--cdc2018-limits")
    if args.tpcap_competition_limits:
        cmd.append("--tpcap-competition-limits")
    clearance = getattr(args, "clearance", 0.0)
    if clearance:
        cmd.append(f"--clearance={clearance}")
    every_run = getattr(args, "export_every_run", False)
    if args.trajectories and (run == 0 or every_run):
        directory = args.output / "trajectories" / group
        if every_run:
            directory /= f"run{run}"
        directory.mkdir(parents=True, exist_ok=True)
        cmd.append(str(directory / f"{Path(case).stem}_{remote}_{layout}_{mode}.csv"))
    # Allow time to unwind after the shared planning deadline.
    try:
        proc = subprocess.run(cmd, env=env, capture_output=True, text=True,
                              timeout=args.budget + 0.5, check=True)
    except subprocess.TimeoutExpired:
        row = dict(zip(FIELDS[:5], (Path(case).name, remote, layout, run, mode)))
        row.update(native=0, strict=0, timeout=1, sweep="not_checked", total_s=args.budget + 0.5)
        return row, []
    except subprocess.CalledProcessError as error:
        raise RuntimeError(f"{cmd}: {error.stderr}") from error
    # Keep the final summary and numbered round records. Some native solvers
    # write an IPOPT banner even with their iteration log disabled.
    content = list(csv.reader(proc.stdout.splitlines()))
    start = next((i for i, fields in enumerate(content)
                  if fields and fields[0] == Path(case).name), None)
    if start is None:
        raise RuntimeError(f"No benchmark result for {cmd}: {proc.stdout}")
    result, *rounds = content[start:]
    round_fields = ROUND_FIELDS
    if mode.startswith("gear_"):
        fields = GEAR_FIELDS
        round_fields = GEAR_ROUND_FIELDS
    elif mode.startswith("guide_"):
        fields = GUIDE_FIELDS
        candidates = [r[1:] for r in rounds if r and r[0] == "guide"]
        if len(result) != len(fields) or any(len(r) != len(GUIDE_CANDIDATE_FIELDS) for r in candidates):
            raise RuntimeError(f"Unexpected guide benchmark output for {cmd}")
        return dict(zip(fields, result)), [dict(zip(GUIDE_CANDIDATE_FIELDS, r)) for r in candidates]
    elif mode.startswith(("mesh_", "integrated_")):
        fields = MESH_FIELDS
        if mode.startswith("integrated_"):
            round_fields = INTEGRATED_ROUND_FIELDS
    else:
        fields = PLANNER_FIELDS if mode in ("planner", "adaptive_planner") else FIELDS
    if len(result) != len(fields) or any(len(r) != len(round_fields) for r in rounds):
        raise RuntimeError(f"Unexpected benchmark output for {cmd}")
    row = dict(zip(fields, result))
    return row, [dict(zip(round_fields, r)) for r in rounds]


def main():
    args = parse_args()
    os.sched_setaffinity(0, {args.cpu})
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               MKL_NUM_THREADS="1", BLIS_NUM_THREADS="1")
    args.output.mkdir(parents=True, exist_ok=True)
    attempts_path = args.output / "attempts.csv"
    rounds_path = args.output / "rounds.csv"
    key_fields = ["group", *FIELDS[:5]]
    planner_group = args.group in ("planner", "adaptive_planner")
    header = ["group", *(PLANNER_FIELDS if planner_group or args.acceptance else FIELDS)]
    completed = set()
    if args.resume:
        with attempts_path.open(newline="") as stream:
            saved = csv.DictReader(stream)
            if saved.fieldnames != header or not rounds_path.is_file():
                raise ValueError("Output files do not match the requested experiment")
            for row in saved:
                key = tuple(row[field] for field in key_fields)
                if key in completed or row["total_s"] in (None, ""):
                    raise ValueError(f"Duplicate or incomplete saved attempt: {key}")
                completed.add(key)
    mode = "a" if args.resume else "w"
    with attempts_path.open(mode, newline="") as attempts, rounds_path.open(mode, newline="") as rounds:
        summary = csv.DictWriter(attempts, header)
        detail = csv.DictWriter(rounds, [*key_fields, *ROUND_FIELDS])
        if not args.resume:
            summary.writeheader()
            detail.writeheader()
        work = list(experiments(args.group, args.acceptance))
        for run in range(args.repeat):
            for case_index, (group, case, remote, layout, methods) in enumerate(work):
                # Rotate method order across cases and repetitions.
                shift = (case_index + run) % len(methods)
                for mode in methods[shift:] + methods[:shift]:
                    if mode == "tpckc" and group == "official" and run > 0:
                        continue
                    key = (group, Path(case).name, str(remote), str(layout), str(run), mode)
                    if key in completed:
                        continue
                    row, stats = run_one(args, env, group, case, remote, layout, run, mode)
                    summary.writerow({"group": group, **row})
                    details = {key: row[key] for key in FIELDS[:5]}
                    for stat in stats:
                        detail.writerow({"group": group, **details, **stat})
                    attempts.flush()
                    rounds.flush()
                print(f"{run + 1}/{args.repeat} {group} {Path(case).name} +{remote} ({layout})",
                      flush=True)


if __name__ == "__main__":
    main()
