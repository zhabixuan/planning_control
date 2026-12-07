#!/usr/bin/env python3
"""Score the frozen software-in-the-loop parking acceptance trials."""

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path


def read(directory, name):
    with (directory / name).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def number(row, key):
    return float(row[key])


def ordered_keys(cases, repeats=3):
    return Counter((case, str(repeat)) for case in cases for repeat in range(1, repeats + 1))


def keys(rows):
    return Counter((row["case"], row["repeat"]) for row in rows)


def reached(row):
    return (
        row["result"] == "goal"
        and number(row, "time_s") <= 1.5 * number(row, "reference_duration_s") + 10 + 1e-8
        and row["observed_gears"] == row["expected_gears"]
        and number(row, "goal_position_m") <= 0.10
        and number(row, "goal_heading_deg") <= 3
        and abs(number(row, "final_speed_m_s")) <= 0.03
    )


def track_error(row):
    return (
        row["moving"] == row["aligned"]
        and int(row["moving"]) > 0
        and number(row, "rmse_lateral_m") <= 0.10
        and number(row, "rmse_heading_deg") <= 4
        and number(row, "rmse_speed_m_s") <= 0.15
    )


def ratio(count, total):
    return count / total if total else 0.0


def check_traces(directory, rows):
    missing = []
    unsafe = []
    commands = 0
    for trial in rows:
        path = f"repeat_{trial['repeat']}/{trial['case']}_dual.csv"
        if not (directory / path).is_file():
            missing.append(path)
            continue
        trace = read(directory, path)
        for row in trace:
            if row["mode"] != "0":
                continue
            commands += 1
            if (row["gear_confirmed"] != "1" or row["gear"] != row["requested_gear"]
                    or float(row["clearance"]) < 0.05):
                unsafe.append((path, row["t"]))
    return missing, unsafe, commands


def verify_stops(directory, trials, plan_case):
    failures = []
    switch_errors = []
    goal_dwells = []
    for row in trials:
        case = row["case"]
        trace = read(directory, f"repeat_{row['repeat']}/{case}_dual.csv")
        plan = read(directory, plan_case(case) + "_plan.csv")
        stops = [p for p in plan if p["gear_switch"] == "1"]
        gear_events = []
        previous_request = None
        for tick, state in enumerate(trace):
            request = state["requested_gear"]
            if request != state["gear"] and previous_request != request:
                gear_events.append(tick)
            previous_request = request
        for event, target in zip(gear_events[1:], stops):
            state = trace[event]
            dx = number(state, "x") - number(target, "x")
            dy = number(state, "y") - number(target, "y")
            position = math.hypot(dx, dy)
            heading = abs(math.degrees(math.remainder(
                number(state, "theta") - number(target, "theta"), 2 * math.pi)))
            switch_errors.append((position, heading))
            history = trace[max(event - 2, 0): event + 1]
            if position > 0.12 or heading > 4 or len(history) != 3 or any(
                sample["brake_confirmed"] != "1" or abs(number(sample, "v")) > 0.03
                for sample in history
            ):
                failures.append((case, row["repeat"], "switch pose or brake dwell"))
        if row["result"] != "goal":
            continue
        if len(gear_events) != int(row["expected_gears"]):
            failures.append((case, row["repeat"], "gear count"))
        goal = plan[-1]
        earliest = number(trace[-1], "t")
        for state in reversed(trace):
            dx = number(state, "x") - number(goal, "x")
            dy = number(state, "y") - number(goal, "y")
            heading = abs(math.degrees(math.remainder(
                number(state, "theta") - number(goal, "theta"), 2 * math.pi)))
            if (math.hypot(dx, dy) > 0.10 or heading > 3 or abs(number(state, "v")) > 0.03
                    or state["brake_confirmed"] != "1"):
                break
            earliest = number(state, "t")
        dwell = number(trace[-1], "t") - earliest
        goal_dwells.append(dwell)
        if dwell < 0.30 - 1e-8:
            failures.append((case, row["repeat"], "goal dwell"))
    return failures, switch_errors, goal_dwells


def check_fault_timing(directory, faults):
    consecutive_release_faults = {"blocked_channel", "goal_occupied", "unknown_boundary", "moving_crossing"}
    intentional_unsafe = "outside_stopping_set"
    immediate = 0
    latency = []
    reasons = []
    for row in faults:
        trace = read(directory, f"repeat_{row['repeat']}/{row['case']}.csv")
        at = next((sample for sample in trace if sample["injection"] == "1"), None)
        if at is None:
            reasons.append((row["case"], row["repeat"], "missing injection"))
            continue
        if row["case"] in consecutive_release_faults:
            # Occupancy ahead may leave earlier commands certifiable. The
            # result is checked for a complete stop and a maintained hold.
            continue
        immediate += at["command_mode"] != "0"
        latency.append(float(at["total_ms"]))
        if at["command_mode"] == "0" or float(at["total_ms"]) > 100:
            reasons.append((row["case"], row["repeat"], "takeover after one cycle"))
        if row["case"] == intentional_unsafe and at["command_mode"] != "3":
            reasons.append((row["case"], row["repeat"], "missing immediate emergency"))
    return immediate, max(latency, default=math.inf), reasons


def score(root):
    nominal_dir = root / "nominal_final"
    perturbation_dir = root / "perturbation"
    fault_dir = root / "fault"
    nominal = read(nominal_dir, "metrics.csv")
    audit = read(nominal_dir, "frozen_reference_audit.csv")
    perturbation = read(perturbation_dir, "metrics.csv")
    faults = read(fault_dir, "metrics.csv")
    perturbation_specs = read(perturbation_dir, "scenarios.csv")
    fault_specs = read(fault_dir, "scenarios.csv")
    perturbation_direction = {row["case"]: row["gear"] for row in perturbation_specs}
    eligible = [row for row in nominal if row["valid_plan"] == "1"]
    complete = [row for row in eligible if reached(row)]
    goal_keys = keys(complete)
    accuracy_passes = [row for row in audit if track_error(row) and (row["case"], row["repeat"]) in goal_keys]
    audit_by_key = {(row["case"], row["repeat"]): row for row in audit}
    freeze_consistent = keys(audit) == keys(eligible) and all(
        abs(number(row, "reference_duration_s") -
            number(audit_by_key[(row["case"], row["repeat"])], "reference_duration_s")) < 1e-6
        for row in eligible
    )
    perturbed_goals = [row for row in perturbation if reached(row)]
    perturbation_cases = [row["case"] for row in perturbation_specs if row["witness_safe"] == "1"]
    fault_passes = [row for row in faults if row["pass"] == "1"]
    regular_faults = [row for row in faults if row["case"] != "outside_stopping_set"]
    immediate, worst_fault_wall_ms, timing_errors = check_fault_timing(fault_dir, faults)
    expected_nominal = ordered_keys(f"Case{i}" for i in range(1, 21))
    expected_perturbation = ordered_keys(perturbation_cases)
    expected_faults = ordered_keys(row["case"] for row in fault_specs)
    nominal_missing, nominal_unsafe, nominal_drives = check_traces(nominal_dir, eligible)
    perturbed_missing, perturbed_unsafe, perturbed_drives = check_traces(perturbation_dir, perturbation)
    nominal_stops, switch_errors, nominal_dwells = verify_stops(nominal_dir, eligible, lambda case: case)
    perturbation_stops, _, perturbed_dwells = verify_stops(perturbation_dir, perturbation,
        lambda case: "Forward" if perturbation_direction[case] == "1" else "Reverse")
    nominal_truth = all(number(row, "clearance_m") >= 0.05 and row["result"] != "truth_sweep_failed"
                        for row in eligible)
    perturbation_truth = all(number(row, "clearance_m") >= 0.05 and row["result"] != "truth_sweep_failed"
                             for row in perturbation)
    fault_truth = all(row["truth_violation"] == "0" and number(row, "truth_clearance_m") >= 0.05
                      for row in regular_faults)
    p99 = max((number(row, "p99_ms") for row in eligible), default=math.inf)
    requests = sum(int(row["solver_requests"]) for row in eligible)
    timeouts = sum(int(row["timeouts"]) for row in eligible)
    ctest = (root / "ctest.log").read_text(encoding="utf-8")
    gates = {
        "registered_runs_complete": keys(nominal) == expected_nominal and
        len(perturbation_cases) == len(perturbation_specs) >= 10 and keys(perturbation) == expected_perturbation
        and len(fault_specs) >= 15 and keys(faults) == expected_faults and freeze_consistent,
        "geometry_and_dispatch": nominal_truth and perturbation_truth and fault_truth
        and not (nominal_missing or nominal_unsafe or perturbed_missing or perturbed_unsafe),
        "nominal_completion": ratio(len(complete), len(eligible)) >= 0.95,
        "tracking_accuracy": ratio(len(accuracy_passes), len(eligible)) >= 0.95,
        "goal_and_gear_interlocks": all(reached(row) for row in eligible + perturbation if row["result"] == "goal")
        and not (nominal_stops or perturbation_stops)
        and not any(row["result"] in {"drive_envelope_failed", "gear_dwell_failed"}
                    for row in eligible + perturbation),
        "local_recovery": ratio(len(perturbed_goals), sum(expected_perturbation.values())) >= 0.90,
        "faults_and_takeover": len(fault_passes) == sum(expected_faults.values()) and not timing_errors,
        "nominal_realtime": p99 < 100 and requests > 0 and ratio(timeouts, requests) <= 0.01,
        "component_tests": "100% tests passed, 0 tests failed" in ctest,
    }
    return {
        "decision": "PASS" if all(gates.values()) else "FAIL",
        "gates": gates,
        "nominal_total": len(nominal),
        "eligible": len(eligible),
        "goals": len(complete),
        "accuracy_passes": len(accuracy_passes),
        "planning_failures": sorted({r["case"] for r in nominal if r["valid_plan"] != "1"}),
        "perturbation_total": sum(expected_perturbation.values()),
        "perturbation_passes": len(perturbed_goals),
        "local_obstacle_goals": sum(row["case"].startswith("local_obstacle") for row in perturbed_goals),
        "fault_total": sum(expected_faults.values()),
        "fault_passes": len(fault_passes),
        "immediate_fault_trials": immediate,
        "max_immediate_tick_wall_ms": worst_fault_wall_ms,
        "stale_drive_rejections": sum(int(row["stale_drive_rejections"]) for row in faults),
        "outside_stopping_set_violations": sum(int(row["truth_violation"]) for row in faults
                                               if row["case"] == "outside_stopping_set"),
        "nominal_drive_count": nominal_drives,
        "perturbation_drive_count": perturbed_drives,
        "nominal_min_clearance_m": min(number(row, "clearance_m") for row in eligible),
        "perturbation_min_clearance_m": min(number(row, "clearance_m") for row in perturbation),
        "max_nominal_p99_ms": p99,
        "nominal_solver_requests": requests,
        "nominal_timeouts": timeouts,
        "max_rmse_lateral_m": max(number(row, "rmse_lateral_m") for row in audit),
        "max_rmse_heading_deg": max(number(row, "rmse_heading_deg") for row in audit),
        "max_rmse_speed_m_s": max(number(row, "rmse_speed_m_s") for row in audit),
        "max_goal_position_m": max(number(row, "goal_position_m") for row in complete),
        "max_goal_heading_deg": max(number(row, "goal_heading_deg") for row in complete),
        "nominal_gear_switches": len(switch_errors),
        "largest_switch_position_error_m": max((error[0] for error in switch_errors), default=None),
        "largest_switch_heading_error_deg": max((error[1] for error in switch_errors), default=None),
        "minimum_goal_brake_dwell_s": min(nominal_dwells + perturbed_dwells, default=None),
        "stop_interlock_failures": nominal_stops + perturbation_stops,
        "failed_faults": [(r["case"], r["repeat"]) for r in faults if r["pass"] != "1"],
        "failed_perturbations": [(r["case"], r["repeat"], r["result"]) for r in perturbation if not reached(r)],
        "fault_timing_errors": timing_errors,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        result = score(args.directory)
    except (FileNotFoundError, KeyError, ValueError) as error:
        print(json.dumps({"decision": "INCOMPLETE", "reason": str(error)}, ensure_ascii=False))
        return 2
    output = json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)
    (args.directory / "decision.json").write_text(output + "\n", encoding="utf-8")
    print(output)
    return 0 if result["decision"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
