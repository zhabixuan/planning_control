#!/usr/bin/env python3
"""Summarize paired tracking runs and independent prediction diagnostics."""

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path


def read(path):
    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    if any(None in row for row in rows):
        raise ValueError(f"misaligned CSV columns in {path}")
    return rows


def value(row, key):
    text = row.get(key)
    return float(text) if text else None


def finite(values):
    return [v for v in values if v is not None and math.isfinite(v)]


def percentile(samples, fraction):
    values = sorted(samples)
    return values[max(0, math.ceil(len(values) * fraction) - 1)] if values else None


def error_stats(samples):
    if not samples:
        return {"n": 0}
    total_time = sum(dt for dt, _ in samples)
    ordered = sorted((abs(error), dt) for dt, error in samples)
    position = 0.0
    p95 = ordered[-1][0]
    for error, dt in ordered:
        position += dt
        if position >= 0.95 * total_time:
            p95 = error
            break
    return {
        "n": len(samples),
        "rmse": math.sqrt(sum(dt * error * error for dt, error in samples) / total_time),
        "p95": p95,
        "max": ordered[-1][0],
    }


def pose(row, prefix):
    fields = ("x", "y", "theta", "v")
    values = tuple(value(row, prefix + k) for k in fields)
    return values if len(finite(values)) == len(fields) else None


def errors(actual, ref):
    dx, dy = actual[0] - ref[0], actual[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return (dx * c + dy * s, -dx * s + dy * c,
            math.degrees(math.remainder(actual[2] - ref[2], 2 * math.pi)), actual[3] - ref[3])


def tracking(rows):
    names = ("along_m", "lateral_m", "heading_deg", "speed_m_s")
    samples = {name: [[] for _ in names] for name in ("truth_frozen", "truth_artificial", "artificial_frozen")}
    for curr, nxt in zip(rows, rows[1:]):
        dt = float(nxt["t"]) - float(curr["t"])
        if dt <= 0 or abs(float(curr["v"])) <= 0.03:
            continue
        truth, fixed, artificial = pose(curr, ""), pose(curr, "frozen_"), pose(curr, "art_")
        for name, x, y in (("truth_frozen", truth, fixed), ("truth_artificial", truth, artificial),
                           ("artificial_frozen", artificial, fixed)):
            if x is not None and y is not None:
                for j, error in enumerate(errors(x, y)):
                    samples[name][j].append((dt, error))
    return {name: {dimension: error_stats(component) for dimension, component in zip(names, groups)}
            for name, groups in samples.items()}


def brake_stats(rows):
    episodes, jerks = [], []
    episode = None
    dt_stationary = 0.0
    for old, curr in zip(rows, rows[1:]):
        dt = float(curr["t"]) - float(old["t"])
        if dt <= 0:
            continue
        if abs(float(old["v"])) <= 0.03:
            dt_stationary += dt
        jerk = abs(float(curr["a"]) - float(old["a"])) / dt
        jerks.append((jerk, curr["mode"] == "0" and old["mode"] == "0"))
        fallback = curr["mode"] in ("1", "3") and curr.get("controller_state") in ("5", "6", "7")
        old_fallback = old["mode"] in ("1", "3") and old.get("controller_state") in ("5", "6", "7")
        if fallback and not old_fallback and episode is None:
            episode = {"time_s": float(curr["t"]), "distance_m": 0.0, "source": curr["source"],
                       "reason": curr["reason"], "stopped": False}
            continue
        if episode is None:
            continue
        episode["distance_m"] += math.hypot(float(curr["x"]) - float(old["x"]),
                                            float(curr["y"]) - float(old["y"]))
        if abs(float(curr["v"])) <= 0.03 or curr["mode"] == "0":
            episode["stopped"] = abs(float(curr["v"])) <= 0.03
            episodes.append(episode)
            episode = None
    if episode:
        episodes.append(episode)
    return {
        "fallback_events": episodes,
        "stationary_s": dt_stationary,
        "jerk_peak_m_s3": max((j for j, _ in jerks), default=0.0),
        "drive_jerk_peak_m_s3": max((j for j, drive in jerks if drive), default=0.0),
    }


def observation_error(rows):
    raw, estimated = [], []
    for row in rows:
        x = float(row["x"])
        y = float(row["y"])
        for values, prefix in ((raw, "raw_feedback_"), (estimated, "feedback_")):
            mx, my = value(row, prefix + "x"), value(row, prefix + "y")
            if mx is not None and my is not None:
                values.append((mx - x) ** 2 + (my - y) ** 2)
    return {"raw_m": math.sqrt(sum(raw) / len(raw)) if raw else None,
            "used_m": math.sqrt(sum(estimated) / len(estimated)) if estimated else None}


def analyze(folder, result):
    post = f"repeat_{result['repeat']}"
    trace = f"{result['case']}_{result['mode']}.csv"
    path = folder / post / trace
    if not path.exists():
        path = folder / trace
    if not path.exists():
        return None
    rows = read(path)
    latency = finite(value(row, "total_ms") + (value(row, "dispatch_ms") or 0.0) for row in rows)
    attempted = [r for r in rows if r["solver_attempted"] == "1"]
    accepted = [r for r in rows if r["mode"] == "0" and r["source"] == "1"]
    node_gaps = [r for r in rows if value(r, "rejected_node_gap_m") is not None]
    step_rejected = sum(float(row["rejected_node_gap_m"]) >= float(row["geometry_required_m"])
                        for row in node_gaps)
    component_p95 = {}
    for name in ("reference_ms", "assembly_ms", "solve_ms", "verify_ms", "dispatch_ms"):
        stream = attempted if name in ("assembly_ms", "solve_ms") else rows
        component_p95[name] = percentile(finite(value(r, name) for r in stream), 0.95)
    component_p95["solve_after_assembly_ms"] = percentile([
        max(0.0, value(r, "solve_ms") - value(r, "assembly_ms"))
        for r in attempted if value(r, "assembly_ms") is not None and value(r, "solve_ms") is not None
    ], 0.95)
    return {
        "case": result["case"], "repeat": int(result["repeat"]), "mode": result["mode"],
        "result": result["result"], "time_s": value(result, "time_s"),
        "final_position_m": value(result, "goal_position_m"),
        "final_heading_deg": value(result, "goal_heading_deg"),
        "final_speed_m_s": value(result, "final_speed_m_s"),
        "truth_clearance_m": next(iter(finite([value(result, "clearance_m")])), None),
        "drives": int(result["drives"]),
        "ticks": len(rows),
        "p50_ms": percentile(latency, 0.50), "p95_ms": percentile(latency, 0.95),
        "p99_ms": percentile(latency, 0.99), "max_ms": max(latency, default=0.0),
        "phase_p95_ms": component_p95,
        "requests": len(attempted),
        "timeout_requests": sum(r["timeout"] == "1" for r in attempted),
        "warm_seed_attempts": sum(r.get("warm_started") == "1" for r in attempted),
        "geometry_checks_max": max(finite(value(r, "geometry_rows") for r in accepted), default=0.0),
        "max_a_m_s2": max(abs(float(r["a"])) for r in rows),
        "max_eta_rad_s": max(abs(float(r["eta"])) for r in rows),
        "max_drive_a_m_s2": max((abs(float(r["a"])) for r in rows if r["mode"] == "0"), default=0.0),
        "max_drive_eta_rad_s": max((abs(float(r["eta"])) for r in rows if r["mode"] == "0"), default=0.0),
        "saturated_activation_ticks": sum(r.get("actuator_saturated") == "1" for r in rows),
        "replay_uncertified_checks": sum(int(r.get("uncertified") or 0) for r in rows),
        "replay_collision_or_margin_checks": sum(int(r.get("collision_checks") or 0) for r in rows),
        "obstacle_witness_ticks": sum(bool(r.get("witness_id")) for r in rows),
        "geometry_node_compares": len(node_gaps), "geometry_node_pass_sweep_reject": step_rejected,
        "geometry_node_pass_sweep_reject_branches": {
            branch: sum(r.get("node_branch") == branch and
                        float(r["rejected_node_gap_m"]) >= float(r["geometry_required_m"]) for r in node_gaps)
            for branch in ("actual", "artificial")
        },
        "accepted_constraint_residual_max": {
            name: max(finite(value(r, name) for r in accepted), default=None)
            for name in ("actual_residual", "artificial_residual", "geometry_violation", "jerk_violation")
        },
        "gears": int(result["observed_gears"]), "expected_gears": int(result["expected_gears"]),
        "tracking": tracking(rows), "pose_observation_rmse": observation_error(rows),
        "reason": result["reason"],
        **brake_stats(rows),
    }


def summarize(trials):
    samples = defaultdict(list)
    for group, trial in trials:
        samples[group, trial["mode"]].append(trial)
    result = []
    for (group, mode), runs in sorted(samples.items()):
        local = [r for r in runs if r["case"].startswith("local_obstacle")]
        result.append({
            "group": group, "mode": mode, "trials": len(runs),
            "goals": sum(r["result"] == "goal" for r in runs),
            "local_trials": len(local), "local_goals": sum(r["result"] == "goal" for r in local),
            "local_max_p99_ms": max((r["p99_ms"] for r in local), default=None),
            "truth_failures": sum(r["result"] == "truth_sweep_failed" for r in runs),
            "safe_stops_without_goal": sum(r["result"] in ("replan", "emergency_stopped") and
                                          abs(r["final_speed_m_s"]) <= 0.03 for r in runs),
            "drive_ratio": sum(r["drives"] for r in runs) / sum(r["ticks"] for r in runs),
            "max_p99_ms": max(r["p99_ms"] for r in runs),
            "min_truth_clearance_m": min(finite(r["truth_clearance_m"] for r in runs), default=None),
            "warm_seed_attempts": sum(r["warm_seed_attempts"] for r in runs),
            "solver_requests": sum(r["requests"] for r in runs),
            "timeout_requests": sum(r["timeout_requests"] for r in runs),
            "fallback_events": sum(len(r["fallback_events"]) for r in runs),
            "fallback_full_stop": sum(e["stopped"] for r in runs for e in r["fallback_events"]),
            "nodes_ok_sweep_reject": sum(r["geometry_node_pass_sweep_reject"] for r in runs),
            "uncertified_checks": sum(r["replay_uncertified_checks"] for r in runs),
            "violation_checks": sum(r["replay_collision_or_margin_checks"] for r in runs),
        })
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("groups", nargs="+")
    args = parser.parse_args()
    trials = []
    for group in args.groups:
        folder = args.root / group
        for result in read(folder / "metrics.csv"):
            trial = analyze(folder, result)
            if trial is not None:
                trials.append((group, trial))
    summary = summarize(trials)
    (args.root / "diagnostic_trials.json").write_text(
        json.dumps([dict(group=g, **row) for g, row in trials], indent=2, ensure_ascii=False,
                   allow_nan=False) + "\n", encoding="utf-8")
    (args.root / "diagnostic_groups.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    with (args.root / "diagnostic_groups.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=summary[0].keys())
        writer.writeheader()
        writer.writerows(summary)
    for r in summary:
        print(f"{r['group']:20} {r['mode']:6} {r['goals']}/{r['trials']} goal "
              f"{r['safe_stops_without_goal']} stops {r['max_p99_ms']:6.2f} ms max P99 "
              f"{r['nodes_ok_sweep_reject']} node-only approvals")


if __name__ == "__main__":
    main()
