#!/usr/bin/env python3
"""Audit every official Self H-OBCA repeat and plot the held-command trajectories."""

import argparse
from collections import Counter, defaultdict
import csv
import math
from pathlib import Path
from statistics import median

import numpy as np

from audit_self_h_obca_mesh import Geos, WHEELBASE, advance, audit, read_case, read_trajectory
from report_self_h_obca_cases import Case, PdfPages, Result, draw_page, plt
from run_self_h_obca_validation import DATA

MODE = "adaptive_planner"
BUDGET = 15.0
SWEEP_LABELS = {"clear": "通过", "collision": "检出碰撞", "uncertified": "未认证",
                "no_trajectory": "无轨迹"}
FLAG_LABELS = {"1": "是", "0": "否", "": "未记录"}
CASE_FIELDS = ("Case", "粗路径", "原生输出", "独立连续扫掠", "15 s 内严格交付",
               "端到端耗时（ms）", "失败阶段")


def read_guide(path):
    with path.open(newline="") as trace:
        return np.asarray([[float(r[key]) for key in ("x", "y", "theta")]
                           for r in csv.DictReader(trace) if r["kind"] == "guide"]).reshape(-1, 3)


def held_command_curve(trajectory, start):
    """Sample the same continuous controls for drawing, independently of sweep sampling."""
    if not trajectory:
        return np.empty((0, 5))
    pose, velocity = start, 0.0
    curve = [[*start, velocity, 0.0]]
    for p, q in zip(trajectory, trajectory[1:]):
        _, _, _, _, steer, acceleration, time = p
        duration = q[-1] - time
        count = max(1, math.ceil(duration / 0.05))
        curvature = math.tan(steer) / WHEELBASE
        for part in range(1, count + 1):
            dt = duration * part / count
            position = advance(pose, dt * (velocity + 0.5 * acceleration * dt), curvature)
            curve.append([*position, velocity + acceleration * dt, time + dt])
        pose, velocity = tuple(curve[-1][:3]), curve[-1][3]
    return np.asarray(curve)


def failure_stage(attempt, guide, output, sweep, audit_status, strict):
    if strict:
        return "—"
    if guide == "0":
        return "粗路径搜索"
    if attempt["timeout"] == "1" or float(attempt["total_s"]) > BUDGET:
        return "规划超时" if guide else "规划超时（阶段未记录）"
    if output == "0":
        if attempt["sweep"] in ("collision", "uncertified"):
            return "在线整车扫掠"
        return "轨迹优化或在线验收"
    if audit_status == "limits":
        return "独立回放运动限值"
    if audit_status == "replay":
        return "独立回放一致性或到位"
    if sweep in ("collision", "uncertified"):
        return "独立连续扫掠"
    return "在线验收"


def audit_attempt(root, attempt, scene, geos, obstacles):
    start, goal, _ = scene
    number = int(Path(attempt["case"]).stem.removeprefix("Case"))
    run = int(attempt["run"])
    filename = f"Case{number}_0_0_{MODE}.csv"
    path = root / "trajectories" / "official" / f"run{run}" / filename
    if not path.is_file() and attempt["timeout"] != "1":
        raise FileNotFoundError(path)
    trajectory = read_trajectory(path) if path.is_file() else []
    guide_poses = read_guide(path) if path.is_file() else np.empty((0, 3))
    guide = attempt["guide"]
    if path.is_file() and guide and (guide == "1") != bool(len(guide_poses)):
        raise ValueError(f"Guide export disagrees with attempt: {path}")
    if attempt["native"] == "1" and not trajectory:
        raise ValueError(f"Missing native output for a successful attempt: {path}")
    output = "1" if trajectory else "0"
    valid_trace = (len(trajectory) >= 2 and trajectory[0][-1] == 0.0 and
                   np.all(np.isfinite(trajectory)) and
                   all(q[-1] > p[-1] for p, q in zip(trajectory, trajectory[1:])))
    if valid_trace:
        status, subdivisions, first_interval, max_deviation = audit(
            geos, obstacles, trajectory, start, goal, 0.0, True, True)
    else:
        status = "replay" if trajectory else "no_trajectory"
        subdivisions, first_interval, max_deviation = 0, "", ""
    sweep = status if status in SWEEP_LABELS else "uncertified"
    elapsed = float(attempt["total_s"])
    timed_out = (attempt["timeout"] == "1" or elapsed > BUDGET)
    strict = (output == "1" and attempt["native"] == "1" and attempt["strict"] == "1" and
              not timed_out and status == "clear")
    return {
        "case": number, "run": run, "guide": guide, "output": output, "independent_sweep": sweep,
        "audit_detail": status, "strict": int(strict), "timeout": int(timed_out),
        "whole_ms": 1000 * elapsed, "failure_stage": failure_stage(
            attempt, guide, output, sweep, status, strict),
        "subdivisions": subdivisions, "first_problem_interval_s": first_interval,
        "max_knot_deviation": max_deviation,
    }, guide_poses, held_command_curve(trajectory, start) if valid_trace else np.empty((0, 5))


def aggregate(values):
    counts = Counter(values)
    if len(counts) == 1:
        return values[0]
    return " / ".join(f"{status} {count}/{len(values)}" for status, count in counts.items())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("--pdf", type=Path, required=True)
    parser.add_argument("--alignment-dir", type=Path)
    args = parser.parse_args()
    root = args.experiment
    require_alignment = None
    if args.alignment_dir:
        from audit_panel_alignment import require_matplotlib_panel_alignment
        require_alignment = require_matplotlib_panel_alignment
        args.alignment_dir.mkdir(parents=True, exist_ok=True)
    with (root / "attempts.csv").open(newline="") as stream:
        by_case = defaultdict(list)
        for attempt in csv.DictReader(stream):
            if attempt["group"] == "official" and attempt["mode"] == MODE:
                by_case[attempt["case"]].append(attempt)

    geos = Geos()
    selected, reports, table = [], [], []
    for number in range(1, 21):
        name = f"Case{number}.csv"
        attempts = sorted(by_case[name], key=lambda row: int(row["run"]))
        if [int(row["run"]) for row in attempts] != [0, 1, 2]:
            raise ValueError(f"{name} requires exactly three runs")
        start, goal, polygons = scene = read_case(DATA / name)
        with geos.obstacle_map(polygons) as obstacles:
            reviewed = [audit_attempt(root, row, scene, geos, obstacles) for row in attempts]
        middle, guide, curve = sorted(reviewed, key=lambda entry: entry[0]["whole_ms"])[1]
        rows = [result for result, _, _ in reviewed]
        reports.extend(rows)
        table.append((
            number, aggregate([FLAG_LABELS[r["guide"]] for r in rows]),
            aggregate([FLAG_LABELS[r["output"]] for r in rows]),
            aggregate([SWEEP_LABELS[r["independent_sweep"]] for r in rows]),
            aggregate([FLAG_LABELS[str(r["strict"])] for r in rows]),
            f'{middle["whole_ms"]:.2f}', aggregate([r["failure_stage"] for r in rows]),
        ))
        selected.append(Result(number, Case.read(DATA / name), np.asarray(start), np.asarray(goal),
                               [np.asarray(p) for p in polygons], guide, curve, middle["whole_ms"],
                               bool(middle["timeout"]), bool(middle["strict"]), None, None,
                               sweep_status=middle["independent_sweep"]))

    with (root / "independent_replay.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, reports[0].keys())
        writer.writeheader()
        writer.writerows(reports)
    with (root / "per_case.csv").open("w", newline="") as stream:
        csv.writer(stream).writerows([CASE_FIELDS, *table])

    args.pdf.parent.mkdir(parents=True, exist_ok=True)
    title = "Self H-OBCA | TPCAP2022 independent held-command sweep"
    with PdfPages(args.pdf, metadata={"Title": title}) as pdf:
        for first in range(0, len(selected), 4):
            manifest = args.alignment_dir / f"page_{first//4+1}.json" if args.alignment_dir else None
            fig = draw_page(selected[first:first+4], 2, 2, (11, 8.4),
                            f"Cases {first+1:02}-{first+4:02}", BUDGET, manifest,
                            require_alignment, control_replay=True)
            pdf.savefig(fig)
            plt.close(fig)
    manifest = args.alignment_dir / "overview.json" if args.alignment_dir else None
    fig = draw_page(selected, 5, 4, (15.7, 16.8), "Cases 01–20", BUDGET, manifest,
                    require_alignment, control_replay=True)
    fig.savefig(root / "trajectories_overview.png", dpi=300)
    plt.close(fig)
    durations = [r.ms for r in selected]
    print(f"All-case median / P95: {median(durations):.2f} / {np.percentile(durations, 95):.2f} ms")
    print(f"Timeouts: {sum(r['timeout'] for r in reports)}/{len(reports)} attempts")
    print("Strict per run:", {run: sum(r["strict"] for r in reports if r["run"] == run)
                             for run in range(3)})
    print("Independent sweep:", dict(Counter(r["independent_sweep"] for r in reports)))


if __name__ == "__main__":
    main()
