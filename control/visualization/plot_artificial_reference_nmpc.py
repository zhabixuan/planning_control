#!/usr/bin/env python3
"""Render nonblank, data-bounded diagnostics for the paper-based controller."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon


ROOT = Path(__file__).resolve().parents[2]
VEHICLE_REAR = 0.929
VEHICLE_FRONT = 2.80 + 0.96
VEHICLE_HALF_WIDTH = 1.942 / 2.0


def read_numeric_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"empty tracking file: {path}")
    return {key: np.asarray([float(row[key]) for row in rows]) for key in rows[0]}


def read_obstacles(path: Path) -> list[np.ndarray]:
    grouped: dict[int, list[tuple[int, float, float]]] = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            grouped.setdefault(int(row["obstacle"]), []).append(
                (int(row["vertex"]), float(row["x"]), float(row["y"]))
            )
    return [
        np.asarray([(x, y) for _, x, y in sorted(grouped[index])])
        for index in sorted(grouped)
    ]


def read_planning_paths(path: Path) -> tuple[np.ndarray, np.ndarray]:
    coarse: list[tuple[float, float]] = []
    optimized: list[tuple[float, float]] = []
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row["kind"] == "coarse":
                coarse.append((float(row["x"]), float(row["y"])))
            elif row["kind"] == "optimized":
                optimized.append((float(row["x"]), float(row["y"])))
    if not coarse or not optimized:
        raise ValueError(f"missing coarse or optimized path: {path}")
    return np.asarray(coarse), np.asarray(optimized)


def read_case_status(path: Path) -> bool:
    """Return whether the controller completed the full planned trajectory."""
    with path.open(newline="") as stream:
        row = next(csv.DictReader(stream))
    return int(row["solver_completed"]) == 1


def physical(values: np.ndarray, limit: float = 1.0e6) -> np.ndarray:
    """Hide solver sentinels such as 1e19 without altering the raw CSV log."""
    clean = values.astype(float, copy=True)
    clean[~np.isfinite(clean) | (np.abs(clean) > limit)] = np.nan
    return clean


def vehicle_polygon(x: float, y: float, theta: float) -> np.ndarray:
    local = np.asarray(
        [
            [-VEHICLE_REAR, -VEHICLE_HALF_WIDTH],
            [VEHICLE_FRONT, -VEHICLE_HALF_WIDTH],
            [VEHICLE_FRONT, VEHICLE_HALF_WIDTH],
            [-VEHICLE_REAR, VEHICLE_HALF_WIDTH],
        ]
    )
    rotation = np.asarray(
        [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]]
    )
    return local @ rotation.T + np.asarray([x, y])


def render_case(results: Path, plans: Path, case_id: int) -> Path:
    values = read_numeric_csv(results / f"Case{case_id}_tracking.csv")
    obstacles = read_obstacles(results / f"Case{case_id}_obstacles.csv")
    coarse, optimized = read_planning_paths(plans / f"Case{case_id}.csv")
    completed = read_case_status(results / f"Case{case_id}_summary.csv")
    figure, axes = plt.subplots(2, 2, figsize=(14.2, 10.2), constrained_layout=True)
    path_axis, error_axis, control_axis, safety_axis = axes.flat

    for index, polygon in enumerate(obstacles):
        path_axis.add_patch(
            Polygon(
                polygon,
                closed=True,
                facecolor="#475569",
                edgecolor="#0f172a",
                alpha=0.68,
                label="Irregular obstacle" if index == 0 else None,
            )
        )
    path_axis.plot(coarse[:, 0], coarse[:, 1], ":", color="#7c3aed",
                   linewidth=1.6, label="Hybrid A* path")
    path_axis.plot(optimized[:, 0], optimized[:, 1], "--", color="#64748b",
                   linewidth=2.0, label="Optimized trajectory")
    path_axis.plot(
        values["artificial_x"], values["artificial_y"], color="#d946ef",
        linewidth=1.2, alpha=0.75, label="Online artificial reference",
    )
    path_axis.plot(
        values["actual_x"], values["actual_y"], color="#0284c7",
        linewidth=2.6, label="Tracked trajectory",
    )
    footprint_indices = np.unique(
        np.linspace(0, len(values["time"]) - 1, min(8, len(values["time"]))).astype(int)
    )
    for counter, index in enumerate(footprint_indices):
        path_axis.add_patch(
            Polygon(
                vehicle_polygon(
                    values["actual_x"][index],
                    values["actual_y"][index],
                    values["actual_theta"][index],
                ),
                closed=True,
                facecolor="#38bdf8",
                edgecolor="#0369a1",
                alpha=0.13,
                linewidth=0.9,
                label="Vehicle footprint" if counter == 0 else None,
            )
        )
    path_axis.scatter(
        [values["actual_x"][0], values["actual_x"][-1]],
        [values["actual_y"][0], values["actual_y"][-1]],
        c=["#16a34a", "#dc2626"], s=45, zorder=5,
    )
    all_x = [values["actual_x"], values["artificial_x"], coarse[:, 0], optimized[:, 0]]
    all_y = [values["actual_y"], values["artificial_y"], coarse[:, 1], optimized[:, 1]]
    all_x.extend(polygon[:, 0] for polygon in obstacles)
    all_y.extend(polygon[:, 1] for polygon in obstacles)
    xmin, xmax = min(np.min(x) for x in all_x), max(np.max(x) for x in all_x)
    ymin, ymax = min(np.min(y) for y in all_y), max(np.max(y) for y in all_y)
    padding = max(1.0, 0.07 * max(xmax - xmin, ymax - ymin))
    path_axis.set(xlim=(xmin - padding, xmax + padding), ylim=(ymin - padding, ymax + padding))
    path_axis.set_aspect("equal", adjustable="box")
    path_axis.set_title("Hybrid A*, optimized trajectory, and closed-loop tracking")
    path_axis.set_xlabel("x [m]")
    path_axis.set_ylabel("y [m]")
    path_axis.grid(alpha=0.18)
    path_axis.legend(loc="best", fontsize=8)

    time = values["time"]
    error_axis.plot(time, physical(values["position_error"]), color="#2563eb", label="Position error [m]")
    error_axis.plot(time, np.abs(physical(values["heading_error"])), color="#f97316", label="|Heading error| [rad]")
    error_axis.set_title("Closed-loop tracking error")
    error_axis.set_xlabel("time [s]")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    control_axis.plot(time, values["linear_velocity"], color="#0f766e", label="v [m/s]")
    control_axis.plot(time, values["angular_velocity"], color="#7c3aed", label="ω [rad/s]")
    control_axis.axhline(0.3, color="#0f766e", linestyle=":", linewidth=1)
    control_axis.axhline(-0.3, color="#0f766e", linestyle=":", linewidth=1)
    control_axis.axhline(0.105, color="#7c3aed", linestyle=":", linewidth=1)
    control_axis.axhline(-0.105, color="#7c3aed", linestyle=":", linewidth=1)
    control_axis.set_title("Applied controls and paper bounds")
    control_axis.set_xlabel("time [s]")
    control_axis.grid(alpha=0.25)
    control_axis.legend()

    safety_axis.plot(time, physical(values["clearance"]), color="#16a34a", label="Measured clearance [m]")
    safety_axis.plot(
        time, physical(values["predicted_clearance"]), color="#84cc16", alpha=0.75,
        label="Minimum predicted clearance [m]",
    )
    safety_axis.axhline(0.30, color="#dc2626", linestyle="--", label="$d_{min}=0.30$ m")
    solve_axis = safety_axis.twinx()
    solve_axis.plot(time, physical(values["solve_ms"]), color="#334155", alpha=0.35, label="IPOPT solve time [ms]")
    solve_axis.axhline(100.0, color="#334155", linestyle=":", linewidth=1)
    safety_axis.set_title("Explicit collision constraint and computation")
    safety_axis.set_xlabel("time [s]")
    safety_axis.set_ylabel("clearance [m]")
    solve_axis.set_ylabel("solve time [ms]")
    safety_axis.grid(alpha=0.25)
    lines1, labels1 = safety_axis.get_legend_handles_labels()
    lines2, labels2 = solve_axis.get_legend_handles_labels()
    safety_axis.legend(lines1 + lines2, labels1 + labels2, fontsize=8, loc="best")

    figure.suptitle(
        f"ParkingBenchmarkCases Case {case_id} - Artificial-reference terminal-free NMPC"
        + ("" if completed else " (partial: solver stopped)"),
        fontsize=15,
    )
    destination = results / f"Case{case_id}_artificial_reference_nmpc.svg"
    figure.savefig(destination, format="svg", dpi=150)
    figure.savefig(destination.with_suffix(".png"), dpi=160)
    plt.close(figure)
    return destination


def write_index(results: Path, rendered: list[tuple[int, Path]]) -> None:
    cards = "\n".join(
        f'<section><h2>Case {case_id} — '
        f'{"complete" if read_case_status(results / f"Case{case_id}_summary.csv") else "partial (solver stopped)"}'
        f'</h2><img src="{path.name}" alt="Case {case_id} tracking visualization"></section>'
        for case_id, path in rendered
    )
    (results / "index.html").write_text(
        "<!doctype html><meta charset='utf-8'><title>Artificial-reference NMPC</title>"
        "<style>body{font-family:system-ui;margin:24px;background:#f1f5f9;color:#0f172a}"
        "section{background:white;padding:16px;margin:18px 0;border-radius:12px;box-shadow:0 2px 8px #0002}"
        "img{display:block;width:100%;height:auto}h1{font-size:24px}h2{font-size:18px}</style>"
        "<h1>Artificial-reference terminal-free NMPC - ParkingBenchmarkCases</h1>" + cards,
        encoding="utf-8",
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--results", type=Path, default=ROOT / "output" / "artificial_reference_nmpc")
    parser.add_argument("--plans", type=Path, default=ROOT / "output" / "parking_benchmark_hybrid_a_star")
    parser.add_argument("--cases", nargs="*", type=int)
    args = parser.parse_args()
    case_ids = args.cases
    if not case_ids:
        case_ids = sorted(
            int(path.stem.removeprefix("Case").removesuffix("_tracking"))
            for path in args.results.glob("Case*_tracking.csv")
        )
    rendered = [(case_id, render_case(args.results, args.plans, case_id)) for case_id in case_ids]
    write_index(args.results, rendered)
    print("\n".join(str(path) for _, path in rendered))


if __name__ == "__main__":
    main()
