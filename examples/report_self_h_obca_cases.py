#!/usr/bin/env python3
"""Summarize and plot the official TPCAP2022 Self H-OBCA runs."""

import argparse
from collections import defaultdict
from dataclasses import dataclass
import csv
from math import atan2, ceil, cos, hypot, sin
from pathlib import Path
from statistics import median
import sys

import matplotlib as mpl
mpl.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, PathPatch, Polygon
from matplotlib.path import Path as PolygonPath
from matplotlib.ticker import MaxNLocator
from matplotlib.transforms import Bbox
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "datasets/TPCAP2022"
sys.path.insert(0, str(DATA))
from official_viewer import Case

DEFAULT_SOURCE = ROOT / "output/self_h_obca_improvement1_tpcap2022"
GUIDE = "#AC471E"
OPTIMIZED = "#1466A6"
START = "#267355"
GOAL = "#655299"
CONTACT = "#BC2749"
OBSTACLE = "#DADFE3"
INK = "#192B3B"
MAX_BODY_STEP = 0.005

mpl.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "Arial", "Liberation Sans"],
    "font.size": 9,
    "axes.labelsize": 8,
    "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5,
    "axes.linewidth": 0.65,
    "axes.edgecolor": "#9CA8B2",
    "pdf.fonttype": 42,
    "svg.fonttype": "none",
    "figure.facecolor": "white",
    "savefig.facecolor": "white",
    "legend.frameon": False,
})


@dataclass
class Contact:
    pose: np.ndarray
    time: float
    interval: int
    obstacle: int


@dataclass
class Result:
    case: int
    scene: Case
    start: np.ndarray
    goal: np.ndarray
    obstacles: list
    guide: np.ndarray
    trajectory: np.ndarray
    ms: float
    timeout: bool
    replay: bool
    terminal: tuple | None
    contact: Contact | None
    sweep_status: str | None = None

    @property
    def arrived_clear(self):
        return self.terminal is not None and self.contact is None and all(
            error <= limit for error, limit in zip(self.terminal, (0.10, 0.05, 0.10)))


def angle_difference(target, origin):
    angle = target - origin
    return atan2(sin(angle), cos(angle))


def path(polygon):
    return PolygonPath(np.vstack((polygon, polygon[0])))


def first_interior_contact(trajectory, obstacles, vehicle):
    """Check interpolated node poses against the original ordered polygons."""
    paths = [path(vertices) for vertices in obstacles]
    lower = np.array([vertices.min(axis=0) for vertices in obstacles])
    upper = np.array([vertices.max(axis=0) for vertices in obstacles])
    radius = hypot(max(vehicle.lr, vehicle.lw + vehicle.lf), vehicle.lb / 2)
    for k, (start, end) in enumerate(zip(trajectory, trajectory[1:])):
        delta = end[:3] - start[:3]
        delta[2] = angle_difference(end[2], start[2])
        bound = np.linalg.norm(delta[:2]) + radius * abs(delta[2])
        divisions = max(1, ceil(bound / MAX_BODY_STEP))
        for i in range(divisions):
            # Midpoint sampling covers every interval even when both knots are clear.
            fraction = (i + 0.5) / divisions
            pose = start[:3] + fraction * delta
            if not paths:
                continue
            nearby = np.flatnonzero(np.all((pose[:2] + radius >= lower) &
                                          (pose[:2] - radius <= upper), axis=1))
            if not len(nearby):
                continue
            body = PolygonPath(vehicle.create_polygon(*pose))
            for obstacle in nearby:
                if body.intersects_path(paths[obstacle], filled=True):
                    time = start[4] + fraction * (end[4] - start[4])
                    return Contact(pose, time, k, int(obstacle) + 1)
    return None


def read_results(source, mode="cumulative"):
    attempts = defaultdict(list)
    with (source / "attempts.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row["group"] == "official" and row["mode"] == mode:
                attempts[row["case"]].append(row)
    results = []
    for case_id in range(1, 21):
        filename = f"Case{case_id}.csv"
        runs = sorted(attempts[filename], key=lambda row: int(row["run"]))
        if [int(row["run"]) for row in runs] != [0, 1, 2]:
            raise ValueError(f"{filename} requires three trials with a first-run export")
        coarse, optimized = [], []
        trace = source / "trajectories" / "official" / f"Case{case_id}_0_0_{mode}.csv"
        with trace.open(newline="") as stream:
            for row in csv.DictReader(stream):
                pose = [float(row[key]) for key in ("x", "y", "theta")]
                if row["kind"] == "guide":
                    coarse.append(pose)
                elif row["kind"] == "optimized":
                    optimized.append([*pose, float(row["v"]), float(row["t"])])
                else:
                    raise ValueError(f"{trace.name} contains an unexpected sample type")
        for row in runs:
            if (row["guide"] == "1", row["native"] == "1") != (bool(coarse), bool(optimized)):
                raise ValueError(f"{trace.name} does not match the recorded native outcomes")
        scene = Case.read(DATA / "cases" / filename)
        origin = np.array([scene.x0, scene.y0])
        start = np.array([0., 0., scene.theta0])
        goal = np.array([*(np.array([scene.xf, scene.yf]) - origin), scene.thetaf])
        obstacles = [vertices - origin for vertices in scene.obs]
        guide, trajectory = np.asarray(coarse).reshape(-1, 3), np.asarray(optimized).reshape(-1, 5)
        terminal = contact = None
        if len(trajectory):
            if not np.all(np.isfinite(trajectory)) or not np.all(np.diff(trajectory[:, 4]) > 0):
                raise ValueError(f"{trace.name} contains invalid trajectory samples")
            last = trajectory[-1]
            terminal = (float(np.linalg.norm(last[:2] - goal[:2])),
                        abs(angle_difference(last[2], goal[2])), abs(last[3]))
            contact = first_interior_contact(trajectory, obstacles, scene.vehicle)
        results.append(Result(case_id, scene, start, goal, obstacles, guide, trajectory,
                              1000 * median(float(row["total_s"]) for row in runs),
                              all(row["timeout"] == "1" for row in runs),
                              all(row["strict"] == "1" for row in runs), terminal, contact))
    return results


def compact_number(value):
    return f"{value:.6g}" if value is not None else ""


def write_results(results, filename):
    with filename.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("case", "guide_found", "native_output", "native_arrived_no_overlap",
                         "interior_overlap_detected", "planning_median_ms", "timeout",
                         "terminal_position_m", "terminal_heading_rad", "terminal_speed_mps",
                         "first_overlap_s", "first_overlap_interval_0_based",
                         "first_overlap_obstacle_1_based", "strict_control_replay", "guide_points",
                         "optimized_knots"))
        for result in results:
            output = result.terminal is not None
            contact = result.contact
            writer.writerow((result.case, int(bool(len(result.guide))), int(output),
                             int(result.arrived_clear), int(bool(contact)) if output else "",
                             f"{result.ms:.6f}", int(result.timeout),
                             *(compact_number(v) for v in (result.terminal or (None,) * 3)),
                             compact_number(contact.time if contact else None),
                             contact.interval if contact else "", contact.obstacle if contact else "",
                             int(result.replay), len(result.guide), len(result.trajectory)))


def fit_view(ax, result, footprints):
    points = np.vstack((result.guide[:, :2], result.trajectory[:, :2], *footprints))
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    extent = np.ptp(points, axis=0) + 5.0
    slot = ax.get_position()
    figure_width, figure_height = ax.figure.get_size_inches()
    aspect = slot.width * figure_width / (slot.height * figure_height)
    height = max(extent[1], extent[0] / aspect)
    width = height * aspect
    ax.set_xlim(center[0] - width / 2, center[0] + width / 2)
    ax.set_ylim(center[1] - height / 2, center[1] + height / 2)
    ax.set_aspect("equal", adjustable="box")


def case_panel(ax, result, columns):
    vehicle = result.scene.vehicle
    footprints = [vehicle.create_polygon(*pose) for pose in (result.start, result.goal)]
    contact_body = vehicle.create_polygon(*result.contact.pose) if result.contact else None
    fit_view(ax, result, footprints if contact_body is None else [*footprints, contact_body])
    ax.set_facecolor("#FCFDFE")
    ax.set_axisbelow(True)
    ax.grid(color="#E1E6EB", linewidth=0.45)
    xmin, xmax = ax.get_xlim()
    ymin, ymax = ax.get_ylim()
    view = Bbox.from_extents(xmin, ymin, xmax, ymax)
    for vertices in result.obstacles:
        # Clip the vector geometry itself so the exported page contains only the visible map.
        visible = path(vertices).clip_to_bbox(view)
        if len(visible.vertices):
            ax.add_patch(PathPatch(visible, facecolor=OBSTACLE, edgecolor="none", zorder=2))
    for pose, footprint, color, style, marker in zip(
            (result.start, result.goal), footprints, (START, GOAL), ("-", "--"), ("o", "D")):
        ax.add_patch(Polygon(footprint, fill=False, edgecolor=color, linestyle=style,
                             linewidth=1.0, alpha=0.95, zorder=3))
        ax.plot(*pose[:2], marker=marker, markersize=5.1, color=color,
                markeredgecolor="white", markeredgewidth=0.6, zorder=7)
    if len(result.guide):
        ax.plot(*result.guide[:, :2].T, color=GUIDE, linewidth=1.5, linestyle=(0, (4, 2.4)),
                zorder=5)
    if len(result.trajectory):
        ax.plot(*result.trajectory[:, :2].T, color=OPTIMIZED, linewidth=1.75, zorder=4)
    if result.contact:
        ax.add_patch(Polygon(contact_body, fill=False,
                             edgecolor=CONTACT, linewidth=1.15, zorder=6))
        ax.plot(*result.contact.pose[:2], marker="x", markersize=7, color=CONTACT,
                markeredgewidth=1.5, zorder=8)
    if result.sweep_status is not None:
        status = {
            "clear": "Independent sweep passed",
            "collision": "Independent sweep found collision",
            "uncertified": "Independent sweep uncertified",
            "no_trajectory": "No output" if len(result.guide) else "No coarse path",
        }[result.sweep_status]
        status_color = {"clear": START, "collision": CONTACT}.get(result.sweep_status, INK)
    elif result.contact:
        status = "Overlap detected"
        status_color = CONTACT
    elif result.arrived_clear:
        status = "Arrived / no overlap detected"
        status_color = START
    elif not len(result.guide):
        status = "Search timed out" if result.timeout else "No coarse path"
        status_color = INK
    elif not len(result.trajectory):
        status = "Guide only / no native output"
        status_color = INK
    else:
        status = "Output / terminal check failed"
        status_color = INK
    ax.set_title(f"Case {result.case:02}", loc="left", color=INK, fontsize=10.5,
                 fontweight="bold", pad=10)
    ax.set_title(status, loc="right", color=status_color, fontsize=7.4, pad=10)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5 if columns == 2 else 4))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
    ax.tick_params(length=2.2, color="#9CA8B2", pad=2, labelcolor="#465768")


def draw_page(results, rows, columns, size, label, budget, audit_path, require_alignment,
              configuration="", control_replay=False):
    fig, axes = plt.subplots(rows, columns, figsize=size, squeeze=False)
    overview = columns == 4
    fig.subplots_adjust(left=0.074 if not overview else 0.051,
                        right=0.971, bottom=0.094 if not overview else 0.077,
                        top=0.825 if not overview else 0.875,
                        wspace=0.22 if not overview else 0.21,
                        hspace=0.39 if not overview else 0.36)
    fig.text(0.074 if not overview else 0.051, 0.954, "Self H-OBCA  |  TPCAP2022",
             fontsize=19 if not overview else 23, fontweight="bold", color=INK, va="top")
    fig.text(0.971, 0.952, label, fontsize=9, color="#526475", ha="right", va="top")
    handles = [
        Line2D([], [], color=GUIDE, linestyle=(0, (4, 2.4)), lw=1.5, label="Hybrid A* guide"),
        Line2D([], [], color=OPTIMIZED, lw=1.75,
               label="Optimized trajectory (control replay)" if control_replay else "Optimized trajectory"),
        Line2D([], [], color=START, marker="o", lw=0, ms=5.5, label="Start"),
        Line2D([], [], color=GOAL, marker="D", lw=0, ms=5.5, label="Goal"),
        Patch(facecolor=OBSTACLE, edgecolor="#9BA6B0", label="Obstacle"),
    ]
    if not control_replay:
        handles.append(Line2D([], [], color=CONTACT, marker="x", lw=0, ms=6.8,
                              label="First interpolated overlap"))
    fig.legend(handles=handles, ncols=len(handles), loc="center",
               bbox_to_anchor=(0.52, 0.883 if not overview else 0.915),
               columnspacing=1.35, handlelength=2.15, fontsize=8.3)
    for ax, result in zip(axes.flat, results):
        case_panel(ax, result, columns)
    fig.text(0.074 if not overview else 0.051, 0.043 if not overview else 0.034,
             "Local rear-axle coordinates (m), with the start at the origin",
             fontsize=8, color="#526475")
    fig.text(0.971, 0.043 if not overview else 0.034,
             f"{configuration}{'Median-time run' if control_replay else 'First recorded run'}"
             f"  /  {budget:g} s planning budget",
             fontsize=8, color="#526475", ha="right")
    fig.canvas.draw()
    if require_alignment is not None:
        require_alignment(fig, json_out=audit_path, strict=True)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--mode", choices=("cumulative", "planner", "adaptive_planner"),
                        default="cumulative", help="Select the benchmark mode recorded in the CSV.")
    parser.add_argument("--budget", type=float, default=5.0,
                        help="Planning budget in seconds used for the figure label.")
    parser.add_argument("--output", type=Path, default=DEFAULT_SOURCE / "self_h_obca_cases")
    parser.add_argument("--pdf", type=Path, default=ROOT / "output/pdf/self_h_obca_tpcap2022_trajectories.pdf")
    parser.add_argument("--alignment-dir", type=Path)
    args = parser.parse_args()
    if not 0 < args.budget < float("inf"):
        parser.error("--budget must be finite and positive")
    require_alignment = None
    if args.alignment_dir:
        from audit_panel_alignment import require_matplotlib_panel_alignment
        require_alignment = require_matplotlib_panel_alignment
        args.alignment_dir.mkdir(parents=True, exist_ok=True)
    results = read_results(args.source, args.mode)
    configuration = "Adaptive mesh  /  " if args.mode == "adaptive_planner" else ""
    args.output.mkdir(parents=True, exist_ok=True)
    args.pdf.parent.mkdir(parents=True, exist_ok=True)
    write_results(results, args.output / "per_case.csv")
    title = f"Self H-OBCA {configuration}trajectories | TPCAP2022"
    with PdfPages(args.pdf, metadata={"Title": title}) as pdf:
        for first in range(0, len(results), 4):
            alignment = args.alignment_dir / f"page_{first // 4 + 1}.json" if args.alignment_dir else None
            fig = draw_page(results[first:first + 4], 2, 2, (11.0, 8.4),
                            f"Cases {first + 1:02}-{first + 4:02}", args.budget,
                            alignment, require_alignment, configuration)
            pdf.savefig(fig)
            plt.close(fig)
    alignment = args.alignment_dir / "overview.json" if args.alignment_dir else None
    fig = draw_page(results, 5, 4, (15.7, 16.8), "Cases 01-20", args.budget,
                    alignment, require_alignment, configuration)
    fig.savefig(args.output / "trajectories_overview.svg")
    fig.savefig(args.output / "trajectories_overview.png", dpi=300)
    plt.close(fig)

    times = [result.ms for result in results]
    print("Guide, native output, arrived without detected overlap, output with overlap:",
          sum(bool(len(r.guide)) for r in results), sum(r.terminal is not None for r in results),
          sum(r.arrived_clear for r in results), sum(r.contact is not None for r in results))
    print(f"All-case P50 / P95 = {median(times):.3f} / {np.percentile(times, 95):.3f} ms")


if __name__ == "__main__":
    main()
