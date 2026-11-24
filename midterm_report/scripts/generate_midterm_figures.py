#!/usr/bin/env python3
"""Generate reproducible midterm-report figures from the current benchmark.

Inputs are read-only project artifacts. Outputs are written to
midterm_report/figures/generated. No values are hard-coded from a previous run.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon
from matplotlib.transforms import ScaledTranslation

# Mandatory editable-text settings.
plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Arial', 'DejaVu Sans', 'Liberation Sans']
plt.rcParams['svg.fonttype'] = 'none'
plt.rcParams['pdf.fonttype'] = 42
plt.rcParams.update(
    {
        "svg.fonttype": "none",
        "pdf.fonttype": 42,
        "font.size": 8,
        "axes.labelsize": 8,
        "axes.titlesize": 8.5,
        "axes.linewidth": 0.8,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "legend.frameon": False,
        "legend.fontsize": 7,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
    }
)

ROOT = Path(__file__).resolve().parents[2]
SKILL_SCRIPTS = ROOT / ".agents" / "skills" / "nature-figure" / "scripts"
sys.path.insert(0, str(SKILL_SCRIPTS))
from audit_panel_alignment import require_matplotlib_panel_alignment  # noqa: E402

COLORS = {
    "blue": "#0F4D92",
    "blue2": "#3775BA",
    "green": "#4C9F70",
    "red": "#B64342",
    "gray": "#767676",
    "light": "#D9D9D9",
    "dark": "#272727",
    "gold": "#D9A321",
    "violet": "#8E5A8A",
}


def panel_label(ax, label: str) -> None:
    offset = ScaledTranslation(-5 / 72, 4 / 72, ax.figure.dpi_scale_trans)
    ax.text(
        0,
        1,
        label,
        transform=ax.transAxes + offset,
        fontsize=9,
        fontweight="bold",
        ha="left",
        va="bottom",
    )


def read_summary(path: Path) -> list[dict[str, object]]:
    integer_fields = {
        "case",
        "coarse_success",
        "optimization_success",
        "converged",
        "expanded_nodes",
        "coarse_points",
        "optimized_points",
        "outer_iterations",
    }
    float_fields = {"coarse_ms", "optimization_ms", "final_time", "infeasibility"}
    rows: list[dict[str, object]] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            row: dict[str, object] = dict(raw)
            for key in integer_fields:
                row[key] = int(raw[key])
            for key in float_fields:
                row[key] = float(raw[key])
            row["history"] = [
                float(value) for value in raw["infeasibility_history"].split(";") if value
            ]
            rows.append(row)
    if not rows:
        raise ValueError(f"No benchmark rows found in {path}")
    return rows


def read_case_definition(path: Path) -> dict[str, object]:
    values = [float(value) for value in path.read_text(encoding="utf-8").strip().split(",")]
    if len(values) < 8:
        raise ValueError(f"Malformed case definition: {path}")
    count = int(values[6])
    sizes = [int(value) for value in values[7 : 7 + count]]
    cursor = 7 + count
    obstacles: list[np.ndarray] = []
    for size in sizes:
        coordinates = values[cursor : cursor + 2 * size]
        cursor += 2 * size
        obstacles.append(np.asarray(coordinates, dtype=float).reshape(size, 2))
    return {
        "start": np.asarray(values[0:3], dtype=float),
        "goal": np.asarray(values[3:6], dtype=float),
        "obstacles": obstacles,
    }


def read_case_output(path: Path) -> dict[str, list[dict[str, float]]]:
    groups: dict[str, list[dict[str, float]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            converted: dict[str, float] = {}
            for key, value in raw.items():
                if key in {"kind", None} or value in {"", None}:
                    continue
                converted[key] = float(value)
            groups[raw["kind"]].append(converted)
    return groups


def percentile(values: list[float], percent: float) -> float:
    return float(np.percentile(np.asarray(values, dtype=float), percent))


def compute_metrics(rows: list[dict[str, object]]) -> dict[str, object]:
    n = len(rows)
    coarse = [float(row["coarse_ms"]) for row in rows]
    optimization = [float(row["optimization_ms"]) for row in rows]
    total = [a + b for a, b in zip(coarse, optimization)]
    infeasibility = [float(row["infeasibility"]) for row in rows]
    converged_rows = [row for row in rows if int(row["converged"]) == 1]
    median_total = statistics.median(total)
    median_case = min(
        converged_rows,
        key=lambda row: abs(
            float(row["coarse_ms"]) + float(row["optimization_ms"]) - median_total
        ),
    )
    longest_case = max(
        converged_rows,
        key=lambda row: float(row["coarse_ms"]) + float(row["optimization_ms"]),
    )
    nonconverged = [row for row in rows if int(row["converged"]) == 0]
    boundary_case = (
        max(nonconverged, key=lambda row: float(row["infeasibility"]))
        if nonconverged
        else max(rows, key=lambda row: float(row["infeasibility"]))
    )
    return {
        "n_cases": n,
        "coarse_success": sum(int(row["coarse_success"]) for row in rows),
        "optimization_success": sum(int(row["optimization_success"]) for row in rows),
        "strict_convergence": sum(int(row["converged"]) for row in rows),
        "coarse_ms": {
            "mean": statistics.mean(coarse),
            "median": statistics.median(coarse),
            "p95": percentile(coarse, 95),
            "max": max(coarse),
        },
        "optimization_ms": {
            "mean": statistics.mean(optimization),
            "median": statistics.median(optimization),
            "p95": percentile(optimization, 95),
            "max": max(optimization),
        },
        "total_ms": {
            "mean": statistics.mean(total),
            "median": statistics.median(total),
            "p95": percentile(total, 95),
            "max": max(total),
        },
        "outer_iterations": {
            "mean": statistics.mean(float(row["outer_iterations"]) for row in rows),
            "median": statistics.median(float(row["outer_iterations"]) for row in rows),
            "max": max(int(row["outer_iterations"]) for row in rows),
        },
        "infeasibility": {
            "median": statistics.median(infeasibility),
            "max": max(infeasibility),
        },
        "selected_cases": {
            "median_runtime": int(median_case["case"]),
            "longest_runtime": int(longest_case["case"]),
            "boundary": int(boundary_case["case"]),
        },
    }


def save_figure(fig, output_dir: Path, stem: str, *, labels: bool = True) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    fig.canvas.draw()
    require_matplotlib_panel_alignment(
        fig,
        json_out=output_dir / f"{stem}.alignment.json",
        overlay_svg=output_dir / f"{stem}.alignment.svg",
        tolerance_pt=1.5,
        gutter_tolerance_pt=1.5,
        require_panel_labels=labels,
        strict=True,
    )
    fig.savefig(output_dir / f"{stem}.svg")
    fig.savefig(output_dir / f"{stem}.pdf")
    fig.savefig(output_dir / f"{stem}.png", dpi=600)
    fig.savefig(output_dir / f"{stem}.tiff", dpi=600)
    plt.close(fig)


def figure_overview(rows: list[dict[str, object]], output_dir: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(7.2, 5.4), constrained_layout=True)
    ax_a, ax_b, ax_c, ax_d = axes.flat

    n = len(rows)
    success = [
        sum(int(row["coarse_success"]) for row in rows),
        sum(int(row["optimization_success"]) for row in rows),
        sum(int(row["converged"]) for row in rows),
    ]
    labels = ["Coarse", "Usable opt.", "Strict conv."]
    bars = ax_a.bar(labels, np.asarray(success) / n * 100, color=[COLORS["blue"], COLORS["green"], COLORS["gold"]])
    ax_a.set_ylabel("Cases (%)")
    ax_a.set_ylim(0, 108)
    plt.setp(ax_a.get_xticklabels(), rotation=16, ha="right", rotation_mode="anchor")
    for bar, value in zip(bars, success):
        ax_a.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 1.5, f"{value}/{n}", ha="center", va="bottom", fontsize=7)
    ax_a.set_title("Three success criteria")

    # Clamp to a strictly positive floor before applying the log axis.
    runtime = [
        [max(float(row["coarse_ms"]) / 1000, 1e-12) for row in rows],
        [max(float(row["optimization_ms"]) / 1000, 1e-12) for row in rows],
        [max((float(row["coarse_ms"]) + float(row["optimization_ms"])) / 1000, 1e-12) for row in rows],
    ]
    box = ax_b.boxplot(runtime, tick_labels=["Hybrid A*", "Optimization", "Total"], patch_artist=True, widths=0.55, showfliers=True)
    for patch, color in zip(box["boxes"], [COLORS["blue2"], COLORS["green"], COLORS["violet"]]):
        patch.set_facecolor(color)
        patch.set_alpha(0.8)
    for median in box["medians"]:
        median.set_color(COLORS["dark"])
    ax_b.set_yscale("log")
    ax_b.set_ylabel("Runtime (s, log scale)")
    ax_b.set_title("Runtime distribution")

    counts = Counter(int(row["outer_iterations"]) for row in rows)
    iterations = list(range(1, max(counts) + 1))
    ax_c.bar(iterations, [counts.get(i, 0) for i in iterations], color=COLORS["blue2"], width=0.7)
    ax_c.set_xlabel("Outer iterations")
    ax_c.set_ylabel("Number of cases")
    ax_c.set_xticks(iterations)
    ax_c.set_title("Optimization iteration count")

    converged = [row for row in rows if int(row["converged"]) == 1]
    failed = [row for row in rows if int(row["converged"]) == 0]
    for subset, color, label, marker in [
        (converged, COLORS["blue"], "Converged", "o"),
        (failed, COLORS["red"], "Not converged", "X"),
    ]:
        if subset:
            ax_d.scatter(
                [float(row["coarse_ms"]) / 1000 for row in subset],
                [float(row["optimization_ms"]) / 1000 for row in subset],
                s=22 if marker == "o" else 52,
                alpha=0.72,
                color=color,
                marker=marker,
                label=label,
                edgecolors="white",
                linewidths=0.35,
            )
    for row in failed:
        ax_d.annotate(
            f"Case {row['case']}",
            (float(row["coarse_ms"]) / 1000, float(row["optimization_ms"]) / 1000),
            xytext=(5, 5),
            textcoords="offset points",
            fontsize=7,
            color=COLORS["red"],
        )
    ax_d.set_xlabel("Hybrid A* runtime (s)")
    ax_d.set_ylabel("Optimization runtime (s)")
    ax_d.set_title("Runtime components by case")
    ax_d.legend(loc="upper right")

    for label, ax in zip("abcd", axes.flat):
        panel_label(ax, label)
    save_figure(fig, output_dir, "fig_01_benchmark_overview")


def vehicle_polygon(pose: np.ndarray) -> np.ndarray:
    rear, front, half_width = 0.929, 2.80 + 0.96, 1.942 / 2
    local = np.asarray([[-rear, -half_width], [front, -half_width], [front, half_width], [-rear, half_width]])
    c, s = math.cos(float(pose[2])), math.sin(float(pose[2]))
    rotation = np.asarray([[c, -s], [s, c]])
    return local @ rotation.T + pose[:2]


def plot_case(ax, case_id: int, title: str, input_dir: Path, result_dir: Path) -> None:
    definition = read_case_definition(input_dir / f"Case{case_id}.csv")
    output = read_case_output(result_dir / f"Case{case_id}.csv")
    for obstacle in definition["obstacles"]:
        ax.add_patch(Polygon(obstacle, closed=True, facecolor=COLORS["light"], edgecolor=COLORS["gray"], linewidth=0.65, zorder=1))
    coarse = output.get("coarse", [])
    optimized = output.get("optimized", [])
    if coarse:
        ax.plot([p["x"] for p in coarse], [p["y"] for p in coarse], color=COLORS["blue"], linestyle="--", linewidth=1.15, label="Hybrid A*", zorder=3)
    if optimized:
        ax.plot([p["x"] for p in optimized], [p["y"] for p in optimized], color=COLORS["green"], linewidth=1.7, label="Optimized", zorder=4)
    for pose, face, label in [
        (definition["start"], "#DCE9F7", "Start"),
        (definition["goal"], "#DDF3DE", "Goal"),
    ]:
        ax.add_patch(Polygon(vehicle_polygon(pose), closed=True, facecolor=face, edgecolor=COLORS["dark"], linewidth=0.8, alpha=0.9, label=label, zorder=5))
    points = [np.asarray(definition["start"][:2]), np.asarray(definition["goal"][:2])]
    points.extend(definition["obstacles"])
    if coarse:
        points.append(np.asarray([[p["x"], p["y"]] for p in coarse]))
    if optimized:
        points.append(np.asarray([[p["x"], p["y"]] for p in optimized]))
    stacked = np.vstack(points)
    xspan = max(float(np.ptp(stacked[:, 0])), 1.0)
    yspan = max(float(np.ptp(stacked[:, 1])), 1.0)
    ax.set_xlim(float(stacked[:, 0].min() - 0.05 * xspan), float(stacked[:, 0].max() + 0.05 * xspan))
    ax.set_ylim(float(stacked[:, 1].min() - 0.05 * yspan), float(stacked[:, 1].max() + 0.05 * yspan))
    # Comparable square axes preserve equal x/y geometry and pass alignment QA.
    ax.set_box_aspect(1)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"{title}\nCase {case_id}")


def figure_trajectories(metrics: dict[str, object], input_dir: Path, result_dir: Path, output_dir: Path) -> None:
    selected = metrics["selected_cases"]
    cases = [
        (int(selected["median_runtime"]), "Median runtime"),
        (int(selected["longest_runtime"]), "Longest runtime"),
        (int(selected["boundary"]), "Boundary case"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 3.0), constrained_layout=False)
    fig.subplots_adjust(left=0.075, right=0.99, bottom=0.24, top=0.83, wspace=0.34)
    for label, ax, (case_id, title) in zip("abc", axes, cases):
        plot_case(ax, case_id, title, input_dir, result_dir)
        panel_label(ax, label)
    handles, legend_labels = axes[0].get_legend_handles_labels()
    unique = dict(zip(legend_labels, handles))
    fig.legend(unique.values(), unique.keys(), loc="lower center", ncol=4, bbox_to_anchor=(0.5, 0.015))
    save_figure(fig, output_dir, "fig_02_representative_trajectories")


def figure_convergence(rows: list[dict[str, object]], output_dir: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 2.9), constrained_layout=True)
    ax_a, ax_b = axes
    threshold = 1e-6
    for row in rows:
        history = [max(float(value), 1e-16) for value in row["history"]]
        color = COLORS["blue2"] if int(row["converged"]) == 1 else COLORS["red"]
        alpha = 0.17 if int(row["converged"]) == 1 else 1.0
        width = 0.65 if int(row["converged"]) == 1 else 1.8
        ax_a.plot(range(1, len(history) + 1), history, color=color, alpha=alpha, linewidth=width)
        if int(row["converged"]) == 0:
            ax_a.scatter([len(history)], [history[-1]], marker="X", s=45, color=color, zorder=5, label=f"Case {row['case']}")
    ax_a.axhline(threshold, color=COLORS["dark"], linestyle="--", linewidth=0.9, label="Tolerance")
    ax_a.set_yscale("log")
    ax_a.set_xlabel("Outer iteration")
    ax_a.set_ylabel("Infeasibility")
    ax_a.set_title("Per-case convergence histories")
    ax_a.set_xticks(range(1, max(int(row["outer_iterations"]) for row in rows) + 1))
    ax_a.legend(loc="upper right")

    values = np.sort(np.asarray([max(float(row["infeasibility"]), 1e-16) for row in rows]))
    ecdf = np.arange(1, len(values) + 1) / len(values) * 100
    ax_b.step(values, ecdf, where="post", color=COLORS["blue"], linewidth=1.7)
    ax_b.axvline(threshold, color=COLORS["dark"], linestyle="--", linewidth=0.9, label="Tolerance")
    ax_b.set_xscale("log")
    ax_b.set_xlabel("Final infeasibility (log scale)")
    ax_b.set_ylabel("Cases at or below value (%)")
    ax_b.set_ylim(0, 103)
    ax_b.set_title("Empirical distribution of final values")
    ax_b.legend(loc="lower right")

    for label, ax in zip("ab", axes):
        panel_label(ax, label)
    save_figure(fig, output_dir, "fig_03_convergence_profiles")


def write_captions(output_dir: Path, metrics: dict[str, object]) -> None:
    n = int(metrics["n_cases"])
    selected = metrics["selected_cases"]
    captions = f"""# 建议图注

**图 1  当前基线在 {n} 组非结构化泊车案例上的总体表现。**（a）分别按粗路径生成、优化器可用输出和严格不可行度阈值统计成功率；（b）Hybrid A*、轨迹优化和总耗时分布，纵轴采用对数尺度；（c）轨迹优化外层迭代次数；（d）逐案例展示两个阶段的耗时，红色标记表示未达到严格收敛阈值。数据源：`output/parking_benchmark_hybrid_a_star/summary.csv`。

**图 2  代表性案例中的粗路径与优化轨迹。** 脚本按总耗时自动选择中位案例 Case {selected['median_runtime']}、严格收敛案例中的最长耗时 Case {selected['longest_runtime']}，以及边界案例 Case {selected['boundary']}。灰色区域为障碍物，蓝色虚线为普通 Hybrid A* 粗路径，绿色实线为优化轨迹。该图只用于展示当前基准中的代表性行为，不用于宣称对任意非结构化场景普适。

**图 3  轻量迭代轨迹优化的不可行度收敛特征。**（a）各案例随外层迭代变化的不可行度，虚线为严格收敛阈值，红色叉号标出未收敛案例；（b）最终不可行度的经验累积分布。该图用于区分“优化器产生可用输出”和“达到严格收敛阈值”。
"""
    (output_dir / "FIGURE_CAPTIONS.md").write_text(captions, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--summary", type=Path, default=ROOT / "output" / "parking_benchmark_hybrid_a_star" / "summary.csv")
    parser.add_argument("--input-dir", type=Path, default=ROOT / "ParkingBenchmarkCases")
    parser.add_argument("--result-dir", type=Path, default=ROOT / "output" / "parking_benchmark_hybrid_a_star")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "midterm_report" / "figures" / "generated")
    args = parser.parse_args()

    rows = read_summary(args.summary)
    metrics = compute_metrics(rows)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
    figure_overview(rows, args.output_dir)
    figure_trajectories(metrics, args.input_dir, args.result_dir, args.output_dir)
    figure_convergence(rows, args.output_dir)
    write_captions(args.output_dir, metrics)
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
