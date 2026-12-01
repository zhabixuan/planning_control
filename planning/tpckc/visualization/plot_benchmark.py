#!/usr/bin/env python3
"""Plot the coarse and optimized rear-axle paths from a TPCKC benchmark run."""

import argparse
import csv
from dataclasses import dataclass
from html import escape
import math
from os.path import relpath
from pathlib import Path
import re
from runpy import run_path

import matplotlib as mpl

mpl.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, PathPatch, Polygon
from matplotlib.path import Path as PlotPath
from matplotlib.ticker import MaxNLocator
from matplotlib.transforms import Bbox
import numpy as np


ROOT = Path(__file__).resolve().parents[3]
DATASET = ROOT / "datasets" / "TPCAP2022"
COARSE = "#6b40ad"
OPTIMIZED = "#007e69"
START = "#226699"
GOAL = "#aa462e"
OBSTACLE = "#e2e7ec"
OUTLINE = "#8895a2"
INK = "#18242f"
MUTED = "#4f6170"
DASH = (0, (3.0, 2.0))

mpl.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "sans-serif"],
    "font.size": 9,
    "text.color": INK,
    "svg.fonttype": "none",
    "pdf.fonttype": 42,
    "path.simplify": False,
    "legend.frameon": False,
    "axes.unicode_minus": True,
})


@dataclass
class CaseView:
    metrics: dict[str, str]
    obstacles: list[np.ndarray]
    start: np.ndarray
    goal: np.ndarray
    start_box: np.ndarray
    goal_box: np.ndarray
    coarse: np.ndarray
    optimized: np.ndarray

    @property
    def name(self):
        return "Case" + self.metrics["case"]

    @property
    def status(self):
        if self.metrics["success"] == "1":
            return "Solved", "成功"
        if self.metrics["coarse_success"] == "0":
            return "Search failed", "混合 A* 失败"
        if self.metrics["overlapping_knots"] != "0":
            return "Overlap at knots", "离散节点存在碰撞"
        return "Optimization failed", "轨迹优化失败"


def read_results(results, case_directory):
    read_case = run_path(str(DATASET / "official_viewer.py"))["Case"].read
    with (results / "summary.csv").open(newline="") as stream:
        metrics = list(csv.DictReader(stream))
    if not metrics:
        raise ValueError("summary.csv contains no cases")

    cases = []
    for row in sorted(metrics, key=lambda r: int(r["case"])):
        name = "Case" + row["case"]
        scene = read_case(case_directory / f"{name}.csv")
        origin = np.asarray([scene.x0, scene.y0])
        start = np.zeros(2)
        goal = np.asarray([scene.xf, scene.yf]) - origin
        # Build both footprints in the same local frame used for the plotted paths.
        start_box = scene.vehicle.create_polygon(*start, scene.theta0)
        goal_box = scene.vehicle.create_polygon(*goal, scene.thetaf)
        paths = {"coarse": [], "optimized": []}
        with (results / f"{name}.csv").open(newline="") as stream:
            for sample in csv.DictReader(stream):
                kind = sample["kind"]
                if kind in paths:
                    paths[kind].append((float(sample["x"]), float(sample["y"])))
        cases.append(CaseView(
            row, [p - origin for p in scene.obs], start, goal, start_box, goal_box,
            np.asarray(paths["coarse"]).reshape(-1, 2) - origin,
            np.asarray(paths["optimized"]).reshape(-1, 2) - origin,
        ))
    return cases


def draw_map(ax, case, detail=False):
    points = np.vstack((case.coarse, case.optimized, case.start_box, case.goal_box))
    minimum, maximum = points.min(axis=0), points.max(axis=0)
    span = maximum - minimum
    margin = max(2.2, 0.12 * max(span))
    if len(case.coarse) == 0:
        margin = max(margin, 6.0)
    width, height = span + 2 * margin
    position = ax.get_position(original=True)
    aspect = position.width * ax.figure.get_figwidth() / (position.height * ax.figure.get_figheight())
    width, height = max(width, height * aspect), max(height, width / aspect)
    x, y = (minimum + maximum) / 2
    xlim, ylim = (x - width / 2, x + width / 2), (y - height / 2, y + height / 2)
    ax.set(xlim=xlim, ylim=ylim)
    ax.set_aspect("equal", adjustable="box")

    viewport = Bbox.from_extents(xlim[0], ylim[0], xlim[1], ylim[1])
    for polygon in case.obstacles:
        boundary = PlotPath(np.vstack((polygon, polygon[0])), closed=True)
        visible = boundary.clip_to_bbox(viewport)
        if len(visible.vertices):
            ax.add_patch(PathPatch(visible, facecolor=OBSTACLE, edgecolor=OUTLINE,
                                   linewidth=0.65, zorder=2))
    for path, label, color, style, width, order in (
        (case.optimized, "optimized", OPTIMIZED, "-", 2.7 if detail else 2.4, 4),
        (case.coarse, "coarse", COARSE, DASH, 1.9 if detail else 1.65, 5),
    ):
        if len(path):
            line, = ax.plot(*path.T, color=color, linestyle=style, linewidth=width,
                            marker="." if len(path) == 1 else None, zorder=order)
            line.set_gid(label)
    for point, footprint, color, marker in (
        (case.start, case.start_box, START, "o"),
        (case.goal, case.goal_box, GOAL, "D"),
    ):
        ax.add_patch(Polygon(footprint, closed=True, fill=False, edgecolor=color,
                             linewidth=1.25 if detail else 0.95, zorder=6))
        ax.plot(*point, marker=marker, linestyle="none", color=color, markeredgecolor="white",
                markeredgewidth=0.45, markersize=5.6 if detail else 4.1, zorder=7)

    for axis in (ax.xaxis, ax.yaxis):
        axis.set_major_locator(MaxNLocator(nbins=6 if detail else 4, integer=True))
    ax.grid(color="#e8edf1", linewidth=0.55)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8 if detail else 7, colors=MUTED, length=2.5, width=0.6, pad=2)
    for spine in ax.spines.values():
        spine.set(color="#c3cdd6", linewidth=0.7)
    ax.set_title(f"Case {case.metrics['case']}", loc="left", fontsize=13 if detail else 10,
                 fontweight="bold", pad=5)
    ax.set_title(case.status[0], loc="right", fontsize=9 if detail else 8,
                 color=MUTED if case.metrics["success"] == "1" else GOAL, pad=5)
    if detail:
        ax.set_xlabel("x relative to start (m)", color=MUTED)
        ax.set_ylabel("y relative to start (m)", color=MUTED)


def add_legend(fig, y):
    handles = [
        Line2D([], [], color=COARSE, linestyle=DASH, linewidth=2.0, label="Hybrid A* coarse path"),
        Line2D([], [], color=OPTIMIZED, linewidth=2.6, label="Optimized trajectory"),
        Line2D([], [], color=START, marker="o", linestyle="none", label="Start pose"),
        Line2D([], [], color=GOAL, marker="D", linestyle="none", label="Goal pose"),
        Patch(facecolor=OBSTACLE, edgecolor=OUTLINE, label="Obstacle"),
    ]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, y),
               ncols=5, columnspacing=1.5, handlelength=2.3, fontsize=8)


def overview_figure(cases):
    columns = min(4, len(cases))
    rows = math.ceil(len(cases) / columns)
    width, height = max(7.5, columns * 3.6), rows * 2.65 + 1.05
    fig, axes = plt.subplots(rows, columns, figsize=(width, height), squeeze=False)
    fig.subplots_adjust(left=0.50 / width, right=1 - 0.22 / width,
                        bottom=0.48 / height, top=1 - 1.05 / height,
                        wspace=0.25, hspace=0.40)
    fig.suptitle("TPCAP2022 parking paths", y=1 - 0.19 / height, fontsize=18, fontweight="bold")
    add_legend(fig, 1 - 0.56 / height)
    for ax, case in zip(axes.flat, cases):
        draw_map(ax, case)
    for ax in list(axes.flat)[len(cases):]:
        fig.delaxes(ax)
    fig.text(0.5, 0.10 / height, "Coordinates in metres relative to each start position",
             ha="center", fontsize=8, color=MUTED)
    return fig


def inline_svg(path, case_name):
    # Namespace the Matplotlib IDs so clip paths and visibility toggles stay local to a case.
    svg = path.read_text(encoding="utf-8")
    svg = svg[svg.index("<svg"):]
    prefix = case_name.lower() + "-"
    svg = re.sub(r'\bid="([^"]+)"', lambda m: f'id="{prefix}{m[1]}"', svg)
    return re.sub(r'(url\(#|href="#)([^)"]+)', lambda m: f"{m[1]}{prefix}{m[2]}", svg)


def write_gallery(output, cases, results):
    with (output / "index.html").open("w", encoding="utf-8") as html:
        html.write("""<!doctype html>
<html lang="zh-CN">
<head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>TPCKC 泊车轨迹</title>
<style>
body{max-width:1440px;margin:0 auto;padding:28px 22px;color:#18242f;background:#f5f7fa;font:15px system-ui,sans-serif}
h1{font-size:28px;margin:0 0 6px}p{margin:8px 0 16px}a{color:#226699}
label{margin-right:22px;white-space:nowrap}input{accent-color:#18242f}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(450px,100%),1fr));gap:14px;margin-top:16px}
article{background:white;border:1px solid #d8e0e6;border-radius:8px;overflow:hidden}
header{padding:12px 14px;border-bottom:1px solid #e4ebf0}
header strong{font-size:14px}header span{margin-left:12px}
header div{font-size:13px;color:#4f6170;margin-top:4px}
header a{float:right;font-size:13px}article svg{display:block;width:100%;height:auto}
.fail{color:#aa462e}.pass{color:#007e69}.coarse{color:#6b40ad}.optimized{color:#007e69}
#coarse-toggle:not(:checked)~main [id$="-coarse"],#optimized-toggle:not(:checked)~main [id$="-optimized"]{display:none}
</style></head><body>
<h1>TPCKC 泊车轨迹</h1>
""")
        solved = sum(c.metrics["success"] == "1" for c in cases)
        searched = sum(c.metrics["coarse_success"] == "1" for c in cases)
        # Resolve a portable link even when the gallery is written to a different directory.
        summary_link = escape(relpath(results / "summary.csv", output))
        html.write(f'<p>{len(cases)} 个场景，{searched} 个生成粗路径，{solved} 个端到端成功。'
                   f' <a href="{summary_link}">运行结果 CSV</a> · '
                   '<a href="overview.pdf">总览 PDF</a> · <a href="cases.pdf">逐场景 PDF</a></p>\n')
        html.write("""<input id="coarse-toggle" type="checkbox" checked>
<label for="coarse-toggle" class="coarse">混合 A* 粗路径（紫色虚线）</label>
<input id="optimized-toggle" type="checkbox" checked>
<label for="optimized-toggle" class="optimized">优化轨迹（绿色实线）</label>
<main>
""")
        for case in cases:
            m = case.metrics
            search = f'{float(m["hybrid_a_star_ms"]):.2f} ms' if m["hybrid_a_star_ms"] else "未运行"
            optimize = f'{float(m["optimization_ms"]):.2f} ms' if m["optimization_ms"] else "未运行"
            status_class = "pass" if m["success"] == "1" else "fail"
            svg = f"{case.name}.svg"
            html.write(f'<article><header><a href="{svg}" target="_blank" rel="noopener">查看大图</a>'
                       f'<strong>Case {m["case"]}</strong><span class="{status_class}">{case.status[1]}</span>'
                       f'<div>混合 A* {search}  ·  轨迹优化 {optimize}</div></header>\n')
            html.write(inline_svg(output / svg, case.name))
            html.write("</article>\n")
        html.write("</main></body></html>\n")


def render(results, case_directory, output, audit_overview=None):
    cases = read_results(results, case_directory)
    output.mkdir(parents=True, exist_ok=True)
    fig = overview_figure(cases)
    if audit_overview is not None:
        audit_overview(fig)
    fig.savefig(output / "overview.png", dpi=300)
    fig.savefig(output / "overview.pdf")
    plt.close(fig)

    with PdfPages(output / "cases.pdf") as pdf:
        for case in cases:
            fig, ax = plt.subplots(figsize=(8.8, 6.0))
            fig.subplots_adjust(left=0.12, right=0.96, bottom=0.13, top=0.87)
            draw_map(ax, case, detail=True)
            add_legend(fig, 0.985)
            fig.savefig(output / f"{case.name}.svg")
            pdf.savefig(fig)
            plt.close(fig)
    write_gallery(output, cases, results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", required=True, type=Path, help="TPCKC benchmark output directory")
    parser.add_argument("--cases", type=Path, default=DATASET / "cases", help="scenario CSV directory")
    parser.add_argument("--output", type=Path, help="visualization output directory")
    args = parser.parse_args()
    render(args.results, args.cases, args.output or args.results / "visualization")
