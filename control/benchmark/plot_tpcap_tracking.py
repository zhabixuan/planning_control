#!/usr/bin/env python3
"""Plot TPCAP2022 benchmark exports in the rear-axle start frame."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon
from matplotlib.ticker import MaxNLocator
import numpy as np


GUIDE = "#a65711"
PLAN = "#3678b8"
TRACK = "#075b54"
OBSTACLE = "#ccd2d9"
INK = "#243444"
GOAL = "#803c87"
LAYERS = (("guide", "Hybrid A* 初始路径", GUIDE, 1.8, (0, (4, 3))),
          ("plan", "Self H-OBCA 优化轨迹", PLAN, 3.4, "-"),
          ("track", "闭环仿真跟踪轨迹", TRACK, 1.25, "-"))


def read_table(path, keys):
    if not path.exists():
        return np.empty((0, len(keys)))
    with path.open(newline="") as stream:
        return np.array([[float(row[key]) for key in keys]
                         for row in csv.DictReader(stream)]).reshape(-1, len(keys))


def footprint(pose, vehicle):
    wheelbase, front, rear, width = vehicle
    x, y, theta = pose
    c, s = np.cos(theta), np.sin(theta)
    corners = np.array([[-rear, -width / 2], [wheelbase + front, -width / 2],
                        [wheelbase + front, width / 2], [-rear, width / 2]])
    return corners @ np.array([[c, s], [-s, c]]) + [x, y]


def replay_plan(knots, wheelbase):
    if len(knots) < 2:
        return knots[:, :2]
    segments = []
    for knot, next_knot in zip(knots[:-1], knots[1:]):
        x, y, theta, speed, phi, accel, time, _ = knot
        duration = next_knot[6] - time
        dt = np.linspace(0, duration, max(1, math.ceil(duration / 0.10)), endpoint=False)
        distance = dt * (speed + 0.5 * accel * dt)
        half_turn = 0.5 * distance * math.tan(phi) / wheelbase
        chord = distance * np.sinc(half_turn / np.pi)
        heading = theta + half_turn
        segments.append(np.column_stack((x + chord * np.cos(heading), y + chord * np.sin(heading))))
    return np.concatenate([*segments, knots[-1:, :2]])


def load_case(case, cases, run, metrics):
    values = np.loadtxt(cases / f"{case}.csv", delimiter=",")
    reference = values[:2]
    count = int(values[6])
    cursor = 7 + count
    obstacles = []
    for sides in values[7:cursor].astype(int):
        obstacles.append(values[cursor:cursor + 2 * sides].reshape(-1, 2) - reference)
        cursor += 2 * sides
    if cursor != len(values):
        raise ValueError(f"{case}: unexpected obstacle data")
    context = dict(line.split("=", 1) for line in (run / f"{case}_context.txt").read_text().splitlines())
    vehicle = [float(value) for value in context["vehicle"].split(",")[:4]]
    start = np.r_[0.0, 0.0, values[2]]
    goal = np.r_[values[3:5] - reference, values[5]]
    guide = read_table(run / f"{case}_guide.csv", ("x", "y"))
    knots = read_table(run / f"{case}_plan.csv",
                       ("x", "y", "theta", "v", "phi", "a", "t", "gear_switch"))
    plant = read_table(run / f"{case}_dual_plant.csv", ("t", "x", "y", "theta", "gear"))
    if metrics["valid_plan"] == "1" and (not len(guide) or not len(knots)):
        raise ValueError(f"{case}: missing guide or optimization samples")
    if metrics["result"] == "goal" and not len(plant):
        raise ValueError(f"{case}: missing plant samples")
    if any(not np.isfinite(series).all() for series in (guide, knots, plant)):
        raise ValueError(f"{case}: nonfinite trajectory sample")
    if np.any(np.diff(plant[:, 0]) <= 0) or np.any(np.diff(knots[:, 6]) <= 0):
        raise ValueError(f"{case}: timestamps must increase")
    actual = plant[:, 1:3]
    plan = replay_plan(knots, vehicle[0])
    optimized_shifts = knots[knots[:, 7] == 1, :2]
    engaged = plant[plant[:, 4] != 0]
    shift_indices = np.flatnonzero(np.diff(engaged[:, 4])) + 1
    actual_shifts = engaged[shift_indices, 1:3]
    hull_points = np.concatenate([footprint(start, vehicle), footprint(goal, vehicle),
                                  guide, plan, actual])
    lower = hull_points.min(axis=0) - 4
    upper = hull_points.max(axis=0) + 4
    if metrics["result"] == "goal":
        status = "到位"
        # The last control command is integrated before the benchmark reports
        # the time of the control tick that confirmed the goal.
        if not 0 <= plant[-1, 0] - float(metrics["time_s"]) <= 0.100001:
            raise ValueError(f"{case}: plant ends outside the final control period")
    elif not len(guide):
        status = "粗路径搜索失败"
    elif not len(knots):
        status = "优化轨迹未交付"
    else:
        status = "跟踪未到位"
    return dict(name=case, status=status, reason=metrics["reason"],
                expanded=int(context["search_expanded"]), vehicle=vehicle,
                start=start, goal=goal, obstacles=obstacles, guide=guide, plan=plan, track=actual,
                optimized_shifts=optimized_shifts, actual_shifts=actual_shifts,
                plant=plant, bounds=np.r_[lower, upper], metrics=metrics)


def draw(ax, case, overview=False):
    for polygon in case["obstacles"]:
        ax.add_patch(Polygon(polygon, fc=OBSTACLE, ec="#89949f", lw=0.65, zorder=2))
    for key, _, color, width, style in LAYERS:
        ax.plot(*case[key].T, color=color, lw=width, ls=style, zorder=4 if key != "guide" else 5)
    for key, color, marker in (("optimized_shifts", PLAN, "s"), ("actual_shifts", TRACK, "x")):
        ax.scatter(*case[key].T, marker=marker, s=15 if overview else 34,
                   facecolors="none" if marker == "s" else color,
                   edgecolors=color if marker == "s" else None, linewidths=1, zorder=6)
    for key, color, style, marker in (("start", INK, "-", "^"), ("goal", GOAL, "--", "D")):
        ax.add_patch(Polygon(footprint(case[key], case["vehicle"]), fill=False, ec=color,
                             ls=style, lw=1.25, zorder=7))
        ax.plot(*case[key][:2], marker=marker, ms=3 if overview else 5,
                color=color, linestyle="none", zorder=7)
    xmin, ymin, xmax, ymax = case["bounds"]
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), aspect="equal")
    ax.set_facecolor("#f6f8fa")
    ax.grid(color="#dee4ea", linewidth=0.55)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_color("#9ca7b3")
    ax.tick_params(labelsize=8 if overview else 10, colors=INK, length=2)
    ax.xaxis.set_major_locator(MaxNLocator(4 if overview else 7))
    ax.yaxis.set_major_locator(MaxNLocator(4 if overview else 7))
    ax.set_title(f'{case["name"]}  ·  {case["status"]}', loc="left",
                 fontsize=10 if overview else 14, color=INK if len(case["plan"]) else "#9a4218")
    if not overview:
        ax.set(xlabel="x（m）", ylabel="y（m）")


def legend(fig, y):
    handles = [Line2D([], [], color=color, lw=width, ls=style, label=label)
               for _, label, color, width, style in LAYERS]
    for color, marker, label in ((INK, "^", "起点"), (GOAL, "D", "目标"),
                                 (PLAN, "s", "优化换挡"), (TRACK, "x", "实际换挡")):
        handles.append(Line2D([], [], color=color, marker=marker, ls="none", label=label,
                              markerfacecolor="none" if marker == "s" else color))
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, y), frameon=False,
               ncol=4, columnspacing=1.65)


def static_plots(cases, output):
    from matplotlib.font_manager import fontManager

    available = {font.name for font in fontManager.ttflist}
    cjk = next((font for font in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Droid Sans Fallback")
                if font in available), None)
    if cjk is None:
        raise RuntimeError("Install a Noto Sans CJK font to render the Chinese plot labels")
    plt.rcParams.update({"font.family": ["DejaVu Sans", cjk],
                         "text.color": INK, "axes.labelcolor": INK})
    per_case = output / "figures"
    per_case.mkdir(exist_ok=True)
    for case in cases:
        fig, ax = plt.subplots(figsize=(8, 6))
        fig.subplots_adjust(left=.10, right=.96, bottom=.20, top=.86)
        fig.suptitle("TPCAP2022  /  Self H-OBCA + 双轨迹人工参考 NMPC", x=.1, ha="left")
        draw(ax, case)
        if case["status"] == "到位":
            metrics = case["metrics"]
            note = (f'闭环 {float(metrics["time_s"]):.1f} s    '
                    f'终点位置误差 {float(metrics["goal_position_m"]) * 100:.2f} cm    '
                    f'车身最小净距下界 {float(metrics["clearance_m"]) * 100:.2f} cm')
        elif not len(case["guide"]):
            note = f'搜索已扩展 {case["expanded"]:,} 个节点，未能生成粗路径。'
        else:
            note = case["reason"]
        fig.text(.1, .108, note, fontsize=10)
        legend(fig, .015)
        fig.savefig(per_case / f'{case["name"]}.png', dpi=170)
        plt.close(fig)
    fig, axes = plt.subplots(4, 5, figsize=(17, 13))
    fig.subplots_adjust(left=.045, right=.978, bottom=.094, top=.89, wspace=.28, hspace=.38)
    fig.text(.045, .968, "TPCAP2022 规划与轨迹跟踪", fontsize=24)
    delivered = sum(case["status"] == "到位" for case in cases)
    fig.text(.045, .935, f"官方 20 例  /  闭环到位 {delivered} 例  /  后轴中心坐标，单位 m", fontsize=13)
    for ax, case in zip(axes.flat, cases, strict=True):
        draw(ax, case, overview=True)
    legend(fig, .027)
    fig.savefig(output / "overview.png", dpi=160)
    plt.close(fig)


def inline_case(case):
    plant = case["plant"]
    if len(plant):
        samples = np.searchsorted(plant[:, 0], np.arange(0, plant[-1, 0], .10))
        samples = np.unique(np.r_[samples, len(plant) - 1])
        plant = plant[samples, :4]
    keys = ("name", "status", "vehicle", "start", "goal", "bounds",
            "obstacles", "guide", "plan", "optimized_shifts", "actual_shifts")
    arrays = {key: case[key] for key in keys}
    for key, values in arrays.items():
        if isinstance(values, np.ndarray):
            arrays[key] = values.round(4).tolist()
    arrays["obstacles"] = [polygon.round(4).tolist() for polygon in case["obstacles"]]
    arrays["plant"] = plant.round(4).tolist()
    arrays["expanded"] = case["expanded"]
    return arrays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--inline", type=Path)
    args = parser.parse_args()
    with (args.run / "metrics.csv").open(newline="") as stream:
        metrics = {row["case"]: row for row in csv.DictReader(stream) if row["mode"] == "dual"}
    cases = [load_case(name, args.cases, args.run, metrics[name])
             for name in (f"Case{i}" for i in range(1, 21))]
    args.output.mkdir(parents=True, exist_ok=True)
    static_plots(cases, args.output)
    if args.inline:
        template = Path(__file__).with_name("tpcap_tracking_view.html").read_text()
        data = json.dumps([inline_case(case) for case in cases], separators=(",", ":"),
                          ensure_ascii=False, allow_nan=False)
        fragment = template.replace("__TPCAP_DATA__", data.replace("<", "\\u003c"), 1)
        if len(fragment.encode("utf-8")) >= 1_000_000:
            raise ValueError("inline chart exceeds its size budget")
        args.inline.write_text(fragment)


if __name__ == "__main__":
    main()
