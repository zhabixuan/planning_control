#!/usr/bin/env python3
"""Method figures for the midterm report (geometry, corridor, envelope, bounds).

All values are recomputed from the project's own data:
  * vehicle geometry from VehicleParameters (L_F, L_W, L_R, L_B);
  * case obstacles from ParkingBenchmarkCases/CaseN.csv;
  * trajectories and corridors from output/parking_benchmark_hybrid_a_star/CaseN.csv.
The formulas implemented here are the ones used by the C++ sources.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

ROOT = Path(__file__).resolve().parents[2]
CASES = ROOT / "ParkingBenchmarkCases"
RESULTS = ROOT / "output" / "parking_benchmark_hybrid_a_star"
OUT = ROOT / "midterm_report" / "figures" / "generated"

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Arial", "DejaVu Sans", "Liberation Sans"],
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
})

BLUE = "#0F4D92"
BLUE2 = "#3775BA"
GREEN = "#4C9F70"
GRAY = "#767676"
LIGHT = "#D9D9D9"
DARK = "#272727"
GOLD = "#C98A1B"

# VehicleParameters (types.hpp): paper Table I.
L_F, L_W, L_R, L_B = 0.96, 2.80, 0.929, 1.942
LEN = L_F + L_W + L_R
D_F = (3 * L_W + 3 * L_F - L_R) / 4
D_R = (L_W + L_F - 3 * L_R) / 4
R_D = 0.25 * math.sqrt(LEN ** 2 + 4 * L_B ** 2)
V_MAX, A_MAX, PHI_MAX, OMEGA_MAX = 2.5, 0.4, 0.7, 0.5


def read_case(path: Path):
    values = [float(x) for x in path.read_text().strip().split(",")]
    start = tuple(values[0:3])
    goal = tuple(values[3:6])
    count = int(values[6])
    offset = 7 + count
    polygons = []
    for i in range(count):
        n = int(values[7 + i])
        pts = [(values[offset + 2 * j], values[offset + 2 * j + 1]) for j in range(n)]
        offset += 2 * n
        polygons.append(pts)
    return start, goal, polygons


def read_result(path: Path):
    coarse, optimized, front, rear = [], [], [], []
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            kind = row["kind"]
            if kind == "coarse":
                coarse.append((float(row["x"]), float(row["y"]), float(row["theta"])))
            elif kind == "optimized":
                optimized.append({k: float(row[k]) for k in ("x", "y", "theta", "v", "phi", "a", "omega", "t")})
            elif kind == "front_corridor":
                front.append((float(row["xmin"]), float(row["xmax"]), float(row["ymin"]), float(row["ymax"])))
            elif kind == "rear_corridor":
                rear.append((float(row["xmin"]), float(row["xmax"]), float(row["ymin"]), float(row["ymax"])))
    return coarse, optimized, front, rear


def vehicle_polygon(x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    corners = [(-L_R, -L_B / 2), (-L_R, L_B / 2), (L_W + L_F, L_B / 2), (L_W + L_F, -L_B / 2)]
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in corners]


def disc_centers(x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    return (x + D_F * c, y + D_F * s), (x + D_R * c, y + D_R * s)


def style_axes(ax, xlabel, ylabel):
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_aspect("equal", adjustable="box")


def fig_two_disc_model() -> Path:
    """图1: two discs covering the vehicle, all dimensions from the code."""
    fig, ax = plt.subplots(figsize=(5.45, 2.35))
    body = vehicle_polygon(0.0, 0.0, 0.0)
    ax.add_patch(Polygon(body, closed=True, facecolor="#EAF0F8", edgecolor=DARK, linewidth=1.1, zorder=3))
    for cx, tint, label in ((D_F, "#8FB3DA", r"$P_f$"), (D_R, "#E4C583", r"$P_r$")):
        ax.add_patch(Circle((cx, 0.0), R_D, fill=False, linestyle=(0, (4, 2)), linewidth=0.9,
                            edgecolor=tint if tint != "#8FB3DA" else BLUE2, zorder=2))
        ax.plot([cx], [0.0], marker="o", markersize=3.2, color=DARK, zorder=4)
        ax.annotate(label, (cx, 0.0), textcoords="offset points", xytext=(0, 6), fontsize=8, ha="center")
    ax.plot([0, 0], [-L_B / 2 - 0.45, -L_B / 2 - 0.1], color=GRAY, linewidth=0.6)
    ax.annotate("rear axle", (0.06, -L_B / 2 - 0.45), ha="left", va="top", fontsize=7, color=GRAY)
    ax.set_xlim(-2.0, LEN + 0.35)
    ax.set_ylim(-R_D - 0.35, R_D + 0.55)
    ax.set_xticks([-L_R, 0, L_W + L_F])
    ax.set_xticklabels([r"$-L_R$", "0", r"$L_W+L_F$"])
    ax.set_yticks([-L_B / 2, L_B / 2])
    ax.set_yticklabels([r"$-L_B/2$", r"$L_B/2$"])
    style_axes(ax, "x (m)", "y (m)")
    ax.text(0.02, 0.97, r"$r_D$ coverage", transform=ax.transAxes, fontsize=7.5, va="top", color=BLUE2)
    fig.tight_layout(pad=0.3)
    out = OUT / "fig_twodisc_model.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def _seg_distance(p, q, a, b):
    def dot(u, v):
        return u[0] * v[0] + u[1] * v[1]

    def clamp(value, lo, hi):
        return max(lo, min(hi, value))

    u = (q[0] - p[0], q[1] - p[1])
    v = (b[0] - a[0], b[1] - a[1])
    w = (p[0] - a[0], p[1] - a[1])
    a1, b1, c1, d1 = dot(u, u), dot(u, v), dot(v, v), dot(u, w)
    e1, f1 = dot(v, w), 1e-12
    denom = a1 * c1 - b1 * b1
    if denom < f1:
        s1, t1 = 0.0, (b1 / c1 if c1 > f1 else 0.0)
    else:
        s1 = clamp((b1 * e1 - c1 * d1) / denom, 0.0, 1.0)
        t1 = (b1 * s1 + e1) / c1
    if t1 < 0.0:
        t1, s1 = 0.0, clamp(-d1 / a1, 0.0, 1.0)
    elif t1 > 1.0:
        t1, s1 = 1.0, clamp((b1 - d1) / a1, 0.0, 1.0)
    return math.hypot(w[0] + s1 * u[0] - t1 * v[0], w[1] + s1 * u[1] - t1 * v[1])


def _box_polygon_distance(box, poly):
    (x0, x1, y0, y1) = box
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    for i in range(4):
        for j in range(len(poly)):
            if _seg_distance(corners[i], corners[(i + 1) % 4], poly[j], poly[(j + 1) % len(poly)]) == 0.0:
                return 0.0
    inside_a = any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in poly)
    if inside_a:
        return 0.0
    best = float("inf")
    for i in range(4):
        for j in range(len(poly)):
            best = min(best, _seg_distance(corners[i], corners[(i + 1) % 4], poly[j], poly[(j + 1) % len(poly)]))
    return best


def _local_box(center, polygon, step=0.1, limit=10.0, radius=R_D):
    """Port of GenerateLocalBox() in trajectory_optimizer.cpp."""
    x, y = center
    box = [x, x, y, y]
    grown = [0.0, 0.0, 0.0, 0.0]
    active = [True] * 4
    stages = []
    while any(active):
        for direction in range(4):
            if not active[direction]:
                continue
            increment = min(step, limit - grown[direction])
            if increment <= 1e-12:
                active[direction] = False
                continue
            trial = list(box)
            if direction == 0:
                trial[3] += increment
            elif direction == 1:
                trial[0] -= increment
            elif direction == 2:
                trial[2] -= increment
            else:
                trial[1] += increment
            if _box_polygon_distance(trial, polygon) <= radius:
                active[direction] = False
            else:
                box = trial
                grown[direction] += increment
                stages.append(tuple(box))
                if grown[direction] + 1e-12 >= limit:
                    active[direction] = False
    return box, stages


def _offset_polygon(polygon, distance):
    """Outward offset of a convex polygon (obstacle dilatation by r_D)."""
    n = len(polygon)
    area = sum(polygon[i][0] * polygon[(i + 1) % n][1] - polygon[(i + 1) % n][0] * polygon[i][1] for i in range(n))
    sign = 1.0 if area > 0 else -1.0
    lines = []
    for i in range(n):
        a, b = polygon[i], polygon[(i + 1) % n]
        dx, dy = b[0] - a[0], b[1] - a[1]
        norm = math.hypot(dx, dy)
        nx, ny = sign * dy / norm, -sign * dx / norm
        lines.append(((a[0] + nx * distance, a[1] + ny * distance), (dx, dy)))
    out = []
    for i in range(n):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        denom = d1[0] * d2[1] - d1[1] * d2[0]
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / denom
        out.append((p1[0] + d1[0] * t, p1[1] + d1[1] * t))
    return out


def fig_speed_envelope(case_id: int = 44) -> Path:
    """图3: initial speed envelope rebuilt from the coarse path (Eq. 13-14)."""
    coarse, _, _, _ = read_result(RESULTS / f"Case{case_id}.csv")
    s = [0.0]
    for i in range(1, len(coarse)):
        s.append(s[-1] + math.hypot(coarse[i][0] - coarse[i - 1][0], coarse[i][1] - coarse[i - 1][1]))
    direction = [1]
    for i in range(1, len(coarse)):
        dx = coarse[i][0] - coarse[i - 1][0]
        dy = coarse[i][1] - coarse[i - 1][1]
        projection = dx * math.cos(coarse[i - 1][2]) + dy * math.sin(coarse[i - 1][2])
        direction.append(1 if projection >= 0 else -1)
    speed = [0.0] * len(coarse)
    start = 0
    while start + 1 < len(coarse):
        end = start + 1
        while end + 1 < len(coarse) and direction[end + 1] == direction[start]:
            end += 1
        for i in range(start, end + 1):
            reach = max(0.0, min(s[i] - s[start], s[end] - s[i]))
            speed[i] = direction[start] * min(V_MAX, math.sqrt(2 * A_MAX * reach))
        speed[start] = speed[end] = 0.0
        start = end

    fig, ax = plt.subplots(figsize=(5.45, 2.25))
    ax.plot(s, speed, color=BLUE, linewidth=1.2, zorder=3)
    ax.axhline(0, color=GRAY, linewidth=0.6, zorder=1)
    ax.fill_between(s, 0, speed, color=BLUE, alpha=0.10)
    changes = [s[i] for i in range(1, len(direction)) if direction[i] != direction[i - 1]]
    for value in changes:
        ax.axvline(value, color=GRAY, linestyle=(0, (2, 2)), linewidth=0.7, zorder=2)
    ax.set_xlim(s[0], s[-1])
    ax.set_ylim(-V_MAX * 1.12, V_MAX * 1.12)
    ax.set_yticks([-V_MAX, 0, V_MAX])
    ax.set_yticklabels([r"$-v_{max}$", "0", r"$v_{max}$"])
    ax.set_xlabel("arc length s (m)")
    ax.set_ylabel("initial speed v (m/s)")
    if changes:
        ax.text(changes[0] + 0.35, V_MAX * 0.72, "gear change (v = 0)",
                fontsize=7, color=GRAY, va="center", ha="left")
    fig.tight_layout(pad=0.3)
    out = OUT / "fig_speed_envelope.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def fig_bound_profiles() -> Path:
    """图7: optimized profiles against the box bounds of Eq. (9)."""
    cases = [(85, BLUE, "-", "Case 85"), (113, GREEN, "--", "Case 113")]
    limits = [("v (m/s)", "v", V_MAX), ("a (m/s$^2$)", "a", A_MAX),
              (r"$\varphi$ (rad)", "phi", PHI_MAX), (r"$\omega$ (rad/s)", "omega", OMEGA_MAX)]
    fig, axes = plt.subplots(2, 2, figsize=(5.45, 3.3))
    for ax, (ylabel, key, bound) in zip(axes.flat, limits):
        for case_id, color, style, label in cases:
            _, optimized, _, _ = read_result(RESULTS / f"Case{case_id}.csv")
            t = [p["t"] for p in optimized]
            ax.plot(t, [p[key] for p in optimized], color=color, linestyle=style, linewidth=1.1, label=label)
        ax.axhline(bound, color=GRAY, linestyle=(0, (4, 2)), linewidth=0.8)
        ax.axhline(-bound, color=GRAY, linestyle=(0, (4, 2)), linewidth=0.8)
        ax.set_ylabel(ylabel)
        ax.set_ylim(-bound * 1.45, bound * 1.45)
        ax.set_yticks([-bound, 0, bound])
        ax.tick_params(labelsize=7)
    for ax in axes[1]:
        ax.set_xlabel("t (s)")
    axes[0, 0].legend(loc="lower left", ncol=2, fontsize=6.5)
    axes[0, 0].text(0.02, 0.95, "dashed: bounds of Eq. (9)", transform=axes[0, 0].transAxes,
                    fontsize=6.5, va="top", color=GRAY)
    fig.tight_layout(pad=0.3, h_pad=0.6, w_pad=0.8)
    out = OUT / "fig_bound_profiles.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    for path in (fig_two_disc_model(), fig_speed_envelope(), fig_bound_profiles()):
        print(path)


if __name__ == "__main__":
    main()
