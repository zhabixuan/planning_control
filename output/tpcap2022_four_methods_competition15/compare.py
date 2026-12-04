"""Audit the four planners against the original TPCAP obstacle polygons."""
import argparse
import csv
import ctypes as ct
from ctypes.util import find_library
from collections import defaultdict
import hashlib
from math import atan2, cos, sin
from pathlib import Path
from statistics import median, quantiles

import numpy as np

from run import OUT, ROOT, METHODS

REAR, FRONT, HALF_WIDTH = 0.929, 3.76, 0.971
CORNERS = np.array([[-REAR, -HALF_WIDTH], [FRONT, -HALF_WIDTH],
                    [FRONT, HALF_WIDTH], [-REAR, HALF_WIDTH]])


class Geometry:
    def __init__(self, polygons):
        library = find_library("geos_c")
        if not library:
            raise RuntimeError("GEOS C runtime is required")
        lib = ct.CDLL(library)
        ptr = ct.c_void_p
        signatures = {
            "initGEOS_r": (ptr, (ptr, ptr)),
            "finishGEOS_r": (None, (ptr,)),
            "GEOSGeomFromWKT_r": (ptr, (ptr, ct.c_char_p)),
            "GEOSGeom_destroy_r": (None, (ptr, ptr)),
            "GEOSisValid_r": (ct.c_byte, (ptr, ptr)),
            "GEOSMakeValid_r": (ptr, (ptr, ptr)),
            "GEOSPrepare_r": (ptr, (ptr, ptr)),
            "GEOSPreparedGeom_destroy_r": (None, (ptr, ptr)),
            "GEOSPreparedIntersects_r": (ct.c_byte, (ptr, ptr, ptr)),
            "GEOSRelatePattern_r": (ct.c_byte, (ptr, ptr, ptr, ct.c_char_p)),
        }
        for name, (result, args) in signatures.items():
            function = getattr(lib, name)
            function.restype, function.argtypes = result, args
        self.lib = lib
        self.context = lib.initGEOS_r(None, None)
        if not self.context:
            raise RuntimeError("GEOS initialization failed")
        self.obstacles = []
        self.repairs = 0
        self.bounds = np.array([(p.min(axis=0), p.max(axis=0)) for p in polygons])
        for polygon in polygons:
            geom = self.polygon(polygon)
            if not self.boolean(lib.GEOSisValid_r(self.context, geom)):
                fixed = lib.GEOSMakeValid_r(self.context, geom)
                lib.GEOSGeom_destroy_r(self.context, geom)
                geom = fixed
                self.repairs += 1
            prepared = lib.GEOSPrepare_r(self.context, geom) if geom else None
            if not prepared:
                raise RuntimeError("Unable to prepare obstacle")
            self.obstacles.append((geom, prepared))

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for geom, prepared in self.obstacles:
            self.lib.GEOSPreparedGeom_destroy_r(self.context, prepared)
            self.lib.GEOSGeom_destroy_r(self.context, geom)
        self.lib.finishGEOS_r(self.context)

    @staticmethod
    def boolean(value):
        if value not in (0, 1):
            raise RuntimeError(f"GEOS predicate failed: {value}")
        return bool(value)

    def polygon(self, vertices):
        coordinates = ",".join(f"{x:.17g} {y:.17g}" for x, y in (*vertices, vertices[0]))
        geom = self.lib.GEOSGeomFromWKT_r(self.context, f"POLYGON (({coordinates}))".encode())
        if not geom:
            raise RuntimeError("Invalid polygon encoding")
        return geom

    def overlaps(self, poses):
        if len(poses) == 0 or not self.obstacles:
            return False
        cosine, sine = np.cos(poses[:, 2, None]), np.sin(poses[:, 2, None])
        x, y = CORNERS.T
        rectangles = np.stack((poses[:, 0, None] + cosine * x - sine * y,
                               poses[:, 1, None] + sine * x + cosine * y), axis=-1)
        lo, hi = rectangles.min(axis=1), rectangles.max(axis=1)
        mask = np.all((lo[:, None, :] < self.bounds[None, :, 1]) &
                      (hi[:, None, :] > self.bounds[None, :, 0]), axis=-1)
        for i in np.flatnonzero(mask.any(axis=1)):
            body = self.polygon(rectangles[i])
            try:
                for j in np.flatnonzero(mask[i]):
                    geom, prepared = self.obstacles[j]
                    intersects = self.lib.GEOSPreparedIntersects_r(self.context, prepared, body)
                    if self.boolean(intersects) and self.boolean(self.lib.GEOSRelatePattern_r(
                            self.context, geom, body, b"T********")):
                        return True
            finally:
                self.lib.GEOSGeom_destroy_r(self.context, body)
        return False


def read_case(case):
    with (ROOT / "datasets/TPCAP2022/cases" / f"Case{case}.csv").open() as stream:
        values = np.asarray(next(csv.reader(stream)), dtype=float)
    origin = values[:2]
    goal = np.array([*(values[3:5] - origin), values[5]])
    count = int(values[6])
    offset = 7 + count
    polygons = []
    for size in values[7:offset].astype(int):
        polygons.append(values[offset:offset + 2 * size].reshape(-1, 2) - origin)
        offset += size * 2
    if offset != len(values):
        raise ValueError(f"Invalid TPCAP case {case}")
    return goal, polygons


def sweep(poses, geometry, step, heading_step):
    for left, right in zip(poses[:-1], poses[1:]):
        delta = right - left
        count = max(1, int(np.ceil(max(np.linalg.norm(delta[:2]) / step,
                                       abs(delta[2]) / heading_step))))
        interior = left + np.arange(1, count)[:, None] * delta / count
        if geometry.overlaps(interior):
            return True
    return False


def audit(path, goal, geometry):
    with path.open() as stream:
        trajectory = np.array([[float(r[k]) for k in ("x", "y", "theta", "v", "t", "a", "phi", "omega")]
                               for r in csv.DictReader(stream) if r["kind"] == "optimized"])
    if not len(trajectory):
        return {}
    if not np.isfinite(trajectory).all() or np.any(np.diff(trajectory[:, 4]) <= 0.0):
        raise ValueError(f"Invalid optimized trajectory {path}")
    poses = trajectory[:, :3].copy()
    poses[:, 2] = np.unwrap(poses[:, 2])
    coarse = sweep(poses, geometry, 0.0025, 0.001)
    fine = sweep(poses, geometry, 0.00125, 0.0005)
    end = trajectory[-1]
    position = float(np.linalg.norm(end[:2] - goal[:2]))
    dtheta = end[2] - goal[2]
    angle = abs(atan2(sin(dtheta), cos(dtheta)))
    speed = abs(end[3])
    within_limits = np.all(np.max(np.abs(trajectory[:, [3, 5, 6, 7]]), axis=0)
                           <= np.array([2.5, 1.0, 0.75, 0.5]) + 2e-6)
    return {
        "rows": len(trajectory),
        "arrived": int(position <= 0.1 and angle <= 0.05 and speed <= 0.1),
        "goal_position_m": position, "goal_angle_rad": angle, "goal_speed_mps": speed,
        "knot_overlap": int(geometry.overlaps(poses)),
        "inter_knot_overlap": int(coarse or fine), "sampling_agrees": int(coarse == fine),
        "repaired_polygons": geometry.repairs,
        "knot_limits_satisfied": int(within_limits),
    }


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def numeric_median(values):
    available = [float(value) for value in values if value != ""]
    return median(available) if available else ""


def p95(values):
    return quantiles(values, n=100, method="inclusive")[94] if len(values) > 1 else (
        values[0] if values else "")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    output = args.output
    with (output / "attempts.csv").open() as stream:
        raw = list(csv.DictReader(stream))
    repeats = {r["repeat"] for r in raw}
    n = len(repeats)
    groups = defaultdict(list)
    for run in raw:
        groups[(int(run["case"]), run["method"])].append(run)
    keys = {(case, method) for case in range(1, 21) for method in METHODS}
    assert repeats == {str(i) for i in range(1, n + 1)}
    assert set(groups) == keys and all({r["repeat"] for r in rows} == repeats
                                       and len(rows) == n for rows in groups.values())
    detail, per_case = [], []
    for case in range(1, 21):
        goal, polygons = read_case(case)
        with Geometry(polygons) as geometry:
            cache = {}
            for method in METHODS:
                combined = []
                for row in groups[(case, method)]:
                    path = output / "trajectories" / row["repeat"] / f"Case{case:02d}_{method}.csv"
                    checked = {}
                    if path.is_file():
                        digest = hashlib.sha256(path.read_bytes()).digest()
                        if digest not in cache:
                            cache[digest] = audit(path, goal, geometry)
                        checked = cache[digest]
                        assert int(row["optimized_points"]) == checked.get("rows", 0)
                    if checked:
                        assert checked["sampling_agrees"], (case, method, row["repeat"])
                    geometric = bool(checked and not checked["knot_overlap"] and
                                     not checked["inter_knot_overlap"])
                    native_arrived = row["native"] == "1" and checked.get("arrived") == 1
                    planned = (float(row["search_ms"]) + float(row["optimization_ms"] or 0)
                               if row["search_ms"] else "")
                    audit_fields = {k: checked.get(k, "") for k in
                                    ("goal_position_m", "goal_angle_rad", "goal_speed_mps",
                                     "knot_overlap", "inter_knot_overlap", "sampling_agrees",
                                     "repaired_polygons", "knot_limits_satisfied")}
                    combined.append({**row, **audit_fields, "planning_ms": planned,
                                     "has_output": int(bool(checked)),
                                     "native_arrived": int(native_arrived),
                                     "geometry_pass_in_budget": int(native_arrived and geometric
                                                                    and row["timeout"] == "0")})
                detail.extend(combined)
                reported = ("guide", "native", "has_output", "native_arrived",
                            "geometry_pass_in_budget", "knot_overlap", "inter_knot_overlap", "timeout")
                counts = {f"{key}_runs": sum(int(r[key] or 0) for r in combined) for key in reported}
                time_fields = ("search_ms", "optimization_ms", "planning_ms", "total_ms",
                               "goal_position_m", "goal_angle_rad", "goal_speed_mps")
                times = {key: numeric_median(r[key] for r in combined) for key in time_fields}
                per_case.append({"case": case, "method": method, "attempts": n, **counts, **times,
                                 "example_status": combined[0]["message"]})
    write_csv(output / "audited_attempts.csv", detail)
    write_csv(output / "per_case.csv", per_case)
    summaries = []
    for method in METHODS:
        rows = [r for r in per_case if r["method"] == method]
        count = lambda key: sum(r[f"{key}_runs"] == n for r in rows)
        timing = lambda key: [r[key] for r in rows if r[key] != ""]
        plans = timing("planning_ms")
        end_to_end = timing("total_ms")
        assert len(plans) == len(end_to_end) == 20, "Censored timing needs separate treatment"
        summaries.append({
            "method": method,
            "guide": count("guide"), "native": count("native"), "output": count("has_output"),
            "native_arrived": count("native_arrived"),
            "geometry_pass_in_budget": count("geometry_pass_in_budget"),
            "knot_overlap": sum(r["knot_overlap_runs"] > 0 for r in rows),
            "inter_knot_overlap": sum(r["inter_knot_overlap_runs"] > 0 for r in rows),
            "timed_out_cases": sum(r["timeout_runs"] > 0 for r in rows),
            "search_p50_ms": median(timing("search_ms")),
            "search_p95_ms": p95(timing("search_ms")),
            "optimization_count": len(timing("optimization_ms")),
            "optimization_p50_ms": median(timing("optimization_ms")),
            "optimization_p95_ms": p95(timing("optimization_ms")),
            "planning_p50_ms": median(plans),
            "planning_p95_ms": p95(plans),
            "end_to_end_p50_ms": median(end_to_end),
            "end_to_end_p95_ms": p95(end_to_end),
            "native_cases_planning_p50_ms": median(r["planning_ms"] for r in rows
                                                   if r["native_runs"] == n),
        })
    write_csv(output / "summary.csv", summaries)


if __name__ == "__main__":
    main()
