#!/usr/bin/env python3
"""Independently check accepted TPCAP held-command trajectories with raw polygons and GEOS."""
import argparse
from contextlib import contextmanager
import csv
import ctypes as c
from ctypes.util import find_library
import math
from pathlib import Path

from run_self_h_obca_validation import DATA

FRONT, REAR, HALF_WIDTH, WHEELBASE = 3.76, 0.929, 0.971, 2.8
RADIUS = math.hypot(FRONT, HALF_WIDTH)
PAD = 1e-8  # Metres, including the independent flow and distance calculations.


class Geos:
    def __init__(self):
        path = find_library("geos_c")
        if path is None:
            raise RuntimeError("The independent audit requires libgeos_c")
        lib = c.CDLL(path)
        self.lib = lib
        ptr, number = c.c_void_p, c.c_double
        api = {
            "initGEOS": ([ptr, ptr], None),
            "GEOSGeomFromWKT": ([c.c_char_p], ptr),
            "GEOSConvexHull": ([ptr], ptr),
            "GEOSDistance": ([ptr, ptr, c.POINTER(number)], c.c_int),
            "GEOSGeom_destroy": ([ptr], None),
        }
        for name, (params, returns) in api.items():
            function = getattr(lib, name)
            function.argtypes, function.restype = params, returns
        lib.initGEOS(None, None)

    def from_wkt(self, kind, points):
        vertices = ", ".join(f"{x:.17g} {y:.17g}" for x, y in points)
        text = f"POLYGON (({vertices}))" if kind == "polygon" else f"MULTIPOINT ({vertices})"
        geometry = self.lib.GEOSGeomFromWKT(text.encode())
        if not geometry:
            raise ValueError(text)
        return geometry

    @contextmanager
    def obstacle_map(self, polygons):
        shapes = [
            (bounds(polygon), self.from_wkt("polygon", [*polygon, polygon[0]]))
            for polygon in polygons
        ]
        try:
            yield shapes
        finally:
            for _, shape in shapes:
                self.lib.GEOSGeom_destroy(shape)

    def clearance(self, points, obstacles, threshold):
        xmin, xmax, ymin, ymax = bounds(points)
        candidates = [
            geometry for (x0, x1, y0, y1), geometry in obstacles
            if max(x0 - xmax, xmin - x1, y0 - ymax, ymin - y1) <= threshold + PAD
        ]
        if not candidates:
            return math.inf
        cloud = self.from_wkt("points", points)
        hull = self.lib.GEOSConvexHull(cloud)
        self.lib.GEOSGeom_destroy(cloud)
        if not hull:
            raise RuntimeError("GEOS could not construct the footprint hull")
        minimum = math.inf
        try:
            for obstacle in candidates:
                distance = c.c_double()
                if self.lib.GEOSDistance(hull, obstacle, c.byref(distance)) != 1:
                    raise RuntimeError("GEOS could not measure clearance")
                minimum = min(minimum, distance.value)
        finally:
            self.lib.GEOSGeom_destroy(hull)
        return minimum


def bounds(points):
    xs, ys = zip(*points)
    return min(xs), max(xs), min(ys), max(ys)


def read_case(path):
    values = [float(v) for v in path.read_text().splitlines()[0].split(",")]
    x, y, angle, gx, gy, heading, count = values[:7]
    count = int(count)
    position = 7 + count
    polygons = []
    for size in map(int, values[7:position]):
        polygons.append([(values[i] - x, values[i + 1] - y)
                         for i in range(position, position + 2 * size, 2)])
        position += 2 * size
    if position != len(values):
        raise ValueError(f"Unexpected polygon data in {path}")
    return (0.0, 0.0, angle), (gx - x, gy - y, heading), polygons


def read_trajectory(path):
    fields = ("x", "y", "theta", "v", "phi", "a", "t")
    with path.open(newline="") as stream:
        return [tuple(float(row[key]) for key in fields)
                for row in csv.DictReader(stream) if row["kind"] == "optimized"]


def footprint(pose):
    x, y, angle = pose
    cosine, sine = math.cos(angle), math.sin(angle)
    return [(x + a * cosine - b * sine, y + a * sine + b * cosine)
            for a in (-REAR, FRONT) for b in (-HALF_WIDTH, HALF_WIDTH)]


def advance(pose, distance, curvature):
    # Integrate cos(theta + curvature*s), sin(theta + curvature*s) using
    # five-point Gauss-Legendre quadrature on two equal subintervals of arc length.
    nodes = (0.0, -0.5384693101056831, 0.5384693101056831,
             -0.906179845938664, 0.906179845938664)
    weights = (0.5688888888888889, 0.4786286704993665, 0.4786286704993665,
               0.2369268850561891, 0.2369268850561891)
    x, y, heading = pose
    turn = curvature * distance
    for center in (0.25, 0.75):
        for node, weight in zip(nodes, weights):
            direction = heading + turn * (center + 0.25 * node)
            x += 0.25 * distance * weight * math.cos(direction)
            y += 0.25 * distance * weight * math.sin(direction)
    return x, y, heading + turn


def audit(geos, obstacles, trajectory, start, goal, clearance, competition, exact):
    pose, speed, steer, previous = start, 0.0, 0.0, None
    maximum_error = 0.0
    subdivisions = 0
    reverse, acceleration, steering = (2.5, 1.0, 0.75) if competition else (1.0, 0.4, 0.7)
    status, first_time = "clear", ""
    if len(trajectory) < 2 or trajectory[0][-1] != 0.0:
        raise ValueError("An accepted trajectory must start at time zero and have at least one interval")
    for point, following in zip(trajectory, trajectory[1:]):
        _, _, _, _, command, accel, time = point
        h = following[-1] - time
        end_speed = speed + accel * h
        if not (h > 0 and abs(command - steer) <= 0.5 * (previous or h) + 2e-6 * (previous or h)
                and abs(command) <= steering + 2e-6 and abs(accel) <= acceleration + 2e-6
                and min(speed, end_speed) >= -reverse - 2e-6 and max(speed, end_speed) <= 2.5 + 2e-6):
            return "limits", subdivisions, time, maximum_error
        curvature = math.tan(command) / WHEELBASE

        def sweep(a, b, depth=0):
            nonlocal subdivisions
            span = b - a
            error = abs(curvature) * (1.0 + RADIUS * abs(curvature)) * span ** 2 / 8.0
            p = footprint(advance(pose, a, curvature))
            q = footprint(advance(pose, b, curvature))
            if geos.clearance(p + q, obstacles, clearance + error + PAD) > clearance + error + PAD:
                return "clear"
            mid = (a + b) / 2.0
            samples = [geos.clearance(body, obstacles, clearance + PAD)
                       for body in (p, q, footprint(advance(pose, mid, curvature)))]
            if min(samples) <= clearance:
                return "collision"
            if depth == 16 or min(samples) <= clearance + PAD:
                return "uncertified"
            subdivisions += 1
            left = sweep(a, mid, depth + 1)
            right = sweep(mid, b, depth + 1)
            if "collision" in (left, right):
                return "collision"
            return "clear" if left == right == "clear" else "uncertified"

        travel = h * (speed + 0.5 * accel * h)
        arc_positions = [0.0, travel]
        if speed * end_speed < 0:
            arc_positions.append(-0.5 * speed * speed / accel)
        if status != "collision":
            interval_status = sweep(min(arc_positions), max(arc_positions))
            if (status == "clear" and interval_status != "clear") or interval_status == "collision":
                status, first_time = interval_status, time
        pose = advance(pose, travel, curvature)
        speed, steer, previous = end_speed, command, h
        maximum_error = max(maximum_error, math.hypot(pose[0] - following[0], pose[1] - following[1]),
                            abs(math.remainder(pose[2] - following[2], 2 * math.pi)),
                            abs(speed - following[3]))
    if status == "clear" and ((exact and maximum_error > 1e-4) or abs(speed) > 0.10 or
                             math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > 0.10 or
                             abs(math.remainder(pose[2] - goal[2], 2 * math.pi)) > 0.05):
        status = "replay"
    return status, subdivisions, first_time, maximum_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("--clearance", type=float, default=0.0)
    parser.add_argument("--tpcap-competition-limits", action="store_true")
    parser.add_argument("--first-run-only", action="store_true",
                        help="Audit run 0 when later attempts lack trajectory exports.")
    args = parser.parse_args()
    geos = Geos()
    with (args.experiment / "attempts.csv").open(newline="") as attempts, \
         (args.experiment / "independent_replay.csv").open("w", newline="") as report:
        writer = csv.writer(report)
        writer.writerow(("case", "run", "mode", "status", "subdivisions", "first_interval_s",
                         "max_knot_deviation"))
        for row in csv.DictReader(attempts):
            if row["strict"] != "1" or (args.first_run_only and row["run"] != "0"):
                continue
            case = Path(row["case"])
            directory = args.experiment / "trajectories" / "official"
            filename = f"{case.stem}_0_0_{row['mode']}.csv"
            trace = directory / f"run{row['run']}" / filename
            if args.first_run_only and not trace.is_file():
                trace = directory / filename
            start, goal, polygons = read_case(DATA / case)
            with geos.obstacle_map(polygons) as obstacles:
                result = audit(geos, obstacles, read_trajectory(trace), start, goal,
                               args.clearance, args.tpcap_competition_limits, row["mode"] != "a0")
            writer.writerow((row["case"], row["run"], row["mode"], *result))


if __name__ == "__main__":
    main()
