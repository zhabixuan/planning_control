#include "planning_control/tpckc/scene.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

namespace planning_control::tpckc {
namespace {

double Turn(Point a, Point b, Point c) { return Cross(b - a, c - b); }

bool SamePoint(Point a, Point b) { return a.x == b.x && a.y == b.y; }

bool IsConvex(const Polygon& polygon) {
  const auto n = polygon.size();
  for (std::size_t i = 0; i < n; ++i)
    if (Turn(polygon[i], polygon[(i + 1) % n], polygon[(i + 2) % n]) < 0.0)
      return false;
  return true;
}

Polygon CleanPolygon(const Polygon& input) {
  Polygon polygon;
  for (const auto p : input) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y))
      throw std::invalid_argument("non-finite obstacle vertex");
    if (polygon.empty() || !SamePoint(polygon.back(), p)) polygon.push_back(p);
  }
  if (polygon.size() > 1 && SamePoint(polygon.front(), polygon.back()))
    polygon.pop_back();
  double twice_area = 0.0;
  for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
    twice_area += Cross(polygon[i] - polygon.front(), polygon[i + 1] - polygon.front());
  if (twice_area == 0.0) throw std::invalid_argument("obstacle has zero area");
  if (twice_area < 0.0) std::reverse(polygon.begin(), polygon.end());
  return polygon;
}

bool InTriangle(Point p, Point a, Point b, Point c) {
  return Turn(a, b, p) >= 0.0 && Turn(b, c, p) >= 0.0 && Turn(c, a, p) >= 0.0;
}

std::vector<Polygon> Decompose(Polygon polygon) {
  std::vector<Polygon> pieces;
  while (!IsConvex(polygon)) {
    const auto n = polygon.size();
    std::size_t i = 0;
    for (; i < n; ++i) {
      const auto prev = (i + n - 1) % n, next = (i + 1) % n;
      const auto a = polygon[prev], b = polygon[i], c = polygon[next];
      if (Turn(a, b, c) <= 0.0) continue;
      bool empty = true;
      for (std::size_t j = 0; j < n && empty; ++j)
        if (j != prev && j != i && j != next && InTriangle(polygon[j], a, b, c))
          empty = false;
      if (!empty) continue;
      pieces.push_back({a, b, c});
      polygon.erase(polygon.begin() + i);
      break;
    }
    if (i == n) throw std::invalid_argument("expected a simple obstacle polygon");
  }
  pieces.push_back(std::move(polygon));

  // Remove triangulation diagonals wherever joining the two pieces stays convex.
  for (std::size_t i = 0; i < pieces.size(); ++i) {
    for (std::size_t j = i + 1; j < pieces.size();) {
      const auto& a = pieces[i];
      const auto& b = pieces[j];
      Polygon merged;
      for (std::size_t ia = 0; ia < a.size() && merged.empty(); ++ia) {
        for (std::size_t ib = 0; ib < b.size(); ++ib) {
          if (!SamePoint(a[ia], b[(ib + 1) % b.size()]) ||
              !SamePoint(a[(ia + 1) % a.size()], b[ib])) continue;
          for (std::size_t k = 1; k <= a.size(); ++k)
            merged.push_back(a[(ia + k) % a.size()]);
          for (std::size_t k = 2; k < b.size(); ++k)
            merged.push_back(b[(ib + k) % b.size()]);
          break;
        }
      }
      if (!merged.empty() && IsConvex(merged)) {
        pieces[i] = std::move(merged);
        pieces.erase(pieces.begin() + j);
        j = i + 1;
      } else {
        ++j;
      }
    }
  }
  return pieces;
}

ConvexObstacle MakeObstacle(Polygon vertices) {
  auto bounds = AxisAlignedBox{vertices.front().x, vertices.front().x,
                               vertices.front().y, vertices.front().y};
  std::vector<HalfSpace> sides;
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    const Point a = vertices[i], d = vertices[(i + 1) % vertices.size()] - a;
    const Point normal = LeftNormal(d) * (-1.0 / std::hypot(d.x, d.y));
    sides.push_back({normal, Dot(normal, a)});
    bounds.xmin = std::min(bounds.xmin, a.x);
    bounds.xmax = std::max(bounds.xmax, a.x);
    bounds.ymin = std::min(bounds.ymin, a.y);
    bounds.ymax = std::max(bounds.ymax, a.y);
  }
  return {std::move(vertices), std::move(sides), bounds};
}

template <class PointRange>
bool Separated(const HalfSpace& side, const PointRange& vertices) {
  return std::all_of(vertices.begin(), vertices.end(),
                     [&](Point p) { return side.residual(p) > 0.0; });
}

}  // namespace

bool ConvexObstacle::contains(Point p) const {
  return bounds.contains(p.x, p.y) &&
      std::none_of(sides.begin(), sides.end(),
                   [&](const HalfSpace& side) { return side.residual(p) > 0.0; });
}

Scene::Scene(AxisAlignedBox search_bounds, const std::vector<Polygon>& obstacles)
    : search_bounds_(search_bounds) {
  if (!(search_bounds.xmin < search_bounds.xmax && search_bounds.ymin < search_bounds.ymax) ||
      !std::isfinite(search_bounds.xmax - search_bounds.xmin) ||
      !std::isfinite(search_bounds.ymax - search_bounds.ymin))
    throw std::invalid_argument("invalid Hybrid A* search bounds");

  for (const auto& polygon : obstacles)
    for (auto& piece : Decompose(CleanPolygon(polygon)))
      obstacles_.push_back(MakeObstacle(std::move(piece)));
}

bool Scene::occupied(Point p) const {
  return std::any_of(obstacles_.begin(), obstacles_.end(),
                     [&](const ConvexObstacle& o) { return o.contains(p); });
}

Scene Scene::relativeTo(Point origin) const {
  Scene local({search_bounds_.xmin - origin.x, search_bounds_.xmax - origin.x,
               search_bounds_.ymin - origin.y, search_bounds_.ymax - origin.y}, {});
  for (const auto& obstacle : obstacles_) {
    auto vertices = obstacle.vertices;
    for (auto& p : vertices) p = p - origin;
    local.obstacles_.push_back(MakeObstacle(std::move(vertices)));
  }
  return local;
}

bool Scene::overlapsVehicle(const Pose2d& pose, const VehicleParameters& vehicle) const {
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const Point position{pose.x, pose.y};
  auto vertices = VehicleVertices(vehicle);
  AxisAlignedBox bounds{pose.x, pose.x, pose.y, pose.y};
  for (auto& p : vertices) {
    p = position + Rotate(p, c, s);
    bounds.xmin = std::min(bounds.xmin, p.x);
    bounds.xmax = std::max(bounds.xmax, p.x);
    bounds.ymin = std::min(bounds.ymin, p.y);
    bounds.ymax = std::max(bounds.ymax, p.y);
  }
  auto sides = VehicleHalfSpaces(vehicle);
  for (auto& side : sides) {
    side.normal = Rotate(side.normal, c, s);
    side.offset += Dot(side.normal, position);
  }
  for (const auto& obstacle : obstacles_) {
    const auto& b = obstacle.bounds;
    if (b.xmax < bounds.xmin || b.xmin > bounds.xmax ||
        b.ymax < bounds.ymin || b.ymin > bounds.ymax) continue;
    if (std::any_of(obstacle.sides.begin(), obstacle.sides.end(),
                    [&](const HalfSpace& side) { return Separated(side, vertices); })) continue;
    if (std::none_of(sides.begin(), sides.end(),
                     [&](const HalfSpace& side) { return Separated(side, obstacle.vertices); }))
      return true;
  }
  return false;
}

std::array<Point, 4> VehicleVertices(const VehicleParameters& v) {
  const double front = v.wheelbase + v.front_overhang, half = v.width / 2.0;
  return {{{front, half}, {front, -half}, {-v.rear_overhang, -half}, {-v.rear_overhang, half}}};
}

std::array<HalfSpace, 4> VehicleHalfSpaces(const VehicleParameters& v) {
  return {{{{1.0, 0.0}, v.wheelbase + v.front_overhang}, {{0.0, 1.0}, v.width / 2.0},
           {{-1.0, 0.0}, v.rear_overhang}, {{0.0, -1.0}, v.width / 2.0}}};
}

VehicleParameters PaperVehicle() {
  VehicleParameters vehicle;
  vehicle.wheelbase = 2.8;
  vehicle.front_overhang = 0.96;
  vehicle.rear_overhang = 0.929;
  vehicle.width = 2.0 * 0.971;
  vehicle.max_velocity = 2.5;
  vehicle.max_acceleration = 1.0;
  vehicle.max_steering = 0.75;
  vehicle.max_steering_rate = 0.5;
  return vehicle;
}

Point PlanningOrigin(const Pose2d& start) {
  // Use a nearby binary-exact origin for large projected coordinates.
  constexpr double span = 1024.0;
  return {span * std::trunc(start.x / span), span * std::trunc(start.y / span)};
}

}  // namespace planning_control::tpckc
