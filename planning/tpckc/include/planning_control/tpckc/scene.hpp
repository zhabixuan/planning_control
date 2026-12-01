#pragma once

#include "planning_control/types.hpp"

#include <array>
#include <vector>

namespace planning_control::tpckc {

struct Point {
  double x;
  double y;

  Point operator+(Point p) const { return {x + p.x, y + p.y}; }
  Point operator-(Point p) const { return {x - p.x, y - p.y}; }
  Point operator*(double s) const { return {x * s, y * s}; }
};

inline double Dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
inline double Cross(Point a, Point b) { return a.x * b.y - a.y * b.x; }
inline Point LeftNormal(Point p) { return {-p.y, p.x}; }
inline Point Rotate(Point p, double c, double s) {
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}

using Polygon = std::vector<Point>;

struct HalfSpace {
  Point normal;  // Unit outward normal.
  double offset;

  double residual(Point p) const { return Dot(normal, p) - offset; }
};

struct ConvexObstacle {
  Polygon vertices;  // Counterclockwise.
  std::vector<HalfSpace> sides;
  AxisAlignedBox bounds;

  bool contains(Point p) const;
};

// The original polygon geometry is preserved through convex decomposition.
// search_bounds is the finite Hybrid A* search window, in world coordinates.
class Scene {
 public:
  Scene(AxisAlignedBox search_bounds, const std::vector<Polygon>& obstacles);

  const AxisAlignedBox& searchBounds() const { return search_bounds_; }
  const std::vector<ConvexObstacle>& obstacles() const { return obstacles_; }
  bool occupied(Point p) const;
  bool overlapsVehicle(const Pose2d& pose, const VehicleParameters& vehicle) const;
  Scene relativeTo(Point origin) const;

 private:
  AxisAlignedBox search_bounds_;
  std::vector<ConvexObstacle> obstacles_;
};

// Rear-axle frame, vertex order from (19) and side order from (8).
std::array<Point, 4> VehicleVertices(const VehicleParameters& vehicle);
std::array<HalfSpace, 4> VehicleHalfSpaces(const VehicleParameters& vehicle);
VehicleParameters PaperVehicle();
Point PlanningOrigin(const Pose2d& start);

}  // namespace planning_control::tpckc
