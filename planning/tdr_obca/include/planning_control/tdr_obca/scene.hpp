#pragma once

#include "planning_control/types.hpp"

#include <Eigen/Core>

namespace planning_control::tdr_obca {

using Point = Eigen::Vector2d;

struct HalfSpace {
  Point normal;  // A row, pointing out of the obstacle.
  double offset; // Corresponding b entry.
};

class ConvexObstacle {
 public:
  // O = {p : Ap <= b}. Half-planes and unbounded intersections are supported.
  explicit ConvexObstacle(std::vector<HalfSpace> faces);
  // Vertices may be clockwise or counterclockwise, with an optional closing vertex.
  static ConvexObstacle FromPolygon(std::vector<Point> vertices);

  const std::vector<HalfSpace>& faces() const { return faces_; }
  const std::vector<Point>& vertices() const { return vertices_; }
  double distanceTo(Point p) const;

 private:
  std::vector<HalfSpace> faces_;
  std::vector<Point> vertices_;
};

class Scene {
 public:
  // Bounds apply to the rear-axle reference point. Use obstacles for walls.
  Scene(AxisAlignedBox bounds, std::vector<ConvexObstacle> obstacles);

  const AxisAlignedBox& bounds() const { return bounds_; }
  const std::vector<ConvexObstacle>& obstacles() const { return obstacles_; }
  bool overlapsVehicle(const Pose2d& pose, const VehicleParameters& vehicle) const;

 private:
  AxisAlignedBox bounds_;
  std::vector<ConvexObstacle> obstacles_;
};

VehicleParameters PaperVehicle();

}  // namespace planning_control::tdr_obca
