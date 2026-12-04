#pragma once

#include "planning_control/self_h_obca/scene.hpp"

#include <array>
#include <functional>

namespace planning_control::self_h_obca::detail {

using Rectangle = std::array<Point, 4>;

Rectangle VehicleRectangle(const Pose2d& pose, const VehicleParameters& vehicle);
double VehicleRadius(const VehicleParameters& vehicle);
double Clearance(const Rectangle& body, const ConvexObstacle& obstacle);

class ObstacleIndex {
 public:
  explicit ObstacleIndex(const Scene& scene);
  // Visits every obstacle whose box distance could be within radius.
  void nearby(const Rectangle& body, double radius,
              const std::function<void(std::size_t)>& visit) const;
  double clearance(const Rectangle& body) const;

 private:
  struct Entry { AxisAlignedBox box; std::size_t obstacle; };
  struct Node { AxisAlignedBox box; std::size_t first, last, right; };
  std::size_t build(std::size_t first, std::size_t last);
  void query(std::size_t node, const AxisAlignedBox& box, const double& radius,
             const std::function<void(std::size_t)>& visit) const;

  const Scene& scene_;
  std::vector<Entry> entries_;
  std::vector<Node> nodes_;
  std::vector<std::size_t> half_spaces_;
};

}  // namespace planning_control::self_h_obca::detail
