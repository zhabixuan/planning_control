#pragma once

#include "planning_control/types.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace planning_control {

class OccupancyGrid {
 public:
  OccupancyGrid() = default;
  OccupancyGrid(std::size_t width, std::size_t height, double resolution,
                double origin_x = 0.0, double origin_y = 0.0)
      : width_(width), height_(height), resolution_(resolution),
        origin_x_(origin_x), origin_y_(origin_y), cells_(width * height, 0) {
    if (width == 0 || height == 0 || resolution <= 0.0) {
      throw std::invalid_argument("invalid occupancy-grid dimensions");
    }
  }

  std::size_t width() const { return width_; }
  std::size_t height() const { return height_; }
  double resolution() const { return resolution_; }
  double origin_x() const { return origin_x_; }
  double origin_y() const { return origin_y_; }
  double max_x() const { return origin_x_ + static_cast<double>(width_) * resolution_; }
  double max_y() const { return origin_y_ + static_cast<double>(height_) * resolution_; }

  bool worldToGrid(double x, double y, int* ix, int* iy) const {
    *ix = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    *iy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    return *ix >= 0 && *iy >= 0 && *ix < static_cast<int>(width_) &&
           *iy < static_cast<int>(height_);
  }

  Pose2d gridCenter(int ix, int iy) const {
    return {origin_x_ + (static_cast<double>(ix) + 0.5) * resolution_,
            origin_y_ + (static_cast<double>(iy) + 0.5) * resolution_, 0.0};
  }

  bool occupied(int ix, int iy) const {
    if (ix < 0 || iy < 0 || ix >= static_cast<int>(width_) ||
        iy >= static_cast<int>(height_)) return true;
    return cells_[static_cast<std::size_t>(iy) * width_ + static_cast<std::size_t>(ix)] != 0;
  }

  bool occupiedWorld(double x, double y) const {
    int ix = 0, iy = 0;
    return !worldToGrid(x, y, &ix, &iy) || occupied(ix, iy);
  }

  void setOccupied(int ix, int iy, bool value = true) {
    if (ix >= 0 && iy >= 0 && ix < static_cast<int>(width_) && iy < static_cast<int>(height_))
      cells_[static_cast<std::size_t>(iy) * width_ + static_cast<std::size_t>(ix)] = value ? 1 : 0;
  }

  bool discCollision(double x, double y, double radius) const {
    int min_ix, min_iy, max_ix, max_iy;
    worldToGrid(x - radius, y - radius, &min_ix, &min_iy);
    worldToGrid(x + radius, y + radius, &max_ix, &max_iy);
    min_ix = std::max(0, min_ix); min_iy = std::max(0, min_iy);
    max_ix = std::min(static_cast<int>(width_) - 1, max_ix);
    max_iy = std::min(static_cast<int>(height_) - 1, max_iy);
    if (x - radius < origin_x_ || y - radius < origin_y_ ||
        x + radius > max_x() || y + radius > max_y()) return true;
    // Occupied cells represent sampled obstacle points.  Use the requested
    // geometric radius directly, matching the benchmark's point-cloud
    // collision model without adding a second, resolution-dependent buffer.
    const double r = radius;
    for (int iy = min_iy; iy <= max_iy; ++iy) {
      for (int ix = min_ix; ix <= max_ix; ++ix) {
        if (!occupied(ix, iy)) continue;
        const auto p = gridCenter(ix, iy);
        if (std::hypot(p.x - x, p.y - y) <= r) return true;
      }
    }
    return false;
  }

  bool boxCollision(const AxisAlignedBox& box) const {
    if (!box.valid() || box.xmin < origin_x_ || box.ymin < origin_y_ ||
        box.xmax > max_x() || box.ymax > max_y()) return true;
    int min_x, min_y, max_x, max_y;
    worldToGrid(box.xmin, box.ymin, &min_x, &min_y);
    worldToGrid(std::nextafter(box.xmax, box.xmin),
                std::nextafter(box.ymax, box.ymin), &max_x, &max_y);
    for (int iy = min_y; iy <= max_y; ++iy)
      for (int ix = min_x; ix <= max_x; ++ix)
        if (occupied(ix, iy)) return true;
    return false;
  }

  // Collision of an axis-aligned region against obstacles dilated by radius.
  // This is the configuration-space test used by paper Algorithm 1.
  bool inflatedBoxCollision(const AxisAlignedBox& box, double radius) const {
    if (!box.valid() || box.xmin - radius < origin_x_ || box.ymin - radius < origin_y_ ||
        box.xmax + radius > max_x() || box.ymax + radius > max_y()) return true;
    int min_x, min_y, max_x, max_y;
    worldToGrid(box.xmin - radius, box.ymin - radius, &min_x, &min_y);
    worldToGrid(std::nextafter(box.xmax + radius, box.xmin),
                std::nextafter(box.ymax + radius, box.ymin), &max_x, &max_y);
    const double allowance = radius;
    for (int iy = min_y; iy <= max_y; ++iy) {
      for (int ix = min_x; ix <= max_x; ++ix) {
        if (!occupied(ix, iy)) continue;
        const auto p = gridCenter(ix, iy);
        const double cx = std::clamp(p.x, box.xmin, box.xmax);
        const double cy = std::clamp(p.y, box.ymin, box.ymax);
        if (std::hypot(p.x - cx, p.y - cy) <= allowance) return true;
      }
    }
    return false;
  }

  bool vehicleCollision(const Pose2d& pose, const VehicleParameters& vehicle) const {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    const double r = vehicle.disc_radius();
    for (double offset : {vehicle.rear_disc_offset(), vehicle.front_disc_offset()}) {
      if (discCollision(pose.x + offset * c, pose.y + offset * s, r)) return true;
    }
    return false;
  }

  // Exact rectangular footprint test used by the reference Hybrid A* setup
  // (its config selects the distance/rectangle checker).  The optimizer still
  // uses the paper's conservative two-disc model for corridor construction.
  bool vehicleRectangleCollision(const Pose2d& pose,
                                 const VehicleParameters& vehicle) const {
    const double rear = vehicle.rear_overhang;
    const double front = vehicle.wheelbase + vehicle.front_overhang;
    const double half_width = vehicle.width * 0.5;
    const double radius = std::hypot(std::max(rear, front), half_width);
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    for (double longitudinal : {-rear, front}) {
      for (double lateral : {-half_width, half_width}) {
        const double x = pose.x + longitudinal * c - lateral * s;
        const double y = pose.y + longitudinal * s + lateral * c;
        if (x < origin_x_ || x > max_x() || y < origin_y_ || y > max_y())
          return true;
      }
    }
    int ix0, iy0, ix1, iy1;
    worldToGrid(pose.x - radius, pose.y - radius, &ix0, &iy0);
    worldToGrid(pose.x + radius, pose.y + radius, &ix1, &iy1);
    ix0 = std::max(0, ix0); iy0 = std::max(0, iy0);
    ix1 = std::min(static_cast<int>(width_) - 1, ix1);
    iy1 = std::min(static_cast<int>(height_) - 1, iy1);
    for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
      if (!occupied(ix, iy)) continue;
      const auto p = gridCenter(ix, iy);
      const double dx = p.x - pose.x, dy = p.y - pose.y;
      const double longitudinal = dx * c + dy * s;
      const double lateral = -dx * s + dy * c;
      if (longitudinal >= -rear && longitudinal <= front &&
          std::abs(lateral) <= half_width) return true;
    }
    return false;
  }

 private:
  std::size_t width_ = 0, height_ = 0;
  double resolution_ = 0.0, origin_x_ = 0.0, origin_y_ = 0.0;
  std::vector<std::uint8_t> cells_;
};

}  // namespace planning_control
