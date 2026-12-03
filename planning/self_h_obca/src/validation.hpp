#pragma once

#include "planning_control/types.hpp"

namespace planning_control::self_h_obca::detail {

inline bool FinitePose(const Pose2d& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta);
}

inline bool Positive(double value) { return std::isfinite(value) && value > 0.0; }
inline bool Nonnegative(double value) { return std::isfinite(value) && value >= 0.0; }

inline void ValidateVehicle(const VehicleParameters& vehicle) {
  if (!Positive(vehicle.wheelbase) || !Positive(vehicle.width) ||
      !Nonnegative(vehicle.front_overhang) || !Nonnegative(vehicle.rear_overhang) ||
      !std::isfinite(vehicle.length()) || !Positive(vehicle.max_velocity) ||
      !Positive(vehicle.max_acceleration) || !Positive(vehicle.max_steering_rate) ||
      !Positive(vehicle.max_steering) || vehicle.max_steering >= kPi / 2.0)
    throw std::invalid_argument("Invalid H-OBCA vehicle parameters");
}

}  // namespace planning_control::self_h_obca::detail
