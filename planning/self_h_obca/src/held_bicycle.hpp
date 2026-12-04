#pragma once

#include "planning_control/types.hpp"

namespace planning_control::self_h_obca::detail {

struct SincDerivatives { double value, first, second; };

inline SincDerivatives SincAt(double x) {
  if (std::abs(x) < 0.05) {
    const double q = x * x;
    return {1.0 + q * (-1.0 / 6 + q * (1.0 / 120 + q * (-1.0 / 5040 + q / 362880))),
            x * (-1.0 / 3 + q * (1.0 / 30 + q * (-1.0 / 840 + q / 45360))),
            -1.0 / 3 + q * (1.0 / 10 + q * (-1.0 / 168 + q / 6480))};
  }
  const double value = std::sin(x) / x;
  const double first = (std::cos(x) - value) / x;
  return {value, first, -value - 2.0 * first / x};
}

inline Pose2d AdvanceHeldBicycle(Pose2d pose, double distance, double curvature) {
  const double half_turn = 0.5 * curvature * distance;
  const double chord = distance * SincAt(half_turn).value;
  return {pose.x + chord * std::cos(pose.theta + half_turn),
          pose.y + chord * std::sin(pose.theta + half_turn), pose.theta + 2.0 * half_turn};
}

inline double HeldArcLength(double speed, double acceleration, double a, double b) {
  const double va = speed + acceleration * a, vb = speed + acceleration * b;
  const double u = std::abs(va), v = std::abs(vb);
  if ((va < 0.0 && vb > 0.0) || (va > 0.0 && vb < 0.0))
    return 0.5 * (b - a) * (u * (u / (u + v)) + v * (v / (u + v)));
  return 0.5 * (b - a) * (u + v);
}

}  // namespace planning_control::self_h_obca::detail
