#pragma once

#include "planning_control/types.hpp"

#include <array>

namespace planning_control::self_h_obca::detail {

struct ReedsSheppPath {
  std::array<int, 5> turns{};       // +1 left, 0 straight, -1 right.
  std::array<double, 5> lengths{};  // Signed physical arc lengths.
};

Pose2d Advance(Pose2d pose, double distance, double curvature);
std::vector<ReedsSheppPath> ReedsSheppPaths(Pose2d from, Pose2d to, double curvature);

}  // namespace planning_control::self_h_obca::detail
