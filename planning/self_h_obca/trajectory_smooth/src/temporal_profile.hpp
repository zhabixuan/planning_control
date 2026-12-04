#pragma once

#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

namespace planning_control::self_h_obca::detail {

struct ProgressKnot {
  double s, speed, acceleration;
};

std::vector<ProgressKnot> TrapezoidalProfile(std::size_t intervals, double step, double distance,
                                            double vmax, double amax, double v0, double vf);

std::vector<ProgressKnot> SolveProgressQp(const std::vector<ProgressKnot>& reference,
                                         double step, double vmax, double amax,
                                         PlanningClock::time_point deadline);

}  // namespace planning_control::self_h_obca::detail
