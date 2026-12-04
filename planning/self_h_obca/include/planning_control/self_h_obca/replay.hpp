#pragma once

#include "planning_control/self_h_obca/scene.hpp"

namespace planning_control::self_h_obca {

enum class SteeringReplay { HeldCommand, IntegratedSteeringRate };
enum class SweepStatus { Clear, Collision, Uncertified, NotChecked };

struct ReplayReport {
  bool success = false;
  bool limits_satisfied = false;
  bool timed_out = false;
  SweepStatus sweep = SweepStatus::NotChecked;
  double minimum_clearance_lower_bound = std::numeric_limits<double>::infinity();
  double terminal_position_error = kInfinity;
  double terminal_heading_error = kInfinity;
  double terminal_speed_error = kInfinity;
  double maximum_position_deviation = 0.0;
};

// Continuous bicycle replay starts at the supplied task start. The sweep check
// certifies full-rectangle separation between samples by a body-displacement bound.
ReplayReport VerifyReplay(const Scene& scene, const Trajectory& trajectory,
                          const TrajectoryPoint& start, const TrajectoryPoint& goal,
                          const VehicleParameters& vehicle, double reverse_speed_limit,
                          SteeringReplay steering, double clearance = 0.0,
                          PlanningClock::time_point deadline = PlanningClock::time_point::max());

}  // namespace planning_control::self_h_obca
