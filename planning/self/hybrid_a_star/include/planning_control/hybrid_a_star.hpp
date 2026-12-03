#pragma once

#include "planning_control/occupancy_grid.hpp"

#include <cstddef>
#include <memory>

namespace planning_control {

struct HybridAStarConfig {
  double xy_resolution = 0.4;
  double theta_resolution = 5.0 * kPi / 180.0;
  double integration_step = 0.10;
  double primitive_length = 0.8;
  int steering_samples = 5;  // per gear, includes both limits and zero
  double forward_penalty = 1.0;
  double reverse_penalty = 1.5;
  double gear_change_penalty = 8.0;
  double steering_penalty = 0.4;
  double steering_change_penalty = 0.8;
  double heuristic_weight = 1.0;
  std::size_t max_expansions = 250000;
  int analytic_expansion_period = 20;
  // Improvement 1: a cheap two-disc rejection is followed by the exact
  // rectangular footprint test only when the conservative discs report a hit.
  bool use_hybrid_geometry = true;
  // Legacy switch used when use_hybrid_geometry is false.
  bool use_two_disc_collision = true;
};

class HybridAStar {
 public:
  HybridAStar(const OccupancyGrid& map, VehicleParameters vehicle = WithTpcapCompetitionLimits(),
              HybridAStarConfig config = {});

  PlanResult plan(const Pose2d& start, const Pose2d& goal,
                  PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  const OccupancyGrid& map_;
  VehicleParameters vehicle_;
  HybridAStarConfig config_;
};

}  // namespace planning_control
