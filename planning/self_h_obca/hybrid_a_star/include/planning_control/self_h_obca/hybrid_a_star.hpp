#pragma once

#include "planning_control/self_h_obca/scene.hpp"

namespace planning_control::self_h_obca {

struct HybridAStarConfig {
  double xy_resolution = 0.3;
  double heading_resolution = 5.0 * kPi / 180.0;
  double motion_resolution = 0.1;
  int steering_samples = 5;  // Odd count including zero and the two limits.
  double reverse_cost = 1.2; // Multiplier on arc length in reverse.
  double switchback_cost = 10.0;
  double steering_cost = 0.1;
  double steering_change_cost = 10.0;
  std::size_t max_expansions = 100000;
  bool sample_obstacle_boundaries = true;  // The CDC experiment uses 0.1 m samples.
};

class HybridAStar {
 public:
  HybridAStar(VehicleParameters vehicle = WithTpcapCompetitionLimits(PaperVehicle()), HybridAStarConfig config = {});
  PlanResult plan(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                  PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  VehicleParameters vehicle_;
  HybridAStarConfig config_;
};

}  // namespace planning_control::self_h_obca
