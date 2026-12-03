#pragma once

#include "planning_control/tpckc/scene.hpp"

namespace planning_control::tpckc {

// TPCKC cites Dolgov et al. for Hybrid A* and gives no search parameters.
struct HybridAStarConfig {
  double xy_resolution = 0.20;
  double heading_resolution = 5.0 * kPi / 180.0;
  double primitive_length = 0.6;
  double collision_step = 0.05;
  double reverse_penalty = 1.5;
  double gear_change_penalty = 8.0;
  std::size_t max_expansions = 350000;
};

class HybridAStar {
 public:
  HybridAStar(VehicleParameters vehicle = PaperVehicle(), HybridAStarConfig config = {});
  // Each direction belongs to the edge arriving at the corresponding pose.
  // A Reeds-Shepp gear switch is retained as an exact path sample.
  PlanResult plan(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                  PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  VehicleParameters vehicle_;
  HybridAStarConfig config_;
};

}  // namespace planning_control::tpckc
