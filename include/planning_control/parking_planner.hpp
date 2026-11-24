#pragma once

#include "planning_control/trajectory_optimizer.hpp"

namespace planning_control {

struct ParkingPlan {
  PlanResult coarse;
  OptimizationResult optimized;
};

class ParkingPlanner {
 public:
  ParkingPlanner(const OccupancyGrid& map, VehicleParameters vehicle = {},
                 HybridAStarConfig search_config = {},
                 TrajectoryOptimizerConfig optimizer_config = {})
      : search_(map, vehicle, search_config),
        optimizer_(map, vehicle, optimizer_config) {}

  ParkingPlan plan(const TrajectoryPoint& start, const TrajectoryPoint& goal) const {
    ParkingPlan output;
    output.coarse = search_.plan(start.pose(), goal.pose());
    if (output.coarse.success)
      output.optimized = optimizer_.optimize(output.coarse, start, goal);
    else
      output.optimized.message = "coarse planner failed";
    return output;
  }

 private:
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
};

}  // namespace planning_control
