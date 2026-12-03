#pragma once

#include "planning_control/tpckc/hybrid_a_star.hpp"
#include "planning_control/tpckc/trajectory_optimizer.hpp"

namespace planning_control::tpckc {

struct ParkingPlan {
  PlanResult coarse;
  OptimizationResult optimized;
};

class ParkingPlanner {
 public:
  ParkingPlanner(VehicleParameters vehicle = PaperVehicle(), HybridAStarConfig search = {},
                 TrajectoryOptimizerConfig optimization = {})
      : search_(vehicle, search), optimizer_(vehicle, optimization) {}

  ParkingPlan plan(const Scene& scene, const TrajectoryPoint& start,
                   const TrajectoryPoint& goal,
                   PlanningClock::time_point deadline = PlanningClock::time_point::max()) const {
    deadline = CapPlanningDeadline(deadline);
    ParkingPlan result;
    result.coarse = search_.plan(scene, start.pose(), goal.pose(), deadline);
    if (result.coarse.success)
      result.optimized = optimizer_.optimize(scene, result.coarse, start, goal, deadline);
    else
      result.optimized.message = result.coarse.message;
    return result;
  }

 private:
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
};

}  // namespace planning_control::tpckc
