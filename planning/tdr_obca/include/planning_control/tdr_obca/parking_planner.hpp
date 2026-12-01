#pragma once

#include "planning_control/tdr_obca/hybrid_a_star.hpp"
#include "planning_control/tdr_obca/trajectory_optimizer.hpp"

namespace planning_control::tdr_obca {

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
                   const TrajectoryPoint& goal) const {
    ParkingPlan plan;
    plan.coarse = search_.plan(scene, start.pose(), goal.pose());
    if (plan.coarse.success)
      plan.optimized = optimizer_.optimize(scene, plan.coarse, start, goal);
    else
      plan.optimized.message = plan.coarse.message;
    return plan;
  }

 private:
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
};

}  // namespace planning_control::tdr_obca
