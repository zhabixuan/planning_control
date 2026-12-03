#pragma once

#include "planning_control/self_h_obca/hybrid_a_star.hpp"
#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

namespace planning_control::self_h_obca {

struct ParkingPlan {
  PlanResult coarse;
  OptimizationResult optimized;
};

class ParkingPlanner {
 public:
  ParkingPlanner(VehicleParameters vehicle = WithTpcapCompetitionLimits(PaperVehicle()), HybridAStarConfig search = {},
                 TrajectoryOptimizerConfig optimization = {})
      : search_(vehicle, search), optimizer_(vehicle, optimization) {}

  static ParkingPlanner ForPaper(TrajectoryOptimizerConfig config) {
    return ParkingPlanner(PaperVehicle(config.paper), {}, config);
  }

  ParkingPlan plan(const Scene& scene, const TrajectoryPoint& start,
                   const TrajectoryPoint& goal,
                   PlanningClock::time_point deadline = PlanningClock::time_point::max()) const {
    deadline = CapPlanningDeadline(deadline);
    ParkingPlan plan;
    plan.coarse = search_.plan(scene, start.pose(), goal.pose(), deadline);
    if (plan.coarse.success)
      plan.optimized = optimizer_.optimize(scene, plan.coarse, start, goal, deadline);
    else
      plan.optimized.message = plan.coarse.message;
    return plan;
  }

 private:
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
};

}  // namespace planning_control::self_h_obca
