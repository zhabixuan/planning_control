#pragma once

#include "planning_control/self_h_obca/hybrid_a_star.hpp"
#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

#include <optional>
#include <utility>

namespace planning_control::self_h_obca {

struct ParkingPlan {
  PlanResult coarse;
  OptimizationResult optimized;
  double search_seconds = 0.0;
  bool retried_with_denser_guide = false;
};

class ParkingPlanner {
 public:
  ParkingPlanner(VehicleParameters vehicle = WithTpcapCompetitionLimits(), HybridAStarConfig search = {},
                 TrajectoryOptimizerConfig optimization = {})
      : search_(vehicle, search), optimizer_(vehicle, optimization) {
    if (optimization.obstacle_mode == ObstacleConstraintMode::Cumulative &&
        optimization.collision_formulation != CollisionFormulation::MinimumPenetration &&
        optimization.downsample_stride > 1) {
      --optimization.downsample_stride;
      denser_optimizer_.emplace(vehicle, optimization);
    }
  }

  static ParkingPlanner ForPaper(TrajectoryOptimizerConfig config) {
    return ParkingPlanner(PaperVehicle(config.paper), {}, config);
  }

  ParkingPlan plan(const Scene& scene, const TrajectoryPoint& start,
                   const TrajectoryPoint& goal,
                   PlanningClock::time_point deadline = PlanningClock::time_point::max()) const {
    deadline = CapPlanningDeadline(deadline);
    ParkingPlan plan;
    const auto search_start = PlanningClock::now();
    plan.coarse = search_.plan(scene, start.pose(), goal.pose(), deadline);
    plan.search_seconds =
        std::chrono::duration<double>(PlanningClock::now() - search_start).count();
    if (!plan.coarse.success) {
      plan.optimized.message = plan.coarse.message;
      return plan;
    }
    plan.optimized = optimizer_.optimize(scene, plan.coarse, start, goal, deadline);
    if (!plan.optimized.success && denser_optimizer_ && !plan.optimized.obstacle_rounds.empty() &&
        PlanningClock::now() < deadline) {
      // Keep the guide and step bounds. Another sampling can resolve tight
      // maneuvers where the first set of knots had no feasible NLP solution.
      plan.retried_with_denser_guide = true;
      auto recovered = denser_optimizer_->optimize(scene, plan.coarse, start, goal, deadline);
      if (recovered.success) plan.optimized = std::move(recovered);
    }
    return plan;
  }

 private:
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
  std::optional<TrajectoryOptimizer> denser_optimizer_;
};

}  // namespace planning_control::self_h_obca
