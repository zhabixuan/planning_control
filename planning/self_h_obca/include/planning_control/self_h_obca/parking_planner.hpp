#pragma once

#include "planning_control/self_h_obca/hybrid_a_star.hpp"
#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

namespace planning_control::self_h_obca {

enum class GuideStrategy { LegacySingle, LabeledSingle, GeometricOrder, BackendFeedback };

struct GuideAttempt {
  std::size_t candidate = 0, attempt = 0, expanded_nodes = 0;
  bool reverse_entry = false, accepted = false;
  std::vector<int> gears, corridor;
  std::vector<Pose2d> switches;
  double guide_seconds = 0.0, clearance = kInfinity;
  double budget_seconds = 0.0, solve_seconds = 0.0;
  OptimizationFailure failure = OptimizationFailure::None;
  std::size_t obstacle = std::numeric_limits<std::size_t>::max();
  std::string reason, message;
};

struct ParkingPlan {
  PlanResult coarse;
  OptimizationResult optimized;
  double search_seconds = 0.0;
  bool retried_with_denser_guide = false;
  std::vector<GuideAttempt> guides;
  std::size_t delivered_candidate = 0, delivered_attempt = 0;
  double first_delivery_seconds = kInfinity;  // Relative to planner entry.
  std::string search_message;
};

class ParkingPlanner {
 public:
  ParkingPlanner(VehicleParameters vehicle = WithTpcapCompetitionLimits(), HybridAStarConfig search = {},
                 TrajectoryOptimizerConfig optimization = {},
                 GuideStrategy strategy = GuideStrategy::BackendFeedback);

  static ParkingPlanner ForPaper(TrajectoryOptimizerConfig config);

  ParkingPlan plan(const Scene& scene, const TrajectoryPoint& start, const TrajectoryPoint& goal,
                   PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  void optimizeGuide(ParkingPlan& plan, const Scene& scene, const TrajectoryPoint& start,
                     const TrajectoryPoint& goal, PlanningClock::time_point deadline) const;

  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig optimization_;
  GuideStrategy strategy_;
  HybridAStar search_;
  TrajectoryOptimizer optimizer_;
  std::optional<TrajectoryOptimizer> denser_optimizer_;
};

}  // namespace planning_control::self_h_obca
