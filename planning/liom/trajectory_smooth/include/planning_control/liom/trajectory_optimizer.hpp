#pragma once

#include "planning_control/liom/hybrid_a_star.hpp"

#include <array>
#include <vector>

namespace planning_control::liom {

struct TrajectoryOptimizerConfig {
  int finite_elements = 50;       // N_FE, paper Table I
  double corridor_step = 0.1;     // Delta s, Algorithm 1
  double corridor_limit = 10.0;   // L_limit, Algorithm 1
  double comfort_weight = 1.0e-2; // w, Eq. (10)
  double penalty_weight = 1.0e9;  // w_penalty, Eq. (21)
  double infeasibility_tolerance = 1.0e-6; // epsilon_tol
  int max_outer_iterations = 10;  // iter_max, Algorithm 3
  int max_inner_iterations = 300;
  int ipopt_print_level = 0;
};

struct CorridorPair {
  AxisAlignedBox rear;
  AxisAlignedBox front;
};

class TrajectoryOptimizer {
 public:
  TrajectoryOptimizer(const OccupancyGrid& map, VehicleParameters vehicle = WithTpcapCompetitionLimits(),
                      TrajectoryOptimizerConfig config = {});

  // Algorithm 3. Boundary state/control values are honored exactly except
  // goal.theta, which is represented by Eq. (5b), as required by the paper.
  OptimizationResult optimize(const PlanResult& coarse_path,
                              const TrajectoryPoint& start,
                              const TrajectoryPoint& goal,
                              PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

  std::vector<CorridorPair> buildCorridors(const Trajectory& reference) const;

 private:
  Trajectory formInitialGuess(const PlanResult& path,
                              const TrajectoryPoint& start,
                              const TrajectoryPoint& goal,
                              double* final_time) const;

  const OccupancyGrid& map_;
  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
};

}  // namespace planning_control::liom
