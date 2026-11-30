#pragma once

#include "planning_control/hybrid_a_star.hpp"

#include <array>
#include <vector>

namespace planning_control {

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
  // Improvement 1: recover conservative two-disc corridor failures with
  // reference-induced exact-rectangle separating half-spaces.
  bool use_hybrid_geometry = true;
  double exact_geometry_clearance = 0.20;
  double exact_constraint_range = 1.50;
  double exact_constraint_margin = 0.01;
  double exact_position_trust_region = 0.35;
  double exact_heading_trust_region = 0.20;
};

struct CorridorPair {
  AxisAlignedBox rear;
  AxisAlignedBox front;
  bool exact_geometry = false;
  Pose2d exact_reference;
};

class TrajectoryOptimizer {
 public:
  TrajectoryOptimizer(const OccupancyGrid& map, VehicleParameters vehicle = {},
                      TrajectoryOptimizerConfig config = {});

  // Algorithm 3. Boundary state/control values are honored exactly except
  // goal.theta, which is represented by Eq. (5b), as required by the paper.
  OptimizationResult optimize(const PlanResult& coarse_path,
                              const TrajectoryPoint& start,
                              const TrajectoryPoint& goal) const;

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

}  // namespace planning_control
