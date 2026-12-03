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

  // Improvement 3: event-driven non-uniform time mesh followed by an
  // independent exact-rectangle swept-motion check and local mesh refinement.
  bool use_adaptive_mesh = true;
  double adaptive_clearance_threshold = 0.40;
  double swept_translation_step = 0.10;
  double swept_heading_step = 0.025;
  double dynamic_defect_tolerance = 0.15;
  double dynamic_refinement_activation = 1.0e-4;
  double curvature_tolerance = 0.05;
  int max_mesh_refinements = 4;
  int max_refinement_knots_per_iteration = 4;
  int max_finite_elements = 80;

  // Improvement 4: dimensionless residual balancing, a geometry-change trust
  // region, and an independently verified feasible-solution archive.
  bool use_residual_balancing = true;
  double dynamic_penalty_initial = 1.0e8;
  double disc_geometry_penalty_initial = 1.0e8;
  double terminal_penalty_initial = 1.0e8;
  double penalty_increase_factor = 10.0;
  double penalty_sufficient_decrease = 0.5;
  double maximum_balanced_penalty = 1.0e9;
  double balanced_residual_tolerance = 1.0e-6;
  double geometry_change_position_trust_region = 0.35;
  double geometry_change_heading_trust_region = 0.20;
  int anytime_quality_iterations = 2;
  double anytime_time_limit = kPlanningBudget.count();
  int max_solver_recoveries = 1;
};

struct CorridorPair {
  AxisAlignedBox rear;
  AxisAlignedBox front;
  bool exact_geometry = false;
  Pose2d exact_reference;
};

struct SweptValidationReport {
  bool collision_free = true;
  bool curvature_feasible = true;
  std::size_t checked_samples = 0;
  std::size_t collision_intervals = 0;
  double minimum_clearance = kInfinity;
  double maximum_curvature = 0.0;
  double maximum_dynamic_defect = 0.0;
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

  // Independent of the NLP collision constraints.  Every interval is
  // adaptively interpolated until both translation and heading increments are
  // below their configured limits, then checked with the exact rectangle.
  SweptValidationReport validateSweptTrajectory(
      const Trajectory& trajectory) const;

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
