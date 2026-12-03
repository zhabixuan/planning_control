#pragma once

#include "planning_control/tpckc/scene.hpp"

namespace planning_control::tpckc {

struct TrajectoryOptimizerConfig {
  // Guo et al., Table I.
  double time_weight = 100.0;
  double comfort_weight = 5.0;
  double steering_weight = 10.0;
  double resample_interval = 0.04;
  double propagation_interval = 0.5;
  double first_trust_region = 1.0;
  double intermediate_trust_region = 1.5;
  double final_trust_region = 1.0;

  int ipopt_max_iterations = 1000;
  int ipopt_print_level = 0;
  // Set to "ma97" when the paper's HSL solver is available.
  std::string ipopt_linear_solver = "mumps";
};

enum class SolveStage { First, Intermediate, FinalTrial };

struct StageReport {
  SolveStage stage;
  std::size_t type_a_constraints;
  std::size_t type_b_constraints;
  int ipopt_status;
};

struct OptimizationResult {
  // Algorithm 1 accepts trajectories based on discrete vertex intrusion.
  bool success = false;
  Trajectory trajectory;
  double objective = kInfinity;
  double max_dynamic_defect = kInfinity;
  std::vector<StageReport> stages;
  // Additional diagnostic for edge-only intersections at the returned knots.
  // It does not change Algorithm 1 or its V2P convergence criterion.
  std::size_t overlapping_knots = 0;
  std::string message;
};

class TrajectoryOptimizer {
 public:
  TrajectoryOptimizer(VehicleParameters vehicle = PaperVehicle(),
                      TrajectoryOptimizerConfig config = {});
  OptimizationResult optimize(const Scene& scene, const PlanResult& coarse,
                              const TrajectoryPoint& start, const TrajectoryPoint& goal,
                              PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  OptimizationResult optimizeLocal(const Scene& scene, const PlanResult& coarse,
                                   const TrajectoryPoint& start, const TrajectoryPoint& goal,
                                   PlanningClock::time_point deadline) const;

  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
};

}  // namespace planning_control::tpckc
