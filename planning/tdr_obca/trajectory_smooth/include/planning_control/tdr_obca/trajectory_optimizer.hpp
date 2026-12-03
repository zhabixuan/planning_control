#pragma once

#include "planning_control/tdr_obca/scene.hpp"

#include <array>

namespace planning_control::tdr_obca {

struct TrajectoryOptimizerConfig {
  double time_step = 0.5;       // Fixed for the temporal QP and final MPC.
  double horizon_ratio = 1.5;   // Section III-A, in [1.2, 1.5].
  double reverse_speed_limit = kTpcapSpeedLimit;
  double temporal_jerk_limit = 4.0;
  double temporal_distance_weight = 10.0;
  double temporal_acceleration_weight = 1.0;
  double temporal_jerk_weight = 1.0;

  double state_weight = 0.001;            // alpha_x in (7).
  double state_difference_weight = 0.1;   // alpha_x' in (7).
  double input_weight = 0.3;               // alpha_u in (7).
  double input_difference_weight = 1.0;   // alpha_utilde in (7).
  double terminal_weight = 100.0;          // alpha_e in (8).
  double clearance_weight = 0.1;           // beta in (5) and (8).
  double strict_slack_epsilon = 1e-5;      // Numerical bound for d < 0 in (9).
  int max_iterations = 350;
  double tolerance = 1e-6;
};

struct DualCertificate {
  double signed_distance;
  std::vector<double> lambda;  // In obstacle face order.
  std::array<double, 4> mu;    // +x, +y, -x, -y of the rear-axle rectangle.
};

// Computes physical signed distance for independent geometric validation.
DualCertificate SignedDistance(const Pose2d& pose, const VehicleParameters& vehicle,
                               const ConvexObstacle& obstacle);

struct OptimizationResult {
  bool success = false;
  bool collision_free_at_knots = false;
  Trajectory trajectory;  // Controls are defined only before the terminal knot.
  double step = 0.0;
  double final_time = 0.0;
  double objective = kInfinity;
  double max_constraint_violation = kInfinity;
  double minimum_signed_distance = std::numeric_limits<double>::infinity();
  double total_certified_clearance = 0.0;  // -sum(d) for knots 1 through K.
  int solver_status = -1;
  std::string message;
};

class TrajectoryOptimizer {
 public:
  TrajectoryOptimizer(VehicleParameters vehicle = WithTpcapCompetitionLimits(PaperVehicle()),
                      TrajectoryOptimizerConfig config = {});

  // The guide connects the requested poses. The initial state is fixed and
  // start.phi/start.a are the preceding control. The goal state is a soft target.
  OptimizationResult optimize(const Scene& scene, const PlanResult& guide,
                              const TrajectoryPoint& start, const TrajectoryPoint& goal,
                              PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
};

}  // namespace planning_control::tdr_obca
