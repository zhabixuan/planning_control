#pragma once

#include "planning_control/self_h_obca/replay.hpp"

#include <array>

namespace planning_control::self_h_obca {

enum class CollisionFormulation {
  SignedDistance,      // Parking paper (7), OBCA Theorem 2.
  Distance,            // OBCA (15).
  MinimumPenetration,  // OBCA (18), without a positive separation margin.
};

enum class ObstacleConstraintMode { Full, FixedDistance, Cumulative };
enum class MeshMode { Paper, Fixed, Diagnose, Adaptive };
enum class WarmStartMode { Legacy, GearTrapezoidal, GearJerk, GearJerkHard };
enum class OptimizationFailure { None, Input, TimeSeed, Solve, Replay };

struct TrajectoryOptimizerConfig {
  double nominal_step = 0.6;    // Reverse parking. Use 0.9 for parallel parking.
  double time_variation = 0.2;  // Zero fixes the sampling time.
  std::size_t downsample_stride = 3;
  double warm_start_acceleration = 0.3;
  double reverse_speed_limit = kTpcapSpeedLimit;
  double minimum_clearance = 0.0;  // Zero denotes the papers' strict separation.
  double time_weight = 1.0;        // kappa in CDC (7) or q in TCST (20).
  Eigen::Matrix2d input_weights = Eigen::Vector2d(0.01, 0.1).asDiagonal();
  Eigen::Matrix2d input_rate_weights = Eigen::Vector2d(0.1, 0.1).asDiagonal();
  double penetration_weight = 100.0;
  CollisionFormulation collision_formulation = CollisionFormulation::SignedDistance;
  int max_iterations = 350;
  double tolerance = 1e-6;
  ParkingPaper paper = ParkingPaper::Cdc2018;
  ObstacleConstraintMode obstacle_mode = ObstacleConstraintMode::Cumulative;
  double screening_distance = 0.35;     // Metres beyond the separation margin.
  double trust_translation = 1.0;       // Metres per Cartesian axis.
  double trust_heading = 0.30;          // Radians on the unwrapped heading branch.
  double activation_distance = 0.04;    // Metres beyond the separation margin.
  double propagation_time = 0.75;       // Seconds on either side of a violating knot.
  int max_sparse_rounds = 4;
  MeshMode mesh_mode = MeshMode::Adaptive;
  std::size_t uniform_subdivisions = 1;
  double minimum_step = 0.04;
  std::size_t max_refinements = 6;
  std::size_t max_added_knots = 36;
  double refinement_clearance_buffer = 0.03;
  WarmStartMode warm_start_mode = WarmStartMode::GearJerkHard;

  static TrajectoryOptimizerConfig Cdc2018(ParkingManeuver maneuver);
  static TrajectoryOptimizerConfig Tcst2021(
      ParkingManeuver maneuver, CollisionFormulation formulation = CollisionFormulation::Distance);
};

struct DualCertificate {
  double signed_distance;
  std::vector<double> lambda;  // In obstacle face order.
  std::array<double, 4> mu;    // +x, +y, -x, -y of the rear-axle rectangle.
};

// Solves the parking paper's fixed-pose dual initialization problem exactly in 2-D.
DualCertificate SignedDistance(const Pose2d& pose, const VehicleParameters& vehicle,
                               const ConvexObstacle& obstacle);

struct ObstacleRoundReport {
  std::size_t active_pairs = 0;
  std::size_t full_pairs = 0;
  std::size_t reference_conflicts = 0;
  std::size_t geometric_dual_variables = 0;
  std::size_t jacobian_nonzeros = 0;
  std::size_t hessian_nonzeros = 0;
  double assembly_seconds = 0.0;
  double ipopt_seconds = 0.0;
  int solver_status = -1;
  int iterations = 0;
  bool fallback = false;
};

struct OptimizationResult {
  bool success = false;
  OptimizationFailure failure = OptimizationFailure::None;
  bool collision_free_at_knots = false;
  std::size_t full_obstacle_pairs = 0;
  std::size_t added_obstacle_pairs = 0;
  double screening_seconds = 0.0;
  double node_check_seconds = 0.0;
  std::vector<ObstacleRoundReport> obstacle_rounds;
  std::size_t initial_knots = 0, final_knots = 0, refinement_rounds = 0;
  std::size_t sweep_subdivisions = 0, collision_intervals = 0, uncertified_intervals = 0;
  std::vector<SweepWitness> initial_witnesses;
  ReplayReport replay;
  std::size_t guide_switches = 0;
  std::size_t temporal_retries = 0;
  std::vector<std::size_t> switch_knots;  // Interior stop indices on the final optimization mesh.
  std::vector<double> seed_segment_durations;
  double seed_position_defect = 0.0, seed_heading_defect = 0.0, seed_speed_defect = 0.0;
  double first_delivery_seconds = kInfinity;  // Relative to optimizer entry.
  Trajectory trajectory;  // Controls are defined only before the terminal knot.
  double step = 0.0;  // Mean interval duration; use trajectory timestamps for individual steps.
  double final_time = 0.0;
  double objective = kInfinity;
  double max_constraint_violation = kInfinity;
  double minimum_signed_distance = std::numeric_limits<double>::infinity();
  double total_penetration_slack = 0.0;
  int solver_status = -1;
  std::string message;
};

class TrajectoryOptimizer {
 public:
  TrajectoryOptimizer(VehicleParameters vehicle = WithTpcapCompetitionLimits(),
                      TrajectoryOptimizerConfig config = {});

  // The guide is sampled at Hybrid A*'s motion resolution. Start/goal fix the
  // four state components. start.phi and start.a are the preceding control.
  OptimizationResult optimize(const Scene& scene, const PlanResult& guide,
                              const TrajectoryPoint& start, const TrajectoryPoint& goal,
                              PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;

 private:
  VehicleParameters vehicle_;
  TrajectoryOptimizerConfig config_;
};

}  // namespace planning_control::self_h_obca
