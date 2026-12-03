#pragma once

#include "planning_control/self_h_obca/scene.hpp"

#include <array>

namespace planning_control::self_h_obca {

enum class CollisionFormulation {
  SignedDistance,      // Parking paper (7), OBCA Theorem 2.
  Distance,            // OBCA (15).
  MinimumPenetration,  // OBCA (18), without a positive separation margin.
};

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

struct OptimizationResult {
  bool success = false;
  bool collision_free_at_knots = false;
  Trajectory trajectory;  // Controls are defined only before the terminal knot.
  double step = 0.0;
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
  TrajectoryOptimizer(VehicleParameters vehicle = WithTpcapCompetitionLimits(PaperVehicle()),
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
