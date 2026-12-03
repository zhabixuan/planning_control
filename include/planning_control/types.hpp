#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace planning_control {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInfinity = 1.0e19;
inline constexpr double kTpcapSpeedLimit = 2.5;
inline constexpr auto kPlanningBudget = std::chrono::seconds(15);
using PlanningClock = std::chrono::steady_clock;

inline PlanningClock::time_point CapPlanningDeadline(
    PlanningClock::time_point deadline = PlanningClock::time_point::max()) {
  return std::min(deadline, PlanningClock::now() + kPlanningBudget);
}

inline double RemainingPlanningSeconds(PlanningClock::time_point deadline) {
  return std::chrono::duration<double>(deadline - PlanningClock::now()).count();
}

inline double NormalizeAngle(double angle) {
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

struct Pose2d {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

struct TrajectoryPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double v = 0.0;
  double phi = 0.0;
  double a = 0.0;
  double omega = 0.0;
  double t = 0.0;

  Pose2d pose() const { return {x, y, theta}; }
};

using Trajectory = std::vector<TrajectoryPoint>;

struct VehicleParameters {
  // Paper Table I.
  double front_overhang = 0.96;   // L_F [m]
  double wheelbase = 2.80;        // L_W [m]
  double rear_overhang = 0.929;   // L_R [m]
  double width = 1.942;           // L_B [m]
  double max_acceleration = 0.4;  // a_max [m/s^2]
  double max_velocity = 2.5;      // v_max [m/s]
  double max_steering = 0.7;      // Phi_max [rad]
  double max_steering_rate = 0.5; // Omega_max [rad/s]

  double length() const { return rear_overhang + wheelbase + front_overhang; }
  double front_disc_offset() const {
    return (3.0 * wheelbase + 3.0 * front_overhang - rear_overhang) / 4.0;
  }
  double rear_disc_offset() const {
    return (wheelbase + front_overhang - 3.0 * rear_overhang) / 4.0;
  }
  double disc_radius() const {
    const double quarter_length = length() / 4.0;
    return 0.5 * std::sqrt(quarter_length * quarter_length * 4.0 + width * width);
  }
};

// Apply the competition's motion limits while preserving the chosen vehicle geometry.
inline VehicleParameters WithTpcapCompetitionLimits(VehicleParameters vehicle = {}) {
  vehicle.max_velocity = kTpcapSpeedLimit;
  vehicle.max_acceleration = 1.0;
  vehicle.max_steering = 0.75;
  vehicle.max_steering_rate = 0.50;
  return vehicle;
}

struct AxisAlignedBox {
  double xmin = 0.0;
  double xmax = 0.0;
  double ymin = 0.0;
  double ymax = 0.0;

  bool valid() const { return xmin <= xmax && ymin <= ymax; }
  bool contains(double x, double y) const {
    return x >= xmin && x <= xmax && y >= ymin && y <= ymax;
  }
  double minSideFrom(double x, double y) const {
    return std::min({ymax - y, x - xmin, y - ymin, xmax - x});
  }
};

struct PlanResult {
  bool success = false;
  std::vector<Pose2d> path;
  std::vector<int> directions;  // +1 forward, -1 reverse; one per pose.
  std::size_t expanded_nodes = 0;
  double cost = 0.0;
  // Number of collision checks for which the conservative discs reported a
  // collision but the exact rectangle was free.
  std::size_t two_disc_false_positive_checks = 0;
  std::string message;
};

// Dimensionless residual groups used by improvement 4.  The first three are
// differentiable and receive independent penalty weights.  Exact-geometry
// and swept-motion residuals are reported by their independent validators.
struct OptimizationResiduals {
  double dynamic = kInfinity;
  double disc_geometry = kInfinity;
  double terminal = kInfinity;
  double exact_geometry = kInfinity;
  double swept = kInfinity;
};

struct OptimizationPenaltyWeights {
  double dynamic = 0.0;
  double disc_geometry = 0.0;
  double terminal = 0.0;
};

struct OptimizationResult {
  bool success = false;
  bool converged = false;
  Trajectory trajectory;
  double final_time = 0.0;
  double infeasibility = kInfinity;
  double objective = kInfinity;
  // Time + comfort objective without feasibility penalties.  Feasible archive
  // entries are compared using this value.
  double quality_objective = kInfinity;
  OptimizationResiduals residuals;
  OptimizationPenaltyWeights penalty_weights;
  // Per-outer-iteration psi values (Algorithm 3); used by the report figures.
  std::vector<double> infeasibility_history;
  std::vector<OptimizationResiduals> residual_history;
  std::vector<OptimizationPenaltyWeights> penalty_weight_history;
  int outer_iterations = 0;
  int solver_status = -1;
  std::size_t exact_geometry_knots = 0;
  std::size_t exact_geometry_constraints = 0;
  bool continuous_collision_free = false;
  bool swept_curvature_feasible = false;
  std::size_t swept_checked_samples = 0;
  std::size_t swept_collision_intervals = 0;
  double minimum_swept_clearance = kInfinity;
  double maximum_swept_curvature = 0.0;
  double maximum_dynamic_defect = 0.0;
  std::size_t initial_knots = 0;
  std::size_t final_knots = 0;
  int mesh_refinements = 0;
  int solver_recoveries = 0;
  int feasible_archive_updates = 0;
  int first_feasible_iteration = 0;
  bool returned_feasible_archive = false;
  std::string message;
};

}  // namespace planning_control
