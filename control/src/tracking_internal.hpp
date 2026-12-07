#pragma once

#include "planning_control/control/parking_tracking_controller.hpp"

#include <Eigen/Core>

namespace planning_control::control::detail {

namespace obca = self_h_obca;
constexpr double kNativeTolerance = 1e-4;
constexpr double kPhysicalTolerance = 2e-6;

inline Clock::duration Duration(double seconds) {
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

inline double Seconds(Clock::duration duration) {
  return std::chrono::duration<double>(duration).count();
}

inline double Wrap(double theta) { return std::remainder(theta, 2.0 * kPi); }
inline int Sign(Gear gear) { return static_cast<int>(gear); }
inline BicycleState StateOf(const TrajectoryPoint& p) { return {p.x, p.y, p.theta, p.v, p.phi}; }
inline double PositionError(const BicycleState& a, const BicycleState& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}
inline bool Finite(const BicycleState& z) {
  return std::isfinite(z.x) && std::isfinite(z.y) && std::isfinite(z.theta) &&
         std::isfinite(z.v) && std::isfinite(z.phi);
}
inline bool Finite(const BicycleInput& u) { return std::isfinite(u.a) && std::isfinite(u.eta); }

using StateVector = Eigen::Matrix<double, 5, 1>;
using InputVector = Eigen::Vector2d;
using DynamicsJacobian = Eigen::Matrix<double, 5, 7>;

inline StateVector Vector(const BicycleState& z) { return {z.x, z.y, z.theta, z.v, z.phi}; }
inline InputVector Vector(const BicycleInput& u) { return {u.a, u.eta}; }
inline BicycleState StateOf(const StateVector& z) { return {z[0], z[1], z[2], z[3], z[4]}; }
StateVector Rk4(const StateVector& z, const InputVector& u, double h, double wheelbase,
                DynamicsJacobian* jacobian = nullptr);

Eigen::Matrix<double, 5, 5> WeightedRk4Hessian(
    const StateVector& z, const InputVector& u, double h, double wheelbase,
    const Eigen::Vector3d& weights);

struct Limits {
  VehicleParameters vehicle;
  double forward, reverse, acceleration, steering, rate, braking;
  double speed(Gear gear) const { return gear == Gear::Forward ? forward : reverse; }
};
Limits MakeLimits(const TrackingConfig& config, const PlanContext& context);
double Radius(const VehicleParameters& vehicle);
bool ValidBox(const AxisAlignedBox& box);

struct ReferenceSample {
  BicycleState state;
  BicycleInput input;
  double s = 0.0;
};

struct Arc {
  double s0, s1, curvature, q0, q1, phi;
  Pose2d origin;
};

struct ReferenceKnot {
  double s, q, t, phi;
  Pose2d pose;
};

struct Segment {
  Gear gear = Gear::Neutral;
  std::vector<Arc> arcs;
  std::vector<ReferenceKnot> knots;
  BicycleState end;
  double entry_steer = 0.0;
  double length() const { return knots.back().s; }
  double duration() const { return knots.back().t; }
  ReferenceSample atTime(double t) const;
  double timeAt(double progress) const;
  std::optional<double> project(const BicycleState& z, double progress,
                                const TrackingConfig& config, bool capture) const;
};

std::vector<Segment> BuildReference(const Trajectory& trajectory,
                                    const std::vector<std::size_t>& switches,
                                    const TrackingConfig& config, const Limits& limits);

struct Motion {
  BicycleInput input;
  double duration;
};

struct Gate {
  BicycleState end;
  Gear gear;
  double region, overshoot;
  bool near(const BicycleState& state) const;
  double longitudinal(const BicycleState& state) const;
};

struct Certificate {
  bool clear = false;
  obca::SweepStatus status = obca::SweepStatus::Uncertified;
  double clearance = -std::numeric_limits<double>::infinity();
  std::optional<std::size_t> obstacle;
  BicycleState end;
};

struct Environment {
  std::shared_ptr<const obca::Scene> scene;
  double required;
};

Environment MakeEnvironment(const ObstacleSnapshot& snapshot, const Limits& limits,
                             const TrackingConfig& config);
Certificate VerifyMotion(const Environment& env, const Limits& limits, BicycleState start,
                         const std::vector<Motion>& motion, Clock::time_point deadline,
                         const std::optional<Gate>& gate = std::nullopt);
bool ApplyStopEnvelope(Segment& segment, const Environment& environment, const Limits& limits,
                       const TrackingConfig& config, Clock::time_point deadline);
std::optional<Motion> BrakeToStop(const BicycleState& state, double braking);
bool InParkingRegion(const BicycleState& state, const VehicleParameters& vehicle,
                     const AxisAlignedBox& box, double margin);

struct Branch {
  std::vector<BicycleState> z;
  std::vector<BicycleInput> u;
};

struct NmpcResult {
  bool feasible = false, timed_out = false, warm_started = false;
  int status = 0, iterations = 0;
  Branch actual, artificial;
  std::optional<SolveDiagnostics> diagnostics;
};

struct PredictionGrid {
  std::vector<double> times, steps;
  double step(std::size_t j) const { return steps[j]; }
  double jerkInterval(std::size_t j) const { return step(j == 0 ? 0 : j - 1); }
  std::size_t shift(std::size_t j) const {
    const double time = times[j] + times[1];
    const auto next = std::upper_bound(times.begin(), times.end(), time + 1e-10);
    return std::min(static_cast<std::size_t>(next - times.begin() - 1), times.size() - 2);
  }
};

inline PredictionGrid MakePredictionGrid(const TrackingConfig& c) {
  PredictionGrid grid;
  grid.times.push_back(0.0);
  for (int i = 0; i < c.horizon; ) {
    const int stride = c.coarse_far_preview && i >= c.horizon / 2 && i + 2 <= c.horizon ? 2 : 1;
    grid.steps.push_back(c.period * stride);
    i += stride;
    grid.times.push_back(c.period * i);
  }
  return grid;
}

struct NmpcRequest {
  TrackingConfig config;
  PredictionGrid grid;
  Limits limits;
  Environment env;
  Gear gear;
  BicycleState actual, artificial;
  BicycleInput previous, previous_artificial;
  std::vector<ReferenceSample> reference;
  std::optional<Gate> gate;
  double remaining;
  Branch warm_actual, warm_artificial;
  Clock::time_point deadline;
};

NmpcResult SolveNmpc(NmpcRequest request);

}  // namespace planning_control::control::detail
