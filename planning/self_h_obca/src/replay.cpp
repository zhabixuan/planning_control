#include "planning_control/self_h_obca/replay.hpp"

#include "geometry.hpp"
#include "validation.hpp"

namespace planning_control::self_h_obca {
namespace {

constexpr double kLimitTolerance = 2e-6;
constexpr double kContactTolerance = 1e-8;

struct Sample {
  Pose2d pose;
  double position_error = 0.0;
  double heading_error = 0.0;
};

Pose2d ExactAdvance(Pose2d p, double distance, double curvature) {
  const double half_turn = 0.5 * curvature * distance;
  const double sinc = std::abs(half_turn) < 1e-6
      ? 1.0 - half_turn * half_turn / 6.0 : std::sin(half_turn) / half_turn;
  return {p.x + distance * sinc * std::cos(p.theta + half_turn),
          p.y + distance * sinc * std::sin(p.theta + half_turn),
          p.theta + 2.0 * half_turn};
}

struct Segment {
  Sample origin;
  double speed, acceleration, steer, rate, wheelbase;

  double curvature(double t) const { return std::tan(steer + rate * t) / wheelbase; }

  double maxSpeed(double duration) const {
    return std::max(std::abs(speed), std::abs(speed + acceleration * duration));
  }

  Sample at(double t) const {
    if (rate == 0.0) {
      auto p = origin;
      const auto distance = t * (speed + 0.5 * t * acceleration);
      p.pose = ExactAdvance(p.pose, distance, curvature(0.0));
      p.position_error += std::abs(distance) * p.heading_error;
      return p;
    }

    // Midpoint integration with an error enclosure. The first and second
    // curvature derivatives are bounded over this linear-steering segment.
    const double v = maxSpeed(t);
    const double tangent = std::max(std::abs(std::tan(steer)), std::abs(std::tan(steer + rate * t)));
    const double curvature_bound = tangent / wheelbase;
    const double curvature_rate = std::abs(rate) * (1.0 + tangent * tangent) / wheelbase;
    const double curvature_acceleration = 2.0 * std::abs(rate) * tangent * curvature_rate;
    const double yaw_rate = v * curvature_bound;
    const double yaw_acceleration = std::abs(acceleration) * curvature_bound + v * curvature_rate;
    const double yaw_second_derivative = 2.0 * std::abs(acceleration) * curvature_rate +
                                         v * curvature_acceleration;
    const auto yaw = [&](double dt) { return (speed + acceleration * dt) * curvature(dt); };

    Sample p = origin;
    const double middle_heading = p.pose.theta + 0.5 * t * yaw(0.25 * t);
    const double distance = t * (speed + 0.5 * acceleration * t);
    const double local_yaw_error = t * t * t * yaw_second_derivative / 24.0;
    const double xy_second_derivative = 2.0 * std::abs(acceleration) * yaw_rate +
                                       v * (yaw_acceleration + yaw_rate * yaw_rate);
    p.pose.x += distance * std::cos(middle_heading);
    p.pose.y += distance * std::sin(middle_heading);
    p.pose.theta += t * yaw(0.5 * t);
    p.position_error += std::abs(distance) * (p.heading_error + local_yaw_error / 8.0) +
                        t * t * t * xy_second_derivative / 24.0;
    p.heading_error += local_yaw_error;
    return p;
  }
};

class SweepCheck {
 public:
  SweepCheck(const Scene& scene, const VehicleParameters& vehicle, double required,
             PlanningClock::time_point deadline, ReplayReport& report)
      : index_(scene), vehicle_(vehicle), radius_(detail::VehicleRadius(vehicle)),
        required_(required), deadline_(deadline), report_(report) {}

  double separation(const Sample& sample) const {
    return index_.clearance(detail::VehicleRectangle(sample.pose, vehicle_));
  }

  SweepStatus check(const Segment& motion, double a, double b, double speed_bound, int depth = 0) {
    if (PlanningClock::now() >= deadline_) {
      report_.timed_out = true;
      return SweepStatus::Uncertified;
    }
    const double mid = 0.5 * (a + b);
    const auto sample = motion.at(mid);
    const double distance = separation(sample);
    const double integration_error = sample.position_error + radius_ * sample.heading_error;
    if (distance + integration_error <= required_ + kContactTolerance)
      return integration_error <= kContactTolerance ? SweepStatus::Collision : SweepStatus::Uncertified;

    const double curvature = std::max(std::abs(motion.curvature(a)), std::abs(motion.curvature(b)));
    const double motion_bound = 0.5 * (b - a) * speed_bound * (1.0 + radius_ * curvature);
    const double lower = distance - integration_error - motion_bound;
    if (lower > required_ + kContactTolerance) {
      report_.minimum_clearance_lower_bound = std::min(report_.minimum_clearance_lower_bound, lower);
      return SweepStatus::Clear;
    }
    if (depth == 16 || distance <= required_ + integration_error + kContactTolerance)
      return SweepStatus::Uncertified;
    const auto left = check(motion, a, mid, speed_bound, depth + 1);
    return left == SweepStatus::Clear ? check(motion, mid, b, speed_bound, depth + 1) : left;
  }

 private:
  detail::ObstacleIndex index_;
  const VehicleParameters& vehicle_;
  double radius_, required_;
  PlanningClock::time_point deadline_;
  ReplayReport& report_;
};

}  // namespace

ReplayReport VerifyReplay(const Scene& scene, const Trajectory& trajectory,
                          const TrajectoryPoint& start, const TrajectoryPoint& goal,
                          const VehicleParameters& vehicle, double reverse_speed_limit,
                          SteeringReplay steering, double clearance,
                          PlanningClock::time_point deadline) {
  ReplayReport report;
  if (trajectory.empty() || !detail::FinitePose(start.pose()) || !detail::FinitePose(goal.pose()) ||
      !detail::Nonnegative(clearance) || !detail::Positive(reverse_speed_limit) ||
      !std::isfinite(goal.v) || !std::isfinite(start.v) || !std::isfinite(start.phi) ||
      start.v < -reverse_speed_limit - kLimitTolerance ||
      start.v > vehicle.max_velocity + kLimitTolerance)
    return report;
  const auto angle_difference = [](double a, double b) {
    return std::abs(std::remainder(a - b, 2.0 * kPi));
  };
  const auto& first = trajectory.front();
  if (!detail::FinitePose(first.pose()) || !std::isfinite(first.t) || !std::isfinite(first.v) ||
      std::hypot(first.x - start.x, first.y - start.y) > kLimitTolerance ||
      angle_difference(first.theta, start.theta) > kLimitTolerance ||
      std::abs(first.v - start.v) > kLimitTolerance || std::abs(first.t) > kLimitTolerance)
    return report;
  const bool integrated = steering == SteeringReplay::IntegratedSteeringRate;
  if (integrated &&
      (!std::isfinite(first.phi) || std::abs(first.phi - start.phi) > kLimitTolerance)) return report;
  SweepCheck sweep(scene, vehicle, clearance, deadline, report);
  Sample sample{start.pose()};
  report.sweep = sweep.separation(sample) > clearance + kContactTolerance
      ? SweepStatus::Clear : SweepStatus::Collision;
  report.limits_satisfied = true;
  double speed = start.v, steer = start.phi;
  for (std::size_t k = 0; k + 1 < trajectory.size(); ++k) {
    if (PlanningClock::now() >= deadline) {
      report.timed_out = true;
      return report;
    }
    const auto& p = trajectory[k];
    const auto& q = trajectory[k + 1];
    const double step = q.t - p.t;
    if (!detail::Positive(step) || !detail::FinitePose(q.pose()) || !std::isfinite(q.v) ||
        !std::isfinite(p.phi) || !std::isfinite(p.a) || !std::isfinite(p.omega)) {
      report.limits_satisfied = false;
      return report;
    }
    const double rate = integrated ? p.omega : (p.phi - steer) / step;
    const double command = integrated ? steer : p.phi;
    const double next_steer = integrated ? steer + rate * step : p.phi;
    const double next_speed = speed + p.a * step;
    if (std::max(std::abs(command), std::abs(next_steer)) > vehicle.max_steering + kLimitTolerance ||
        std::abs(rate) > vehicle.max_steering_rate + kLimitTolerance ||
        std::abs(p.a) > vehicle.max_acceleration + kLimitTolerance ||
        std::min(speed, next_speed) < -reverse_speed_limit - kLimitTolerance ||
        std::max(speed, next_speed) > vehicle.max_velocity + kLimitTolerance) {
      report.limits_satisfied = false;
      return report;
    }
    if (integrated && step / 0.02 >= std::numeric_limits<int>::max()) {
      report.limits_satisfied = false;
      return report;
    }
    const int pieces = integrated ? static_cast<int>(std::ceil(step / 0.02)) : 1;
    const double h = step / pieces;
    for (int j = 0; j < pieces; ++j) {
      if (integrated && PlanningClock::now() >= deadline) {
        report.timed_out = true;
        return report;
      }
      const Segment motion{sample, speed + p.a * j * h, p.a,
                           command + (integrated ? rate * j * h : 0.0),
                           integrated ? rate : 0.0, vehicle.wheelbase};
      if (report.sweep == SweepStatus::Clear)
        report.sweep = sweep.check(motion, 0.0, h, motion.maxSpeed(h));
      sample = motion.at(h);
    }
    speed = next_speed;
    steer = next_steer;
    report.maximum_position_deviation = std::max(report.maximum_position_deviation,
        std::hypot(sample.pose.x - q.x, sample.pose.y - q.y) + sample.position_error);
  }
  report.terminal_position_error =
      std::hypot(sample.pose.x - goal.x, sample.pose.y - goal.y) + sample.position_error;
  report.terminal_heading_error = angle_difference(sample.pose.theta, goal.theta) + sample.heading_error;
  report.terminal_speed_error = std::abs(speed - goal.v);
  report.timed_out = report.timed_out || PlanningClock::now() >= deadline;
  report.success = !report.timed_out && report.sweep == SweepStatus::Clear &&
      report.terminal_position_error <= 0.10 && report.terminal_heading_error <= 0.05 &&
      report.terminal_speed_error <= 0.10;
  return report;
}

}  // namespace planning_control::self_h_obca
