#include "planning_control/self_h_obca/replay.hpp"

#include "geometry.hpp"
#include "held_bicycle.hpp"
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
      const double turn = distance * curvature(0.0);
      const double scale = 1.0 + std::abs(p.pose.x) + std::abs(p.pose.y) +
                           std::abs(p.pose.theta) + std::abs(distance) * (1.0 + std::abs(turn));
      const double rounding = 128.0 * std::numeric_limits<double>::epsilon() * scale;
      p.pose = detail::AdvanceHeldBicycle(p.pose, distance, curvature(0.0));
      p.position_error += std::abs(distance) * p.heading_error + rounding;
      p.heading_error += rounding;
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

// Any separating projection gives a distance lower bound, even when its axis
// is not the closest-point direction. Accumulate projected coordinates in long
// double and pad both projections relative to their world-coordinate scale.
template <class Body>
double ProjectionLower(const Body& body, const ConvexObstacle& obstacle,
                       double tighten_below = -1.0) {
  long double lower = 0.0L;
  const auto& polygon = obstacle.polygonBoundary();
  const auto test = [&](const Point& axis, double offset, bool one_sided) {
    const long double x = axis.x(), y = axis.y(), norm = std::hypot(x, y);
    if (!(norm > 0.0L) || !std::isfinite(norm)) return;
    long double body_min = std::numeric_limits<long double>::infinity(), body_max = -body_min;
    long double scale = 1.0L + std::abs(offset);
    const auto project = [&](const Point& p) {
      const long double px = x * p.x(), py = y * p.y();
      scale = std::max(scale, std::abs(px) + std::abs(py));
      return px + py;
    };
    for (const auto& p : body) {
      const auto value = project(p);
      body_min = std::min(body_min, value);
      body_max = std::max(body_max, value);
    }
    long double gap = body_min - offset;
    if (!one_sided) {
      long double obstacle_min = std::numeric_limits<long double>::infinity();
      long double obstacle_max = -obstacle_min;
      for (const auto& p : polygon) {
        const auto value = project(p);
        obstacle_min = std::min(obstacle_min, value);
        obstacle_max = std::max(obstacle_max, value);
      }
      gap = std::max(body_min - obstacle_max, obstacle_min - body_max);
    }
    if (std::isfinite(scale)) {
      const long double padding = 128 * std::numeric_limits<double>::epsilon() * scale;
      lower = std::max(lower, (gap - padding) / norm);
    }
  };
  for (const auto& face : obstacle.faces()) test(face.normal, face.offset, polygon.empty());
  if (!polygon.empty()) {
    for (std::size_t i = 0; i < 2; ++i) {
      const Point edge = body[i + 1] - body[i];
      test(Point(edge.y(), -edge.x()), 0.0, false);
    }
    if (lower <= tighten_below) {
      // The best SAT axis can underestimate a diagonal corner-to-corner gap.
      // Use the nearest feature direction, then certify it with the same
      // rounded projections over both complete convex sets.
      double nearest = std::numeric_limits<double>::infinity();
      Point axis = Point::Zero();
      const auto find = [&](const auto& points, const auto& edges) {
        for (const auto& p : points) {
          for (std::size_t j = 0; j < edges.size(); ++j) {
            const auto& a = edges[j];
            const Point d = edges[(j + 1) % edges.size()] - a;
            const double denominator = d.squaredNorm();
            if (denominator <= 0.0) continue;
            const double t = std::clamp((p - a).dot(d) / denominator, 0.0, 1.0);
            const Point separation = p - a - t * d;
            if (separation.squaredNorm() < nearest) {
              nearest = separation.squaredNorm();
              axis = separation;
            }
          }
        }
      };
      find(body, polygon);
      find(polygon, body);
      test(axis, 0.0, false);
    }
  }
  return static_cast<double>(lower);
}

class SweepCheck {
 public:
  SweepCheck(const Scene& scene, const VehicleParameters& vehicle, double required,
             PlanningClock::time_point deadline, ReplayReport& report, bool fail_fast)
      : scene_(scene), index_(scene), vehicle_(vehicle), radius_(detail::VehicleRadius(vehicle)),
        required_(required), deadline_(deadline), report_(report), fail_fast_(fail_fast) {}

  void inspect(const Segment& motion, double duration, std::size_t interval, double time) {
    const auto first = sampleAt(motion.origin, 0.0, interval, time);
    const auto last = sampleAt(motion.at(duration), 0.0, interval, time + duration);
    if (first.status == SweepStatus::Collision) add(first);
    else if (last.status == SweepStatus::Collision) add(last);
    else {
      auto result = check(motion, 0.0, duration, interval, time, 0);
      if (result.status == SweepStatus::Clear && first.status != SweepStatus::Clear) result = first;
      if (result.status == SweepStatus::Clear && last.status != SweepStatus::Clear) result = last;
      if (result.status != SweepStatus::Clear) add(result);
    }
  }

  void inspectStationary(const Sample& sample) {
    const auto result = sampleAt(sample, 0.0, 0, 0.0);
    if (result.status != SweepStatus::Clear) add(result);
  }

 private:
  void add(const SweepWitness& witness) {
    if (report_.sweep == SweepStatus::Clear || witness.status == SweepStatus::Collision)
      report_.sweep = witness.status;
    report_.witnesses.push_back(witness);
  }

  SweepWitness sampleAt(const Sample& sample, double motion, std::size_t interval, double time) {
    constexpr auto unknown = std::numeric_limits<std::size_t>::max();
    SweepWitness result{interval, unknown, time, std::numeric_limits<double>::infinity(),
                        SweepStatus::Clear};
    const double integration = sample.position_error + radius_ * sample.heading_error;
    const double padding = kContactTolerance + 128.0 * std::numeric_limits<double>::epsilon() *
        (1.0 + std::abs(sample.pose.x) + std::abs(sample.pose.y) + radius_ + motion);
    const double threshold = required_ + motion + integration + padding;
    if (!std::isfinite(threshold) || !detail::FinitePose(sample.pose)) {
      result.status = SweepStatus::Uncertified;
      return result;
    }
    const auto body = detail::VehicleRectangle(sample.pose, vehicle_);
    // Axes in the spatial index provide a separate lower bound for excluded boxes.
    const double radius = std::max(1.0, 2.0 * threshold);
    double lower = radius - padding;
    index_.nearby(body, radius, [&](std::size_t j) {
      const auto& obstacle = scene_.obstacles()[j];
      const double bound = ProjectionLower(body, obstacle, fail_fast_ ? threshold : -1.0);
      lower = std::min(lower, bound);
      if (bound > threshold || result.status == SweepStatus::Collision) return;
      const double distance = detail::Clearance(body, obstacle);
      if (!std::isfinite(distance) || distance >= result.clearance) return;
      result.obstacle = j;
      result.clearance = distance;
      result.status = distance + integration <= required_ + kContactTolerance
          ? SweepStatus::Collision : SweepStatus::Uncertified;
    });
    const double clearance = lower - motion - integration - padding;
    if (clearance > required_) {
      result.status = SweepStatus::Clear;
      if (motion > 0.0)
        report_.minimum_clearance_lower_bound = std::min(report_.minimum_clearance_lower_bound,
                                                         clearance);
    } else if (result.status == SweepStatus::Clear) {
      result.status = SweepStatus::Uncertified;
    }
    return result;
  }

  double arcHullClearance(const Segment& segment, double a, double b) {
    // With held steering, every corner is a differentiable function of signed
    // travel s. Its chord error is at most max |corner''(s)| * delta_s^2 / 8.
    const auto distance = [&](double t) { return t * (segment.speed + 0.5 * t * segment.acceleration); };
    double first = a, last = b;
    if (segment.acceleration != 0.0) {
      const double zero = -segment.speed / segment.acceleration;
      if (zero > a && zero < b) {
        if (std::abs(distance(zero) - distance(a)) > std::abs(distance(zero) - distance(b)))
          last = zero;
        else
          first = zero;
      }
    }
    const auto left = segment.at(first), right = segment.at(last);
    if (!detail::FinitePose(left.pose) || !detail::FinitePose(right.pose)) return 0.0;
    const auto left_body = detail::VehicleRectangle(left.pose, vehicle_);
    const auto right_body = detail::VehicleRectangle(right.pose, vehicle_);
    std::array<Point, 8> hull;
    std::copy(left_body.begin(), left_body.end(), hull.begin());
    std::copy(right_body.begin(), right_body.end(), hull.begin() + left_body.size());
    const double travel = std::abs(distance(last) - distance(first));
    const double curvature = std::abs(segment.curvature(a));
    const double uncertainty = std::max(left.position_error + radius_ * left.heading_error,
                                        right.position_error + radius_ * right.heading_error);
    const double pad = kContactTolerance + 128.0 * std::numeric_limits<double>::epsilon() *
        (1.0 + left.pose.x * left.pose.x + left.pose.y * left.pose.y + travel * travel + radius_);
    const double error = curvature * (1.0 + radius_ * curvature) * travel * travel / 8.0 +
                         uncertainty + pad;
    const double query = travel * (1.0 + radius_ * curvature) + error + required_ + 0.1;
    if (!std::isfinite(query)) return 0.0;
    double minimum = required_ + 0.1;
    index_.nearby(left_body, query, [&](std::size_t j) {
      minimum = std::min(minimum, ProjectionLower(hull, scene_.obstacles()[j]) - error);
    });
    return minimum;
  }

  SweepWitness check(const Segment& segment, double a, double b, std::size_t interval,
                     double time, int depth) {
    const double mid = 0.5 * (a + b);
    if (PlanningClock::now() >= deadline_) {
      report_.timed_out = true;
      return {interval, std::numeric_limits<std::size_t>::max(), time + mid,
              std::numeric_limits<double>::infinity(), SweepStatus::Uncertified};
    }
    const double curvature = std::max(std::abs(segment.curvature(a)), std::abs(segment.curvature(b)));
    const double arc = std::max(detail::HeldArcLength(segment.speed, segment.acceleration, a, mid),
                                detail::HeldArcLength(segment.speed, segment.acceleration, mid, b));
    const double bound = arc * (1.0 + radius_ * curvature);
    const auto middle = segment.at(mid);
    auto result = sampleAt(middle, bound, interval, time + mid);
    if (result.status != SweepStatus::Uncertified)
      return result;
    if (segment.rate == 0.0) {
      const double lower = arcHullClearance(segment, a, b);
      if (lower > required_) {
        report_.minimum_clearance_lower_bound = std::min(report_.minimum_clearance_lower_bound, lower);
        result.status = SweepStatus::Clear;
        return result;
      }
    }
    // Once a pose itself is unresolved, subdivision cannot certify the whole
    // interval. Keep that witness for feedback instead of expanding both trees.
    const double midpoint_error = fail_fast_ ? middle.position_error + radius_ * middle.heading_error : 0.0;
    if (depth == 16 || result.clearance <= required_ + kContactTolerance + midpoint_error) return result;
    ++report_.subdivisions;
    const auto left = check(segment, a, mid, interval, time, depth + 1);
    if (left.status == SweepStatus::Collision || report_.timed_out ||
        (fail_fast_ && left.status == SweepStatus::Uncertified)) return left;
    const auto right = check(segment, mid, b, interval, time, depth + 1);
    if (right.status == SweepStatus::Collision || left.status == SweepStatus::Clear) return right;
    if (right.status == SweepStatus::Clear || left.clearance <= right.clearance) return left;
    return right;
  }

  const Scene& scene_;
  detail::ObstacleIndex index_;
  const VehicleParameters& vehicle_;
  double radius_, required_;
  PlanningClock::time_point deadline_;
  ReplayReport& report_;
  bool fail_fast_;
};

}  // namespace

ReplayReport VerifyReplay(const Scene& scene, const Trajectory& trajectory,
                          const TrajectoryPoint& start, const TrajectoryPoint& goal,
                          const VehicleParameters& vehicle, double reverse_speed_limit,
                          SteeringReplay steering, double clearance,
                          PlanningClock::time_point deadline, ReplayValidation validation) {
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
  const bool fail_fast = validation == ReplayValidation::StopAtFirstFailure;
  SweepCheck sweep(scene, vehicle, clearance, deadline, report, fail_fast);
  Sample sample{{start.x, start.y, std::remainder(start.theta, 2.0 * kPi)}};
  if (!detail::Positive(vehicle.wheelbase) || !detail::Positive(vehicle.max_steering) ||
      vehicle.max_steering >= kPi / 2.0) return report;
  report.sweep = SweepStatus::Clear;
  if (trajectory.size() == 1) sweep.inspectStationary(sample);
  report.limits_satisfied = true;
  double speed = start.v, steer = start.phi, previous_step = 0.0;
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
    const double elapsed = k > 0 && steering == SteeringReplay::HeldCommandPreviousStep
        ? previous_step : step;
    const double rate = integrated ? p.omega : (p.phi - steer) / elapsed;
    previous_step = step;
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
      sweep.inspect(motion, h, k, p.t + j * h);
      if (report.timed_out || (fail_fast && report.sweep != SweepStatus::Clear)) return report;
      sample = motion.at(h);
    }
    speed = next_speed;
    steer = next_steer;
    report.maximum_position_deviation = std::max(report.maximum_position_deviation,
        std::hypot(sample.pose.x - q.x, sample.pose.y - q.y) + sample.position_error);
    report.maximum_heading_deviation = std::max(report.maximum_heading_deviation,
        angle_difference(sample.pose.theta, q.theta) + sample.heading_error);
    report.maximum_speed_deviation = std::max(report.maximum_speed_deviation, std::abs(speed - q.v));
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
