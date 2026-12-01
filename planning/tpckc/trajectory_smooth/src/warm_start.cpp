#include "optimization_problem.hpp"

#include <iterator>
#include <utility>

namespace planning_control::tpckc::detail {
namespace {

// Natural cubic spline as a function of arc length for (X,Y,Psi).
class PoseSpline {
 public:
  PoseSpline(std::vector<double> distance, std::vector<Pose2d> poses)
      : distance_(std::move(distance)), poses_(std::move(poses)), second_(poses_.size()) {
    std::vector<double> upper(poses_.size(), 0.0);
    for (std::size_t i = 1; i + 1 < poses_.size(); ++i) {
      const double left = distance_[i] - distance_[i - 1];
      const double right = distance_[i + 1] - distance_[i];
      const double diagonal = 2.0 * (left + right) - left * upper[i - 1];
      upper[i] = right / diagonal;
      const auto a = poses_[i - 1], b = poses_[i], c = poses_[i + 1];
      const auto solve = [&](double u, double v, double w, double previous) {
        return (6.0 * ((w - v) / right - (v - u) / left) - left * previous) / diagonal;
      };
      second_[i] = {solve(a.x, b.x, c.x, second_[i - 1].x),
                    solve(a.y, b.y, c.y, second_[i - 1].y),
                    solve(a.theta, b.theta, c.theta, second_[i - 1].theta)};
    }
    for (std::size_t i = poses_.size() - 1; i > 1; --i) {
      second_[i - 1].x -= upper[i - 1] * second_[i].x;
      second_[i - 1].y -= upper[i - 1] * second_[i].y;
      second_[i - 1].theta -= upper[i - 1] * second_[i].theta;
    }
  }

  Pose2d evaluate(double distance) const {
    if (distance <= 0.0) return poses_.front();
    if (distance >= distance_.back()) return poses_.back();
    const auto hi = std::upper_bound(distance_.begin(), distance_.end(), distance);
    const std::size_t j = std::distance(distance_.begin(), hi), i = j - 1;
    const double width = distance_[j] - distance_[i];
    const double b = (distance - distance_[i]) / width, a = 1.0 - b;
    const double ca = (a * a * a - a) * width * width / 6.0;
    const double cb = (b * b * b - b) * width * width / 6.0;
    return {a * poses_[i].x + b * poses_[j].x + ca * second_[i].x + cb * second_[j].x,
            a * poses_[i].y + b * poses_[j].y + ca * second_[i].y + cb * second_[j].y,
            a * poses_[i].theta + b * poses_[j].theta +
                ca * second_[i].theta + cb * second_[j].theta};
  }

 private:
  std::vector<double> distance_;
  std::vector<Pose2d> poses_, second_;
};

struct Motion {
  double distance, speed, acceleration;
};

struct SpeedProfile {
  double length, start_speed, end_speed, acceleration;
  double peak_speed, accel_time, cruise_time, brake_time;

  SpeedProfile(double s, double v0, double vf, const VehicleParameters& v)
      : length(s), start_speed(v0), end_speed(vf), acceleration(v.max_acceleration) {
    if (v0 < 0.0 || vf < 0.0 ||
        std::abs(vf * vf - v0 * v0) > 2.0 * acceleration * length + 1e-9)
      throw std::invalid_argument("endpoint speed is inconsistent with the Hybrid A* gear section");
    const double triangular_peak = std::sqrt(acceleration * length + (v0 * v0 + vf * vf) / 2.0);
    peak_speed = std::min(v.max_velocity, std::max({triangular_peak, v0, vf}));
    accel_time = (peak_speed - v0) / acceleration;
    brake_time = (peak_speed - vf) / acceleration;
    const double ramp_distance = (v0 + peak_speed) * accel_time / 2.0 +
                                 (vf + peak_speed) * brake_time / 2.0;
    cruise_time = std::max(0.0, length - ramp_distance) / peak_speed;
  }

  double duration() const { return accel_time + cruise_time + brake_time; }

  Motion evaluate(double t) const {
    if (t < accel_time) {
      const double speed = start_speed + acceleration * t;
      return {(start_speed + speed) * t / 2.0, speed, acceleration};
    }
    t -= accel_time;
    if (t < cruise_time)
      return {(start_speed + peak_speed) * accel_time / 2.0 + peak_speed * t, peak_speed, 0.0};
    const double remaining = std::max(0.0, cruise_time + brake_time - t);
    const double speed = end_speed + acceleration * remaining;
    return {length - (end_speed + speed) * remaining / 2.0, speed, -acceleration};
  }
};

struct Section {
  int gear;
  double begin_time;
  SpeedProfile profile;
  PoseSpline spline;
};

}  // namespace

Trajectory WarmStart(const PlanResult& coarse, const TrajectoryPoint& start,
                     const TrajectoryPoint& goal, const VehicleParameters& vehicle, double hr) {
  std::vector<Section> sections;
  const auto& path = coarse.path;
  double time = 0.0;
  Pose2d previous = start.pose();
  for (std::size_t first = 1; first < path.size();) {
    const int gear = coarse.directions[first];
    if (gear != -1 && gear != 1) throw std::invalid_argument("invalid Hybrid A* gear");
    std::vector<double> distance{0.0};
    std::vector<Pose2d> poses{previous};
    std::size_t next = first;
    for (; next < path.size() && coarse.directions[next] == gear; ++next) {
      auto pose = path[next];
      const double chord = std::hypot(pose.x - previous.x, pose.y - previous.y);
      const double turn = std::remainder(pose.theta - previous.theta, 2.0 * kPi);
      pose.theta = previous.theta + turn;
      if (chord <= 1e-10) {
        if (std::abs(turn) > 1e-8) throw std::invalid_argument("Hybrid A* path rotates in place");
        continue;
      }
      // The Hybrid A* samples lie on constant-curvature arcs.
      const double arc = std::abs(turn) < 1e-8 ? chord : chord * turn / (2.0 * std::sin(turn / 2.0));
      distance.push_back(distance.back() + arc);
      poses.push_back(pose);
      previous = pose;
    }
    if (poses.size() > 1) {
      SpeedProfile profile(distance.back(), first == 1 ? gear * start.v : 0.0,
                           next == path.size() ? gear * goal.v : 0.0, vehicle);
      sections.push_back({gear, time, profile, PoseSpline(std::move(distance), std::move(poses))});
      time += profile.duration();
    }
    first = next;
  }
  if (sections.empty()) throw std::invalid_argument("Hybrid A* path has no travel distance");

  // Round up to a uniform grid. Time-dilate the analytic profile by at most one
  // sample interval to keep both endpoints on that grid.
  const auto n = std::max<std::size_t>(2, static_cast<std::size_t>(std::ceil(time / hr)));
  const double ratio = time / (n * hr);
  Trajectory warm(n + 1);
  std::size_t section = 0;
  for (std::size_t k = 0; k <= n; ++k) {
    const double t = time * k / n;
    while (section + 1 < sections.size() && t >= sections[section + 1].begin_time) ++section;
    const auto& s = sections[section];
    const auto motion = s.profile.evaluate(t - s.begin_time);
    const auto pose = s.spline.evaluate(motion.distance);
    warm[k] = {pose.x, pose.y, pose.theta, s.gear * motion.speed * ratio, 0.0,
               s.gear * motion.acceleration * ratio * ratio, 0.0, k * hr};
  }
  warm.front().v = start.v;
  warm.front().phi = start.phi;
  warm.back() = {goal.x, goal.y, warm.back().theta + std::remainder(goal.theta - warm.back().theta,
                 2.0 * kPi), goal.v, goal.phi, 0.0, 0.0, n * hr};
  return warm;
}

}  // namespace planning_control::tpckc::detail
