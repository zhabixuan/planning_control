#include "obca_internal.hpp"

namespace planning_control::self_h_obca::detail {

Trajectory BuildWarmStart(const PlanResult& guide, const TrajectoryPoint& start,
                          const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                          const TrajectoryOptimizerConfig& config) {
  std::vector<Pose2d> path;
  path.reserve(guide.path.size());
  path.push_back({start.x, start.y, std::remainder(start.theta, 2.0 * kPi)});
  for (std::size_t i = 1; i < guide.path.size(); ++i) {
    auto p = guide.path[i];
    p.theta = path.back().theta + std::remainder(std::remainder(p.theta, 2.0 * kPi) -
                                           path.back().theta, 2.0 * kPi);
    path.push_back(p);
  }
  if (path.size() == 1) path.push_back(path.front());
  const double target_heading = std::remainder(goal.theta, 2.0 * kPi);
  path.back() = {goal.x, goal.y, path.back().theta +
                                    std::remainder(target_heading - path.back().theta, 2.0 * kPi)};

  // Seed tiny maneuvers with at least three control intervals.
  while (path.size() < 4) {
    const Pose2d a = path.front(), b = path[1];
    path.insert(path.begin() + 1, {(a.x + b.x) / 2.0, (a.y + b.y) / 2.0,
                                   (a.theta + b.theta) / 2.0});
  }
  const auto stride = std::min(config.downsample_stride, (path.size() - 1) / 3);
  const double sample_time = config.nominal_step / stride;
  std::vector<double> arc(path.size() - 1);
  for (std::size_t k = 0; k + 1 < path.size(); ++k) {
    const auto& p = path[k];
    const auto& q = path[k + 1];
    const double half_turn = (q.theta - p.theta) / 2.0;
    const double heading = p.theta + half_turn;
    const double chord = (q.x - p.x) * std::cos(heading) + (q.y - p.y) * std::sin(heading);
    arc[k] = std::abs(half_turn) < 1e-9 ? chord : chord * half_turn / std::sin(half_turn);
  }

  std::vector<double> speed(path.size());
  speed.front() = start.v;
  speed.back() = goal.v;
  for (std::size_t k = 1; k + 1 < path.size(); ++k) {
    // A switchback is a zero-speed boundary between forward and reverse runs.
    if (arc[k - 1] * arc[k] <= 0.0) continue;
    speed[k] = std::clamp((arc[k - 1] + arc[k]) / (2.0 * sample_time),
                           -config.reverse_speed_limit, vehicle.max_velocity);
  }
  const double max_change = std::min(config.warm_start_acceleration, vehicle.max_acceleration) *
                            sample_time;
  for (std::size_t k = 1; k + 1 < speed.size(); ++k)
    speed[k] = std::copysign(std::min(std::abs(speed[k]), std::abs(speed[k - 1]) + max_change),
                             speed[k]);
  for (std::size_t k = speed.size() - 2; k > 0; --k)
    speed[k] = std::copysign(std::min(std::abs(speed[k]), std::abs(speed[k + 1]) + max_change),
                             speed[k]);

  Trajectory warm;
  for (std::size_t k = 0;; k = std::min(path.size() - 1, k + stride)) {
    const auto& pose = path[k];
    warm.push_back({pose.x, pose.y, pose.theta, speed[k]});
    if (k + 1 == path.size()) break;
    const std::size_t next = std::min(path.size() - 1, k + stride);
    const double delta = std::abs(arc[k]) > 1e-9
                             ? std::atan(vehicle.wheelbase * (path[k + 1].theta - pose.theta) / arc[k])
                             : 0.0;
    auto& state = warm.back();
    state.phi = std::clamp(delta, -vehicle.max_steering, vehicle.max_steering);
    state.a = std::clamp((speed[next] - speed[k]) / config.nominal_step,
                         -vehicle.max_acceleration, vehicle.max_acceleration);
  }
  return warm;
}

}  // namespace planning_control::self_h_obca::detail
