#include "obca_internal.hpp"
#include "temporal_profile.hpp"

#include "../../src/geometry.hpp"
#include "../../src/held_bicycle.hpp"

namespace planning_control::self_h_obca::detail {
namespace {

struct GearPath {
  int gear;
  std::vector<Pose2d> poses;
  std::vector<double> distance;
};

std::vector<GearPath> Partition(const PlanResult& guide, const TrajectoryPoint& start,
                               const TrajectoryPoint& goal, PlanningClock::time_point deadline) {
  std::vector<GearPath> segments;
  Pose2d previous{start.x, start.y, std::remainder(start.theta, 2 * kPi)};
  if (!guide.directions.empty() && guide.directions.size() != guide.path.size()) return {};
  for (std::size_t k = 1; k < guide.path.size(); ++k) {
    if (PlanningClock::now() >= deadline) return {};
    auto pose = k + 1 == guide.path.size() ? goal.pose() : guide.path[k];
    const double turn = std::remainder(std::remainder(pose.theta, 2 * kPi) - previous.theta, 2 * kPi);
    pose.theta = previous.theta + turn;
    const double dx = pose.x - previous.x, dy = pose.y - previous.y;
    const double chord = std::hypot(dx, dy);
    if (chord <= 1e-10) {
      if (std::abs(turn) > 1e-8) return {};
      continue;
    }
    const double heading = previous.theta + turn / 2;
    const int inferred = dx * std::cos(heading) + dy * std::sin(heading) < 0 ? -1 : 1;
    // Hybrid A* labels the edge ending at pose k. Ignore labels on duplicate poses.
    const int gear = guide.directions.empty() ? inferred : guide.directions[k];
    if (gear != inferred) return {};
    if (segments.empty() || segments.back().gear != gear)
      segments.push_back({gear, {previous}, {0}});
    auto& segment = segments.back();
    const double arc = std::abs(turn) < 1e-8 ? chord : chord * (turn / 2) / std::sin(turn / 2);
    segment.distance.push_back(segment.distance.back() + arc);
    segment.poses.push_back(pose);
    previous = pose;
  }
  return segments;
}

Pose2d ReferencePose(const GearPath& path, double s, const VehicleParameters& vehicle,
                     const ObstacleIndex& index) {
  if (s <= 0) return path.poses.front();
  if (s >= path.distance.back()) return path.poses.back();
  const auto k = static_cast<std::size_t>(std::upper_bound(path.distance.begin(),
                       path.distance.end(), s) - path.distance.begin() - 1);
  const auto& a = path.poses[k];
  const auto& b = path.poses[k+1];
  const double arc = path.distance[k+1] - path.distance[k];
  const double distance = s - path.distance[k];
  const double curvature = (b.theta - a.theta) / (path.gear * arc);
  const auto endpoint = AdvanceHeldBicycle(a, path.gear * arc, curvature);
  const auto clear = [&](const Pose2d& p) {
    return index.clearance(VehicleRectangle(p, vehicle)) > 0.0;
  };
  // Reconstruct the original constant-curvature motion when the samples
  // agree with it. For a caller-supplied chord, check the interpolated body.
  if (std::hypot(endpoint.x - b.x, endpoint.y - b.y) <= 1e-6) {
    const auto pose = AdvanceHeldBicycle(a, path.gear * distance, curvature);
    if (clear(pose)) return pose;
  } else {
    const double f = distance / arc;
    const Pose2d pose{a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
                      a.theta + f * (b.theta - a.theta)};
    if (clear(pose)) return pose;
  }
  // A sampled guide can graze an obstacle between samples. Use a checked
  // original sample for this initial knot. The hard solve handles the gap.
  const auto& near = distance < arc / 2 ? a : b;
  const auto& far = distance < arc / 2 ? b : a;
  if (clear(near)) return near;
  return far;
}

double MinimumTime(double distance, double vmax, double amax, double v0, double vf) {
  const double peak = std::min(vmax, std::sqrt(amax * distance + (v0*v0 + vf*vf) / 2));
  const double cruise = std::max(0.0, distance - (2*peak*peak - v0*v0 - vf*vf) / (2*amax));
  return (2*peak - v0 - vf) / amax + cruise / peak;
}

}  // namespace

TemporalSeed BuildTemporalSeed(const Scene& scene, const PlanResult& guide,
                               const TrajectoryPoint& start, const TrajectoryPoint& goal,
                               const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                               PlanningClock::time_point deadline, bool retime) {
  const auto segments = Partition(guide, start, goal, deadline);
  const ObstacleIndex index(scene);
  TemporalSeed seed;
  double time = 0;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto& path = segments[i];
    const double v0 = i == 0 ? path.gear * start.v : 0;
    const double vf = i + 1 == segments.size() ? path.gear * goal.v : 0;
    const double vmax = path.gear > 0 ? vehicle.max_velocity : config.reverse_speed_limit;
    const double amax = vehicle.max_acceleration;
    const double distance = path.distance.back();
    if (v0 < 0 || vf < 0 || distance < std::abs(vf*vf - v0*v0) / (2*amax) - 1e-8)
      return {};

    // Sample in time while keeping comparable spatial resolution to the
    // underlying guide. At least two intervals can realize a short rest-to-rest segment.
    const bool trapezoidal = config.warm_start_mode == WarmStartMode::GearTrapezoidal;
    const double suggested = MinimumTime(distance, vmax, amax, v0, vf) * (trapezoidal ? 1.10 : 1.25);
    const double resolution = config.nominal_step / config.uniform_subdivisions;
    const double spatial_stride = std::max(0.10, 0.16 * config.downsample_stride);
    // On a single uninterrupted run, preserve the original guide's spatial
    // resolution at the nominal step. Compact timing is most useful when it
    // avoids wasting knots on short gear changes.
    const bool nominal_grid = retime || segments.size() == 1;
    const double spatial_count = nominal_grid
        ? static_cast<double>(path.poses.size()-1) / config.downsample_stride
        : distance / spatial_stride;
    const double count = std::max({2.0, std::ceil(suggested / resolution), std::ceil(spatial_count)});
    if (!std::isfinite(count) || count >= std::numeric_limits<int>::max() / 12) return {};
    const auto intervals = static_cast<std::size_t>(count);
    double duration = std::max({suggested, intervals * config.minimum_step,
                               intervals * resolution * (nominal_grid ? 1.0 : 0.65)});
    if (retime && segments.size() == 1) duration *= 1.15;
    std::vector<ProgressKnot> profile;
    for (int attempt = 0; attempt < 4 && PlanningClock::now() < deadline; ++attempt) {
      const double h = duration / intervals;
      auto reference = TrapezoidalProfile(intervals, h, distance, vmax, amax, v0, vf);
      if (!reference.empty()) {
        profile = trapezoidal ? std::move(reference)
                              : SolveProgressQp(reference, h, vmax, amax, deadline);
        if (!profile.empty()) break;
      }
      duration *= 1.15;
    }
    if (profile.empty()) return {};
    seed.durations.push_back(duration);
    const double h = duration / intervals;
    auto pose = path.poses.front();
    for (std::size_t k = 0; k < intervals; ++k) {
      if (PlanningClock::now() >= deadline) return {};
      const auto next = ReferencePose(path, profile[k+1].s, vehicle, index);
      const double ds = profile[k+1].s - profile[k].s;
      TrajectoryPoint p{pose.x, pose.y, pose.theta, path.gear * profile[k].speed};
      if (ds > 1e-10)
        p.phi = std::clamp(std::atan(vehicle.wheelbase * (next.theta - pose.theta) / (path.gear * ds)),
                           -vehicle.max_steering, vehicle.max_steering);
      p.a = path.gear * (profile[k+1].speed - profile[k].speed) / h;
      p.t = time + h * k;
      seed.knots.push_back(p);
      seed.gears.push_back(path.gear);
      pose = next;
    }
    time += duration;
  }
  if (!segments.empty()) {
    seed.knots.push_back({goal.x, goal.y, segments.back().poses.back().theta, goal.v});
    seed.knots.back().t = time;
  }
  return seed;
}

}  // namespace planning_control::self_h_obca::detail
