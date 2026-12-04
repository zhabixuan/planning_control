#include "planning_control/self_h_obca/trajectory_optimizer.hpp"

#include "../planning/self_h_obca/trajectory_smooth/src/obca_internal.hpp"
#include "../planning/self_h_obca/trajectory_smooth/src/temporal_profile.hpp"

#include <iostream>

namespace {

using namespace planning_control;
namespace h = self_h_obca;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void CheckProgressQp() {
  const auto reference = h::detail::TrapezoidalProfile(10, 0.4, 2.0, 2.5, 1.0, 0.1, 0);
  Require(reference.size() == 11, "Expected a feasible trapezoidal profile");
  const auto profile = h::detail::SolveProgressQp(reference, 0.4, 2.5, 1.0,
      PlanningClock::now() + std::chrono::seconds(3));
  Require(profile.size() == reference.size(), "Expected a feasible fixed-time jerk QP");
  Require(profile.front().speed == 0.1 && profile.back().speed == 0 && profile.back().s == 2.0,
          "The QP must preserve distance and the specified boundary speeds");
  for (std::size_t k = 0; k + 1 < profile.size(); ++k) {
    const auto& p = profile[k];
    const auto& q = profile[k+1];
    constexpr double step = 0.4;
    Require(std::abs(q.speed - p.speed - step * (p.acceleration + q.acceleration) / 2) < 1e-7 &&
            std::abs(q.s - p.s - step * p.speed -
                     step * step * (2*p.acceleration + q.acceleration) / 6) < 1e-7,
            "The speed and distance must integrate the same constant jerk");
  }
}

void CheckShortGearSegment() {
  const auto vehicle = WithTpcapCompetitionLimits();
  const h::Scene scene({-10, 10, -10, 10}, {});
  const TrajectoryPoint start{0, 0, 0, 0.1};
  const TrajectoryPoint goal{1.5, 0, 0, 0.1};
  PlanResult guide;
  guide.success = true;
  guide.path = {{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {0.95, 0, 0}, {1.5, 0, 0}};
  guide.directions = {1, 1, -1, -1, 1};
  const h::TrajectoryOptimizerConfig config;
  const auto deadline = PlanningClock::now() + std::chrono::seconds(3);
  const auto seed = h::detail::BuildTemporalSeed(scene, guide, start, goal, vehicle, config, deadline);
  Require(seed.durations.size() == 3, "The duplicate point must not consume the short reverse run");
  std::size_t changes = 0;
  for (std::size_t k = 1; k < seed.gears.size(); ++k) {
    if (seed.gears[k-1] == seed.gears[k]) continue;
    const auto& stop = seed.knots[k];
    Require(stop.v == 0 && stop.x == (changes == 0 ? 1.0 : 0.95),
            "Each initial gear event must be at its original pose and at zero speed");
    ++changes;
  }
  Require(changes == 2 && seed.knots.front().v == start.v && seed.knots.back().v == goal.v,
          "Timed seeding must preserve both stops and both requested speeds");
  const auto solved = h::TrajectoryOptimizer(vehicle, config).optimize(scene, guide, start, goal, deadline);
  Require(solved.success && solved.replay.success && solved.switch_knots.size() == 2,
          "The adaptive hard solve must preserve both mapped stops");
  for (const auto k : solved.switch_knots)
    Require(solved.trajectory[k].v == 0, "Mapped stop velocity must be fixed at zero");
  Require(solved.trajectory.back().v == goal.v, "Terminal velocity must remain fixed");
}

}  // namespace

int main() try {
  CheckProgressQp();
  CheckShortGearSegment();
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
