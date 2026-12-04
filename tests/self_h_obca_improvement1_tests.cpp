#include "planning_control/self_h_obca/parking_planner.hpp"
#include "planning_control/self_h_obca/replay.hpp"

#include "../planning/self_h_obca/src/geometry.hpp"

#include <iostream>

namespace {
using namespace planning_control;
namespace hobca = self_h_obca;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

hobca::ConvexObstacle Box(double xmin, double xmax, double ymin, double ymax) {
  return hobca::ConvexObstacle::FromPolygon({{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}});
}

void CheckSweepBetweenKnots() {
  const VehicleParameters vehicle;
  const auto rod = Box(-0.005, 0.005, -1.35, 1.35);
  const hobca::Scene scene({-10, 10, -10, 10}, {rod});
  const hobca::detail::ObstacleIndex index(scene);
  const TrajectoryPoint start{-6, 0, 0, 2};
  TrajectoryPoint goal{3, 0, 0, 2};
  goal.t = 4.5;
  const auto distance = [&](Pose2d pose) {
    return index.clearance(hobca::detail::VehicleRectangle(pose, vehicle));
  };
  Require(distance(start.pose()) > 0.0 && distance(goal.pose()) > 0.0,
          "The edge-crossing fixture needs clear interval endpoints");
  Require(distance({-1.5, 0, 0}) == 0.0, "The car and rod edges should cross");
  const auto replay = hobca::VerifyReplay(scene, {start, goal}, start, goal, vehicle, 1.0,
                                          hobca::SteeringReplay::HeldCommand);
  Require(!replay.success && replay.sweep == hobca::SweepStatus::Collision,
          "The continuous check missed an edge crossing between clear knots");
}

void CheckClearanceAgainstDualCertificates() {
  const VehicleParameters vehicle;
  const auto finite = hobca::ConvexObstacle::FromPolygon({{1, 0}, {4, 1}, {2, 3}, {0, 2}});
  const hobca::ConvexObstacle wedge({{{1, 0}, 3.0}, {{0, 1}, -1.0}});
  const hobca::Scene scene({-12, 12, -12, 12}, {finite, wedge});
  const hobca::detail::ObstacleIndex index(scene);
  for (int k = 0; k < 24; ++k) {
    const double angle = (2.0 * kPi * k) / 24;
    const Pose2d pose{7.0 * std::cos(angle), 5.0 * std::sin(angle), 2.0 * angle};
    const auto body = hobca::detail::VehicleRectangle(pose, vehicle);
    double minimum = kInfinity;
    for (const auto& obstacle : scene.obstacles()) {
      const double expected = std::max(0.0,
          hobca::SignedDistance(pose, vehicle, obstacle).signed_distance);
      Require(std::abs(hobca::detail::Clearance(body, obstacle) - expected) < 1e-8,
              "Independent shape distance disagrees with the analytic dual");
      minimum = std::min(minimum, expected);
    }
    Require(std::abs(index.clearance(body) - minimum) < 1e-8,
            "The obstacle index must retain the nearest polygon or half-space");
  }
}

void CheckModesAndDeadline() {
  const auto wall = hobca::ConvexObstacle({{{0, 1}, -3.0}});
  const auto remote = Box(-10, -9, 13, 14);
  const hobca::Scene scene({-12, 14, -12, 12}, {wall, remote});
  const VehicleParameters vehicle;
  const TrajectoryPoint start{}, goal{4, 0, 0};
  const auto guide = hobca::HybridAStar(vehicle).plan(scene, start.pose(), goal.pose());
  Require(guide.success, "The straight guide must reach the goal");
  for (const auto mode : {hobca::ObstacleConstraintMode::Full, hobca::ObstacleConstraintMode::FixedDistance,
                           hobca::ObstacleConstraintMode::Cumulative}) {
    hobca::TrajectoryOptimizerConfig config;
    config.obstacle_mode = mode;
    config.mesh_mode = hobca::MeshMode::Paper;
    const auto optimized = hobca::TrajectoryOptimizer(vehicle, config).optimize(scene, guide, start, goal);
    Require(optimized.success && optimized.collision_free_at_knots && optimized.obstacle_rounds.size() == 1,
            "Every obstacle mode should solve the straight fixture in one round");
    const auto& round = optimized.obstacle_rounds.front();
    const auto intervals = optimized.trajectory.size() - 1;
    const auto active = mode == hobca::ObstacleConstraintMode::Full ? 2 * intervals : intervals;
    Require(round.active_pairs == active && optimized.full_obstacle_pairs == 2 * intervals,
            "The half-space must stay active and the remote polygon must be omitted in sparse modes");
    const auto replay = hobca::VerifyReplay(scene, optimized.trajectory, start, goal, vehicle, 1.0,
                                            hobca::SteeringReplay::HeldCommand);
    Require(replay.success, "The straight trajectory must pass strict continuous replay");
  }
  const auto expired = hobca::TrajectoryOptimizer(vehicle).optimize(
      scene, guide, start, goal, PlanningClock::now());
  Require(!expired.success && expired.trajectory.empty() && expired.obstacle_rounds.empty(),
          "An expired deadline must not start another NLP");
}

void CheckDefaultCompetitionVehicle() {
  // This wall clears the TPCAP body (1.942 m wide) and overlaps the paper body.
  const auto wall = hobca::ConvexObstacle({{{0, -1}, -0.985}});
  const hobca::Scene scene({-12, 14, -12, 12}, {wall});
  const TrajectoryPoint start{}, goal{4, 0, 0};
  const auto guide = hobca::HybridAStar{}.plan(scene, start.pose(), goal.pose());
  Require(guide.success, "The default search must use the TPCAP vehicle geometry");
  const auto optimized = hobca::TrajectoryOptimizer{}.optimize(scene, guide, start, goal);
  Require(optimized.success, "The default optimizer must use the TPCAP vehicle geometry");
  const auto result = hobca::ParkingPlanner{}.plan(scene, start, goal);
  Require(result.coarse.success && result.optimized.success,
          "The default planner must use the TPCAP vehicle geometry throughout");
}

void CheckSoftPenetrationKeepsEveryPair() {
  const VehicleParameters vehicle;
  const hobca::Scene scene({-12, 14, -12, 12},
      {hobca::ConvexObstacle({{{0, 1}, -0.5}}), Box(-10, -9, 13, 14)});
  const TrajectoryPoint parked{};
  PlanResult guide;
  guide.success = true;
  guide.path.push_back(parked.pose());
  guide.directions.push_back(1);
  const auto config = hobca::TrajectoryOptimizerConfig::Tcst2021(
      hobca::ParkingManeuver::Reverse, hobca::CollisionFormulation::MinimumPenetration);
  const auto result = hobca::TrajectoryOptimizer(vehicle, config).optimize(scene, guide, parked, parked);
  Require(result.success && !result.collision_free_at_knots && result.obstacle_rounds.size() == 1 &&
              result.obstacle_rounds.front().active_pairs == result.full_obstacle_pairs,
          "The soft cost requires every obstacle pair even with cumulative mode selected");
  const double expected = (vehicle.width / 2.0 - 0.5 + 10.0 * config.tolerance) *
                          (result.trajectory.size() - 1);
  Require(std::abs(result.total_penetration_slack - expected) < 1e-5,
          "The original soft penetration objective must retain its slack");
}

}  // namespace

int main() try {
  CheckSweepBetweenKnots();
  CheckClearanceAgainstDualCertificates();
  CheckModesAndDeadline();
  CheckDefaultCompetitionVehicle();
  CheckSoftPenetrationKeepsEveryPair();
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
