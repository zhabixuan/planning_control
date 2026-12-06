#include "planning_control/self_h_obca/hybrid_a_star.hpp"

#include <iostream>

namespace {
using namespace planning_control;
namespace h = self_h_obca;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void CheckResumedConnections() {
  const h::Scene scene({-12, 12, -12, 12}, {});
  h::HybridAStarConfig config;
  config.max_expansions = 1;
  const auto deadline = PlanningClock::now() + std::chrono::seconds(2);
  auto search = h::HybridAStar(WithTpcapCompetitionLimits(), config)
                    .beginGuideSearch(scene, {0, 0, 0}, {5, 0, 0}, deadline);
  Require(!search.next(PlanningClock::now()), "An expired search slice must yield immediately");
  const auto direct = search.next(deadline);
  const auto folded = search.next(deadline);
  Require(direct && folded, "One expansion should expose more than one Reeds-Shepp connection");
  Require(search.expandedNodes() == 1 && direct->gears != folded->gears,
          "Resume must preserve the analytic cursor and provide a different gear sequence");
  for (const auto* candidate : {&*direct, &*folded}) {
    const auto& path = candidate->guide.path;
    Require(path.front().x == 0.0 && path.back().x == 5.0 && path.back().y == 0.0,
            "Every connection must preserve both task endpoints");
    Require(candidate->guide.directions.size() == path.size(),
            "A candidate needs one incoming gear per pose");
  }
}

void CheckThinBarrierBetweenSamples() {
  VehicleParameters vehicle = WithTpcapCompetitionLimits();
  vehicle.wheelbase = 0.25;
  vehicle.front_overhang = vehicle.rear_overhang = 0.04;
  vehicle.width = 0.12;
  vehicle.max_steering = 0.1;
  h::HybridAStarConfig config;
  config.xy_resolution = config.motion_resolution = 0.65;
  config.max_expansions = 1;
  const h::Scene scene({-0.1, 2, -0.05, 0.05}, {h::ConvexObstacle::FromPolygon(
      {{0.35, -1.0}, {0.36, -1.0}, {0.36, 1.0}, {0.35, 1.0}})});
  const h::HybridAStar planner(vehicle, config);
  const Pose2d start{0, 0, 0}, goal{1.3, 0, 0};
  const auto deadline = PlanningClock::now() + std::chrono::seconds(2);
  Require(planner.plan(scene, start, goal, deadline).success,
          "The thin barrier should sit strictly between legacy sample footprints");
  auto search = planner.beginGuideSearch(scene, start, goal, deadline);
  Require(!search.next(deadline), "Whole-vehicle sweep must reject a between-sample barrier");
}

void CheckReverseExecutionOrder() {
  const h::Scene scene({-12, 12, -12, 12}, {});
  const auto deadline = PlanningClock::now() + std::chrono::seconds(2);
  auto search = h::HybridAStar().beginGuideSearch(scene, {0, 0, 0}, {5, 0, 0}, deadline);
  const auto reverse = search.nextFromGoal(deadline);
  Require(reverse && reverse->reverse_entry, "The goal-side search should produce a guide");
  Require(reverse->guide.path.front().x == 0.0 && reverse->guide.path.back().x == 5.0 &&
              reverse->gears == std::vector<int>{1},
          "Reversing the stored path must reverse each incoming gear and preserve the task poses");
}

}  // namespace

int main() try {
  CheckResumedConnections();
  CheckThinBarrierBetweenSamples();
  CheckReverseExecutionOrder();
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
