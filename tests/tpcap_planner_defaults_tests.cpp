#include "planning_control/h_obca/parking_planner.hpp"
#include "planning_control/liom/parking_planner.hpp"
#include "planning_control/parking_planner.hpp"
#include "planning_control/self_h_obca/parking_planner.hpp"
#include "planning_control/tdr_obca/parking_planner.hpp"
#include "planning_control/tpckc/parking_planner.hpp"

#include <iostream>

namespace {
using namespace planning_control;

template <class Plan>
void CheckPlanner(const char* name, Plan plan) {
  const auto expired = plan(PlanningClock::now());
  if (expired.coarse.success || expired.optimized.success ||
      expired.coarse.expanded_nodes != 0 || expired.coarse.message.find("deadline") == std::string::npos)
    throw std::runtime_error(std::string(name) + " ignored the shared deadline");

  const auto solved = plan(PlanningClock::time_point::max());
  if (!solved.coarse.success || !solved.optimized.success || solved.optimized.trajectory.empty())
    throw std::runtime_error(std::string(name) + " rejected a valid reverse start: " + solved.optimized.message);

  const auto vehicle = WithTpcapCompetitionLimits();
  constexpr double tolerance = 1e-5;
  for (const auto& point : solved.optimized.trajectory) {
    if (std::abs(point.v) > vehicle.max_velocity + tolerance ||
        std::abs(point.a) > vehicle.max_acceleration + tolerance ||
        std::abs(point.phi) > vehicle.max_steering + tolerance ||
        std::abs(point.omega) > vehicle.max_steering_rate + tolerance)
      throw std::runtime_error(std::string(name) + " exceeded the competition motion limits");
  }
}

template <class Scene, class Planner>
void CheckPolygonPlanner(const char* name, const TrajectoryPoint& start,
                         const TrajectoryPoint& goal) {
  const Scene scene({-20, 20, -20, 20}, {});
  const Planner planner;
  CheckPlanner(name, [&](PlanningClock::time_point deadline) {
    return planner.plan(scene, start, goal, deadline);
  });
}
}  // namespace

int main() try {
  const auto vehicle = WithTpcapCompetitionLimits();
  if (vehicle.max_velocity != 2.5 || vehicle.max_acceleration != 1.0 ||
      vehicle.max_steering != 0.75 || vehicle.max_steering_rate != 0.50 ||
      kPlanningBudget != std::chrono::seconds(15))
    throw std::runtime_error("Unexpected TPCAP defaults");

  const TrajectoryPoint start{3, 0, 0, -1.5}, goal{-5, 0, 0};
  const OccupancyGrid map(200, 200, 0.2, -20, -20);
  const ParkingPlanner self(map);
  const liom::ParkingPlanner liom_planner(map);
  CheckPlanner("Self", [&](auto deadline) { return self.plan(start, goal, deadline); });
  CheckPlanner("LIOM", [&](auto deadline) { return liom_planner.plan(start, goal, deadline); });
  CheckPolygonPlanner<h_obca::Scene, h_obca::ParkingPlanner>("H-OBCA", start, goal);
  CheckPolygonPlanner<self_h_obca::Scene, self_h_obca::ParkingPlanner>("Self H-OBCA", start, goal);
  CheckPolygonPlanner<tdr_obca::Scene, tdr_obca::ParkingPlanner>("TDR-OBCA", start, goal);
  CheckPolygonPlanner<tpckc::Scene, tpckc::ParkingPlanner>("TPCKC", start, goal);
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
