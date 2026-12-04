// Reuse the existing TPCAP reader and trajectory writer.
#define main RepositoryParkingBenchmark
#include "../../examples/parking_benchmark.cpp"
#undef main

#include "planning_control/h_obca/parking_planner.hpp"
#include "planning_control/liom/parking_planner.hpp"
#include "planning_control/tdr_obca/parking_planner.hpp"

namespace {
using namespace planning_control;
namespace h = h_obca;
namespace tdr = tdr_obca;

template <class Obstacle>
std::vector<Obstacle> Convert(const tpckc::Scene& scene) {
  std::vector<Obstacle> result;
  for (const auto& obstacle : scene.obstacles()) {
    std::vector<Eigen::Vector2d> vertices;
    for (const auto& p : obstacle.vertices) vertices.emplace_back(p.x, p.y);
    result.push_back(Obstacle::FromPolygon(std::move(vertices)));
  }
  return result;
}

OccupancyGrid RasterizeCenters(const tpckc::Scene& scene) {
  constexpr double cell = 0.20;
  const auto& b = scene.searchBounds();
  OccupancyGrid map(std::ceil((b.xmax - b.xmin) / cell), std::ceil((b.ymax - b.ymin) / cell),
                    cell, b.xmin, b.ymin);
  for (const auto& obstacle : scene.obstacles()) {
    int x0, y0, x1, y1;
    map.worldToGrid(obstacle.bounds.xmin, obstacle.bounds.ymin, &x0, &y0);
    map.worldToGrid(obstacle.bounds.xmax, obstacle.bounds.ymax, &x1, &y1);
    for (int y = std::max(0, y0); y <= std::min(y1, static_cast<int>(map.height()) - 1); ++y)
      for (int x = std::max(0, x0); x <= std::min(x1, static_cast<int>(map.width()) - 1); ++x) {
        const auto center = map.gridCenter(x, y);
        if (obstacle.contains({center.x, center.y})) map.setOccupied(x, y);
      }
  }
  return map;
}

struct Metrics {
  PlanResult coarse;
  Trajectory trajectory;
  bool native = false;
  std::string message;
  std::optional<double> search_ms, optimize_ms;
};

template <class Search, class Optimize, class Native>
Metrics Run(Search search, Optimize optimize, Native native, PlanningClock::time_point deadline) {
  Metrics metrics;
  {
    const StageTimer timer{metrics.search_ms};
    metrics.coarse = search();
  }
  if (metrics.coarse.success && PlanningClock::now() < deadline) {
    const StageTimer timer{metrics.optimize_ms};
    auto result = optimize(metrics.coarse);
    metrics.native = native(result);
    metrics.message = std::move(result.message);
    metrics.trajectory = std::move(result.trajectory);
  } else {
    metrics.message = metrics.coarse.message;
  }
  return metrics;
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 4) throw std::invalid_argument("benchmark METHOD CASE.csv TRACE.csv");
  const std::string method = argv[1];
  const auto began = PlanningClock::now();
  const auto deadline = began + kPlanningBudget;
  const auto c = ReadCase(argv[2]);
  const TrajectoryPoint start{0, 0, c.start.theta};
  const TrajectoryPoint goal{c.goal.x - c.start.x, c.goal.y - c.start.y, c.goal.theta};
  const AxisAlignedBox bounds{std::min(0.0, goal.x) - 12.0, std::max(0.0, goal.x) + 12.0,
                              std::min(0.0, goal.y) - 12.0, std::max(0.0, goal.y) + 12.0};
  std::vector<tpckc::Polygon> polygons;
  for (const auto& obstacle : c.obstacles) {
    auto& polygon = polygons.emplace_back();
    for (const auto& p : obstacle.vertices)
      polygon.push_back({p.x - c.start.x, p.y - c.start.y});
  }
  const auto vehicle = WithTpcapCompetitionLimits();
  const tpckc::Scene map(bounds, polygons);
  const auto accepted = [](const auto& result) { return result.success; };
  Metrics result;
  if (method == "h_obca") {
    const h::Scene scene(bounds, Convert<h::ConvexObstacle>(map));
    const h::HybridAStar search(vehicle);
    const h::TrajectoryOptimizer optimizer(vehicle);
    result = Run([&] { return search.plan(scene, start.pose(), goal.pose(), deadline); },
                 [&](const auto& guide) { return optimizer.optimize(scene, guide, start, goal, deadline); },
                 accepted, deadline);
  } else if (method == "tdr_obca") {
    const tdr::Scene scene(bounds, Convert<tdr::ConvexObstacle>(map));
    const tdr::HybridAStar search(vehicle);
    const tdr::TrajectoryOptimizer optimizer(vehicle);
    result = Run([&] { return search.plan(scene, start.pose(), goal.pose(), deadline); },
                 [&](const auto& guide) { return optimizer.optimize(scene, guide, start, goal, deadline); },
                 accepted, deadline);
  } else if (method == "tpckc") {
    const tpckc::HybridAStar search(vehicle);
    const tpckc::TrajectoryOptimizer optimizer(vehicle);
    result = Run([&] { return search.plan(map, start.pose(), goal.pose(), deadline); },
                 [&](const auto& guide) { return optimizer.optimize(map, guide, start, goal, deadline); },
                 accepted, deadline);
  } else if (method == "liom") {
    const auto grid = RasterizeCenters(map);
    const liom::HybridAStar search(grid, vehicle);
    const liom::TrajectoryOptimizer optimizer(grid, vehicle);
    result = Run([&] { return search.plan(start.pose(), goal.pose(), deadline); },
                 [&](const auto& guide) { return optimizer.optimize(guide, start, goal, deadline); },
                 [](const auto& solved) { return solved.converged; }, deadline);
  } else {
    throw std::invalid_argument("unknown planning method");
  }
  const auto ended = PlanningClock::now();
  const bool timed_out = ended > deadline || result.message.find("deadline reached") != std::string::npos;
  WriteTrajectoryCsv(argv[3], result.coarse, result.trajectory, {},
                     std::numeric_limits<double>::max_digits10);
  std::cout << std::setprecision(12) << "@result," << result.coarse.success << ','
            << result.native << ',' << result.coarse.expanded_nodes << ','
            << result.trajectory.size() << ',' << timed_out << ',';
  if (result.search_ms) std::cout << *result.search_ms;
  std::cout << ',';
  if (result.optimize_ms) std::cout << *result.optimize_ms;
  std::cout << ',' << std::chrono::duration<double, std::milli>(ended - began).count()
            << ',' << std::quoted(result.message, '"', '"') << '\n';
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
