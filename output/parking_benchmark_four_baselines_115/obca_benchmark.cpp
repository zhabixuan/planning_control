// Reuse the dataset parser, trajectory exporters and stage timer from the existing benchmark.
#define main ExistingParkingBenchmarkMain
#include "examples/parking_benchmark.cpp"
#undef main

#include "planning_control/h_obca/parking_planner.hpp"
#include "planning_control/tdr_obca/parking_planner.hpp"

namespace h_obca = planning_control::h_obca;
namespace tdr_obca = planning_control::tdr_obca;

namespace {

VehicleParameters WithBenchmarkGeometry(VehicleParameters vehicle) {
  const VehicleParameters benchmark;
  vehicle.wheelbase = benchmark.wheelbase;
  vehicle.front_overhang = benchmark.front_overhang;
  vehicle.rear_overhang = benchmark.rear_overhang;
  vehicle.width = benchmark.width;
  return vehicle;
}

template <class Obstacle>
std::vector<Obstacle> ConvexObstacles(const BenchmarkCase& scene) {
  std::vector<tpckc::Polygon> polygons;
  for (const auto& obstacle : scene.obstacles) {
    auto& polygon = polygons.emplace_back();
    for (const auto& vertex : obstacle.vertices) polygon.push_back({vertex.x, vertex.y});
  }
  const tpckc::Scene decomposed({scene.xmin, scene.xmax, scene.ymin, scene.ymax}, polygons);
  std::vector<Obstacle> result;
  for (const auto& piece : decomposed.obstacles()) {
    std::vector<Eigen::Vector2d> vertices;
    for (const auto& vertex : piece.vertices) vertices.emplace_back(vertex.x, vertex.y);
    result.push_back(Obstacle::FromPolygon(std::move(vertices)));
  }
  return result;
}

template <typename Scene, typename Obstacle, typename Search, typename Optimizer, typename Result>
int Run(const fs::path& input, const fs::path& output, VehicleParameters vehicle,
        int first_case, int last_case) {
  fs::create_directories(output);
  std::ofstream summary(output / "summary.csv");
  if (!summary) throw std::runtime_error("cannot open OBCA benchmark summary");
  summary << "case,success,coarse_success,collision_free_at_knots,expanded_nodes,knots,"
             "final_time,objective,max_constraint_violation,min_signed_distance,solver_status,"
             "hybrid_a_star_ms,optimization_ms,message\n";
  summary << std::setprecision(std::numeric_limits<double>::max_digits10);
  const Search search(vehicle);
  const Optimizer optimizer(vehicle);
  for (int id = first_case; id <= last_case; ++id) {
    const auto name = "Case" + std::to_string(id);
    auto c = ReadCase(input / (name + ".csv"));
    PlanResult coarse;
    Result result;
    std::optional<double> search_ms, optimization_ms;
    try {
      const Scene scene({c.xmin, c.xmax, c.ymin, c.ymax}, ConvexObstacles<Obstacle>(c));
      {
        const StageTimer timer{search_ms};
        coarse = search.plan(scene, c.start, c.goal);
      }
      if (coarse.success) {
        const StageTimer timer{optimization_ms};
        result = optimizer.optimize(scene, coarse, {c.start.x, c.start.y, c.start.theta},
                                    {c.goal.x, c.goal.y, c.goal.theta});
      } else {
        result.message = coarse.message;
      }
    } catch (const std::exception& error) {
      result.message = error.what();
    }
    WriteTrajectoryCsv(output / (name + ".csv"), coarse, result.trajectory, {},
                       std::numeric_limits<double>::max_digits10);
    const bool success = result.success && result.collision_free_at_knots;
    summary << id << ',' << success << ',' << coarse.success << ',' << result.collision_free_at_knots
            << ',' << coarse.expanded_nodes << ',' << result.trajectory.size() << ','
            << result.final_time << ',' << result.objective << ',' << result.max_constraint_violation
            << ',' << result.minimum_signed_distance << ',' << result.solver_status << ',';
    if (search_ms) summary << *search_ms;
    summary << ',';
    if (optimization_ms) summary << *optimization_ms;
    summary << ",\"";
    for (char character : result.message) {
      if (character == '"') summary << '"';
      summary << character;
    }
    summary << "\"" << std::endl;
    std::cout << name << (success ? " PASS" : " FAIL") << " | search " << search_ms.value_or(0.0)
              << " ms | optimization " << optimization_ms.value_or(0.0) << " ms | "
              << result.message << std::endl;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4 && argc != 6) return 1;
  const auto first = argc == 6 ? std::stoi(argv[4]) : 1;
  const auto last = argc == 6 ? std::stoi(argv[5]) : 115;
  if (first < 1 || last < first || last > 115) return 1;
  const std::string algorithm = argv[3];
  if (algorithm == "h_obca")
    return Run<h_obca::Scene, h_obca::ConvexObstacle, h_obca::HybridAStar,
               h_obca::TrajectoryOptimizer, h_obca::OptimizationResult>(
        argv[1], argv[2], WithBenchmarkGeometry(h_obca::PaperVehicle()), first, last);
  if (algorithm == "tdr_obca")
    return Run<tdr_obca::Scene, tdr_obca::ConvexObstacle, tdr_obca::HybridAStar,
               tdr_obca::TrajectoryOptimizer, tdr_obca::OptimizationResult>(
        argv[1], argv[2], WithBenchmarkGeometry(tdr_obca::PaperVehicle()), first, last);
  return 1;
}
