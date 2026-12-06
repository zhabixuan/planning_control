#include "planning_control/h_obca/parking_planner.hpp"
#include "planning_control/self_h_obca/parking_planner.hpp"
#include "planning_control/self_h_obca/replay.hpp"
#include "planning_control/tdr_obca/trajectory_optimizer.hpp"
#include "planning_control/tpckc/parking_planner.hpp"

#include "../planning/self_h_obca/src/geometry.hpp"
#include "../planning/self_h_obca/src/held_bicycle.hpp"
#include "../planning/self_h_obca/trajectory_smooth/src/obca_internal.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {
namespace h = planning_control::self_h_obca;
namespace a0 = planning_control::h_obca;
namespace tp = planning_control::tpckc;
namespace tdr = planning_control::tdr_obca;
using namespace planning_control;

struct Task {
  TrajectoryPoint start, goal;
  AxisAlignedBox bounds;
  std::vector<tp::Polygon> polygons;
  std::optional<Pose2d> thin_probe;
};

Task ReadTask(const std::string& file) {
  std::ifstream input(file);
  std::string line;
  if (!std::getline(input, line)) throw std::runtime_error("Cannot read " + file);
  std::replace(line.begin(), line.end(), ',', ' ');
  std::istringstream stream(line);
  Task task;
  auto& p = task.start;
  auto& q = task.goal;
  std::size_t count;
  if (!(stream >> p.x >> p.y >> p.theta >> q.x >> q.y >> q.theta >> count))
    throw std::runtime_error("Invalid case header");
  std::vector<std::size_t> sizes(count);
  for (auto& size : sizes)
    if (!(stream >> size) || size < 3) throw std::runtime_error("Invalid polygon size");
  const auto origin = p.pose();
  q.x -= origin.x;
  q.y -= origin.y;
  p.x = p.y = 0.0;
  constexpr double padding = 12.0;
  task.bounds = {std::min(0.0, q.x) - padding, std::max(0.0, q.x) + padding,
                 std::min(0.0, q.y) - padding, std::max(0.0, q.y) + padding};
  task.polygons.resize(count);
  for (std::size_t i = 0; i < sizes.size(); ++i) {
    auto& polygon = task.polygons[i];
    polygon.resize(sizes[i]);
    for (auto& v : polygon) {
      if (!(stream >> v.x >> v.y)) throw std::runtime_error("Invalid polygon vertex");
      v.x -= origin.x;
      v.y -= origin.y;
    }
  }
  return task;
}

tp::Polygon Box(double xmin, double xmax, double ymin, double ymax) {
  return {{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}};
}

Task ThinTask(int variant) {
  if (variant < 1 || variant > 4) throw std::invalid_argument("Invalid thin-wall variant");
  // Rigidly rotate a shallow oblique approach to exercise a thin rod or wall.
  const double angle = (variant - 1) * 0.21;
  const double length = variant % 2 == 0 ? 2.0 : 1.35;
  const double width = variant % 2 == 0 ? 0.04 : 0.005;
  auto polygon = Box(-width, width, -length, length);
  for (auto& p : polygon) p = tp::Rotate(p, std::cos(angle), std::sin(angle));

  const auto start = tp::Rotate({-9.0, length + 1.40}, std::cos(angle), std::sin(angle));
  const auto goal = tp::Rotate({6.0, length + 1.40}, std::cos(angle), std::sin(angle));
  Task task{{start.x, start.y, angle}, {goal.x, goal.y, angle}, {-21, 21, -21, 21},
            {std::move(polygon)}, Pose2d{-1.5 * std::cos(angle), -1.5 * std::sin(angle), angle}};
  return task;
}

Task OpenTask(int variant) {
  if (variant < 1 || variant > 3) throw std::invalid_argument("Invalid open-space variant");
  const double direction = variant == 2 ? -1.0 : 1.0;
  return {{0, 0, 0}, {direction * (4.0 + variant), 0, 0}, {-12, 20, -12, 12}, {}, std::nullopt};
}

void AddRemoteObstacles(Task& task, int count, int layout) {
  for (int i = 0; i < count; ++i) {
    const double stagger = layout >= 2 ? 0.15 + 0.2 * (layout - 2) + 0.1 * (i % 2) : 0.5;
    const double fraction = (i / 2 + stagger) / ((count + 1) / 2);
    const double x = task.bounds.xmin + fraction * (task.bounds.xmax - task.bounds.xmin);
    const double y = (i % 2 == 0 ? task.bounds.ymax + 8.0 : task.bounds.ymin - 8.0) +
                     (i % 2 == 0 ? 1.0 : -1.0) * ((i + layout) % 3);
    task.polygons.push_back(Box(x - 0.25, x + 0.25, y - 0.4, y + 0.4));
  }
}

template <class Obstacle>
std::vector<Obstacle> Convert(const tp::Scene& scene) {
  std::vector<Obstacle> obstacles;
  for (const auto& piece : scene.obstacles()) {
    std::vector<Eigen::Vector2d> vertices;
    for (const auto& p : piece.vertices) vertices.emplace_back(p.x, p.y);
    obstacles.push_back(Obstacle::FromPolygon(std::move(vertices)));
  }
  return obstacles;
}

template <class ObcaResult>
void CopyObcaResult(h::OptimizationResult& result, ObcaResult solved) {
  result.success = solved.success;
  result.collision_free_at_knots = solved.collision_free_at_knots;
  result.trajectory = std::move(solved.trajectory);
  result.max_constraint_violation = solved.max_constraint_violation;
  result.minimum_signed_distance = solved.minimum_signed_distance;
  result.final_time = solved.final_time;
  result.solver_status = solved.solver_status;
}

h::OptimizationResult SolveOnTestMesh(const h::Scene& scene, const PlanResult& guide, const Task& task,
                                     const VehicleParameters& vehicle,
                                     const h::TrajectoryOptimizerConfig& config,
                                     bool fine, PlanningClock::time_point deadline) {
  const auto began = PlanningClock::now();
  const auto solve = [&](bool retime, PlanningClock::time_point cutoff) {
    auto seed = h::detail::BuildTemporalSeed(scene, guide, task.start, task.goal, vehicle, config,
                                            cutoff, retime);
    if (seed.knots.empty()) return h::OptimizationResult{};
    if (fine) {
      // Split each original time interval in two without changing the gear
      // schedule, reference endpoints, or nominal segment durations.
      h::detail::TemporalSeed split;
      for (std::size_t k = 0; k + 1 < seed.knots.size(); ++k) {
        const auto& p = seed.knots[k];
        const double dt = (seed.knots[k + 1].t - p.t) / 2;
        auto mid = p;
        const auto pose = h::detail::AdvanceHeldBicycle(p.pose(), dt * (p.v + 0.5 * dt * p.a),
                                                       std::tan(p.phi) / vehicle.wheelbase);
        mid.x = pose.x;
        mid.y = pose.y;
        mid.theta = pose.theta;
        mid.v += dt * p.a;
        mid.t += dt;
        split.knots.insert(split.knots.end(), {p, mid});
        split.gears.insert(split.gears.end(), {seed.gears[k], seed.gears[k]});
      }
      split.knots.push_back(seed.knots.back());
      seed = std::move(split);
    } else if (seed.knots.size() > 2) {
      const auto& probe = *task.thin_probe;
      // Inject the edge-only conflict after time parameterization so the
      // geometry test doesn't create an artificial gear change in the guide.
      auto closest = std::min_element(seed.knots.begin() + 1, seed.knots.end() - 1,
          [&](const auto& a, const auto& b) {
            return std::hypot(a.x - probe.x, a.y - probe.y) < std::hypot(b.x - probe.x, b.y - probe.y);
          });
      closest->x = probe.x;
      closest->y = probe.y;
      closest->theta = probe.theta;
    }
    return h::detail::SolveOnMesh(scene, std::move(seed.knots), task.start, task.goal, vehicle,
                                  config, cutoff, std::move(seed.gears));
  };
  auto result = solve(false, began + (deadline - began) * 2 / 3);
  if (!result.success && PlanningClock::now() < deadline) {
    auto recovered = solve(true, deadline);
    recovered.obstacle_rounds.insert(recovered.obstacle_rounds.begin(), result.obstacle_rounds.begin(),
                                     result.obstacle_rounds.end());
    return recovered;
  }
  return result;
}

std::size_t VertexIntrusions(const tp::Scene& scene, const Pose2d& pose,
                             const VehicleParameters& vehicle) {
  // Same two vertex tests as the local TPCKC detector.
  std::size_t count = 0;
  const tp::Point origin{pose.x, pose.y};
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const auto sides = tp::VehicleHalfSpaces(vehicle);
  for (const auto& obstacle : scene.obstacles()) {
    for (const auto& p : tp::VehicleVertices(vehicle))
      count += obstacle.contains(origin + tp::Rotate(p, c, s));
    for (const auto& p : obstacle.vertices) {
      const auto local = tp::Rotate(p - origin, c, -s);
      count += std::all_of(sides.begin(), sides.end(),
                           [&](const auto& side) { return side.residual(local) <= 0.0; });
    }
  }
  return count;
}

void WriteTrajectory(const std::string& file, const PlanResult& coarse, const Trajectory& trajectory,
                     const std::vector<std::size_t>* switches) {
  std::ofstream out(file);
  if (!out) throw std::runtime_error("Cannot write " + file);
  out << "kind,index,x,y,theta,v,phi,a,omega,t,direction";
  if (switches) out << ",gear_switch";
  out << '\n';
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (std::size_t k = 0; k < coarse.path.size(); ++k) {
    const auto& p = coarse.path[k];
    out << "guide," << k << ',' << p.x << ',' << p.y << ',' << p.theta << ",,,,,,"
        << coarse.directions[k];
    if (switches) out << ',';
    out << '\n';
  }
  for (std::size_t k = 0; k < trajectory.size(); ++k) {
    const auto& p = trajectory[k];
    out << "optimized," << k << ',' << p.x << ',' << p.y << ',' << p.theta << ','
        << p.v << ',' << p.phi << ',' << p.a << ',' << p.omega << ',' << p.t << ','
        << (p.v > 0.02 ? 1 : (p.v < -0.02 ? -1 : 0));
    if (switches) out << ',' << std::binary_search(switches->begin(), switches->end(), k);
    out << '\n';
  }
}

double Seconds(PlanningClock::time_point from, PlanningClock::time_point to) {
  return std::chrono::duration<double>(to - from).count();
}

const char* SweepName(h::SweepStatus status) {
  switch (status) {
    case h::SweepStatus::Clear: return "clear";
    case h::SweepStatus::Collision: return "collision";
    case h::SweepStatus::Uncertified: return "uncertified";
    case h::SweepStatus::NotChecked: return "not_checked";
  }
  return "not_checked";
}

const char* FailureName(h::OptimizationFailure failure) {
  switch (failure) {
    case h::OptimizationFailure::None: return "none";
    case h::OptimizationFailure::Input: return "input";
    case h::OptimizationFailure::TimeSeed: return "time_seed";
    case h::OptimizationFailure::Solve: return "solve";
    case h::OptimizationFailure::Replay: return "sweep";
  }
  return "unknown";
}

}  // namespace

int main(int argc, char** argv) try {
  if (argc < 8 || argc > 11) {
    std::cerr << "Usage: self_h_obca_benchmark MODE CASE.csv|openN|thinN SECONDS REMOTE LAYOUT RUN "
                 "GROUP [--cdc2018-limits|--tpcap-competition-limits] "
                 "[--clearance=METRES] [TRAJECTORY.csv]\n";
    return 2;
  }
  const std::string mode = argv[1], name = argv[2];
  const double budget = std::stod(argv[3]);
  if (!(budget > 0.0 && budget <= std::chrono::duration<double>(kPlanningBudget).count()))
    throw std::invalid_argument("Invalid deadline");
  const int remote = std::stoi(argv[4]), layout = std::stoi(argv[5]), run = std::stoi(argv[6]);
  if (remote < 0) throw std::invalid_argument("Invalid remote obstacle count");
  VehicleParameters vehicle;
  bool vehicle_limits_selected = false;
  double clearance = 0.0;
  double reverse_speed_limit =
      h::TrajectoryOptimizerConfig::Cdc2018(h::ParkingManeuver::Reverse).reverse_speed_limit;
  int next_argument = 8;
  while (next_argument < argc && std::string(argv[next_argument]).rfind("--", 0) == 0) {
    const std::string option = argv[next_argument];
    if (option == "--cdc2018-limits" || option == "--tpcap-competition-limits") {
      if (vehicle_limits_selected) throw std::invalid_argument("Select only one vehicle limit profile");
      vehicle_limits_selected = true;
      if (option == "--tpcap-competition-limits") {
        vehicle = WithTpcapCompetitionLimits();
        reverse_speed_limit = vehicle.max_velocity;
      } else {
        const auto limits = h::PaperVehicle();
        vehicle.max_velocity = limits.max_velocity;
        vehicle.max_acceleration = limits.max_acceleration;
        vehicle.max_steering = limits.max_steering;
        vehicle.max_steering_rate = limits.max_steering_rate;
      }
    } else if (option.rfind("--clearance=", 0) == 0) {
      clearance = std::stod(option.substr(12));
      if (!std::isfinite(clearance) || clearance < 0.0)
        throw std::invalid_argument("Invalid nominal clearance");
    } else {
      throw std::invalid_argument("Unknown benchmark option: " + option);
    }
    ++next_argument;
  }
  const char* trajectory_file = next_argument < argc ? argv[next_argument++] : nullptr;
  if (next_argument != argc) throw std::invalid_argument("Invalid benchmark argument list");
  const auto began = PlanningClock::now();
  const auto deadline = began + std::chrono::duration_cast<PlanningClock::duration>(
      std::chrono::duration<double>(budget));
  auto task = name.rfind("thin", 0) == 0 ? ThinTask(std::stoi(name.substr(4))) :
              name.rfind("open", 0) == 0 ? OpenTask(std::stoi(name.substr(4))) : ReadTask(name);
  if (std::string(argv[7]) == "angles") {
    task.start.theta += layout * 2.0 * kPi;
    task.goal.theta -= layout * 2.0 * kPi;
  }
  if (std::string(argv[7]) == "gear_pressure" || std::string(argv[7]) == "guide_pressure") {
    task.start.x += 0.1 * layout * std::cos(task.start.theta);
    task.start.y += 0.1 * layout * std::sin(task.start.theta);
  }
  AddRemoteObstacles(task, remote, layout);
  const tp::Scene decomposed(task.bounds, task.polygons);
  const h::Scene scene(task.bounds, Convert<h::ConvexObstacle>(decomposed));
  const bool tpckc = mode == "tpckc" || mode == "tpckc_probe";
  const bool integrated = mode.rfind("integrated_", 0) == 0;
  const bool integrated_fine = mode == "integrated_fine";
  const bool integrated_probe = mode == "integrated_probe";
  if (integrated && mode != "integrated_adaptive" && mode != "integrated_full" &&
      mode != "integrated_fixed" && mode != "integrated_diagnose" &&
      !integrated_fine && !integrated_probe)
    throw std::invalid_argument("Unknown integrated benchmark mode");
  if (integrated_probe && !task.thin_probe)
    throw std::invalid_argument("The integrated probe needs a thin obstacle case");
  const bool mesh_full = mode == "mesh_diagnose_full" || mode == "mesh_adaptive_full" ||
                         mode == "integrated_full";
  const bool mesh_probe = mode == "mesh_adaptive_probe";
  const bool probe = mode == "cumulative_probe" || mode == "tpckc_probe" || mesh_probe;
  const bool gear_comparison = mode.rfind("gear_", 0) == 0;
  if (gear_comparison && mode != "gear_legacy" && mode != "gear_trapezoidal" &&
      mode != "gear_jerk" && mode != "gear_hard" && mode != "gear_tdr")
    throw std::invalid_argument("Unknown gear benchmark mode");
  const bool tdr_comparison = mode == "gear_tdr";
  const bool guide_comparison = mode.rfind("guide_", 0) == 0;
  const bool adaptive_planner = mode == "adaptive_planner" || (gear_comparison && !tdr_comparison) ||
                                guide_comparison;
  const bool planner_mode = mode == "planner" || adaptive_planner;
  const bool diagnose_mesh = mode == "mesh_diagnose" || mode == "mesh_diagnose_full" ||
                             mode == "integrated_diagnose" || integrated_fine;
  const bool adaptive_mesh = mode == "mesh_adaptive" || mode == "mesh_adaptive_full" || mesh_probe ||
                             (integrated && !diagnose_mesh);
  const bool mesh = mode == "mesh_coarse" || mode == "mesh_fine" || adaptive_mesh || diagnose_mesh;
  std::optional<a0::Scene> baseline;
  if (mode == "a0")
    baseline.emplace(task.bounds, Convert<a0::ConvexObstacle>(decomposed));
  const auto loaded = PlanningClock::now();
  PlanningClock::time_point searched;
  PlanResult coarse;
  h::OptimizationResult result;
  h::ParkingPlan plan;
  bool resampled_retry = false;
  if (planner_mode) {
    h::TrajectoryOptimizerConfig config;
    config.reverse_speed_limit = reverse_speed_limit;
    config.minimum_clearance = clearance;
    if (!adaptive_planner) config.mesh_mode = h::MeshMode::Paper;
    if (mode == "gear_legacy") config.warm_start_mode = h::WarmStartMode::Legacy;
    if (mode == "gear_trapezoidal") config.warm_start_mode = h::WarmStartMode::GearTrapezoidal;
    if (mode == "gear_jerk") config.warm_start_mode = h::WarmStartMode::GearJerk;
    auto strategy = gear_comparison ? h::GuideStrategy::LegacySingle : h::GuideStrategy::BackendFeedback;
    if (guide_comparison) {
      if (mode == "guide_legacy") strategy = h::GuideStrategy::LegacySingle;
      else if (mode == "guide_labeled") strategy = h::GuideStrategy::LabeledSingle;
      else if (mode == "guide_geometry") strategy = h::GuideStrategy::GeometricOrder;
      else if (mode != "guide_feedback") throw std::invalid_argument("Unknown guide benchmark mode");
    }
    const h::ParkingPlanner planner(vehicle, {}, config, strategy);
    plan = planner.plan(scene, task.start, task.goal, deadline);
    searched = loaded + std::chrono::duration_cast<PlanningClock::duration>(
        std::chrono::duration<double>(plan.search_seconds));
    coarse = std::move(plan.coarse);
    result = std::move(plan.optimized);
    resampled_retry = plan.retried_with_denser_guide;
  } else {
    coarse = h::HybridAStar(vehicle).plan(scene, task.start.pose(), task.goal.pose(), deadline);
    searched = PlanningClock::now();
  }

  int probe_full = -1, probe_v2p = -1;
  if (task.thin_probe) {
    probe_full = h::detail::ObstacleIndex(scene).clearance(
        h::detail::VehicleRectangle(*task.thin_probe, vehicle)) == 0.0;
    probe_v2p = VertexIntrusions(decomposed, *task.thin_probe, vehicle);
    if (probe && coarse.path.size() > 6) {
      // Insert the same edge-only collision near the obstacle into either
      // optimizer's input on a task with a known clear parallel solution.
      const auto closest = std::min_element(coarse.path.begin() + 3, coarse.path.end() - 3,
          [&](const auto& a, const auto& b) {
        return std::hypot(a.x - task.thin_probe->x, a.y - task.thin_probe->y) <
               std::hypot(b.x - task.thin_probe->x, b.y - task.thin_probe->y);
      });
      const auto k = static_cast<std::size_t>(closest - coarse.path.begin());
      coarse.path[std::min(k - k % 3, coarse.path.size() - 2)] = *task.thin_probe;
    }
  }

  std::size_t tp_overlaps = 0, tp_constraints = 0, tp_stages = 0;
  if (!planner_mode && coarse.success && PlanningClock::now() < deadline) {
    if (baseline) {
      a0::TrajectoryOptimizerConfig config;
      config.reverse_speed_limit = reverse_speed_limit;
      CopyObcaResult(result, a0::TrajectoryOptimizer(vehicle, config).optimize(
          *baseline, coarse, task.start, task.goal, deadline));
    } else if (tdr_comparison) {
      tdr::TrajectoryOptimizerConfig config;
      config.reverse_speed_limit = reverse_speed_limit;
      const tdr::Scene tdr_scene(task.bounds, Convert<tdr::ConvexObstacle>(decomposed));
      CopyObcaResult(result, tdr::TrajectoryOptimizer(vehicle, config).optimize(
          tdr_scene, coarse, task.start, task.goal, deadline));
    } else if (tpckc) {
      const auto solved = tp::TrajectoryOptimizer(vehicle).optimize(decomposed, coarse, task.start, task.goal, deadline);
      result.success = solved.success;
      result.collision_free_at_knots = solved.success && solved.overlapping_knots == 0;
      result.trajectory = solved.trajectory;
      if (!solved.trajectory.empty()) result.final_time = solved.trajectory.back().t;
      result.max_constraint_violation = solved.max_dynamic_defect;
      tp_overlaps = solved.overlapping_knots;
      tp_stages = solved.stages.size();
      if (!solved.stages.empty()) {
        const auto& stage = solved.stages.back();
        result.solver_status = stage.ipopt_status;
        tp_constraints = stage.type_a_constraints + stage.type_b_constraints;
      }
    } else {
      h::TrajectoryOptimizerConfig config;
      config.reverse_speed_limit = reverse_speed_limit;
      config.mesh_mode = h::MeshMode::Paper;
      config.minimum_clearance = clearance;
      if (mesh) {
        if (!integrated) config.warm_start_mode = h::WarmStartMode::Legacy;
        if (adaptive_mesh) config.mesh_mode = h::MeshMode::Adaptive;
        else if (diagnose_mesh) config.mesh_mode = h::MeshMode::Diagnose;
        else config.mesh_mode = h::MeshMode::Fixed;
        if (mode == "mesh_fine") config.uniform_subdivisions = 2;
        if (mesh_full) config.obstacle_mode = h::ObstacleConstraintMode::Full;
        if (mode == "integrated_fixed") config.obstacle_mode = h::ObstacleConstraintMode::FixedDistance;
      } else if (mode == "full") config.obstacle_mode = h::ObstacleConstraintMode::Full;
      else if (mode == "fixed") config.obstacle_mode = h::ObstacleConstraintMode::FixedDistance;
      else if (mode != "cumulative" && mode != "cumulative_probe")
        throw std::invalid_argument("Unknown solver mode");
      if (integrated_fine || integrated_probe) {
        result = SolveOnTestMesh(scene, coarse, task, vehicle, config, integrated_fine, deadline);
      } else {
        result = h::TrajectoryOptimizer(vehicle, config).optimize(scene, coarse, task.start,
                                                                   task.goal, deadline);
      }
    }
  }
  const auto solved_at = PlanningClock::now();
  const auto replay = adaptive_planner || adaptive_mesh || diagnose_mesh
      ? result.replay : h::VerifyReplay(scene, result.trajectory, task.start, task.goal, vehicle,
          reverse_speed_limit,
          mesh ? h::SteeringReplay::HeldCommandPreviousStep :
              (tpckc ? h::SteeringReplay::IntegratedSteeringRate : h::SteeringReplay::HeldCommand),
          clearance, deadline);
  const auto ended = PlanningClock::now();
  const bool consistent = !mesh || std::max({replay.maximum_position_deviation,
      replay.maximum_heading_deviation, replay.maximum_speed_deviation}) <= 1e-4;
  const bool strict = result.success && replay.success && consistent && ended <= deadline;
  if (trajectory_file) WriteTrajectory(trajectory_file, coarse, result.trajectory,
                                       gear_comparison || guide_comparison ? &result.switch_knots : nullptr);
  std::size_t peak = 0, fallbacks = 0;
  for (const auto& round : result.obstacle_rounds) {
    peak = std::max(peak, round.fallback ? result.full_obstacle_pairs : round.active_pairs);
    fallbacks += round.fallback;
  }
  const auto pos = name.find_last_of('/');
  std::cout << std::setprecision(12)
    << (pos == std::string::npos ? name : name.substr(pos + 1)) << ',' << remote << ',' << layout
    << ',' << run << ',' << mode << ',' << coarse.success << ',' << result.success << ','
    << result.collision_free_at_knots << ',' << strict
    << ',' << (ended > deadline || replay.timed_out) << ',' << SweepName(replay.sweep)
    << ',' << replay.limits_satisfied << ',' << coarse.expanded_nodes << ',' << coarse.path.size()
    << ',' << scene.obstacles().size() << ',' << result.full_obstacle_pairs << ',' << peak << ','
    << result.added_obstacle_pairs << ',' << fallbacks << ',' << result.solver_status << ','
    << result.max_constraint_violation << ',' << result.minimum_signed_distance << ','
    << Seconds(began, loaded) << ',' << Seconds(loaded, searched) << ','
    << Seconds(searched, solved_at) << ',' << Seconds(solved_at, ended) << ','
    << Seconds(began, ended) << ',' << result.screening_seconds << ',' << result.node_check_seconds
    << ',' << replay.terminal_position_error << ',' << replay.terminal_heading_error << ','
    << replay.terminal_speed_error << ',' << replay.minimum_clearance_lower_bound << ','
    << replay.maximum_position_deviation << ',' << result.final_time << ','
    << probe_full << ',' << probe_v2p << ',' << tp_overlaps << ',' << tp_constraints << ','
    << tp_stages;
  if (planner_mode) std::cout << ',' << resampled_retry;
  else if (gear_comparison) std::cout << ",0";
  if (gear_comparison) {
    std::size_t switches = 0;
    int previous = 0;
    for (std::size_t k = 1; k < coarse.path.size(); ++k) {
      if (std::hypot(coarse.path[k].x - coarse.path[k-1].x,
                     coarse.path[k].y - coarse.path[k-1].y) <= 1e-10) continue;
      switches += previous != 0 && previous != coarse.directions[k];
      previous = coarse.directions[k];
    }
    const auto& trajectory = result.trajectory;
    const auto goal_errors = [&](const TrajectoryPoint& p) {
      std::cout << ',' << std::hypot(p.x - task.goal.x, p.y - task.goal.y)
                << ',' << std::abs(std::remainder(p.theta - task.goal.theta, 2 * kPi))
                << ',' << std::abs(p.v);
    };
    std::cout << ',' << switches << ',' << result.switch_knots.size() << ',' << result.temporal_retries
              << ',' << result.initial_knots << ',' << result.final_knots
              << ',' << result.seed_position_defect << ',' << result.seed_heading_defect
              << ',' << result.seed_speed_defect;
    if (trajectory.empty()) std::cout << ",,,";
    else goal_errors(trajectory.back());
    std::cout << ',';
    for (double duration : result.seed_segment_durations) std::cout << duration << '|';
    std::cout << ',' << result.message;
  }
  if (mesh) {
    const bool online = adaptive_mesh || diagnose_mesh;
    const auto& initial = online ? result.initial_witnesses : replay.witnesses;
    std::cout << ',' << result.initial_knots << ',' << result.final_knots << ','
      << result.refinement_rounds << ',' << (online ? result.sweep_subdivisions : replay.subdivisions)
      << ',' << (online ? result.collision_intervals : std::count_if(initial.begin(), initial.end(),
          [](const auto& w) { return w.status == h::SweepStatus::Collision; }))
      << ',' << (online ? result.uncertified_intervals : std::count_if(initial.begin(), initial.end(),
          [](const auto& w) { return w.status == h::SweepStatus::Uncertified; }))
      << ',' << (strict ? Seconds(began, ended) : -1.0)
      << ',' << replay.maximum_heading_deviation << ',' << replay.maximum_speed_deviation << ',';
    for (const auto& w : initial)
      std::cout << w.interval << ':' << w.obstacle << ':' << w.time << ':' << SweepName(w.status) << '|';
    std::cout << ',' << result.message;
  }
  if (guide_comparison) {
    const auto first = std::find_if(plan.guides.begin(), plan.guides.end(),
                                    [](const auto& guide) { return guide.attempt == 1; });
    const auto first_failure = !coarse.success ? "search" :
        first != plan.guides.end() ? FailureName(first->failure) : FailureName(result.failure);
    std::cout << ',' << (strict ? Seconds(began, loaded) + plan.first_delivery_seconds : -1.0)
              << ',' << (mode == "guide_legacy" ? static_cast<std::size_t>(coarse.success) : plan.guides.size())
              << ',' << plan.delivered_candidate << ',' << plan.delivered_attempt << ',' << first_failure
              << ',' << plan.search_message << ',' << result.message;
  }
  std::cout << '\n';
  for (std::size_t i = 0; i < result.obstacle_rounds.size(); ++i) {
    const auto& round = result.obstacle_rounds[i];
    std::cout << i + 1 << ',' << round.active_pairs << ',' << round.reference_conflicts << ','
      << round.geometric_dual_variables << ',' << round.jacobian_nonzeros << ','
      << round.hessian_nonzeros << ',' << round.assembly_seconds << ',' << round.ipopt_seconds
      << ',' << round.solver_status << ',' << round.fallback;
    if (gear_comparison) std::cout << ',' << round.iterations;
    if (integrated) std::cout << ',' << round.full_pairs;
    std::cout << '\n';
  }
  if (guide_comparison) {
    for (const auto& guide : plan.guides) {
      std::cout << "guide," << guide.candidate << ',' << guide.attempt << ',' << guide.expanded_nodes
                << ',' << guide.reverse_entry << ',' << guide.guide_seconds << ',' << guide.clearance
                << ',' << guide.budget_seconds << ',' << guide.solve_seconds << ',' << guide.accepted
                << ',' << FailureName(guide.failure) << ',';
      if (guide.obstacle < scene.obstacles().size()) std::cout << guide.obstacle;
      std::cout << ',' << guide.reason << ',';
      for (int gear : guide.gears) std::cout << (gear > 0 ? '+' : '-');
      std::cout << ',';
      for (int side : guide.corridor) std::cout << side << '|';
      std::cout << ',';
      for (const auto& pose : guide.switches) std::cout << pose.x << ':' << pose.y << ':' << pose.theta << '|';
      std::cout << ',' << guide.message << '\n';
    }
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
