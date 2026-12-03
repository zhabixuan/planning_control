#include "optimization_problem.hpp"

#include <set>
#include <utility>

namespace planning_control::tpckc {
namespace {

using detail::Constraint;
using detail::Key;
using detail::Type;

bool IsInside(Point p, const std::array<HalfSpace, 4>& sides) {
  return std::none_of(sides.begin(), sides.end(),
      [&](const auto& side) { return side.residual(p) > 0.0; });
}

std::set<Key> DetectIntrusions(const Scene& scene, const Trajectory& trajectory,
                               const VehicleParameters& vehicle, PlanningClock::time_point deadline) {
  std::set<Key> collision;
  const auto vehicle_vertices = VehicleVertices(vehicle);
  const auto vehicle_sides = VehicleHalfSpaces(vehicle);
  for (std::size_t k = 1; k + 1 < trajectory.size() && PlanningClock::now() < deadline; ++k) {
    const auto& q = trajectory[k];
    const Point origin{q.x, q.y};
    const double c = std::cos(q.theta), s = std::sin(q.theta);
    std::array<Point, 4> world;
    std::transform(vehicle_vertices.begin(), vehicle_vertices.end(), world.begin(),
                   [&](Point v) { return origin + Rotate(v, c, s); });
    for (std::size_t i = 0; i < scene.obstacles().size(); ++i) {
      const auto& obstacle = scene.obstacles()[i];
      for (std::size_t j = 0; j < world.size(); ++j)
        if (obstacle.contains(world[j])) collision.insert({k, Type::A, i, j});
      for (std::size_t j = 0; j < obstacle.vertices.size(); ++j)
        if (IsInside(Rotate(obstacle.vertices[j] - origin, c, -s), vehicle_sides))
          collision.insert({k, Type::B, i, j});
    }
  }
  return collision;
}

// (22) separates into one 2D point/polytope SOCP per key. Projection gives its
// exact solution: A^T lambda is the unit displacement from the closest point,
// expressed as a nonnegative combination of the active outward normals.
std::vector<double> SolveDual(Point p, const Polygon& vertices,
                              const std::vector<HalfSpace>& sides) {
  const auto n = sides.size();
  std::vector<double> lambda(n, 0.0);
  if (std::none_of(sides.begin(), sides.end(),
                   [&](const auto& side) { return side.residual(p) > 0.0; }))
    return lambda;

  double best = kInfinity, fraction = 0.0;
  std::size_t edge = 0;
  Point displacement{};
  for (std::size_t i = 0; i < n; ++i) {
    const Point a = vertices[i], d = vertices[(i + 1) % n] - a;
    const double t = std::clamp(Dot(p - a, d) / Dot(d, d), 0.0, 1.0);
    const auto gap = p - (a + d * t);
    const double distance = std::hypot(gap.x, gap.y);
    if (distance < best) {
      best = distance;
      fraction = t;
      edge = i;
      displacement = gap;
    }
  }
  if (best == 0.0) return lambda;
  if (fraction > 0.0 && fraction < 1.0) {
    lambda[edge] = 1.0;
    return lambda;
  }
  // At a polygon corner the closest displacement is in the cone of two normals.
  const auto other = fraction == 0.0 ? (edge + n - 1) % n : (edge + 1) % n;
  const auto a = sides[edge].normal, b = sides[other].normal;
  const double det = Cross(a, b);
  if (det == 0.0) {
    lambda[edge] = 1.0;
    return lambda;
  }
  const Point direction = displacement * (1.0 / best);
  lambda[edge] = std::max(0.0, Cross(direction, b) / det);
  lambda[other] = std::max(0.0, Cross(a, direction) / det);
  const auto normal = a * lambda[edge] + b * lambda[other];
  const double norm = std::hypot(normal.x, normal.y);
  if (norm > 1.0) {
    lambda[edge] /= norm;
    lambda[other] /= norm;
  }
  return lambda;
}

Constraint NewConstraint(const Scene& scene, const Key& key, const Trajectory& warm,
                         const VehicleParameters& vehicle) {
  const auto& q = warm[key.knot];
  const auto& obstacle = scene.obstacles()[key.obstacle];
  const double c = std::cos(q.theta), s = std::sin(q.theta);
  const Point origin{q.x, q.y};
  const auto vertices = VehicleVertices(vehicle);
  if (key.type == Type::A) {
    const auto vertex = vertices[key.vertex];
    return {key, vertex, obstacle.sides,
            SolveDual(origin + Rotate(vertex, c, s), obstacle.vertices, obstacle.sides)};
  }
  const auto vertex = obstacle.vertices[key.vertex];
  const auto vehicle_sides = VehicleHalfSpaces(vehicle);
  std::vector<HalfSpace> sides(vehicle_sides.begin(), vehicle_sides.end());
  // Each vertex is the intersection of the preceding and current face in (8).
  Polygon box{vertices[1], vertices[0], vertices[3], vertices[2]};
  auto dual = SolveDual(Rotate(vertex - origin, c, -s), box, sides);
  return {key, vertex, std::move(sides), std::move(dual)};
}

bool ValidBoundary(const TrajectoryPoint& q, const VehicleParameters& v) {
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.theta) &&
      std::abs(q.v) <= v.max_velocity && std::abs(q.phi) <= v.max_steering;
}

}  // namespace

TrajectoryOptimizer::TrajectoryOptimizer(VehicleParameters vehicle, TrajectoryOptimizerConfig config)
    : vehicle_(vehicle), config_(std::move(config)) {
  const auto positive = [](double x) { return x > 0.0 && std::isfinite(x); };
  if (!(positive(vehicle_.wheelbase) && positive(vehicle_.width) &&
        vehicle_.front_overhang >= 0.0 && std::isfinite(vehicle_.front_overhang) &&
        vehicle_.rear_overhang >= 0.0 && std::isfinite(vehicle_.rear_overhang) &&
        positive(vehicle_.max_velocity) && positive(vehicle_.max_acceleration) &&
        positive(vehicle_.max_steering) && vehicle_.max_steering < kPi / 2.0 &&
        positive(vehicle_.max_steering_rate) && positive(config_.time_weight) &&
        config_.comfort_weight >= 0.0 && std::isfinite(config_.comfort_weight) &&
        config_.steering_weight >= 0.0 && std::isfinite(config_.steering_weight) &&
        positive(config_.resample_interval) && config_.propagation_interval >= 0.0 &&
        std::isfinite(config_.propagation_interval) && positive(config_.first_trust_region) &&
        positive(config_.intermediate_trust_region) && positive(config_.final_trust_region) &&
        config_.ipopt_max_iterations > 0))
    throw std::invalid_argument("invalid TPCKC trajectory optimizer configuration");
}

OptimizationResult TrajectoryOptimizer::optimize(const Scene& world, const PlanResult& coarse,
                                                 const TrajectoryPoint& start,
                                                 const TrajectoryPoint& goal,
                                                 PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  OptimizationResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Planning deadline reached";
    return result;
  }
  if (!coarse.success || coarse.path.empty() || coarse.directions.size() != coarse.path.size() ||
      !ValidBoundary(start, vehicle_) || !ValidBoundary(goal, vehicle_)) {
    result.message = "TPCKC requires a valid Hybrid A* path and endpoint states";
    return result;
  }
  if (std::any_of(coarse.path.begin(), coarse.path.end(), [](const Pose2d& p) {
        return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta);
      })) {
    result.message = "TPCKC Hybrid A* path contains non-finite samples";
    return result;
  }
  const auto matches = [](const Pose2d& p, const TrajectoryPoint& q) {
    return std::hypot(p.x - q.x, p.y - q.y) <= 1e-8 &&
        std::abs(std::remainder(p.theta - q.theta, 2.0 * kPi)) <= 1e-8;
  };
  if (!matches(coarse.path.front(), start) || !matches(coarse.path.back(), goal)) {
    result.message = "TPCKC Hybrid A* path does not match the endpoint poses";
    return result;
  }

  // Cases 13–15 have coordinates in the billions of metres. Subtract the
  // origin before evaluating dynamics, half-spaces and dual warm starts.
  const Point origin = PlanningOrigin(start.pose());
  const Scene scene = world.relativeTo(origin);
  auto local_path = coarse;
  for (auto& p : local_path.path) {
    p.x -= origin.x;
    p.y -= origin.y;
  }
  auto local_start = start, local_goal = goal;
  local_start.x -= origin.x;
  local_start.y -= origin.y;
  local_goal.x -= origin.x;
  local_goal.y -= origin.y;
  result = optimizeLocal(scene, local_path, local_start, local_goal, deadline);
  for (auto& p : result.trajectory) {
    p.x += origin.x;
    p.y += origin.y;
  }
  if (PlanningClock::now() >= deadline) {
    result.success = false;
    result.trajectory.clear();
    result.message = "Planning deadline reached";
  }
  return result;
}

OptimizationResult TrajectoryOptimizer::optimizeLocal(
    const Scene& scene, const PlanResult& coarse, const TrajectoryPoint& start,
    const TrajectoryPoint& goal, PlanningClock::time_point deadline) const {
  OptimizationResult result;
  if (scene.overlapsVehicle(start.pose(), vehicle_) || scene.overlapsVehicle(goal.pose(), vehicle_)) {
    result.message = "TPCKC endpoint in collision";
    return result;
  }
  if (coarse.path.size() == 1 && start.x == goal.x && start.y == goal.y &&
      std::abs(std::remainder(start.theta - goal.theta, 2.0 * kPi)) < 1e-10 &&
      start.v == 0.0 && goal.v == 0.0 && start.phi == goal.phi) {
    result.success = true;
    result.trajectory = {{start.x, start.y, start.theta, 0.0, start.phi}};
    result.objective = result.max_dynamic_defect = 0.0;
    result.message = "TPCKC stationary solution";
    return result;
  }
  Trajectory ha;
  try {
    ha = detail::WarmStart(coarse, start, goal, vehicle_, config_.resample_interval);
  } catch (const std::invalid_argument& error) {
    result.message = error.what();
    return result;
  }
  TrajectoryPoint final = goal;
  final.theta = ha.back().theta;
  const std::size_t last_interior = ha.size() - 2;
  const auto propagation = static_cast<std::size_t>(std::min<double>(last_interior,
      std::round(config_.propagation_interval / config_.resample_interval)));

  std::vector<Constraint> constraints;
  std::set<Key> accumulated;
  std::size_t type_a = 0;
  const auto solve = [&](SolveStage stage, const Trajectory& warm, double radius) {
    auto solved = detail::SolveProblem(warm, constraints, start, final, vehicle_, config_, radius, deadline);
    result.stages.push_back({stage, type_a, constraints.size() - type_a, solved.status});
    if (solved.trajectory.empty()) {
      const char* name = stage == SolveStage::First ? "first" :
                         stage == SolveStage::Intermediate ? "intermediate" : "final trial";
      result.message = std::string("TPCKC ") + name + " NLP failed (IPOPT " +
          std::to_string(solved.status) + ")";
    }
    return solved;
  };

  // Algorithm 1, lines 1-2: the first NLP has no collision constraints.
  auto current = solve(SolveStage::First, ha, config_.first_trust_region);
  auto violations = DetectIntrusions(scene, current.trajectory, vehicle_, deadline);
  while (!current.trajectory.empty() && PlanningClock::now() < deadline) {
    if (!violations.empty()) {
      const auto& warm = result.stages.size() == 1 ? ha : current.trajectory;
      // Algorithm 2: propagate from the original detection set only,
      // then add the set difference and initialize just the new duals.
      std::set<Key> propagated;
      for (const auto& key : violations) {
        const auto first = key.knot > propagation ? key.knot - propagation : 1;
        const auto last = std::min(last_interior, key.knot + propagation);
        for (std::size_t k = first; k <= last; ++k)
          propagated.insert({k, key.type, key.obstacle, key.vertex});
      }
      for (const auto& key : propagated) {
        if (PlanningClock::now() >= deadline) break;
        if (!accumulated.insert(key).second) continue;
        constraints.push_back(NewConstraint(scene, key, warm, vehicle_));
        type_a += key.type == Type::A;
      }
      current = solve(SolveStage::Intermediate, warm, config_.intermediate_trust_region);
      violations = DetectIntrusions(scene, current.trajectory, vehicle_, deadline);
      continue;
    }
    current = solve(SolveStage::FinalTrial, current.trajectory, config_.final_trust_region);
    if (current.trajectory.empty()) break;
    violations = DetectIntrusions(scene, current.trajectory, vehicle_, deadline);
    if (violations.empty()) {
      result.success = true;
      result.trajectory = std::move(current.trajectory);
      result.objective = current.objective;
      result.max_dynamic_defect = current.max_dynamic_defect;
      result.overlapping_knots = std::count_if(result.trajectory.begin(), result.trajectory.end(),
          [&](const TrajectoryPoint& q) { return scene.overlapsVehicle(q.pose(), vehicle_); });
      result.message = result.overlapping_knots == 0 ? "TPCKC final trial passed V2P" :
          "TPCKC final trial passed V2P; rectangle intersections detected at knots";
      break;
    }
  }
  return result;
}

}  // namespace planning_control::tpckc
