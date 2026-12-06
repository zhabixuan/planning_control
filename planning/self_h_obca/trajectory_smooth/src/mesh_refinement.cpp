#include "obca_internal.hpp"

#include "../../src/held_bicycle.hpp"

namespace planning_control::self_h_obca::detail {
namespace {

Trajectory UniformSeed(const Trajectory& coarse, double step, std::size_t pieces) {
  Trajectory seed;
  for (std::size_t k = 0; k + 1 < coarse.size(); ++k) {
    const auto& p = coarse[k];
    const auto& q = coarse[k + 1];
    for (std::size_t i = 0; i < pieces; ++i) {
      const double f = static_cast<double>(i) / pieces;
      auto knot = p;
      knot.x += f * (q.x - p.x);
      knot.y += f * (q.y - p.y);
      knot.theta += f * (q.theta - p.theta);
      knot.v += f * (q.v - p.v);
      knot.t = (k + f) * step;
      seed.push_back(knot);
    }
  }
  seed.push_back(coarse.back());
  seed.back().t = (coarse.size() - 1) * step;
  return seed;
}

bool Refine(const Trajectory& candidate, const ReplayReport& replay, const VehicleParameters& vehicle,
            const TrajectoryOptimizerConfig& config, std::size_t room, Trajectory& seed,
            std::vector<double>& steps, std::vector<int>& gears,
            ObstacleKeys& active, ObstacleKeys& required) {
  auto witnesses = replay.witnesses;
  std::stable_sort(witnesses.begin(), witnesses.end(), [](const auto& a, const auto& b) {
    if (a.status != b.status) return a.status == SweepStatus::Collision;
    return a.clearance < b.clearance;
  });
  std::map<std::size_t, SweepWitness> split;
  for (const auto& witness : witnesses) {
    if (split.size() >= room) break;
    if (witness.obstacle == std::numeric_limits<std::size_t>::max()) continue;
    const auto k = witness.interval;
    const double elapsed = candidate[k + 1].t - candidate[k].t;
    if (std::min(elapsed, steps[k] * (1.0 + config.time_variation)) >= 2.0 * config.minimum_step)
      split.try_emplace(k, witness);
  }
  if (split.empty()) return false;

  seed.clear();
  std::vector<double> new_steps;
  std::vector<int> new_gears;
  std::vector<std::size_t> new_indices;
  ObstacleKeys new_required;
  for (std::size_t k = 0; k < steps.size(); ++k) {
    const auto& p = candidate[k];
    new_indices.push_back(seed.size());
    seed.push_back(p);
    if (!gears.empty()) new_gears.push_back(gears[k]);
    const auto found = split.find(k);
    if (found == split.end()) {
      new_steps.push_back(steps[k]);
      continue;
    }
    const double h = candidate[k + 1].t - p.t;
    const double fraction_min = std::max(0.20, config.minimum_step /
                                   std::min(h, steps[k] * (1.0 + config.time_variation)));
    const double fraction = std::clamp((found->second.time - p.t) / h, fraction_min,
                                       1.0 - fraction_min);
    const double t = fraction * h;
    const auto pose = AdvanceHeldBicycle(p.pose(), t * (p.v + 0.5 * t * p.a),
                                        std::tan(p.phi) / vehicle.wheelbase);
    auto knot = p;
    knot.x = pose.x;
    knot.y = pose.y;
    knot.theta = pose.theta;
    knot.v += t * p.a;
    knot.t += t;
    knot.omega = 0.0;  // The split keeps the same acceleration and steering command.
    new_required.emplace(seed.size(), found->second.obstacle);
    // Give both adjacent subintervals clearance to the offending piece.
    // The start and goal remain fixed, so only buffer movable knots.
    if (k > 0) new_required.emplace(seed.size() - 1, found->second.obstacle);
    if (k + 1 < steps.size()) new_required.emplace(seed.size() + 1, found->second.obstacle);
    seed.push_back(knot);
    new_steps.insert(new_steps.end(), {steps[k] * fraction, steps[k] * (1.0 - fraction)});
    if (!gears.empty()) new_gears.push_back(gears[k]);
  }
  seed.push_back(candidate.back());
  const auto remap = [&](ObstacleKeys& keys) {
    ObstacleKeys updated;
    for (const auto& [k, obstacle] : keys) updated.emplace(new_indices[k], obstacle);
    keys = std::move(updated);
  };
  remap(active);
  remap(required);
  required.merge(new_required);
  steps = std::move(new_steps);
  gears = std::move(new_gears);
  return true;
}

}  // namespace

OptimizationResult SolveOnMesh(const Scene& scene, Trajectory seed, const TrajectoryPoint& start,
                               const TrajectoryPoint& goal, const VehicleParameters& vehicle,
                               const TrajectoryOptimizerConfig& config,
                               PlanningClock::time_point deadline, std::vector<int> gears) {
  const bool exact = config.mesh_mode != MeshMode::Paper &&
                     config.collision_formulation != CollisionFormulation::MinimumPenetration;
  std::vector<double> steps;
  const bool timed_seed = exact && seed.back().t > 0;
  if (timed_seed) {
    for (std::size_t k = 0; k + 1 < seed.size(); ++k) steps.push_back(seed[k+1].t - seed[k].t);
  }
  const bool nonuniform = timed_seed && std::any_of(steps.begin(), steps.end(),
      [&](double h) { return std::abs(h - steps.front()) > 1e-9; });
  if (exact && !timed_seed) {
    seed = UniformSeed(seed, config.nominal_step, config.uniform_subdivisions);
    steps.assign(seed.size() - 1, config.nominal_step / config.uniform_subdivisions);
  }
  const auto initial_knots = seed.size();
  ObstacleKeys active, required;
  OptimizationResult result, history;
  for (std::size_t k = 0; k + 1 < seed.size(); ++k) {
    const auto& p = seed[k];
    const auto& q = seed[k+1];
    const double h = exact ? steps[k] : config.nominal_step;
    const double curvature = std::tan(p.phi) / vehicle.wheelbase;
    const double fraction = config.paper == ParkingPaper::Cdc2018 ? 0.5 : 0;
    const double distance = h * (p.v + (exact ? 0.5 : fraction) * h * p.a);
    const double heading = p.theta + fraction * h * p.v * curvature;
    const auto pose = exact ? AdvanceHeldBicycle(p.pose(), distance, curvature)
        : Pose2d{p.x + distance * std::cos(heading), p.y + distance * std::sin(heading),
                 p.theta + distance * curvature};
    history.seed_position_defect = std::max(history.seed_position_defect, std::hypot(pose.x-q.x, pose.y-q.y));
    history.seed_heading_defect = std::max(history.seed_heading_defect, std::abs(pose.theta-q.theta));
    history.seed_speed_defect = std::max(history.seed_speed_defect, std::abs(p.v+h*p.a-q.v));
  }
  for (;;) {
    result = SolveWithObstacleConstraints(scene, seed, start, vehicle, config, steps, required,
                                          gears, nonuniform || !required.empty(),
                                          active, deadline);
    history.obstacle_rounds.insert(history.obstacle_rounds.end(), result.obstacle_rounds.begin(),
                                   result.obstacle_rounds.end());
    history.screening_seconds += result.screening_seconds;
    history.node_check_seconds += result.node_check_seconds;
    history.added_obstacle_pairs += result.added_obstacle_pairs;
    if (!result.success || !exact || config.mesh_mode == MeshMode::Fixed) break;

    result.replay = VerifyReplay(scene, result.trajectory, start, goal, vehicle,
        config.reverse_speed_limit, SteeringReplay::HeldCommandPreviousStep,
        config.minimum_clearance, deadline);
    const auto& replay = result.replay;
    history.sweep_subdivisions += replay.subdivisions;
    for (const auto& witness : replay.witnesses) {
      if (witness.status == SweepStatus::Collision) ++history.collision_intervals;
      else ++history.uncertified_intervals;
    }
    if (history.refinement_rounds == 0) history.initial_witnesses = replay.witnesses;
    const bool consistent = std::max({replay.maximum_position_deviation, replay.maximum_heading_deviation,
                                      replay.maximum_speed_deviation}) <= 1e-4;
    if (replay.success && consistent) {
      result.message = "OBCA trajectory passed continuous whole-vehicle replay";
      break;
    }
    if (config.mesh_mode == MeshMode::Diagnose) break;
    if (replay.limits_satisfied && consistent && !replay.timed_out &&
        history.refinement_rounds < config.max_refinements) {
      const auto remaining = config.max_added_knots - (seed.size() - initial_knots);
      if (Refine(result.trajectory, replay, vehicle, config, std::min<std::size_t>(remaining, 12),
                 seed, steps, gears, active, required)) {
        ++history.refinement_rounds;
        continue;
      }
    }
    result.success = false;
    result.failure = OptimizationFailure::Replay;
    result.trajectory.clear();
    result.message = replay.timed_out ? "OBCA deadline reached during continuous replay"
        : (replay.witnesses.empty() ? "OBCA trajectory did not pass control replay"
                                    : "OBCA local refinement exhausted before sweep certification");
    break;
  }
  result.initial_knots = initial_knots;
  result.seed_position_defect = history.seed_position_defect;
  result.seed_heading_defect = history.seed_heading_defect;
  result.seed_speed_defect = history.seed_speed_defect;
  for (std::size_t k = 1; k < gears.size(); ++k) {
    if (gears[k-1] != gears[k]) result.switch_knots.push_back(k);
  }
  result.final_knots = seed.size();
  result.refinement_rounds = history.refinement_rounds;
  result.sweep_subdivisions = history.sweep_subdivisions;
  result.collision_intervals = history.collision_intervals;
  result.uncertified_intervals = history.uncertified_intervals;
  result.initial_witnesses = std::move(history.initial_witnesses);
  result.obstacle_rounds = std::move(history.obstacle_rounds);
  result.screening_seconds = history.screening_seconds;
  result.node_check_seconds = history.node_check_seconds;
  result.added_obstacle_pairs = history.added_obstacle_pairs;
  if (!result.success && result.failure == OptimizationFailure::None)
    result.failure = OptimizationFailure::Solve;
  return result;
}

}  // namespace planning_control::self_h_obca::detail
