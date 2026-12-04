#include "obca_internal.hpp"

#include "../../src/geometry.hpp"

namespace planning_control::self_h_obca::detail {
namespace {

double SecondsSince(PlanningClock::time_point time) {
  return std::chrono::duration<double>(PlanningClock::now() - time).count();
}

std::size_t SeedKeys(const Scene& scene, const ObstacleIndex& index, const Trajectory& reference,
                     const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
                     bool trusted, double separation, PlanningClock::time_point deadline,
                     ObstacleKeys& keys) {
  // The Cartesian box implies a Euclidean translation radius of sqrt(2)*r.
  // The farthest vehicle corner bounds displacement from a change in heading.
  const double motion = std::hypot(config.trust_translation, config.trust_translation) +
      2.0 * VehicleRadius(vehicle) * std::sin(std::min(config.trust_heading, kPi) / 2.0);
  std::size_t conflicts = 0;
  for (std::size_t k = 0; k + 1 < reference.size(); ++k) {
    if (PlanningClock::now() >= deadline) break;
    const auto body = VehicleRectangle(reference[k].pose(), vehicle);
    double seed_distance = config.screening_distance;
    if (trusted && k > 0) {
      const double turn = std::abs(reference[k + 1].theta - reference[k - 1].theta);
      if (turn > 0.15 || reference[k - 1].v * reference[k + 1].v < 0.0 ||
          k + 3 >= reference.size())
        seed_distance *= 2.0;
    }
    // Box distance certifies pairs beyond this radius throughout the trust
    // region. Inside it, the local seed is heuristic and checked after solving.
    const double certified_radius = separation + motion + 2.0 * config.tolerance;
    const double radius = trusted ? certified_radius : separation + seed_distance;
    index.nearby(body, radius, [&](std::size_t j) {
      const auto& obstacle = scene.obstacles()[j];
      const double clearance = Clearance(body, obstacle);
      if (clearance < separation) ++conflicts;
      if (obstacle.polygonBoundary().empty() ||
          ((!trusted || clearance <= certified_radius) && clearance <= separation + seed_distance))
        keys.emplace(k, j);
    });
  }
  return conflicts;
}

struct NodeCheck {
  double minimum = std::numeric_limits<double>::infinity();
  ObstacleKeys close;
  bool timed_out = false;
};

NodeCheck CheckNodes(const Scene& scene, const ObstacleIndex& index, const Trajectory& trajectory,
                     const VehicleParameters& vehicle, double activation, bool soft, bool collect,
                     PlanningClock::time_point deadline) {
  NodeCheck report;
  for (std::size_t k = 0; k < trajectory.size(); ++k) {
    if (PlanningClock::now() >= deadline) {
      report.timed_out = true;
      break;
    }
    const auto body = VehicleRectangle(trajectory[k].pose(), vehicle);
    if (soft) {
      for (const auto& obstacle : scene.obstacles())
        report.minimum = std::min(report.minimum,
            SignedDistance(trajectory[k].pose(), vehicle, obstacle).signed_distance);
    } else {
      report.minimum = std::min(report.minimum, index.clearance(body));
      if (collect && k + 1 < trajectory.size()) {
        index.nearby(body, activation, [&](std::size_t j) {
          if (Clearance(body, scene.obstacles()[j]) <= activation) report.close.emplace(k, j);
        });
      }
    }
  }
  return report;
}

void Propagate(const ObstacleKeys& neighbors, const Trajectory& trajectory, double time_window,
               ObstacleKeys& active) {
  const auto end = std::prev(trajectory.end());
  // Take the difference before inserting neighbors so overlapping windows
  // cannot suppress propagation from another newly discovered violation.
  std::vector<ObstacleKey> missing;
  for (const auto& key : neighbors) {
    if (active.count(key) == 0) missing.push_back(key);
  }
  for (const auto& [k, obstacle] : missing) {
    const auto center = trajectory[k].t;
    const auto first = std::lower_bound(trajectory.begin(), end, center - time_window,
        [](const auto& p, double t) { return p.t < t; });
    for (auto it = first; it != end && it->t <= center + time_window; ++it)
      active.emplace(it - trajectory.begin(), obstacle);
  }
}

}  // namespace

OptimizationResult SolveWithObstacleConstraints(
    const Scene& scene, const Trajectory& warm, const TrajectoryPoint& start,
    const VehicleParameters& vehicle, const TrajectoryOptimizerConfig& config,
    const std::vector<double>& nominal_steps, const ObstacleKeys& required_keys,
    const std::vector<int>& gears, bool local_time,
    ObstacleKeys& active,
    PlanningClock::time_point deadline) {
  const auto began = PlanningClock::now();
  const ObstacleIndex index(scene);
  const bool soft = config.collision_formulation == CollisionFormulation::MinimumPenetration;
  const bool cumulative = !soft && config.obstacle_mode == ObstacleConstraintMode::Cumulative;
  bool full = soft || config.obstacle_mode == ObstacleConstraintMode::Full;
  bool trusted = cumulative;
  const double separation = std::max(10.0 * config.tolerance, config.minimum_clearance);
  const double acceptance = separation - 2.0 * config.tolerance;

  const std::size_t full_count = (warm.size() - 1) * scene.obstacles().size();
  bool fallback = false;
  active.insert(required_keys.begin(), required_keys.end());
  Trajectory guess = warm;
  NlpWarmStart previous;
  double screening_seconds = 0.0, check_seconds = 0.0;
  auto screening_start = began;
  std::size_t additions = 0;
  std::vector<ObstacleRoundReport> rounds;
  OptimizationResult result;

  const auto finish = [&] {
    result.full_obstacle_pairs = full_count;
    result.added_obstacle_pairs = additions;
    result.screening_seconds = screening_seconds;
    result.node_check_seconds = check_seconds;
    result.obstacle_rounds = std::move(rounds);
    if (!result.success) {
      result.trajectory.clear();
      result.collision_free_at_knots = false;
    }
    return result;
  };

  while (PlanningClock::now() < deadline) {
    std::size_t seed_conflicts = 0;
    if (full) {
      for (std::size_t k = 0; k + 1 < warm.size() && PlanningClock::now() < deadline; ++k)
        for (std::size_t j = 0; j < scene.obstacles().size(); ++j) active.emplace(k, j);
    } else {
      seed_conflicts = SeedKeys(scene, index, guess, vehicle, config, trusted, separation,
                               deadline, active);
    }
    screening_seconds += SecondsSince(screening_start);
    if (PlanningClock::now() >= deadline) break;

    auto solved = SolveObca(scene, guess, start, vehicle, config, active, nominal_steps, required_keys,
                            gears, local_time,
                            trusted ? &guess : nullptr,
                            previous.step > 0.0 ? &previous : nullptr, deadline);
    solved.report.fallback = fallback;
    solved.report.reference_conflicts = seed_conflicts;
    solved.report.full_pairs = full_count;
    rounds.push_back(solved.report);
    result = std::move(solved.result);
    const bool feasible = !result.trajectory.empty() &&
                          result.max_constraint_violation <= 2.0 * config.tolerance;
    NodeCheck check;
    if (feasible) {
      const auto check_start = PlanningClock::now();
      check = CheckNodes(scene, index, result.trajectory, vehicle,
                         separation + config.activation_distance, soft, cumulative && !full,
                         deadline);
      check_seconds += SecondsSince(check_start);
      result.minimum_signed_distance = check.minimum;
      result.collision_free_at_knots = !check.timed_out && check.minimum > 0.0;
      result.success = !check.timed_out && (soft || check.minimum >= acceptance);
      if (result.success) {
        result.message = soft ? "OBCA minimum-penetration problem solved"
                              : "OBCA converged with clearance at every trajectory knot";
        return finish();
      }
      result.message = check.timed_out ? "OBCA deadline reached during node verification"
                                      : "OBCA solution violated whole-vehicle node clearance";
    } else if (result.message.empty()) {
      result.message = "OBCA solution failed NLP feasibility checks";
    }
    if (!cumulative || full || PlanningClock::now() >= deadline) return finish();

    screening_start = PlanningClock::now();
    if (feasible) {
      const auto prior_count = active.size();
      Propagate(check.close, result.trajectory, config.propagation_time, active);
      additions += active.size() - prior_count;
      if (active.size() > prior_count && rounds.size() < static_cast<std::size_t>(config.max_sparse_rounds)
          && active.size() < 0.7 * full_count) {
        guess = std::move(result.trajectory);
        previous = std::move(solved.warm);
        continue;
      }
    } else if (trusted && rounds.size() < static_cast<std::size_t>(config.max_sparse_rounds)) {
      // A failed local solve may have been limited by the box. Drop the box,
      // keep its keys, and perform a new independent verification after solving.
      trusted = false;
      previous = {};
      guess = warm;
      continue;
    }

    fallback = full = true;
    trusted = false;
    previous = {};
    guess = warm;
  }

  result.message = "OBCA deadline reached";
  return finish();
}

}  // namespace planning_control::self_h_obca::detail
