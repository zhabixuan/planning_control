#include "planning_control/self_h_obca/parking_planner.hpp"

#include "../trajectory_smooth/src/obca_internal.hpp"
#include "geometry.hpp"

#include <tuple>

namespace planning_control::self_h_obca {
namespace {

constexpr auto kSearchBudget = std::chrono::seconds(5);
constexpr auto kBackupSearchBudget = std::chrono::milliseconds(450);
constexpr auto kReverseSearchBudget = std::chrono::milliseconds(750);
constexpr std::size_t kMaxGuides = 3;
constexpr auto kUnknownObstacle = std::numeric_limits<std::size_t>::max();

double Seconds(PlanningClock::duration duration) {
  return std::chrono::duration<double>(duration).count();
}

std::size_t WitnessObstacle(const OptimizationResult& result) {
  // The latest replay is preferred. If a refined NLP failed, retain the
  // obstacle that triggered refinement rather than treating it as a seed failure.
  for (const auto* witnesses : {&result.replay.witnesses, &result.initial_witnesses}) {
    if (witnesses->empty()) continue;
    auto witness = std::min_element(witnesses->begin(), witnesses->end(), [](const auto& a, const auto& b) {
      return std::make_tuple(a.obstacle == kUnknownObstacle, a.status != SweepStatus::Collision,
                             a.clearance) <
             std::make_tuple(b.obstacle == kUnknownObstacle, b.status != SweepStatus::Collision,
                             b.clearance);
    });
    if (witness->obstacle != kUnknownObstacle) return witness->obstacle;
  }
  return kUnknownObstacle;
}

double DistanceToWitness(const GuideCandidate& candidate, const ConvexObstacle& obstacle,
                         const VehicleParameters& vehicle, PlanningClock::time_point deadline) {
  double distance = 1.0;
  for (const auto& pose : candidate.guide.path) {
    if (PlanningClock::now() >= deadline) return 0.0;
    distance = std::min(distance, detail::Clearance(detail::VehicleRectangle(pose, vehicle), obstacle));
  }
  return distance;
}

double GeometryScore(const GuideCandidate& guide) {
  return guide.travel_seconds + 1.5 * guide.switches.size() +
         4.0 * (0.15 - std::min(0.15, guide.clearance));
}

}  // namespace

ParkingPlanner::ParkingPlanner(VehicleParameters vehicle, HybridAStarConfig search,
                               TrajectoryOptimizerConfig optimization, GuideStrategy strategy)
    : vehicle_(vehicle), optimization_(optimization),
      strategy_(optimization.mesh_mode == MeshMode::Adaptive &&
                        optimization.collision_formulation != CollisionFormulation::MinimumPenetration
                    ? strategy : GuideStrategy::LegacySingle),
      search_(vehicle, search), optimizer_(vehicle, optimization) {
  if (optimization.obstacle_mode == ObstacleConstraintMode::Cumulative &&
      optimization.collision_formulation != CollisionFormulation::MinimumPenetration &&
      optimization.downsample_stride > 1) {
    --optimization.downsample_stride;
    denser_optimizer_.emplace(vehicle, optimization);
  }
}

ParkingPlanner ParkingPlanner::ForPaper(TrajectoryOptimizerConfig config) {
  return ParkingPlanner(PaperVehicle(config.paper), {}, config, GuideStrategy::LegacySingle);
}

void ParkingPlanner::optimizeGuide(ParkingPlan& plan, const Scene& scene, const TrajectoryPoint& start,
                                   const TrajectoryPoint& goal, PlanningClock::time_point deadline) const {
  plan.optimized = optimizer_.optimize(scene, plan.coarse, start, goal, deadline);
  if (!plan.optimized.success && denser_optimizer_ && !plan.optimized.obstacle_rounds.empty() &&
      PlanningClock::now() < deadline) {
    // Retry the same guide and nominal step configuration. A denser seed
    // can resolve tight maneuvers that failed on the first mesh.
    plan.retried_with_denser_guide = true;
    auto recovered = denser_optimizer_->optimize(scene, plan.coarse, start, goal, deadline);
    if (recovered.success) {
      recovered.obstacle_rounds.insert(recovered.obstacle_rounds.begin(),
          plan.optimized.obstacle_rounds.begin(), plan.optimized.obstacle_rounds.end());
      recovered.temporal_retries += plan.optimized.temporal_retries;
      recovered.screening_seconds += plan.optimized.screening_seconds;
      recovered.node_check_seconds += plan.optimized.node_check_seconds;
      plan.optimized = std::move(recovered);
    } else {
      plan.optimized.obstacle_rounds.insert(plan.optimized.obstacle_rounds.end(),
          recovered.obstacle_rounds.begin(), recovered.obstacle_rounds.end());
      plan.optimized.temporal_retries += recovered.temporal_retries;
      plan.optimized.screening_seconds += recovered.screening_seconds;
      plan.optimized.node_check_seconds += recovered.node_check_seconds;
    }
  }
}

ParkingPlan ParkingPlanner::plan(const Scene& scene, const TrajectoryPoint& start,
                                 const TrajectoryPoint& goal, PlanningClock::time_point deadline) const {
  const auto began = PlanningClock::now();
  deadline = CapPlanningDeadline(deadline);
  ParkingPlan plan;
  if (strategy_ == GuideStrategy::LegacySingle) {
    plan.coarse = search_.plan(scene, start.pose(), goal.pose(), deadline);
    plan.search_seconds = Seconds(PlanningClock::now() - began);
    plan.search_message = plan.coarse.message;
    if (plan.coarse.success) {
      optimizeGuide(plan, scene, start, goal, deadline);
      if (plan.optimized.success && plan.optimized.replay.success && PlanningClock::now() <= deadline) {
        plan.delivered_candidate = plan.delivered_attempt = 1;
        plan.first_delivery_seconds = Seconds(PlanningClock::now() - began);
      }
    } else {
      plan.optimized.message = plan.coarse.message;
    }
    return plan;
  }

  const bool feedback = strategy_ == GuideStrategy::BackendFeedback;
  const bool multiple = strategy_ != GuideStrategy::LabeledSingle;
  const auto initial_cutoff = std::min(deadline, began + kSearchBudget);
  auto search = search_.beginGuideSearch(scene, start.pose(), goal.pose(), initial_cutoff);
  auto search_time = PlanningClock::now() - began;
  std::vector<GuideCandidate> candidates;
  const auto collect = [&](std::size_t count, PlanningClock::time_point cutoff, bool from_goal = false) {
    const auto entered = PlanningClock::now();
    cutoff = std::min({cutoff, deadline, entered + kSearchBudget - search_time});
    while (candidates.size() < count && PlanningClock::now() < cutoff) {
      auto found = from_goal ? search.nextFromGoal(cutoff) : search.next(cutoff);
      if (!found) break;
      GuideAttempt report;
      report.candidate = candidates.size() + 1;
      report.expanded_nodes = found->guide.expanded_nodes;
      report.reverse_entry = found->reverse_entry;
      report.gears = found->gears;
      report.corridor = found->corridor;
      report.switches = found->switches;
      report.guide_seconds = Seconds(search_time + PlanningClock::now() - entered);
      report.clearance = found->clearance;
      plan.guides.push_back(std::move(report));
      candidates.push_back(std::move(*found));
    }
    search_time += PlanningClock::now() - entered;
  };
  const auto collect_backups = [&] {
    collect(kMaxGuides, PlanningClock::now() + kBackupSearchBudget);
    if (candidates.size() < kMaxGuides)
      collect(kMaxGuides, PlanningClock::now() + kReverseSearchBudget, true);
  };

  collect(1, initial_cutoff);
  if (candidates.empty()) {
    plan.search_seconds = Seconds(search_time);
    plan.coarse.expanded_nodes = search.expandedNodes();
    plan.search_message = search.message().empty() ? "Hybrid A* search deadline reached" : search.message();
    plan.optimized.message = plan.coarse.message = plan.search_message;
    return plan;
  }
  if (strategy_ == GuideStrategy::GeometricOrder) collect_backups();

  std::size_t last = 0;
  for (std::size_t attempt = 1; attempt <= (multiple ? kMaxGuides : 1) &&
                                PlanningClock::now() < deadline; ++attempt) {
    const auto witness = feedback && attempt > 1 ? WitnessObstacle(plan.optimized) : kUnknownObstacle;
    const bool failed_time_seed = feedback && attempt > 1 &&
                                  plan.optimized.failure == OptimizationFailure::TimeSeed;
    const bool prefer_other_gear = feedback && attempt > 1 && witness == kUnknownObstacle;
    std::string reason = strategy_ == GuideStrategy::GeometricOrder ? "geometry_order" : "first_guide";
    if (feedback && attempt > 1) {
      collect_backups();
      reason = witness != kUnknownObstacle ? "avoid_sweep_witness" :
               failed_time_seed ? "change_gears_after_time_seed" : "change_gears_after_solve";
    }
    std::size_t best = candidates.size();
    std::tuple<bool, bool, double> best_score{true, true, kInfinity};
    const auto ranking_cutoff = std::min(deadline, PlanningClock::now() + std::chrono::milliseconds(120));
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (plan.guides[i].attempt != 0) continue;
      const auto& candidate = candidates[i];
      double geometry = GeometryScore(candidate);
      bool failed_preview = false;
      if (failed_time_seed && optimization_.warm_start_mode != WarmStartMode::Legacy &&
          PlanningClock::now() < ranking_cutoff) {
        const auto seed_cutoff = std::min(ranking_cutoff, PlanningClock::now() + std::chrono::milliseconds(50));
        const auto preview = detail::BuildTemporalSeed(scene, candidate.guide, start, goal,
                                                       vehicle_, optimization_, seed_cutoff);
        failed_preview = preview.knots.empty() && PlanningClock::now() < seed_cutoff;
      }
      if (witness < scene.obstacles().size()) {
        geometry += 12.0 * (1.0 - DistanceToWitness(candidate, scene.obstacles()[witness],
                                                   vehicle_, ranking_cutoff));
        if (candidate.corridor == candidates[last].corridor) geometry += 3.0;
      }
      const auto score = std::make_tuple(failed_preview,
          prefer_other_gear && candidate.gears == candidates[last].gears, geometry);
      if (score < best_score) {
        best_score = score;
        best = i;
      }
    }
    if (best == candidates.size() || PlanningClock::now() >= deadline) break;

    const auto solve_start = PlanningClock::now();
    const auto remaining = deadline - solve_start;
    auto cutoff = deadline;
    if (multiple && attempt == 1) cutoff = solve_start + remaining / 2;
    if (multiple && attempt == 2 && candidates.size() == kMaxGuides)
      cutoff = solve_start + remaining * 4 / 5;
    plan.coarse = candidates[best].guide;
    optimizeGuide(plan, scene, start, goal, cutoff);

    const auto ended = PlanningClock::now();
    auto& report = plan.guides[best];
    report.attempt = attempt;
    report.reason = std::move(reason);
    report.budget_seconds = Seconds(cutoff - solve_start);
    report.solve_seconds = Seconds(ended - solve_start);
    report.accepted = plan.optimized.success && plan.optimized.replay.success && ended <= deadline;
    report.failure = report.accepted ? OptimizationFailure::None : plan.optimized.failure;
    if (!report.accepted && report.failure == OptimizationFailure::None)
      report.failure = OptimizationFailure::Replay;
    report.obstacle = WitnessObstacle(plan.optimized);
    report.message = plan.optimized.message;
    last = best;

    if (report.accepted) {
      plan.delivered_candidate = best + 1;
      plan.delivered_attempt = attempt;
      plan.first_delivery_seconds = Seconds(ended - began);
      break;
    }
    // Never expose a failed or unverified alternative through the strict planner.
    plan.optimized.success = false;
    plan.optimized.trajectory.clear();
    if (report.failure == OptimizationFailure::Input) break;
  }
  if (plan.coarse.path.empty()) {
    plan.coarse = candidates.front().guide;
    plan.optimized.message = "Planning deadline reached before an optimization attempt";
  }
  plan.coarse.expanded_nodes = search.expandedNodes();
  plan.search_seconds = Seconds(search_time);
  plan.search_message = search.message().empty() ? plan.coarse.message : search.message();
  return plan;
}

}  // namespace planning_control::self_h_obca
