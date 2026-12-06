#pragma once

#include "planning_control/self_h_obca/scene.hpp"

#include <memory>

namespace planning_control::self_h_obca {

struct HybridAStarConfig {
  double xy_resolution = 0.3;
  double heading_resolution = 5.0 * kPi / 180.0;
  double motion_resolution = 0.1;
  int steering_samples = 5;  // Odd count including zero and the two limits.
  double reverse_cost = 1.2; // Multiplier on arc length in reverse.
  double switchback_cost = 10.0;
  double steering_cost = 0.1;
  double steering_change_cost = 10.0;
  std::size_t max_expansions = 100000;
  bool sample_obstacle_boundaries = true;  // The CDC experiment uses 0.1 m samples.
};

struct GuideCandidate {
  PlanResult guide;
  double travel_seconds = 0.0;
  double clearance = kInfinity;
  std::size_t bottleneck = std::numeric_limits<std::size_t>::max();
  Pose2d bottleneck_pose;
  bool reverse_entry = false;
  std::vector<int> gears;
  std::vector<int> corridor;
  std::vector<Pose2d> switches;
};

class GuideSearch {
 public:
  ~GuideSearch();
  GuideSearch(GuideSearch&&) noexcept;
  GuideSearch& operator=(GuideSearch&&) noexcept;

  // Resume the same frontier, including untried connections at the last node.
  // The scene must outlive this search.
  std::optional<GuideCandidate> next(PlanningClock::time_point deadline);
  std::optional<GuideCandidate> nextFromGoal(PlanningClock::time_point deadline);
  std::size_t expandedNodes() const;
  const std::string& message() const;

 private:
  friend class HybridAStar;
  struct State;
  explicit GuideSearch(std::unique_ptr<State> state);
  std::unique_ptr<State> state_;
};

class HybridAStar {
 public:
  HybridAStar(VehicleParameters vehicle = WithTpcapCompetitionLimits(), HybridAStarConfig config = {});
  PlanResult plan(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                  PlanningClock::time_point deadline = PlanningClock::time_point::max()) const;
  GuideSearch beginGuideSearch(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                              PlanningClock::time_point deadline) const;

 private:
  VehicleParameters vehicle_;
  HybridAStarConfig config_;
};

}  // namespace planning_control::self_h_obca
