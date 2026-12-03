#include "planning_control/tpckc/hybrid_a_star.hpp"

#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/ReedsSheppStateSpace.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <queue>
#include <unordered_map>
#include <utility>

namespace planning_control::tpckc {
namespace {

namespace ob = ompl::base;
using ReedsShepp = ob::ReedsSheppStateSpace;

struct Key {
  int x, y, heading, gear;
  bool operator==(const Key& b) const {
    return x == b.x && y == b.y && heading == b.heading && gear == b.gear;
  }
};

struct KeyHash {
  std::size_t operator()(const Key& a) const {
    return (std::size_t(a.x) * 73856093u) ^ (std::size_t(a.y) * 19349663u) ^
        (std::size_t(a.heading) * 83492791u) ^ std::size_t(a.gear > 0);
  }
};

struct Node {
  Pose2d pose;
  double cost, curvature;
  int gear;
  std::size_t parent;
};

Pose2d Integrate(Pose2d pose, double distance, double curvature) {
  if (curvature == 0.0) {
    pose.x += distance * std::cos(pose.theta);
    pose.y += distance * std::sin(pose.theta);
  } else {
    const double heading = pose.theta + distance * curvature;
    pose.x += (std::sin(heading) - std::sin(pose.theta)) / curvature;
    pose.y += (std::cos(pose.theta) - std::cos(heading)) / curvature;
    pose.theta = std::remainder(heading, 2.0 * kPi);
  }
  return pose;
}

template <class Visitor>
bool SampleArc(Pose2d start, double distance, double curvature, double step, Visitor visit) {
  const int n = static_cast<int>(std::ceil(std::abs(distance) / step));
  for (int i = 1; i <= n; ++i)
    if (!visit(Integrate(start, distance * i / n, curvature))) return false;
  return true;
}

class HolonomicHeuristic {
 public:
  HolonomicHeuristic(const Scene& scene, const Pose2d& goal, double resolution,
                     PlanningClock::time_point deadline)
      : bounds_(scene.searchBounds()), resolution_(resolution),
        width_(static_cast<int>(std::ceil((bounds_.xmax - bounds_.xmin) / resolution))),
        height_(static_cast<int>(std::ceil((bounds_.ymax - bounds_.ymin) / resolution))),
        distance_(std::size_t(width_) * height_, kInfinity) {
    std::vector<bool> blocked(distance_.size());
    for (int y = 0; y < height_ && PlanningClock::now() < deadline; ++y)
      for (int x = 0; x < width_; ++x)
        blocked[index(x, y)] = scene.occupied({bounds_.xmin + (x + 0.5) * resolution_,
                                                bounds_.ymin + (y + 0.5) * resolution_});

    using Item = std::pair<double, std::size_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const auto [gx, gy] = cell(goal);
    const auto goal_index = index(gx, gy);
    distance_[goal_index] = 0.0;
    open.emplace(0.0, goal_index);
    while (!open.empty() && PlanningClock::now() < deadline) {
      const auto [distance, id] = open.top();
      open.pop();
      if (distance != distance_[id]) continue;
      const int x = id % width_, y = id / width_;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if ((dx == 0 && dy == 0) || nx < 0 || nx >= width_ || ny < 0 || ny >= height_) continue;
          const auto next = index(nx, ny);
          const double candidate = distance + resolution_ * (dx && dy ? std::sqrt(2.0) : 1.0);
          if (blocked[next] || candidate >= distance_[next]) continue;
          distance_[next] = candidate;
          open.emplace(candidate, next);
        }
      }
    }
  }

  std::pair<int, int> cell(const Pose2d& p) const {
    return {std::min(width_ - 1, int((p.x - bounds_.xmin) / resolution_)),
            std::min(height_ - 1, int((p.y - bounds_.ymin) / resolution_))};
  }

  double operator()(const Pose2d& p) const {
    const auto [x, y] = cell(p);
    const auto d = distance_[index(x, y)];
    return d < kInfinity ? d : 0.0;  // A narrow opening can be missed by the 2D grid.
  }

 private:
  std::size_t index(int x, int y) const { return std::size_t(y) * width_ + x; }

  AxisAlignedBox bounds_;
  double resolution_;
  int width_, height_;
  std::vector<double> distance_;
};

}  // namespace

HybridAStar::HybridAStar(VehicleParameters vehicle, HybridAStarConfig config)
    : vehicle_(vehicle), config_(config) {
  const auto positive = [](double x) { return x > 0.0 && std::isfinite(x); };
  if (!(positive(vehicle.wheelbase) && positive(vehicle.width) &&
        vehicle.front_overhang >= 0.0 && std::isfinite(vehicle.front_overhang) &&
        vehicle.rear_overhang >= 0.0 && std::isfinite(vehicle.rear_overhang) &&
        vehicle.max_steering > 0.0 && vehicle.max_steering < kPi / 2.0 &&
        positive(config.xy_resolution) && positive(config.heading_resolution) &&
        positive(config.primitive_length) && positive(config.collision_step) &&
        config.reverse_penalty >= 1.0 && config.gear_change_penalty >= 0.0 &&
        std::isfinite(config.reverse_penalty) && std::isfinite(config.gear_change_penalty) &&
        config.max_expansions > 0))
    throw std::invalid_argument("invalid TPCKC Hybrid A* configuration");
}

PlanResult HybridAStar::plan(const Scene& world, const Pose2d& world_start,
                             const Pose2d& world_goal,
                             PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  PlanResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Hybrid A* deadline reached";
    return result;
  }
  const auto& bounds = world.searchBounds();
  if (!bounds.contains(world_start.x, world_start.y) || !bounds.contains(world_goal.x, world_goal.y)) {
    result.message = "TPCKC start or goal is outside the search window";
    return result;
  }
  const Point origin = PlanningOrigin(world_start);
  const Scene scene = world.relativeTo(origin);
  const Pose2d start{world_start.x - origin.x, world_start.y - origin.y, world_start.theta};
  const Pose2d goal{world_goal.x - origin.x, world_goal.y - origin.y, world_goal.theta};
  const auto free = [&](const Pose2d& p) {
    return PlanningClock::now() < deadline && std::isfinite(p.theta) && scene.searchBounds().contains(p.x, p.y) &&
        !scene.overlapsVehicle(p, vehicle_);
  };
  if (!free(start) || !free(goal)) {
    result.message = "TPCKC start or goal is obstructed or outside the search window";
    return result;
  }

  const HolonomicHeuristic holonomic(scene, goal, config_.xy_resolution, deadline);
  const double max_curvature = std::tan(vehicle_.max_steering) / vehicle_.wheelbase;
  const auto space = std::make_shared<ReedsShepp>(1.0 / max_curvature);
  ob::ScopedState<ob::SE2StateSpace> from(space), to(space);
  to[0] = goal.x; to[1] = goal.y; to[2] = std::remainder(goal.theta, 2.0 * kPi);
  const auto reeds_shepp = [&](const Pose2d& p) {
    from[0] = p.x; from[1] = p.y; from[2] = std::remainder(p.theta, 2.0 * kPi);
    return space->reedsShepp(from.get(), to.get());
  };
  const auto heuristic = [&](const Pose2d& p) {
    return std::max(holonomic(p), reeds_shepp(p).length() / max_curvature);
  };
  const auto key = [&](const Pose2d& p, int gear) {
    const auto [x, y] = holonomic.cell(p);
    double heading = std::remainder(p.theta, 2.0 * kPi) + kPi;
    if (heading >= 2.0 * kPi) heading = 0.0;
    return Key{x, y, static_cast<int>(std::floor(heading / config_.heading_resolution)), gear};
  };
  const auto edge_cost = [&](double length, int gear, int previous_gear) {
    return length * (gear < 0 ? config_.reverse_penalty : 1.0) +
        (previous_gear != 0 && gear != previous_gear ? config_.gear_change_penalty : 0.0);
  };

  using QueueItem = std::pair<double, std::size_t>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> open;
  std::vector<Node> nodes{{start, 0.0, 0.0, 0, 0}};
  std::unordered_map<Key, std::size_t, KeyHash> best;
  best.emplace(key(start, 0), 0);
  open.emplace(heuristic(start), 0);
  while (!open.empty() && result.expanded_nodes < config_.max_expansions &&
         PlanningClock::now() < deadline) {
    const auto [score, id] = open.top();
    open.pop();
    const auto current = nodes[id];
    if (best.at(key(current.pose, current.gear)) != id) continue;
    ++result.expanded_nodes;

    // Dolgov et al. §2.2: try the analytic connection more often near the goal.
    const double h = score - current.cost;
    const auto period = 1 + static_cast<std::size_t>(std::min(h / 4.0, 40.0));
    if (id == 0 || result.expanded_nodes % period == 0) {
      const auto shot = reeds_shepp(current.pose);
      std::vector<Pose2d> path;
      std::vector<int> gears;
      Pose2d pose = current.pose;
      int previous_gear = current.gear;
      double cost = current.cost;
      bool clear = true;
      for (int i = 0; i < 5 && clear; ++i) {
        const double length = shot.length_[i] / max_curvature;
        if (std::abs(length) < 1e-10) continue;
        const int gear = length > 0.0 ? 1 : -1;
        double curvature = 0.0;
        if (shot.type_[i] == ReedsShepp::RS_LEFT) curvature = max_curvature;
        if (shot.type_[i] == ReedsShepp::RS_RIGHT) curvature = -max_curvature;
        clear = SampleArc(pose, length, curvature, config_.collision_step, [&](const Pose2d& p) {
          if (!free(p)) return false;
          path.push_back(p);
          gears.push_back(gear);
          return true;
        });
        if (!clear) break;
        pose = path.back();
        cost += edge_cost(std::abs(length), gear, previous_gear);
        previous_gear = gear;
      }
      if (clear) {
        std::vector<std::size_t> chain;
        for (auto node = id; node != 0; node = nodes[node].parent) chain.push_back(node);
        result.path.push_back(start);
        result.directions.push_back(1);
        for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
          const auto& child = nodes[*it];
          SampleArc(nodes[child.parent].pose, child.gear * config_.primitive_length,
                    child.curvature, config_.collision_step, [&](const Pose2d& p) {
            result.path.push_back(p);
            result.directions.push_back(child.gear);
            return true;
          });
        }
        result.path.insert(result.path.end(), path.begin(), path.end());
        result.directions.insert(result.directions.end(), gears.begin(), gears.end());
        for (auto& p : result.path) {
          p.x += origin.x;
          p.y += origin.y;
        }
        if (result.path.size() > 1) {
          result.path.back() = world_goal;
          result.directions.front() = result.directions[1];
        }
        if (PlanningClock::now() >= deadline) {
          result.path.clear();
          result.directions.clear();
          result.message = "Hybrid A* deadline reached";
          return result;
        }
        result.success = true;
        result.cost = cost;
        result.message = "TPCKC Hybrid A* path";
        return result;
      }
    }

    for (const int gear : {1, -1}) {
      for (const double curvature : {-max_curvature, 0.0, max_curvature}) {
        const double travel = gear * config_.primitive_length;
        if (!SampleArc(current.pose, travel, curvature, config_.collision_step, free)) continue;
        const auto pose = Integrate(current.pose, travel, curvature);
        const auto next_key = key(pose, gear);
        const double cost = current.cost + edge_cost(config_.primitive_length, gear, current.gear);
        const auto old = best.find(next_key);
        if (old != best.end() && nodes[old->second].cost <= cost) continue;
        const auto index = nodes.size();
        best[next_key] = index;
        nodes.push_back({pose, cost, curvature, gear, id});
        open.emplace(cost + heuristic(pose), index);
      }
    }
  }
  result.message = PlanningClock::now() >= deadline ? "Hybrid A* deadline reached"
                                                    : "TPCKC Hybrid A* exhausted the search";
  return result;
}

}  // namespace planning_control::tpckc
