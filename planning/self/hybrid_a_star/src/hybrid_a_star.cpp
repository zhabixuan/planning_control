#include "planning_control/hybrid_a_star.hpp"

#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/ReedsSheppStateSpace.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace planning_control {
namespace {

struct Key {
  int x = 0, y = 0, theta = 0;
  bool operator==(const Key& rhs) const {
    return x == rhs.x && y == rhs.y && theta == rhs.theta;
  }
};

struct KeyHash {
  std::size_t operator()(const Key& k) const {
    std::size_t seed = static_cast<std::size_t>(k.x) * 73856093u;
    seed ^= static_cast<std::size_t>(k.y) * 19349663u;
    seed ^= static_cast<std::size_t>(k.theta) * 83492791u;
    return seed;
  }
};

struct Node {
  Pose2d pose;
  double g = kInfinity, h = kInfinity;
  double steering = 0.0;
  int direction = 1;
  bool closed = false;
  std::shared_ptr<Node> parent;
  Key key;
};

struct QueueItem {
  double f;
  std::uint64_t serial;
  std::shared_ptr<Node> node;
  bool operator<(const QueueItem& rhs) const {
    return f > rhs.f || (f == rhs.f && serial > rhs.serial);
  }
};

Key MakeKey(const Pose2d& p, const OccupancyGrid& map,
            const HybridAStarConfig& c) {
  const int heading_bins = std::max(1, static_cast<int>(std::ceil(2.0 * kPi / c.theta_resolution)));
  int heading = static_cast<int>(std::floor((NormalizeAngle(p.theta) + kPi) / c.theta_resolution));
  heading = std::clamp(heading, 0, heading_bins - 1);
  return {static_cast<int>(std::floor((p.x - map.origin_x()) / c.xy_resolution)),
          static_cast<int>(std::floor((p.y - map.origin_y()) / c.xy_resolution)), heading};
}

std::vector<Pose2d> Simulate(const Pose2d& start, int direction, double steering,
                             const VehicleParameters& vehicle,
                             const HybridAStarConfig& config) {
  const int n = std::max(1, static_cast<int>(std::ceil(
      config.primitive_length / config.integration_step)));
  const double ds = direction * config.primitive_length / static_cast<double>(n);
  std::vector<Pose2d> result;
  result.reserve(static_cast<std::size_t>(n));
  Pose2d pose = start;
  for (int i = 0; i < n; ++i) {
    // Exact constant-curvature bicycle integration.
    const double curvature = std::tan(steering) / vehicle.wheelbase;
    if (std::abs(curvature) < 1e-10) {
      pose.x += ds * std::cos(pose.theta);
      pose.y += ds * std::sin(pose.theta);
    } else {
      const double next_theta = pose.theta + ds * curvature;
      pose.x += (std::sin(next_theta) - std::sin(pose.theta)) / curvature;
      pose.y += (-std::cos(next_theta) + std::cos(pose.theta)) / curvature;
      pose.theta = NormalizeAngle(next_theta);
    }
    result.push_back(pose);
  }
  return result;
}

std::vector<Pose2d> ReedsSheppPath(const Pose2d& start, const Pose2d& goal,
                                   double radius, double step) {
  namespace ob = ompl::base;
  auto space = std::make_shared<ob::ReedsSheppStateSpace>(radius);
  ob::ScopedState<ob::SE2StateSpace> s(space), g(space);
  s[0] = start.x; s[1] = start.y; s[2] = start.theta;
  g[0] = goal.x; g[1] = goal.y; g[2] = goal.theta;
  auto path = space->reedsShepp(s.get(), g.get());
  const int count = std::max(1, static_cast<int>(std::ceil(path.length() / step)));
  ob::ScopedState<> state(space);
  bool first_time = true;
  std::vector<Pose2d> out;
  out.reserve(static_cast<std::size_t>(count));
  for (int i = 1; i <= count; ++i) {
    space->interpolate(s.get(), g.get(), static_cast<double>(i) / count,
                       first_time, path, state.get());
    out.push_back({state[0], state[1], NormalizeAngle(state[2])});
  }
  return out;
}

std::vector<std::shared_ptr<Node>> NodeChain(std::shared_ptr<Node> node) {
  std::vector<std::shared_ptr<Node>> chain;
  while (node) { chain.push_back(node); node = node->parent; }
  std::reverse(chain.begin(), chain.end());
  return chain;
}

void AppendPrimitivePath(const std::vector<std::shared_ptr<Node>>& chain,
                         const VehicleParameters& vehicle,
                         const HybridAStarConfig& config,
                         std::vector<Pose2d>* path, std::vector<int>* directions) {
  if (chain.empty()) return;
  path->push_back(chain.front()->pose);
  directions->push_back(chain.size() > 1 ? chain[1]->direction : 1);
  for (std::size_t i = 1; i < chain.size(); ++i) {
    auto segment = Simulate(chain[i - 1]->pose, chain[i]->direction,
                            chain[i]->steering, vehicle, config);
    for (const auto& pose : segment) {
      path->push_back(pose);
      directions->push_back(chain[i]->direction);
    }
  }
}

std::vector<double> BuildHolonomicHeuristic(const OccupancyGrid& map,
                                            const Pose2d& goal,
                                            double inflation, PlanningClock::time_point deadline) {
  const int w = static_cast<int>(map.width()), h = static_cast<int>(map.height());
  std::vector<double> cost(static_cast<std::size_t>(w * h), kInfinity);
  int gx = 0, gy = 0;
  if (!map.worldToGrid(goal.x, goal.y, &gx, &gy)) return cost;
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  cost[static_cast<std::size_t>(gy * w + gx)] = 0.0;
  open.emplace(0.0, gy * w + gx);
  constexpr int dx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
  constexpr int dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
  while (!open.empty() && PlanningClock::now() < deadline) {
    const auto [c, index] = open.top(); open.pop();
    if (c != cost[static_cast<std::size_t>(index)]) continue;
    const int x = index % w, y = index / w;
    for (int i = 0; i < 8; ++i) {
      const int nx = x + dx[i], ny = y + dy[i];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const Pose2d p = map.gridCenter(nx, ny);
      if (map.discCollision(p.x, p.y, inflation)) continue;
      const double nc = c + map.resolution() * (i % 2 == 0 ? 1.0 : std::sqrt(2.0));
      const int ni = ny * w + nx;
      if (nc < cost[static_cast<std::size_t>(ni)]) {
        cost[static_cast<std::size_t>(ni)] = nc;
        open.emplace(nc, ni);
      }
    }
  }
  return cost;
}

double DirectionFromMotion(const Pose2d& a, const Pose2d& b) {
  return (b.x - a.x) * std::cos(a.theta) + (b.y - a.y) * std::sin(a.theta);
}

}  // namespace

HybridAStar::HybridAStar(const OccupancyGrid& map, VehicleParameters vehicle,
                         HybridAStarConfig config)
    : map_(map), vehicle_(vehicle), config_(config) {}

PlanResult HybridAStar::plan(const Pose2d& start, const Pose2d& goal,
                             PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  PlanResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Hybrid A* deadline reached";
    return result;
  }
  const auto collides = [&](const Pose2d& p) {
    if (config_.use_hybrid_geometry) {
      if (!map_.vehicleCollision(p, vehicle_)) return false;
      const bool rectangle_collision = map_.vehicleRectangleCollision(p, vehicle_);
      if (!rectangle_collision) ++result.two_disc_false_positive_checks;
      return rectangle_collision;
    }
    return config_.use_two_disc_collision
        ? map_.vehicleCollision(p, vehicle_)
        : map_.vehicleRectangleCollision(p, vehicle_);
  };
  const bool start_collision = collides(start);
  const bool goal_collision = collides(goal);
  if (start_collision || goal_collision) {
    if (start_collision && goal_collision)
      result.message = "start and goal rectangles are in collision";
    else if (start_collision)
      result.message = "start rectangle is in collision";
    else
      result.message = "goal rectangle is in collision";
    return result;
  }
  // The non-holonomic collision check is applied to every primitive.  The 2-D
  // heuristic itself follows the reference implementation and uses only the
  // obstacle grid, preserving reachability through parking-width passages.
  const auto h2d = BuildHolonomicHeuristic(map_, goal, 0.0, deadline);
  auto heuristic = [&](const Pose2d& p) {
    int ix = 0, iy = 0;
    if (!map_.worldToGrid(p.x, p.y, &ix, &iy)) return kInfinity;
    const double grid_h = h2d[static_cast<std::size_t>(iy) * map_.width() + static_cast<std::size_t>(ix)];
    const double radius = vehicle_.wheelbase / std::tan(vehicle_.max_steering);
    const auto rs = ReedsSheppPath(p, goal, radius, config_.primitive_length);
    double rs_length = 0.0;
    Pose2d previous = p;
    for (const auto& q : rs) { rs_length += std::hypot(q.x - previous.x, q.y - previous.y); previous = q; }
    return std::max(grid_h, rs_length);
  };

  std::priority_queue<QueueItem> open;
  std::unordered_map<Key, std::shared_ptr<Node>, KeyHash> nodes;
  auto root = std::make_shared<Node>();
  root->pose = start; root->g = 0.0; root->h = heuristic(start); root->key = MakeKey(start, map_, config_);
  nodes[root->key] = root;
  std::uint64_t serial = 0;
  open.push({root->g + config_.heuristic_weight * root->h, serial++, root});
  std::shared_ptr<Node> terminal;
  std::vector<Pose2d> shot;
  const int samples = std::max(3, config_.steering_samples);

  while (!open.empty() && result.expanded_nodes < config_.max_expansions &&
         PlanningClock::now() < deadline) {
    auto current = open.top().node; open.pop();
    if (current->closed) continue;
    current->closed = true;
    ++result.expanded_nodes;
    const double distance = std::hypot(current->pose.x - goal.x, current->pose.y - goal.y);
    const bool try_shot = distance < 8.0 ||
        (config_.analytic_expansion_period > 0 &&
         result.expanded_nodes % static_cast<std::size_t>(config_.analytic_expansion_period) == 0);
    if (try_shot) {
      const double radius = vehicle_.wheelbase / std::tan(vehicle_.max_steering);
      auto candidate = ReedsSheppPath(current->pose, goal, radius, config_.integration_step);
      if (std::all_of(candidate.begin(), candidate.end(),
                      [&](const Pose2d& p) { return !collides(p); })) {
        terminal = current; shot = std::move(candidate); break;
      }
    }

    for (int direction : {1, -1}) {
      for (int si = 0; si < samples; ++si) {
        const double steering = -vehicle_.max_steering +
            2.0 * vehicle_.max_steering * static_cast<double>(si) / (samples - 1);
        auto primitive = Simulate(current->pose, direction, steering, vehicle_, config_);
        if (std::any_of(primitive.begin(), primitive.end(),
                        [&](const Pose2d& p) { return collides(p); })) continue;
        const Pose2d next_pose = primitive.back();
        const Key key = MakeKey(next_pose, map_, config_);
        const double travel = config_.primitive_length *
            (direction > 0 ? config_.forward_penalty : config_.reverse_penalty);
        const double transition = travel + config_.steering_penalty * std::abs(steering) +
            config_.steering_change_penalty * std::abs(steering - current->steering) +
            (direction != current->direction ? config_.gear_change_penalty : 0.0);
        const double new_g = current->g + transition;
        auto it = nodes.find(key);
        if (it != nodes.end() && (it->second->closed || new_g >= it->second->g)) continue;
        std::shared_ptr<Node> next;
        if (it == nodes.end()) {
          next = std::make_shared<Node>(); next->key = key; nodes.emplace(key, next);
        } else next = it->second;
        next->pose = next_pose; next->g = new_g; next->h = heuristic(next_pose);
        next->steering = steering; next->direction = direction; next->parent = current;
        open.push({new_g + config_.heuristic_weight * next->h, serial++, next});
      }
    }
  }

  if (!terminal) {
    result.message = PlanningClock::now() >= deadline ? "Hybrid A* deadline reached"
                                                      : "Hybrid A* exhausted its search budget";
    return result;
  }
  AppendPrimitivePath(NodeChain(terminal), vehicle_, config_, &result.path, &result.directions);
  Pose2d previous = result.path.back();
  for (const auto& p : shot) {
    result.path.push_back(p);
    result.directions.push_back(DirectionFromMotion(previous, p) >= 0.0 ? 1 : -1);
    previous = p;
  }
  if (PlanningClock::now() >= deadline) {
    result.path.clear();
    result.directions.clear();
    result.message = "Hybrid A* deadline reached";
    return result;
  }
  result.success = true;
  result.cost = terminal->g;
  result.message = "Hybrid A* path";
  return result;
}

}  // namespace planning_control
