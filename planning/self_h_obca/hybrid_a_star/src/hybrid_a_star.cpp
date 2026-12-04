#include "planning_control/self_h_obca/hybrid_a_star.hpp"

#include "../../src/validation.hpp"
#include "reeds_shepp.hpp"

#include <cstdint>
#include <numeric>
#include <queue>
#include <unordered_map>
#include <utility>

namespace planning_control::self_h_obca {
namespace {

using detail::Advance;
constexpr double kTolerance = 1e-8;
using Cell = std::uint64_t;
using NodeId = std::size_t;
constexpr NodeId kNoParent = std::numeric_limits<NodeId>::max();
using Queue = std::priority_queue<std::pair<double, NodeId>,
                                  std::vector<std::pair<double, NodeId>>,
                                  std::greater<>>;

struct Grid {
  AxisAlignedBox bounds;
  double resolution;
  int width, height, headings;

  int xIndex(double x) const { return std::lround((x - bounds.xmin) / resolution); }
  int yIndex(double y) const { return std::lround((y - bounds.ymin) / resolution); }
  NodeId xyIndex(int x, int y) const { return static_cast<NodeId>(y) * width + x; }

  Cell cell(const Pose2d& p) const {
    const double yaw = std::remainder(p.theta, 2.0 * kPi);
    const auto bin = std::lround(yaw * headings / (2.0 * kPi)) + headings;
    return static_cast<Cell>(xyIndex(xIndex(p.x), yIndex(p.y))) * headings + bin % headings;
  }
};

struct Node {
  Pose2d pose;
  NodeId parent;
  double steering;
  double cost;
  int direction;
};

struct Samples {
  std::vector<Pose2d> poses;
  std::vector<int> directions;
};

struct Boundary {
  Point origin, tangent;
  double lower = -std::numeric_limits<double>::infinity();
  double upper = std::numeric_limits<double>::infinity();
};

struct ObstacleBoundary {
  AxisAlignedBox bounds;
  std::vector<Boundary> edges;
};

AxisAlignedBox BoundaryBounds(const ConvexObstacle& obstacle) {
  const auto& vertices = obstacle.polygonBoundary();
  if (vertices.empty()) {
    const double inf = std::numeric_limits<double>::infinity();
    return {-inf, inf, -inf, inf};
  }
  const auto& first = vertices.front();
  AxisAlignedBox bounds{first.x(), first.x(), first.y(), first.y()};
  for (const auto& vertex : vertices) {
    bounds.xmin = std::min(bounds.xmin, vertex.x());
    bounds.xmax = std::max(bounds.xmax, vertex.x());
    bounds.ymin = std::min(bounds.ymin, vertex.y());
    bounds.ymax = std::max(bounds.ymax, vertex.y());
  }
  return bounds;
}

bool ClipLine(double slope, double offset, double& lower, double& upper) {
  if (std::abs(slope) <= 1e-12) return offset >= -kTolerance;
  if (slope > 0.0) upper = std::min(upper, offset / slope);
  else lower = std::max(lower, offset / slope);
  return lower <= upper;
}

class SearchCollision {
 public:
  SearchCollision(const Scene& scene, const VehicleParameters& vehicle, bool sampled,
                  PlanningClock::time_point deadline)
      : scene_(scene), vehicle_(vehicle), sampled_(sampled), deadline_(deadline) {
    if (!sampled_) return;
    for (const auto& obstacle : scene.obstacles()) {
      auto& boundary = boundaries_.emplace_back(ObstacleBoundary{BoundaryBounds(obstacle), {}});
      for (const auto& face : obstacle.faces()) {
        if (PlanningClock::now() >= deadline_) return;
        Boundary edge{face.offset * face.normal, Point(-face.normal.y(), face.normal.x())};
        const auto& faces = obstacle.faces();
        const bool valid = std::all_of(faces.begin(), faces.end(), [&](const auto& other) {
          return ClipLine(other.normal.dot(edge.tangent), other.offset - other.normal.dot(edge.origin),
                          edge.lower, edge.upper);
        });
        if (valid) boundary.edges.push_back(edge);
      }
    }
  }

  bool blocked(const Pose2d& pose) const {
    if (PlanningClock::now() >= deadline_ || !scene_.searchBounds().contains(pose.x, pose.y)) return true;
    if (!sampled_) return scene_.overlapsVehicle(pose, vehicle_);

    const Point forward(std::cos(pose.theta), std::sin(pose.theta));
    const Point left(-forward.y(), forward.x());
    const Point center(pose.x, pose.y);
    const double front = vehicle_.wheelbase + vehicle_.front_overhang;
    const double width = vehicle_.width / 2.0;
    const Point front_center = center + front * forward;
    const Point rear_center = center - vehicle_.rear_overhang * forward;
    const Point half_width = width * left.cwiseAbs();
    const Point lower = front_center.cwiseMin(rear_center) - half_width;
    const Point upper = front_center.cwiseMax(rear_center) + half_width;
    // Disjoint boxes cannot contain a boundary sample in the rectangle.
    for (const auto& obstacle : boundaries_) {
      const auto& box = obstacle.bounds;
      if (box.xmax < lower.x() - kTolerance || box.xmin > upper.x() + kTolerance ||
          box.ymax < lower.y() - kTolerance || box.ymin > upper.y() + kTolerance)
        continue;
      for (const auto& edge : obstacle.edges)
        if (hitsEdge(edge, center, forward, left, front, width)) return true;
    }
    return false;
  }

 private:
  bool hitsEdge(const Boundary& edge, const Point& center, const Point& forward,
                const Point& left, double front, double width) const {
    constexpr double resolution = 0.1;
    const Point relative = edge.origin - center;
    const double x = forward.dot(relative), y = left.dot(relative);
    const double dx = forward.dot(edge.tangent), dy = left.dot(edge.tangent);
    double low = edge.lower, high = edge.upper;
    if (!ClipLine(dx, front - x, low, high) ||
        !ClipLine(-dx, vehicle_.rear_overhang + x, low, high) ||
        !ClipLine(dy, width - y, low, high) || !ClipLine(-dy, width + y, low, high))
      return false;
    if (low == edge.lower || high == edge.upper) return true;  // A finite edge endpoint.

    // Check the evenly spaced boundary samples inside the intersection with
    // the vehicle rectangle, including samples on unbounded obstacle faces.
    const double origin = std::isfinite(edge.lower) ? edge.lower :
                          std::isfinite(edge.upper) ? edge.upper : 0.0;
    const double first = std::ceil((low - origin - kTolerance) / resolution);
    return origin + first * resolution <= high + kTolerance;
  }

  const Scene& scene_;
  const VehicleParameters& vehicle_;
  bool sampled_;
  PlanningClock::time_point deadline_;
  std::vector<ObstacleBoundary> boundaries_;
};

double EdgeCost(const HybridAStarConfig& config, double length, double steering, int direction,
                double previous_steering, int previous_direction) {
  return length * (direction > 0 ? 1.0 : config.reverse_cost) +
         (direction != previous_direction ? config.switchback_cost : 0.0) +
         config.steering_cost * std::abs(steering) +
         config.steering_change_cost * std::abs(steering - previous_steering);
}

std::vector<double> DistancePolicy(const Scene& scene, const Grid& grid, const Pose2d& goal,
                                   double inflation, PlanningClock::time_point deadline) {
  constexpr double inf = std::numeric_limits<double>::infinity();
  const NodeId cells = static_cast<NodeId>(grid.width) * grid.height;
  std::vector<double> costs(cells, inf);
  std::vector<bool> blocked(cells);
  for (int y = 0; y < grid.height && PlanningClock::now() < deadline; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      const Point p(grid.bounds.xmin + x * grid.resolution, grid.bounds.ymin + y * grid.resolution);
      blocked[grid.xyIndex(x, y)] =
          std::any_of(scene.obstacles().begin(), scene.obstacles().end(), [&](const auto& obstacle) {
            return obstacle.distanceTo(p) < inflation;
          });
    }
  }
  const auto target = grid.xyIndex(grid.xIndex(goal.x), grid.yIndex(goal.y));
  Queue queue;
  costs[target] = 0.0;
  queue.emplace(0.0, target);
  while (!queue.empty() && PlanningClock::now() < deadline) {
    const auto [cost, id] = queue.top();
    queue.pop();
    if (cost > costs[id]) continue;
    const int x = id % grid.width, y = id / grid.width;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = x + dx, ny = y + dy;
        if ((dx == 0 && dy == 0) || nx < 0 || nx >= grid.width || ny < 0 || ny >= grid.height)
          continue;
        const auto next = grid.xyIndex(nx, ny);
        const double distance = cost + grid.resolution * (dx && dy ? std::sqrt(2.0) : 1.0);
        if (blocked[next] || distance >= costs[next]) continue;
        costs[next] = distance;
        queue.emplace(distance, next);
      }
    }
  }
  return costs;
}

bool SampleArc(const SearchCollision& collision, double resolution, Pose2d from,
               double length, double curvature, Samples& out) {
  const int direction = length < 0.0 ? -1 : 1;
  const double distance = std::abs(length);
  for (double d = resolution; d < distance - kTolerance; d += resolution) {
    const Pose2d next = Advance(from, direction * d, curvature);
    if (collision.blocked(next)) return false;
    out.poses.push_back(next);
    out.directions.push_back(direction);
  }
  const Pose2d end = Advance(from, length, curvature);
  if (collision.blocked(end)) return false;
  out.poses.push_back(end);
  out.directions.push_back(direction);
  return true;
}

bool AnalyticExpansion(const SearchCollision& collision, const VehicleParameters& vehicle,
                       const HybridAStarConfig& config, const Node& from, const Pose2d& goal,
                       double curvature, Samples& shot, double& cost) {
  auto paths = detail::ReedsSheppPaths(from.pose, goal, curvature);
  const auto length = [](const detail::ReedsSheppPath& path) {
    return std::accumulate(path.lengths.begin(), path.lengths.end(), 0.0,
                           [](double sum, double distance) { return sum + std::abs(distance); });
  };
  std::stable_sort(paths.begin(), paths.end(), [&](const auto& a, const auto& b) {
    return length(a) < length(b);
  });
  for (const auto& path : paths) {
    shot.poses.clear();
    shot.directions.clear();
    Pose2d pose = from.pose;
    double steering = from.steering;
    int direction = from.direction;
    cost = from.cost;
    bool valid = true;
    for (std::size_t i = 0; i < path.lengths.size(); ++i) {
      const double arc = path.lengths[i];
      if (std::abs(arc) <= kTolerance) continue;
      if (!SampleArc(collision, config.motion_resolution, pose, arc,
                     path.turns[i] * curvature, shot)) {
        valid = false;
        break;
      }
      const double next_steer = path.turns[i] * vehicle.max_steering;
      const int next_direction = arc > 0.0 ? 1 : -1;
      cost += EdgeCost(config, std::abs(arc), next_steer, next_direction, steering, direction);
      pose = shot.poses.back();
      steering = next_steer;
      direction = next_direction;
    }
    if (!valid || std::hypot(pose.x - goal.x, pose.y - goal.y) > 1e-6 ||
        std::abs(std::remainder(pose.theta - goal.theta, 2.0 * kPi)) > 1e-6)
      continue;
    if (!shot.poses.empty())
      shot.poses.back() = {goal.x, goal.y,
                          pose.theta + std::remainder(goal.theta - pose.theta, 2.0 * kPi)};
    return true;
  }
  return false;
}

}  // namespace

HybridAStar::HybridAStar(VehicleParameters vehicle, HybridAStarConfig config)
    : vehicle_(vehicle), config_(config) {
  detail::ValidateVehicle(vehicle_);
  if (!detail::Positive(config_.xy_resolution) || !detail::Positive(config_.heading_resolution) ||
      !detail::Positive(config_.motion_resolution) || config_.motion_resolution > config_.xy_resolution ||
      config_.steering_samples < 3 || config_.steering_samples % 2 == 0 ||
      !detail::Positive(config_.reverse_cost) || !detail::Nonnegative(config_.switchback_cost) ||
      !detail::Nonnegative(config_.steering_cost) || !detail::Nonnegative(config_.steering_change_cost) ||
      config_.max_expansions == 0)
    throw std::invalid_argument("Invalid H-OBCA Hybrid A* configuration");
}

PlanResult HybridAStar::plan(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                             PlanningClock::time_point deadline) const {
  deadline = CapPlanningDeadline(deadline);
  PlanResult result;
  if (PlanningClock::now() >= deadline) {
    result.message = "Hybrid A* deadline reached";
    return result;
  }
  const auto& bounds = scene.searchBounds();
  if (!detail::FinitePose(start) || !detail::FinitePose(goal) ||
      !bounds.contains(start.x, start.y) || !bounds.contains(goal.x, goal.y) ||
      scene.overlapsVehicle(start, vehicle_) || scene.overlapsVehicle(goal, vehicle_)) {
    result.message = "Start or goal lies outside the search window or in collision";
    return result;
  }

  const double width = std::round((bounds.xmax - bounds.xmin) / config_.xy_resolution) + 1.0;
  const double height = std::round((bounds.ymax - bounds.ymin) / config_.xy_resolution) + 1.0;
  const double headings = std::max(1.0, std::round(2.0 * kPi / config_.heading_resolution));
  if (width * height > 1e7 || headings > std::numeric_limits<int>::max()) {
    result.message = "Hybrid A* search grid exceeds the supported size";
    return result;
  }
  const Grid grid{bounds, config_.xy_resolution, static_cast<int>(width),
                  static_cast<int>(height), static_cast<int>(headings)};
  const SearchCollision collision(scene, vehicle_, config_.sample_obstacle_boundaries, deadline);
  // Reverse Dijkstra computes the same 2-D shortest-path heuristic for every cell.
  const auto policy = DistancePolicy(scene, grid, goal, vehicle_.width / 2.0, deadline);
  const auto heuristic = [&](const Pose2d& pose) {
    const double distance = policy[grid.xyIndex(grid.xIndex(pose.x), grid.yIndex(pose.y))];
    return std::isfinite(distance) ? distance : std::hypot(pose.x - goal.x, pose.y - goal.y);
  };
  const double curvature = std::tan(vehicle_.max_steering) / vehicle_.wheelbase;
  // The sample implementation advances one motion sample beyond one grid cell.
  const double primitive_length = config_.xy_resolution + config_.motion_resolution;
  const Pose2d origin{start.x, start.y, std::remainder(start.theta, 2.0 * kPi)};
  const Pose2d target{goal.x, goal.y, std::remainder(goal.theta, 2.0 * kPi)};
  std::vector<Node> nodes{{origin, kNoParent, 0.0, 0.0, 1}};
  std::unordered_map<Cell, NodeId> best{{grid.cell(origin), 0}};
  Queue queue;
  queue.emplace(heuristic(origin), 0);
  Samples shot, primitive;
  while (!queue.empty() && result.expanded_nodes < config_.max_expansions &&
         PlanningClock::now() < deadline) {
    const NodeId id = queue.top().second;
    queue.pop();
    const Node current = nodes[id];
    if (best.at(grid.cell(current.pose)) != id) continue;
    ++result.expanded_nodes;
    if (AnalyticExpansion(collision, vehicle_, config_, current, target, curvature, shot, result.cost)) {
      std::vector<NodeId> chain;
      for (NodeId i = id; i != kNoParent; i = nodes[i].parent) chain.push_back(i);
      Samples path{{origin}, {1}};
      for (auto i = chain.rbegin() + 1; i != chain.rend(); ++i) {
        const Node& node = nodes[*i];
        SampleArc(collision, config_.motion_resolution, nodes[node.parent].pose,
                  node.direction * primitive_length,
                  std::tan(node.steering) / vehicle_.wheelbase, path);
        if (PlanningClock::now() >= deadline) break;
      }
      path.poses.insert(path.poses.end(), shot.poses.begin(), shot.poses.end());
      path.directions.insert(path.directions.end(), shot.directions.begin(), shot.directions.end());
      if (path.poses.size() > 1) path.directions.front() = path.directions[1];
      result.path = std::move(path.poses);
      result.directions = std::move(path.directions);
      if (PlanningClock::now() >= deadline) {
        result.path.clear();
        result.directions.clear();
        result.message = "Hybrid A* deadline reached";
        return result;
      }
      result.success = true;
      result.message = "Hybrid A* found a collision-free sampled path";
      return result;
    }
    for (int direction : {1, -1}) {
      const int half = config_.steering_samples / 2;
      for (int i = -half; i <= half; ++i) {
        const double steering = vehicle_.max_steering * i / half;
        const double cost = current.cost + EdgeCost(config_, primitive_length, steering,
                                                    direction, current.steering, current.direction);
        primitive.poses.clear();
        primitive.directions.clear();
        if (!SampleArc(collision, config_.motion_resolution, current.pose,
                       direction * primitive_length, std::tan(steering) / vehicle_.wheelbase,
                       primitive))
          continue;
        const Pose2d next = primitive.poses.back();
        const Cell cell = grid.cell(next);
        const auto entry = best.find(cell);
        if (entry != best.end() && nodes[entry->second].cost <= cost) continue;
        best[cell] = nodes.size();
        queue.emplace(cost + heuristic(next), nodes.size());
        nodes.push_back({next, id, steering, cost, direction});
      }
    }
  }
  result.cost = 0.0;
  result.message = PlanningClock::now() >= deadline ? "Hybrid A* deadline reached"
                   : queue.empty() ? "Hybrid A* exhausted the search space"
                                 : "Hybrid A* reached its expansion limit";
  return result;
}

}  // namespace planning_control::self_h_obca
