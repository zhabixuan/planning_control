#include "planning_control/self_h_obca/hybrid_a_star.hpp"

#include "../../src/geometry.hpp"
#include "../../src/validation.hpp"
#include "reeds_shepp.hpp"

#include <cstdint>
#include <numeric>
#include <queue>
#include <tuple>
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
  double length = 0.0;
  int steering_bin = 0;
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

  void setDeadline(PlanningClock::time_point deadline) { deadline_ = deadline; }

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

std::vector<detail::ReedsSheppPath> SortedConnections(const Pose2d& from, const Pose2d& goal,
                                                       double curvature) {
  auto paths = detail::ReedsSheppPaths(from, goal, curvature);
  const auto length = [](const detail::ReedsSheppPath& path) {
    return std::accumulate(path.lengths.begin(), path.lengths.end(), 0.0,
                           [](double sum, double distance) { return sum + std::abs(distance); });
  };
  std::stable_sort(paths.begin(), paths.end(), [&](const auto& a, const auto& b) {
    return length(a) < length(b);
  });
  return paths;
}

bool SampleConnection(const SearchCollision& collision, const VehicleParameters& vehicle,
                      const HybridAStarConfig& config, const Node& from, const Pose2d& goal,
                      double curvature, const detail::ReedsSheppPath& path, Samples& shot,
                      Node& end) {
  shot.poses.clear();
  shot.directions.clear();
  end = from;
  for (std::size_t i = 0; i < path.lengths.size(); ++i) {
    const double arc = path.lengths[i];
    if (std::abs(arc) <= kTolerance) continue;
    if (!SampleArc(collision, config.motion_resolution, end.pose, arc,
                   path.turns[i] * curvature, shot)) return false;
    const double steering = path.turns[i] * vehicle.max_steering;
    const int direction = arc > 0.0 ? 1 : -1;
    end.cost += EdgeCost(config, std::abs(arc), steering, direction, end.steering, end.direction);
    end.pose = shot.poses.back();
    end.steering = steering;
    end.direction = direction;
  }
  if (std::hypot(end.pose.x - goal.x, end.pose.y - goal.y) > 1e-6 ||
      std::abs(std::remainder(end.pose.theta - goal.theta, 2.0 * kPi)) > 1e-6) return false;
  end.pose = {goal.x, goal.y, end.pose.theta + std::remainder(goal.theta - end.pose.theta, 2.0 * kPi)};
  if (!shot.poses.empty()) shot.poses.back() = end.pose;
  return true;
}

bool AnalyticExpansion(const SearchCollision& collision, const VehicleParameters& vehicle,
                       const HybridAStarConfig& config, const Node& from, const Pose2d& goal,
                       double curvature, Samples& shot, double& cost) {
  for (const auto& path : SortedConnections(from.pose, goal, curvature)) {
    Node end;
    if (SampleConnection(collision, vehicle, config, from, goal, curvature, path, shot, end)) {
      cost = end.cost;
      return true;
    }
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

namespace {

constexpr auto kNoObstacle = std::numeric_limits<std::size_t>::max();

struct Label {
  Cell cell;
  int direction, steering;

  bool operator==(const Label& other) const {
    return std::tie(cell, direction, steering) ==
           std::tie(other.cell, other.direction, other.steering);
  }
};

struct LabelHash {
  std::size_t operator()(const Label& label) const {
    return std::hash<Cell>{}(label.cell * 31 + 3 * static_cast<Cell>(label.steering) +
                             label.direction);
  }
};

struct ReverseEntry {
  Pose2d pose;
  NodeId parent;
  double length, steering;
  int direction;
};

double PoseDistance(const Pose2d& a, const Pose2d& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool SameGuide(const GuideCandidate& a, const GuideCandidate& b) {
  if (a.gears != b.gears || a.corridor != b.corridor) return false;
  if (a.clearance < 0.1 && b.clearance < 0.1 &&
      (a.bottleneck != b.bottleneck || PoseDistance(a.bottleneck_pose, b.bottleneck_pose) > 1.0))
    return false;
  for (std::size_t i = 0; i < a.switches.size(); ++i) {
    if (PoseDistance(a.switches[i], b.switches[i]) > 0.65 ||
        std::abs(std::remainder(a.switches[i].theta - b.switches[i].theta, 2 * kPi)) > 0.25)
      return false;
  }
  return true;
}

}  // namespace

struct GuideSearch::State {
  State(const Scene& scene, const VehicleParameters& vehicle, const HybridAStarConfig& config,
        const Pose2d& start, const Pose2d& goal, PlanningClock::time_point cutoff)
      : scene(scene), vehicle(vehicle), config(config), bounds(scene.searchBounds()),
        origin{start.x, start.y, std::remainder(start.theta, 2 * kPi)},
        goal{goal.x, goal.y, std::remainder(goal.theta, 2 * kPi)},
        curvature(std::tan(vehicle.max_steering) / vehicle.wheelbase),
        radius(detail::VehicleRadius(vehicle)), index(scene), deadline(cutoff),
        expansion_limit(config.max_expansions) {
    if (PlanningClock::now() >= deadline) {
      message = "Hybrid A* search deadline reached";
      return;
    }
    if (!detail::FinitePose(origin) || !detail::FinitePose(this->goal) ||
        !bounds.contains(start.x, start.y) || !bounds.contains(goal.x, goal.y) ||
        scene.overlapsVehicle(start, vehicle) || scene.overlapsVehicle(goal, vehicle)) {
      message = "Start or goal lies outside the search window or in collision";
      return;
    }
    const double width = std::round((bounds.xmax - bounds.xmin) / config.xy_resolution) + 1;
    const double height = std::round((bounds.ymax - bounds.ymin) / config.xy_resolution) + 1;
    const double headings = std::max(1.0, std::round(2 * kPi / config.heading_resolution));
    if (width * height > 1e7 || headings > std::numeric_limits<int>::max() / 4) {
      message = "Hybrid A* search grid exceeds the supported size";
      return;
    }
    grid = {bounds, config.xy_resolution, static_cast<int>(width), static_cast<int>(height),
            static_cast<int>(headings)};
    this->config.motion_resolution = std::min(config.motion_resolution, 0.5 / curvature);
    const double fine = config.xy_resolution * 0.25;
    fine_grid = {bounds, fine, static_cast<int>(std::round((bounds.xmax - bounds.xmin) / fine)) + 1,
                 static_cast<int>(std::round((bounds.ymax - bounds.ymin) / fine)) + 1,
                 grid.headings * 4};
    collision.emplace(scene, this->vehicle, config.sample_obstacle_boundaries, deadline);
    policy = DistancePolicy(scene, grid, goal, vehicle.width / 2, deadline);
    narrow_entry = PoseDistance(origin, this->goal) < 10.0 && poseClearance(this->goal, 0.18).first < 0.18;
    reset();
  }

  void reset() {
    nodes.assign(1, Node{origin, kNoParent, 0.0, 0.0, 1});
    best.clear();
    primary_best.clear();
    primary = {};
    auxiliary = {};
    visited.assign(1, false);
    current = kNoParent;
    enqueue(0, true, true);
  }

  bool nearGoal(const Pose2d& pose) const { return PoseDistance(pose, goal) < 6.0; }

  Cell primaryCell(const Pose2d& pose) const {
    return fine_search && nearGoal(pose) ? 2 * fine_grid.cell(pose) + 1 : 2 * grid.cell(pose);
  }

  Label key(const Node& node) const {
    if (!nearGoal(node.pose)) return {grid.cell(node.pose), 0, 0};
    return {(fine_search ? fine_grid : grid).cell(node.pose), node.direction, node.steering_bin};
  }

  double heuristic(const Pose2d& pose) const {
    const double distance = policy[grid.xyIndex(grid.xIndex(pose.x), grid.yIndex(pose.y))];
    return std::isfinite(distance) ? distance : PoseDistance(pose, goal);
  }

  void enqueue(NodeId id, bool use_primary, bool use_auxiliary) {
    const auto& node = nodes[id];
    const double h = heuristic(node.pose);
    if (use_primary) {
      primary_best[primaryCell(node.pose)] = id;
      primary.emplace(node.cost + h, id);
    }
    if (!use_auxiliary) return;
    best[key(node)] = id;
    const double heading = std::abs(std::remainder(node.pose.theta - goal.theta, 2 * kPi));
    // The second queue favors states with room to maneuver and heading progress.
    const double space = nearGoal(node.pose) ? poseClearance(node.pose, 0.3).first : 0.3;
    auxiliary.emplace(node.cost + 2.0 * h + heading / curvature + 3.0 * (0.3 - space), id);
  }

  NodeId pop() {
    const auto take = [&](Queue& queue, bool labeled) {
      while (!queue.empty()) {
        const NodeId id = queue.top().second;
        queue.pop();
        const bool current = labeled ? best.at(key(nodes[id])) == id
                                     : primary_best.at(primaryCell(nodes[id].pose)) == id;
        if (!visited[id] && current) {
          visited[id] = true;
          return id;
        }
      }
      return kNoParent;
    };
    // Preserve the original 2-D queue order for the first pass. The auxiliary
    // queue keeps arrival labels so it can revisit the same area differently.
    if ((fine_search || !returned.empty()) && expanded % 3 == 2) {
      const NodeId id = take(auxiliary, true);
      if (id != kNoParent) return id;
    }
    const auto id = take(primary, false);
    return id != kNoParent ? id : take(auxiliary, true);
  }

  std::pair<double, std::size_t> poseClearance(const Pose2d& pose, double limit) const {
    const auto body = detail::VehicleRectangle(pose, vehicle);
    std::pair<double, std::size_t> closest{limit, kNoObstacle};
    index.nearby(body, limit, [&](std::size_t j) {
      const double clearance = detail::Clearance(body, scene.obstacles()[j]);
      if (clearance < closest.first) closest = {clearance, j};
    });
    return closest;
  }

  // A point on the rectangle can move by at most ds * (1 + r * |curvature|).
  // At a tight gap, split the original constant-steering arc and retry the bound.
  bool clearArc(const Pose2d& start, double length, double turn, int depth,
                GuideCandidate* candidate = nullptr) const {
    if (PlanningClock::now() >= deadline) return false;
    const Pose2d middle = Advance(start, 0.5 * length, turn);
    if (!bounds.contains(middle.x, middle.y)) return false;
    const double motion = std::abs(0.5 * length) * (1 + radius * std::abs(turn));
    const double padding = 1e-8 + 128.0 * std::numeric_limits<double>::epsilon() *
        (1.0 + std::abs(middle.x) + std::abs(middle.y) + radius);
    const auto [clearance, obstacle] = poseClearance(middle, motion + padding + 0.15);
    if (clearance > motion + padding) {
      if (candidate && clearance < candidate->clearance) {
        candidate->clearance = clearance;
        candidate->bottleneck = obstacle;
        candidate->bottleneck_pose = middle;
      }
      return true;
    }
    if (clearance <= padding || depth == 16) return false;
    return clearArc(start, 0.5 * length, turn, depth + 1, candidate) &&
           clearArc(middle, 0.5 * length, turn, depth + 1, candidate);
  }

  void expand(const Node& node, NodeId parent) {
    const int half = config.steering_samples / 2;
    const bool local = fine_search && nearGoal(node.pose);
    const double length = (config.xy_resolution + config.motion_resolution) * (local ? 0.3 : 1.0);
    for (int direction : {1, -1}) {
      for (int i = -half; i <= half && PlanningClock::now() < deadline; ++i) {
        const double steering = vehicle.max_steering * i / half;
        const double turn = std::tan(steering) / vehicle.wheelbase;
        primitive.poses.clear();
        primitive.directions.clear();
        if (!SampleArc(*collision, config.motion_resolution, node.pose, direction * length,
                       turn, primitive) || (local && !clearArc(node.pose, direction * length, turn, 0)))
          continue;
        const double cost = node.cost + EdgeCost(config, length, steering, direction,
                                                 node.steering, node.direction);
        const Node child{primitive.poses.back(), parent, steering, cost, direction, length, i};
        const auto base = primary_best.find(primaryCell(child.pose));
        const bool use_primary = base == primary_best.end() || nodes[base->second].cost > cost;
        const auto incumbent = best.find(key(child));
        const bool use_auxiliary = incumbent == best.end() || nodes[incumbent->second].cost > cost;
        if (!use_primary && !use_auxiliary) continue;
        nodes.push_back(child);
        visited.push_back(false);
        enqueue(nodes.size() - 1, use_primary, use_auxiliary);
      }
    }
  }

  void makeReverseEntries() {
    reverse.push_back({goal, kNoParent, 0.0, 0.0, 1});
    const double step = std::max(0.3, 2.0 * config.xy_resolution);
    std::size_t first = 0;
    std::unordered_map<Cell, bool> seen;
    for (int depth = 0; depth < 5 && PlanningClock::now() < deadline; ++depth) {
      const auto last = reverse.size();
      for (; first < last && reverse.size() < 96; ++first) {
        const auto from = reverse[first];
        for (const int direction : {-1, 1}) {
          for (const double fraction : {0.0, -1.0, 1.0}) {
            const double steering = fraction * vehicle.max_steering;
            const double turn = std::tan(steering) / vehicle.wheelbase;
            for (const double length : {step, step / 3}) {
              const auto pose = Advance(from.pose, direction * length, turn);
              if (!bounds.contains(pose.x, pose.y) || !clearArc(from.pose, direction * length, turn, 0))
                continue;
              const Cell key = 2 * fine_grid.cell(pose) + (direction > 0);
              if (!seen.emplace(key, true).second) continue;
              // Reversing traversal changes the gear, while the steering angle is preserved.
              reverse.push_back({pose, first, length, steering, -direction});
              break;
            }
          }
        }
      }
    }
  }

  void loadTargets(bool prefix_probe) {
    targets.clear();
    if (!prefix_probe) targets.push_back(0);
    if (prefix_probe || (fine_search && expanded % 8 == 0) ||
        (!returned.empty() && expanded % 24 == 0) || (narrow_entry && expanded % 128 == 0)) {
      if (reverse.empty()) makeReverseEntries();
      const auto& pose = nodes[current].pose;
      std::vector<std::pair<double, std::size_t>> ranked;
      for (std::size_t i = 1; i < reverse.size(); ++i) {
        const auto& entry = reverse[i].pose;
        ranked.emplace_back(PoseDistance(pose, entry) +
            std::abs(std::remainder(pose.theta - entry.theta, 2 * kPi)) / curvature, i);
      }
      const auto count = std::min<std::size_t>(ranked.size(), prefix_probe ? 8 : fine_search ? 4 : 3);
      std::partial_sort(ranked.begin(), ranked.begin() + count, ranked.end());
      for (std::size_t i = 0; i < count; ++i) targets.push_back(ranked[i].second);
    }
    target_cursor = connection_cursor = 0;
    connections.clear();
  }

  void rememberPrefix() {
    // Previously expanded approach states can connect to a different terminal
    // primitive without replaying the entire search or re-expanding the prefix.
    const std::size_t stride = std::max(1L, std::lround(0.8 / config.xy_resolution));
    for (auto id = current; id != kNoParent && backup_prefix.size() < 12; ) {
      if (PoseDistance(nodes[id].pose, goal) <= 12.0) backup_prefix.push_back(id);
      for (std::size_t i = 0; i < stride && id != kNoParent; ++i) id = nodes[id].parent;
    }
  }

  bool assemble(NodeId id, std::size_t target, Node& end, Samples& path) const {
    std::vector<NodeId> chain;
    for (auto i = id; i != kNoParent; i = nodes[i].parent) chain.push_back(i);
    for (auto i = chain.rbegin() + 1; i != chain.rend(); ++i) {
      const auto& n = nodes[*i];
      if (!SampleArc(*collision, config.motion_resolution, nodes[n.parent].pose,
                     n.direction * n.length, std::tan(n.steering) / vehicle.wheelbase, path)) return false;
    }
    path.poses.insert(path.poses.end(), shot.poses.begin(), shot.poses.end());
    path.directions.insert(path.directions.end(), shot.directions.begin(), shot.directions.end());
    for (auto i = target; i != 0; i = reverse[i].parent) {
      const auto& e = reverse[i];
      if (!SampleArc(*collision, config.motion_resolution, end.pose, e.direction * e.length,
                     std::tan(e.steering) / vehicle.wheelbase, path)) return false;
      end.cost += EdgeCost(config, e.length, e.steering, e.direction, end.steering, end.direction);
      end.steering = e.steering;
      end.direction = e.direction;
      end.pose = path.poses.back();
    }
    if (path.poses.size() > 1) path.directions.front() = path.directions[1];
    if (PoseDistance(path.poses.back(), goal) > 1e-6) return false;
    path.poses.back() = {goal.x, goal.y, end.pose.theta +
                        std::remainder(goal.theta - end.pose.theta, 2 * kPi)};
    return true;
  }

  std::optional<GuideCandidate> makeCandidate(std::size_t target, Node end) {
    Samples path{{origin}, {1}};
    if (!assemble(current, target, end, path)) return std::nullopt;
    GuideCandidate candidate;
    candidate.reverse_entry = target != 0;
    auto& guide = candidate.guide;
    guide.expanded_nodes = expanded;
    guide.cost = end.cost;
    const auto stop = [&](double length) {
      const double v = std::min(vehicle.max_velocity, std::sqrt(vehicle.max_acceleration * length));
      return v > 0.0 ? v / vehicle.max_acceleration + length / v : 0.0;
    };
    double run = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto& p = path.poses[i - 1];
      const auto& q = path.poses[i];
      const int gear = path.directions[i];
      const double chord = PoseDistance(p, q);
      const double yaw = std::remainder(q.theta - p.theta, 2 * kPi);
      if (chord <= kTolerance) {
        if (std::abs(yaw) > kTolerance) return std::nullopt;
        continue;
      }
      const double arc = std::abs(yaw) < 1e-8 ? chord : chord * (0.5 * yaw / std::sin(0.5 * yaw));
      if (!clearArc(p, gear * arc, yaw / (gear * arc), 0, &candidate)) return std::nullopt;
      if (candidate.gears.empty() || candidate.gears.back() != gear) {
        if (!candidate.gears.empty()) candidate.switches.push_back(p);
        candidate.travel_seconds += stop(run);
        candidate.gears.push_back(gear);
        run = 0.0;
      }
      run += arc;
    }
    candidate.travel_seconds += stop(run);
    guide.path = std::move(path.poses);
    guide.directions = std::move(path.directions);
    guide.success = true;
    guide.message = "Hybrid A* certified a swept whole-vehicle guide";
    identifyCorridor(candidate);
    if (PlanningClock::now() >= deadline) return std::nullopt;
    return candidate;
  }

  void identifyCorridor(GuideCandidate& candidate) {
    if (representatives.empty()) {
      std::vector<std::pair<double, std::size_t>> ranking;
      std::vector<Point> centers;
      for (const auto& obstacle : scene.obstacles()) {
        const auto& vertices = obstacle.polygonBoundary();
        if (vertices.empty()) continue;
        const Point center = std::accumulate(vertices.begin(), vertices.end(), Point(0, 0)) /
                             static_cast<double>(vertices.size());
        const Pose2d pose{center.x(), center.y(), 0.0};
        ranking.emplace_back(PoseDistance(origin, pose) + PoseDistance(goal, pose), centers.size());
        centers.push_back(center);
      }
      const auto count = std::min<std::size_t>(12, ranking.size());
      std::partial_sort(ranking.begin(), ranking.begin() + count, ranking.end());
      for (std::size_t i = 0; i < count; ++i) representatives.push_back(centers[ranking[i].second]);
    }
    // Signed ray crossings distinguish which side of obstacle pieces was used.
    for (const auto& center : representatives) {
      int crossings = 0;
      const auto& path = candidate.guide.path;
      for (std::size_t k = 1; k < path.size(); ++k) {
        const auto& p = path[k - 1];
        const auto& q = path[k];
        if ((p.y > center.y()) == (q.y > center.y())) continue;
        const double x = p.x + (q.x - p.x) * (center.y() - p.y) / (q.y - p.y);
        if (x > center.x()) crossings += q.y > p.y ? 1 : -1;
      }
      candidate.corridor.push_back(crossings);
    }
  }

  std::optional<GuideCandidate> next(PlanningClock::time_point cutoff) {
    // SearchCollision only uses the deadline when querying poses. It shares this
    // cutoff with the rest of the resumed search.
    deadline = cutoff;
    if (!collision) return std::nullopt;
    collision->setDeadline(deadline);
    message.clear();
    while (PlanningClock::now() < deadline &&
           (current != kNoParent || prefix_cursor < backup_prefix.size() || expanded < config.max_expansions)) {
      if (current == kNoParent) {
        if (prefix_cursor < backup_prefix.size()) {
          current = backup_prefix[prefix_cursor++];
          probing_prefix = true;
          loadTargets(true);
        } else {
          const auto primary_limit = narrow_entry ? config.max_expansions / 5
                                                  : config.max_expansions - config.max_expansions / 20;
          if (!fine_search && expanded > 0 && expanded >= primary_limit) {
            fine_search = true;
            reset();
          }
          current = pop();
          if (current == kNoParent) {
            if (fine_search) break;
            fine_search = true;
            reset();
            continue;
          }
          ++expanded;
          probing_prefix = false;
          loadTargets(false);
        }
      }
      while (target_cursor < targets.size() && PlanningClock::now() < deadline) {
        const auto target = targets[target_cursor];
        const Pose2d& pose = target == 0 ? goal : reverse[target].pose;
        if (connection_cursor == 0)
          connections = SortedConnections(nodes[current].pose, pose, curvature);
        while (connection_cursor < connections.size() && PlanningClock::now() < deadline) {
          Node end;
          if (!SampleConnection(*collision, vehicle, config, nodes[current], pose, curvature,
                                connections[connection_cursor++], shot, end)) continue;
          auto candidate = makeCandidate(target, end);
          if (!candidate || std::any_of(returned.begin(), returned.end(), [&](const auto& previous) {
                return SameGuide(previous, *candidate);
              })) continue;
          if (returned.empty()) rememberPrefix();
          returned.push_back(*candidate);
          return candidate;
        }
        if (connection_cursor < connections.size()) break;
        connection_cursor = 0;
        ++target_cursor;
      }
      if (PlanningClock::now() < deadline) {
        if (!probing_prefix) {
          const Node node = nodes[current];
          expand(node, current);
        }
        current = kNoParent;
      }
    }
    message = PlanningClock::now() >= deadline ? "Hybrid A* search deadline reached"
                : expanded >= config.max_expansions ? "Hybrid A* reached its expansion limit"
                                                     : "Hybrid A* exhausted the search space";
    return std::nullopt;
  }

  std::optional<GuideCandidate> nextFromGoal(PlanningClock::time_point cutoff) {
    if (PlanningClock::now() >= cutoff || expanded >= expansion_limit) return std::nullopt;
    if (!reverse_search) {
      auto reverse_config = config;
      reverse_config.max_expansions = expansion_limit - expanded;
      reverse_search = std::make_unique<State>(scene, vehicle, reverse_config, goal, origin, cutoff);
    }
    reverse_search->config.max_expansions = expansion_limit - expanded;
    while (auto found = reverse_search->next(cutoff)) {
      auto& candidate = *found;
      auto& guide = candidate.guide;
      std::reverse(guide.path.begin(), guide.path.end());
      std::reverse(guide.directions.begin() + 1, guide.directions.end());
      for (auto& direction : guide.directions) direction = -direction;
      if (guide.directions.size() > 1) guide.directions.front() = guide.directions[1];
      guide.path.front() = origin;
      guide.path.back() = goal;
      double steer = 0.0, length = 0.0, last_steer = 0.0;
      int gear = guide.directions.front(), last_gear = 1;
      candidate.gears.clear();
      candidate.switches.clear();
      candidate.corridor.clear();
      guide.cost = 0.0;
      for (std::size_t i = 1; i < guide.path.size(); ++i) {
        const auto& p = guide.path[i - 1];
        auto& q = guide.path[i];
        const double yaw = std::remainder(q.theta - p.theta, 2 * kPi);
        q.theta = p.theta + yaw;
        const double chord = PoseDistance(p, q);
        if (chord <= kTolerance) continue;
        const double arc = std::abs(yaw) < 1e-8 ? chord : chord * (0.5 * yaw / std::sin(0.5 * yaw));
        const int direction = guide.directions[i];
        const double command = std::atan(vehicle.wheelbase * yaw / (direction * arc));
        if (std::abs(command - steer) > 1e-6 || direction != gear) {
          if (length > 0.0) {
            guide.cost += EdgeCost(config, length, steer, gear, last_steer, last_gear);
            last_steer = steer;
            last_gear = gear;
          }
          steer = command;
          gear = direction;
          length = 0.0;
        }
        if (candidate.gears.empty() || candidate.gears.back() != direction) {
          if (!candidate.gears.empty()) candidate.switches.push_back(p);
          candidate.gears.push_back(direction);
        }
        length += arc;
      }
      if (length > 0.0) guide.cost += EdgeCost(config, length, steer, gear, last_steer, last_gear);
      candidate.reverse_entry = true;
      guide.expanded_nodes = expanded + reverse_search->expanded;
      identifyCorridor(candidate);
      if (PlanningClock::now() >= cutoff) return std::nullopt;
      if (std::any_of(returned.begin(), returned.end(), [&](const auto& previous) {
            return SameGuide(previous, candidate);
          })) continue;
      returned.push_back(candidate);
      return found;
    }
    return std::nullopt;
  }

  const Scene& scene;
  VehicleParameters vehicle;
  HybridAStarConfig config;
  AxisAlignedBox bounds;
  Pose2d origin, goal;
  double curvature, radius;
  detail::ObstacleIndex index;
  PlanningClock::time_point deadline;
  std::size_t expansion_limit;
  Grid grid{}, fine_grid{};
  std::optional<SearchCollision> collision;
  std::vector<double> policy;
  std::vector<Point> representatives;
  std::vector<Node> nodes;
  std::vector<bool> visited;
  std::unordered_map<Label, NodeId, LabelHash> best;
  std::unordered_map<Cell, NodeId> primary_best;
  Queue primary, auxiliary;
  std::vector<ReverseEntry> reverse;
  std::vector<std::size_t> targets;
  std::vector<NodeId> backup_prefix;
  std::vector<detail::ReedsSheppPath> connections;
  std::vector<GuideCandidate> returned;
  std::unique_ptr<State> reverse_search;
  Samples shot, primitive;
  NodeId current = kNoParent;
  std::size_t expanded = 0, target_cursor = 0, connection_cursor = 0, prefix_cursor = 0;
  bool fine_search = false, narrow_entry = false, probing_prefix = false;
  std::string message;
};

GuideSearch::GuideSearch(std::unique_ptr<State> state) : state_(std::move(state)) {}
GuideSearch::~GuideSearch() = default;
GuideSearch::GuideSearch(GuideSearch&&) noexcept = default;
GuideSearch& GuideSearch::operator=(GuideSearch&&) noexcept = default;

std::optional<GuideCandidate> GuideSearch::next(PlanningClock::time_point deadline) {
  state_->config.max_expansions = state_->expansion_limit -
      (state_->reverse_search ? state_->reverse_search->expanded : 0);
  return state_->next(deadline);
}

std::optional<GuideCandidate> GuideSearch::nextFromGoal(PlanningClock::time_point deadline) {
  return state_->nextFromGoal(deadline);
}

std::size_t GuideSearch::expandedNodes() const {
  return state_->expanded + (state_->reverse_search ? state_->reverse_search->expanded : 0);
}
const std::string& GuideSearch::message() const { return state_->message; }

GuideSearch HybridAStar::beginGuideSearch(const Scene& scene, const Pose2d& start, const Pose2d& goal,
                                         PlanningClock::time_point deadline) const {
  return GuideSearch(std::make_unique<GuideSearch::State>(scene, vehicle_, config_, start, goal,
                                                         CapPlanningDeadline(deadline)));
}

}  // namespace planning_control::self_h_obca
