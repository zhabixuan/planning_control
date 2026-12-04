#include "geometry.hpp"

namespace planning_control::self_h_obca::detail {
namespace {

constexpr double kContactTolerance = 1e-9;

template <class Points>
AxisAlignedBox BoundingBox(const Points& points) {
  AxisAlignedBox box{points.front().x(), points.front().x(), points.front().y(), points.front().y()};
  for (const auto& p : points) {
    box = {std::min(box.xmin, p.x()), std::max(box.xmax, p.x()),
           std::min(box.ymin, p.y()), std::max(box.ymax, p.y())};
  }
  return box;
}

double BoxDistance(const AxisAlignedBox& a, const AxisAlignedBox& b) {
  return std::hypot(std::max({0.0, a.xmin - b.xmax, b.xmin - a.xmax}),
                    std::max({0.0, a.ymin - b.ymax, b.ymin - a.ymax}));
}

bool Intersects(const Rectangle& body, const ConvexObstacle& obstacle) {
  std::vector<Point> clipped(body.begin(), body.end()), next;
  for (const auto& face : obstacle.faces()) {
    next.clear();
    Point previous = clipped.back();
    double previous_gap = face.normal.dot(previous) - face.offset - kContactTolerance;
    for (const Point& current : clipped) {
      const double gap = face.normal.dot(current) - face.offset - kContactTolerance;
      if ((gap <= 0.0) != (previous_gap <= 0.0))
        next.push_back(previous + (current - previous) * (previous_gap / (previous_gap - gap)));
      if (gap <= 0.0) next.push_back(current);
      previous = current;
      previous_gap = gap;
    }
    if (next.empty()) return false;
    clipped.swap(next);
  }
  return true;
}

template <class Polygon>
double DistanceToEdges(const Point& p, const Polygon& vertices) {
  double squared = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    const auto& a = vertices[i];
    const Point d = vertices[(i + 1) % vertices.size()] - a;
    const double t = std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
    squared = std::min(squared, (p - a - t * d).squaredNorm());
  }
  return std::sqrt(squared);
}

}  // namespace

Rectangle VehicleRectangle(const Pose2d& pose, const VehicleParameters& vehicle) {
  const Point forward(std::cos(pose.theta), std::sin(pose.theta));
  const Point side = (vehicle.width / 2.0) * Point(-forward.y(), forward.x());
  const Point origin(pose.x, pose.y);
  const Point rear = origin - vehicle.rear_overhang * forward;
  const Point front = origin + (vehicle.wheelbase + vehicle.front_overhang) * forward;
  return {rear - side, front - side, front + side, rear + side};
}

double VehicleRadius(const VehicleParameters& vehicle) {
  return std::hypot(std::max(vehicle.rear_overhang, vehicle.wheelbase + vehicle.front_overhang),
                    vehicle.width / 2.0);
}

double Clearance(const Rectangle& body, const ConvexObstacle& obstacle) {
  if (Intersects(body, obstacle)) return 0.0;
  double distance = std::numeric_limits<double>::infinity();
  for (const auto& vertex : body) {
    const double gap = !obstacle.polygonBoundary().empty()
        ? DistanceToEdges(vertex, obstacle.polygonBoundary()) : obstacle.distanceTo(vertex);
    distance = std::min(distance, gap);
  }
  const auto& vertices = obstacle.polygonBoundary().empty()
      ? obstacle.vertices() : obstacle.polygonBoundary();
  for (const auto& vertex : vertices)
    distance = std::min(distance, DistanceToEdges(vertex, body));
  return distance;
}

ObstacleIndex::ObstacleIndex(const Scene& scene) : scene_(scene) {
  for (std::size_t j = 0; j < scene.obstacles().size(); ++j) {
    const auto& obstacle = scene.obstacles()[j];
    if (!obstacle.polygonBoundary().empty()) entries_.push_back({BoundingBox(obstacle.polygonBoundary()), j});
    else half_spaces_.push_back(j);
  }
  if (!entries_.empty()) build(0, entries_.size());
}

std::size_t ObstacleIndex::build(std::size_t first, std::size_t last) {
  auto box = entries_[first].box;
  for (std::size_t i = first + 1; i < last; ++i) {
    const auto& b = entries_[i].box;
    box = {std::min(box.xmin, b.xmin), std::max(box.xmax, b.xmax),
           std::min(box.ymin, b.ymin), std::max(box.ymax, b.ymax)};
  }
  const auto node = nodes_.size();
  nodes_.push_back({box, first, last, 0});
  if (last - first <= 4) return node;

  const auto middle = first + (last - first) / 2;
  const bool x_axis = box.xmax - box.xmin >= box.ymax - box.ymin;
  std::nth_element(entries_.begin() + first, entries_.begin() + middle, entries_.begin() + last,
                   [x_axis](const auto& a, const auto& b) {
    const auto center = [x_axis](const auto& v) {
      return x_axis ? 0.5 * v.xmin + 0.5 * v.xmax : 0.5 * v.ymin + 0.5 * v.ymax;
    };
    return center(a.box) < center(b.box);
  });
  build(first, middle);
  const auto right = build(middle, last);
  nodes_[node].right = right;
  return node;
}

void ObstacleIndex::query(std::size_t node, const AxisAlignedBox& box, const double& radius,
                          const std::function<void(std::size_t)>& visit) const {
  const auto& n = nodes_[node];
  if (BoxDistance(box, n.box) > radius + kContactTolerance) return;
  if (n.right) {
    query(node + 1, box, radius, visit);
    query(n.right, box, radius, visit);
    return;
  }
  for (std::size_t i = n.first; i < n.last; ++i) {
    if (BoxDistance(box, entries_[i].box) <= radius + kContactTolerance)
      visit(entries_[i].obstacle);
  }
}

void ObstacleIndex::nearby(const Rectangle& body, double radius,
                           const std::function<void(std::size_t)>& visit) const {
  for (auto j : half_spaces_) visit(j);
  if (!nodes_.empty()) query(0, BoundingBox(body), radius, visit);
}

double ObstacleIndex::clearance(const Rectangle& body) const {
  double distance = std::numeric_limits<double>::infinity();
  const auto visit = [&](std::size_t j) {
    distance = std::min(distance, Clearance(body, scene_.obstacles()[j]));
  };
  for (auto j : half_spaces_) visit(j);
  if (!nodes_.empty()) query(0, BoundingBox(body), distance, visit);
  return distance;
}

}  // namespace planning_control::self_h_obca::detail
