#include "planning_control/self_h_obca/scene.hpp"

#include <array>
#include <utility>

namespace planning_control::self_h_obca {
namespace {

constexpr double kTolerance = 1e-9;

double Cross(const Point& a, const Point& b) { return a.x() * b.y() - a.y() * b.x(); }

bool Contains(const std::vector<HalfSpace>& faces, const Point& p) {
  return std::all_of(faces.begin(), faces.end(), [&](const HalfSpace& face) {
    return face.normal.dot(p) <= face.offset + kTolerance;
  });
}

Point Intersection(const HalfSpace& a, const HalfSpace& b, double det) {
  return {(a.offset * b.normal.y() - b.offset * a.normal.y()) / det,
          (a.normal.x() * b.offset - b.normal.x() * a.offset) / det};
}

}  // namespace

ConvexObstacle::ConvexObstacle(std::vector<HalfSpace> faces) : faces_(std::move(faces)) {
  if (faces_.empty()) throw std::invalid_argument("An H-OBCA obstacle needs at least one half-space");
  for (auto& face : faces_) {
    const double norm = face.normal.stableNorm();
    if (!std::isfinite(norm) || norm == 0.0 || !std::isfinite(face.offset / norm))
      throw std::invalid_argument("Invalid H-OBCA obstacle face");
    face.normal /= norm;
    face.offset /= norm;
  }
  for (std::size_t i = 0; i < faces_.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      const double det = Cross(faces_[i].normal, faces_[j].normal);
      if (std::abs(det) <= kTolerance) continue;
      const Point vertex = Intersection(faces_[i], faces_[j], det);
      if (Contains(faces_, vertex)) vertices_.push_back(vertex);
    }
  }
  if (!std::isfinite(distanceTo(Point::Zero())))
    throw std::invalid_argument("H-OBCA obstacle half-spaces have empty intersection");
}

ConvexObstacle ConvexObstacle::FromPolygon(std::vector<Point> vertices) {
  if (vertices.size() > 1 && (vertices.front() - vertices.back()).norm() <= kTolerance)
    vertices.pop_back();
  if (vertices.size() < 3 ||
      !std::all_of(vertices.begin(), vertices.end(), [](const Point& p) { return p.allFinite(); }))
    throw std::invalid_argument("Invalid H-OBCA polygon vertices");

  const Point origin = vertices.front();
  double twice_area = 0.0;
  for (std::size_t i = 1; i + 1 < vertices.size(); ++i)
    twice_area += Cross(vertices[i] - origin, vertices[i + 1] - origin);
  if (std::abs(twice_area) <= kTolerance) throw std::invalid_argument("Degenerate H-OBCA polygon");
  if (twice_area < 0.0) std::reverse(vertices.begin(), vertices.end());

  std::vector<HalfSpace> faces;
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    const Point edge = vertices[(i + 1) % vertices.size()] - vertices[i];
    const double length = edge.norm();
    if (length <= kTolerance) throw std::invalid_argument("Duplicate H-OBCA polygon vertex");
    const Point normal = Point(edge.y(), -edge.x()) / length;
    faces.push_back({normal, normal.dot(vertices[i])});
  }
  for (const auto& vertex : vertices) {
    if (!Contains(faces, vertex)) throw std::invalid_argument("H-OBCA polygons must be convex");
  }
  ConvexObstacle obstacle(std::move(faces));
  obstacle.polygon_boundary_ = std::move(vertices);
  return obstacle;
}

double ConvexObstacle::distanceTo(Point p) const {
  if (Contains(faces_, p)) return 0.0;
  double distance = std::numeric_limits<double>::infinity();
  for (const auto& vertex : vertices_) distance = std::min(distance, (p - vertex).norm());
  for (const auto& face : faces_) {
    const double gap = face.normal.dot(p) - face.offset;
    if (Contains(faces_, p - gap * face.normal)) distance = std::min(distance, std::abs(gap));
  }
  return distance;
}

Scene::Scene(AxisAlignedBox bounds, std::vector<ConvexObstacle> obstacles,
             std::optional<AxisAlignedBox> search_bounds)
    : bounds_(bounds), search_bounds_(search_bounds.value_or(bounds)), obstacles_(std::move(obstacles)) {
  const auto valid = [](const AxisAlignedBox& box) {
    return box.xmin < box.xmax && box.ymin < box.ymax &&
           std::isfinite(box.xmax - box.xmin) && std::isfinite(box.ymax - box.ymin);
  };
  if (!valid(bounds_) || !valid(search_bounds_))
    throw std::invalid_argument("Invalid H-OBCA search bounds");
}

bool Scene::overlapsVehicle(const Pose2d& pose, const VehicleParameters& vehicle) const {
  const Point forward(std::cos(pose.theta), std::sin(pose.theta));
  const Point lateral(-forward.y(), forward.x());
  const Point rear = Point(pose.x, pose.y) - vehicle.rear_overhang * forward;
  const Point front = Point(pose.x, pose.y) + (vehicle.wheelbase + vehicle.front_overhang) * forward;
  const Point side = (vehicle.width / 2.0) * lateral;
  const std::array<Point, 4> rectangle{rear - side, front - side, front + side, rear + side};

  // Clip the body's rectangle by the obstacle faces. A nonempty intersection,
  // including boundary contact, means this pose is in collision.
  std::vector<Point> clipped, next;
  for (const auto& obstacle : obstacles_) {
    clipped.assign(rectangle.begin(), rectangle.end());
    for (const auto& face : obstacle.faces()) {
      next.clear();
      Point previous = clipped.back();
      double before = face.normal.dot(previous) - face.offset - kTolerance;
      for (const auto& point : clipped) {
        const double after = face.normal.dot(point) - face.offset - kTolerance;
        if ((before <= 0.0) != (after <= 0.0))
          next.push_back(previous + (before / (before - after)) * (point - previous));
        if (after <= 0.0) next.push_back(point);
        previous = point;
        before = after;
      }
      clipped.swap(next);
      if (clipped.empty()) break;
    }
    if (!clipped.empty()) return true;
  }
  return false;
}

VehicleParameters PaperVehicle(ParkingPaper paper) {
  VehicleParameters vehicle;
  vehicle.front_overhang = 1.0;
  vehicle.wheelbase = 2.7;
  vehicle.rear_overhang = 1.0;
  vehicle.width = 2.0;
  vehicle.max_acceleration = paper == ParkingPaper::Tcst2021 ? 1.0 : 0.4;
  vehicle.max_velocity = 2.0;
  vehicle.max_steering = 0.6;
  vehicle.max_steering_rate = 0.6;
  return vehicle;
}

}  // namespace planning_control::self_h_obca
