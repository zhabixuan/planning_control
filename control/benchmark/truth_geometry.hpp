#pragma once

#include "planning_control/self_h_obca/scene.hpp"

#include <array>
#include <utility>

namespace parking_acceptance {

namespace pc = planning_control;
using Point = pc::self_h_obca::Point;
using Rectangle = std::array<Point, 4>;

inline Rectangle Body(const pc::Pose2d& z, const pc::VehicleParameters& v) {
  const Point x{std::cos(z.theta), std::sin(z.theta)}, y{-x.y(), x.x()}, p{z.x, z.y};
  const Point rear = p - v.rear_overhang * x, front = p + (v.wheelbase + v.front_overhang) * x;
  const Point side = 0.5 * v.width * y;
  return {rear - side, front - side, front + side, rear + side};
}

template <class Polygon>
double PointEdgeDistance(const Point& p, const Polygon& polygon) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t j = 0; j < polygon.size(); ++j) {
    const auto& a = polygon[j];
    const Point d = polygon[(j + 1) % polygon.size()] - a;
    const double t = std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
    best = std::min(best, (p - a - t * d).squaredNorm());
  }
  return best;
}

template <class A, class B>
double AxisGap(const A& a, const B& b, const Point& axis) {
  const auto projection = [&](const auto& points) {
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const auto& p : points) {
      const double d = p.dot(axis);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
    return std::pair<double, double>{lo, hi};
  };
  const auto [alo, ahi] = projection(a);
  const auto [blo, bhi] = projection(b);
  return std::max(blo - ahi, alo - bhi);
}

// Exact polygon distance by SAT and nearest edges. For unbounded pieces each
// normalized half-space alone gives a conservative lower bound.
inline double Gap(const Rectangle& body, const pc::self_h_obca::ConvexObstacle& piece) {
  const auto& poly = piece.polygonBoundary();
  if (poly.empty()) {
    double distance = 0;
    for (const auto& face : piece.faces()) {
      double gap = std::numeric_limits<double>::infinity();
      for (const auto& p : body) gap = std::min(gap, face.normal.dot(p) - face.offset);
      distance = std::max(distance, gap);
    }
    return distance;
  }
  bool separate = AxisGap(body, poly, body[1] - body[0]) > 0 ||
                  AxisGap(body, poly, body[2] - body[1]) > 0;
  for (const auto& face : piece.faces()) separate = separate || AxisGap(body, poly, face.normal) > 0;
  if (!separate) return 0;
  double best = std::numeric_limits<double>::infinity();
  for (const auto& p : body) best = std::min(best, PointEdgeDistance(p, poly));
  for (const auto& p : poly) best = std::min(best, PointEdgeDistance(p, body));
  return std::sqrt(best);
}

inline double Clearance(const pc::Pose2d& z, const pc::VehicleParameters& v,
                        const pc::self_h_obca::Scene& scene, std::size_t* nearest = nullptr) {
  const auto body = Body(z, v);
  double distance = std::numeric_limits<double>::infinity();
  const auto& pieces = scene.obstacles();
  for (std::size_t i = 0; i < pieces.size(); ++i) {
    const double gap = Gap(body, pieces[i]);
    if (gap < distance) {
      distance = gap;
      if (nearest) *nearest = i;
    }
  }
  return distance - 1e-9;
}

inline double CornerTravel(double speed, double steer, double dt, const pc::VehicleParameters& v) {
  const double radius = std::hypot(std::max(v.rear_overhang, v.wheelbase + v.front_overhang),
                                   0.5 * v.width);
  return speed * dt * (1.0 + radius * std::abs(std::tan(steer)) / v.wheelbase);
}

inline pc::Pose2d HeldPose(const pc::TrajectoryPoint& z, double t, double wheelbase) {
  const double d = t * (z.v + 0.5 * t * z.a);
  const double half_turn = 0.5 * d * std::tan(z.phi) / wheelbase;
  const double chord = std::abs(half_turn) > 1e-8 ? d * std::sin(half_turn) / half_turn : d;
  return {z.x + chord * std::cos(z.theta + half_turn), z.y + chord * std::sin(z.theta + half_turn),
          z.theta + 2.0 * half_turn};
}

inline bool ClearNativePlan(const pc::Trajectory& path, const pc::VehicleParameters& v,
                            const pc::self_h_obca::Scene& scene, double required) {
  if (path.empty()) return false;
  for (std::size_t j = 0; j + 1 < path.size(); ++j) {
    const auto& p = path[j];
    const double duration = path[j + 1].t - p.t;
    if (!(duration > 0.0 && duration < 30.0)) return false;
    const double speed = std::max(std::abs(p.v), std::abs(p.v + duration * p.a));
    const int n = std::max(1, static_cast<int>(std::ceil(duration / 0.002)));
    const double dt = duration / n;
    const double allowance = CornerTravel(speed, p.phi, dt / 2, v);
    for (int k = 0; k < n; ++k)
      if (Clearance(HeldPose(p, (k + 0.5) * dt, v.wheelbase), v, scene) - allowance < required)
        return false;
  }
  return Clearance(path.back().pose(), v, scene) >= required;
}

}  // namespace parking_acceptance
