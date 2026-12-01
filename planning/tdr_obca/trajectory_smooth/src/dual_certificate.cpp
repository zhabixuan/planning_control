#include "obca_internal.hpp"

namespace planning_control::tdr_obca {
namespace {

constexpr double kTolerance = 1e-10;

double Cross(Point a, Point b) { return a.x() * b.y() - a.y() * b.x(); }

}  // namespace

DualCertificate SignedDistance(const Pose2d& pose, const VehicleParameters& vehicle,
                               const ConvexObstacle& obstacle) {
  const Point translation(pose.x, pose.y);
  const Point forward(std::cos(pose.theta), std::sin(pose.theta));
  const Point left(-forward.y(), forward.x());
  const double front = vehicle.wheelbase + vehicle.front_overhang;
  const double rear = vehicle.rear_overhang;
  const double half_width = vehicle.width / 2.0;
  const auto& faces = obstacle.faces();
  DualCertificate best{-std::numeric_limits<double>::infinity(),
                       std::vector<double>(faces.size()), {}};

  const auto check_direction = [&](const Point& normal) {
    const double x = -normal.dot(forward), y = -normal.dot(left);
    const std::array<double, 4> mu{std::max(0.0, x), std::max(0.0, y),
                                   std::max(0.0, -x), std::max(0.0, -y)};
    const double body_support = front * mu[0] + half_width * mu[1] +
                                rear * mu[2] + half_width * mu[3];
    const double projection = normal.dot(translation) - body_support;
    const auto update = [&](std::size_t i, double a, std::size_t j, double b) {
      const double value = projection - a * faces[i].offset - b * faces[j].offset;
      if (value <= best.signed_distance) return;
      best.signed_distance = value;
      std::fill(best.lambda.begin(), best.lambda.end(), 0.0);
      best.lambda[i] += a;
      best.lambda[j] += b;
      best.mu = mu;
    };
    // The LP for obstacle support has two equalities, so an optimal basic
    // feasible lambda has at most two nonzero components.
    for (std::size_t i = 0; i < faces.size(); ++i) {
      const Point& ni = faces[i].normal;
      if ((ni - normal).norm() <= kTolerance) update(i, 1.0, i, 0.0);
      for (std::size_t j = 0; j < i; ++j) {
        const Point& nj = faces[j].normal;
        const double det = Cross(ni, nj);
        if (std::abs(det) <= kTolerance) continue;
        const double a = Cross(normal, nj) / det, b = Cross(ni, normal) / det;
        if (a >= 0.0 && b >= 0.0) update(i, a, j, b);
      }
    }
  };

  // On the unit circle, support values are piecewise linear in the normal.
  // Sector boundaries are face normals. Inside each sector the extrema are
  // the two unit directions parallel to a body/obstacle vertex difference.
  for (const auto& face : faces) check_direction(face.normal);
  for (const Point& normal : std::array<Point, 4>{forward, left, -forward, -left})
    check_direction(normal);
  for (double longitudinal : {front, -rear}) {
    for (double lateral : {half_width, -half_width}) {
      const Point corner = translation + longitudinal * forward + lateral * left;
      for (const Point& vertex : obstacle.vertices()) {
        const Point diff = corner - vertex;
        const double norm = diff.norm();
        if (norm <= kTolerance) continue;
        check_direction(diff / norm);
        check_direction(-diff / norm);
      }
    }
  }
  return best;
}

namespace detail {

DualCertificate BuildDualWarmStart(const Pose2d& pose, const VehicleParameters& vehicle,
                                   const ConvexObstacle& obstacle, double beta) {
  auto dual = SignedDistance(pose, vehicle, obstacle);
  // Write A^T lambda = rho*n with ||n|| = 1. For rho >= 0 the best
  // separation is rho*D, where D is the positive unit-norm separation.
  // Eliminating d reduces (5) to minimizing rho^2/beta - rho*D.
  // Proposition III.1 then divides all three variables by max(1, rho).
  const double separation = std::max(0.0, dual.signed_distance);
  const double scale = std::min(1.0, (beta / 2.0) * separation);
  for (double& value : dual.lambda) value *= scale;
  for (double& value : dual.mu) value *= scale;
  dual.signed_distance = scale * separation;
  return dual;
}

}  // namespace detail
}  // namespace planning_control::tdr_obca
