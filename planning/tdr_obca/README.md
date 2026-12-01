# TDR-OBCA

C++17 implementation of the free-space planner in [*TDR-OBCA: A Reliable Planner for Autonomous Driving in Free-Space Environment*](../../paper/轨迹优化/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf) (ACC 2021). Link the `planning_control` CMake target and call `planning_control::tdr_obca::ParkingPlanner::plan`.

| Paper stage | Implementation |
| --- | --- |
| Fig. 1, Hybrid A* | [`hybrid_a_star/`](hybrid_a_star) uses continuous bicycle motion primitives, a discretized SE(2) search, a 2-D obstacle-distance heuristic, Reeds–Shepp analytic expansion and polygon collision checking. |
| Section III-A, temporal warm start | [`trajectory_smooth/src/warm_start.cpp`](trajectory_smooth/src/warm_start.cpp) partitions the path at gear changes and solves a piecewise-jerk QP for arc length, speed and acceleration in each gear. Each segment uses `ceil(r * (v_max / a_max + s / v_max) / dt)` intervals, with a minimum of three for the QP boundary conditions. The segments share a fixed time grid and stop at their shared cusp. |
| Section III-B, dual warm start | [`trajectory_smooth/src/dual_certificate.cpp`](trajectory_smooth/src/dual_certificate.cpp) solves each Eq. (5) block analytically. For positive geometric separation `D`, eliminating `d` gives the scalar QP `rho² / beta - rho * D`. After Proposition III.1, the norm of `Aᵀ lambda` is `min(1, beta * D / 2)`, and `d = -rho * D` at that scaled norm. At zero or negative separation, zero is the solution of the closed relaxation used to initialize the solver. |
| Section III-C, reformulated MPC | [`trajectory_smooth/src/obca_problem.cpp`](trajectory_smooth/src/obca_problem.cpp) uses fixed-step forward Euler from Eq. (2), the state and control costs from Eq. (7), and the soft terminal cost and negative clearance slacks from Eqs. (8)–(9). IPOPT solves the temporal QP and final nonlinear program with sparse exact derivatives. |

```cpp
#include "planning_control/tdr_obca/parking_planner.hpp"

namespace pc = planning_control;
namespace tdr = pc::tdr_obca;

const tdr::Scene scene({-15, 15, -5.2, 5.6}, {
    tdr::ConvexObstacle({{{1, 0}, 0}, {{0, 1}, 0}}),
    tdr::ConvexObstacle({{{-1, 0}, -2.8}, {{0, 1}, 0}}),
    tdr::ConvexObstacle({{{0, -1}, -5.6}}),
    tdr::ConvexObstacle({{{0, 1}, -5.2}}),
});
const pc::TrajectoryPoint start{-6, 4, 0};
const pc::TrajectoryPoint goal{1.4, -4, pc::kPi / 2};
const auto plan = tdr::ParkingPlanner().plan(scene, start, goal);
```

The scene takes convex polygons or intersections of half-planes `A p <= b`. Use a union of convex pieces for nonconvex geometry. Coordinates refer to the rear axle. Positions are in metres, headings in radians, and timestamps in seconds. Controls at knot `k` apply to the next interval. Set `start.phi` and `start.a` to the preceding controls when stitching a plan.

With the defaults, `dt = 0.5 s` and `r = 1.5`. The paper does not list the objective weights, time step or rear overhang. Their configurable defaults use the local Apollo reference for the temporal QP and rear overhang, with repository defaults for the final objective weights. The state cost in Eq. (7) uses the supplied coordinate frame. The numerical upper bound on `d` is `-strict_slack_epsilon`, which defaults to `-1e-5 m`.

Use `plan.coarse` to inspect the geometric path and `plan.optimized` for the timed result. Success reports solver convergence and geometric separation at all knots. The terminal error follows the soft penalty and the caller can assess it against the task's arrival tolerance. The paper's Apollo integration runs trajectory stitching, moving-obstacle checks, and gear-based output partitioning around this planner.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target tdr_obca_tests -j
ctest --test-dir build -R tdr_obca_tests --output-on-failure
./build/tdr_obca_tests --paper-grid
```

The optional grid check reconstructs the geometry from Fig. 2 and uses the
inclusive coordinate ranges and increments printed in Section IV-A.1. Those
ranges generate 105 initial poses. Table I reports 80 cases without listing
which points were selected.
