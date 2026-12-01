# H-OBCA

C++17 implementation of Algorithm 1 and equation (7) in *Autonomous Parking Using Optimization-Based Collision Avoidance*. Link the existing `planning_control` CMake target and include `planning_control/h_obca/parking_planner.hpp`.

- [`hybrid_a_star/`](hybrid_a_star) searches continuous rear-axle poses in discretized SE(2) cells. It uses a 2-D obstacle-aware shortest-path heuristic and checks the canonical Reeds–Shepp candidates at each expansion. The default grids are 0.3 m and 5°, with five steering inputs per gear and pose samples at most 0.1 m apart. At each sample the vehicle rectangle is intersected with the obstacle half-spaces using polygon clipping.
- [`trajectory_smooth/`](trajectory_smooth) builds a signed, acceleration-limited velocity seed from the path, extracts the initial controls, and computes `lambda` and `mu` at each knot. The fixed-pose dual maximum is computed directly in 2-D over support directions. IPOPT solves the full nonlinear program with midpoint RK2, a common variable sampling time, state and control bounds, and the signed-distance certificate for each obstacle and knot.
- The default optimization uses the parking paper's linear sampling-time cost and a 0.05 m separation margin from the authors' example. The nominal sampling time is 0.6 s for reverse parking. Set `nominal_step = 0.9` for the paper's parallel parking setup or `time_variation = 0` for fixed-step optimization. The `Distance` and `MinimumPenetration` formulations implement (15) and (18) in *Optimization-Based Collision Avoidance*. Minimum penetration accepts a caller-provided guide even if it intersects obstacles. Its success flag indicates that the soft problem was solved. Check `collision_free_at_knots` and `total_penetration_slack` to interpret the result.

```cpp
#include "planning_control/h_obca/parking_planner.hpp"

namespace pc = planning_control;
namespace obca = pc::h_obca;

std::vector<obca::ConvexObstacle> obstacles{
    obca::ConvexObstacle({{{1, 0}, -1.3}, {{0, 1}, 5.0}}),
    obca::ConvexObstacle({{{-1, 0}, -1.3}, {{0, 1}, 5.0}}),
    obca::ConvexObstacle({{{0, -1}, -11.0}}),
};
const obca::Scene scene({-15, 15, -1, 10}, obstacles);
const pc::TrajectoryPoint start{-6, 9.5, 0};
const pc::TrajectoryPoint goal{0, 1.3, pc::kPi / 2};
const auto plan = obca::ParkingPlanner().plan(scene, start, goal);
// plan.coarse is the Hybrid A* result. plan.optimized contains the timed trajectory.
```

Provide obstacles as convex polygons or intersections of half-planes of the form `normal.dot(p) <= offset`. Represent nonconvex obstacles as a union of convex pieces. Positions are in metres and headings are in radians. The optimized state is `(x, y, heading, speed)`. The steering and acceleration stored at knot `k` apply on the next interval. Collision constraints apply at the optimization knots.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target hobca_tests -j
ctest --test-dir build -R hobca_tests --output-on-failure
./build/hobca_tests --paper-grid
```

The last command exercises the 57 start poses for each of the paper's two parking layouts.
