# TPCKC

C++17 implementation of Guo, Wang, Yu and Xi, *Fast Optimization-Based
Trajectory Planning With Cumulative Key Constraints for Automated Parking in
Unstructured Environments*, IEEE Transactions on Vehicular Technology, 2025.
[Local paper](../../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)

| Paper | Implementation |
| --- | --- |
| §IV-A and reference [7] | [Hybrid A*](hybrid_a_star/src/hybrid_a_star.cpp) uses continuous bicycle-model poses in discrete position, heading and gear bins. It takes the maximum of the holonomic obstacle-aware and obstacle-free Reeds–Shepp heuristics, then attempts a collision-checked Reeds–Shepp goal connection. |
| §IV-A | [Warm start](trajectory_smooth/src/warm_start.cpp) splits the path at gear switches, fits splines in arc length, and resamples the trapezoidal or triangular velocity profiles on the uniform time grid. |
| (6), (12), (14), (16), (18), (20) | [IPOPT problem](trajectory_smooth/src/optimization_problem.cpp) uses implicit Euler dynamics, the explicit Euler objective, fixed endpoint states, scaled bounds, and both V2P constraints. Each active V2P constraint carries its own nonnegative dual vector and Euclidean norm bound. |
| (22) and Algorithms 1–2 | [Optimizer](trajectory_smooth/src/trajectory_optimizer.cpp) detects both vertex-intrusion types, propagates keys across time, and adds only new keys. The separable SOCP has an analytical solution through closest-point projection and the active face normals. Its duals are stored and reused in subsequent solves. |
| §II | [Scene geometry](src/scene.cpp) decomposes non-convex static polygon obstacles into convex parts and computes the half-space representation. |

The default vehicle, weights, resampling interval, propagation interval and
trust regions follow Table I. The paper cites Dolgov et al. for Hybrid A*.
Its search resolution, primitive length and gear penalties are configurable
implementation choices. The warm start rounds up to a uniform 0.04 s grid.
IPOPT uses exact sparse first and second derivatives. The default linear
solver is MUMPS. Set `TrajectoryOptimizerConfig::ipopt_linear_solver` to
`"ma97"` on an IPOPT installation with HSL MA97.

Include `planning_control/tpckc/parking_planner.hpp` and link
`planning_control`. Construct a `planning_control::tpckc::Scene` with the
search window and static polygons in boundary order, then call
`ParkingPlanner::plan(scene, start, goal)`. The start and goal states use
the rear-axle center. Output headings use the continuous branch selected by
the path. The individual `HybridAStar` and `TrajectoryOptimizer` classes can
also be called directly.

From the repository root, run one benchmark case or omit the last argument
to run the full dataset.

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
OPENBLAS_NUM_THREADS=1 build/parking_benchmark datasets/TPCAP2022/cases output/tpckc tpckc 20
```

The benchmark prints the outcome and wall-clock time for Hybrid A* and trajectory
optimization for each case. The same fields are saved in `summary.csv` as
`success`, `hybrid_a_star_ms`, and `optimization_ms`. A stage that did not
run has an empty duration. The benchmark also writes per-case CSV and SVG files
and stage-by-stage V2P counts and IPOPT statuses. The paper evaluates 18 of the
20 competition cases, omitting Cases 7 and 19. The benchmark checks all cases
when run without a case number and returns a nonzero exit code if a case fails.

Generate the comparison gallery from the saved results with Python, Matplotlib,
and NumPy.

```bash
python3 planning/tpckc/visualization/plot_benchmark.py --results output/tpckc
```

Open `output/tpckc/visualization/index.html` to toggle either path layer and
open each scene at full size. The same directory contains the overview and
one-page-per-scene PDF. Both paths trace the rear axle center on equal-scale
axes measured in metres from the start position.

Optimizer success uses the paper's vertex-intrusion criterion at discrete
knots. The `overlapping_knots` diagnostic also checks for edge-only rectangle
and polygon intersections, a limitation discussed in §V-E. Collision between
knots is outside the paper's V2P formulation. The benchmark marks a case as
solved when the final trial passes V2P and there are zero overlapping knots.
