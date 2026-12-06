# Self H-OBCA

C++17 parking implementation of *Autonomous Parking Using Optimization-Based Collision Avoidance* (CDC 2018) and *Optimization-Based Collision Avoidance* (TCST 2021). Link the `planning_self_h_obca` CMake target and include `planning_control/self_h_obca/parking_planner.hpp`.

## Paper configurations

| Configuration | Dynamics and time cost | Collision constraints |
| --- | --- | --- |
| `TrajectoryOptimizerConfig::Cdc2018(maneuver)` | Explicit midpoint RK2, `time_weight * step`, acceleration limited to ±0.4 m/s² | Signed-distance certificate in (7), with unit normal and strict separation |
| `TrajectoryOptimizerConfig::Tcst2021(maneuver)` | Forward Euler, `time_weight * final_time` from (20), acceleration limited to ±1.0 m/s² | Distance certificate in (15), with normal norm at most one and strict separation |
| `TrajectoryOptimizerConfig::Tcst2021(maneuver, CollisionFormulation::MinimumPenetration)` | Same Euler dynamics and time cost, plus the linear sum of penetration slacks | Signed-distance certificate in (18), with a unit normal and one nonnegative slack per obstacle per interval start |

Use `ParkingPlanner::ForPaper(config)` to pair a paper's optimizer configuration with its vehicle geometry and limits. The default `ParkingPlanner`, `HybridAStar` and `TrajectoryOptimizer` use the TPCAP demonstration vehicle (2.8 m wheelbase, 1.942 m width) and competition motion limits. The forward and reverse speed limits are 2.5 m/s, the absolute acceleration limit is 1.0 m/s², the absolute steering limit is 0.75 rad, and the steering rate limit is 0.50 rad/s. The planner shares its 15 s deadline across search and optimization.

The search uses a 0.3 m position grid, 5° heading bins, five steering commands per gear, and 0.1 m motion and obstacle boundary samples. Each default search primitive advances 0.4 m, following the sample implementation. Set `HybridAStarConfig::sample_obstacle_boundaries = false` to use rectangle clipping at each sampled pose. `Scene` accepts an optional separate search window in addition to the optimizer's rear-axle position bounds.

Hybrid A* tries the canonical Reeds–Shepp candidates at each expanded node. Its guide supplies the horizon and pose, velocity, and control seeds. The fixed-pose dual warm start maximizes signed separation over support directions. The paper configurations use one shared sampling time and enforce the dual constraints at each interval start. The hard modes also check the fixed goal geometrically. Set `time_variation = 0` to fix the sampling times.

Sampled collision checks prefilter polygon obstacles using the full vehicle's axis-aligned bounding box. Boundary samples in the remaining polygons and half-space obstacles use the original rectangle test.

IPOPT accepts closed bounds. The strict inequalities in (7), (15), and (18) are represented with a residual lower bound of `10 * tolerance` (10 µm at the default tolerance), including after adding slack in (18). `minimum_clearance` defaults to zero and can request a larger hard clearance. For the minimum-penetration mode, `success` reports whether the soft optimization was solved. Use `collision_free_at_knots` and `total_penetration_slack` to assess the solution. `TrajectoryOptimizer::optimize` also accepts a caller-supplied guide that intersects obstacles in this mode.

The CDC paper specifies nominal steps of 0.6 s (reverse) and 0.9 s (parallel), with ±20% variation. The TCST preset uses these values from the authors' [OBCA parking example](https://github.com/XiaojingGeorgeZhang/OBCA/blob/master/AutonomousParking/main.jl). Both presets use time weight 1 as a configurable choice. The TCST preset takes its input and rate matrices from the paper's reported driveability metric and uses a configurable penetration weight of 100. CDC control weights and the warm-start settings are implementation choices based on the [H-OBCA example](../../H-OBCA-master/ParkingSignedDist.jl) and [its driver](../../H-OBCA-master/main.jl).

```cpp
#include "planning_control/self_h_obca/parking_planner.hpp"

namespace pc = planning_control;
namespace obca = pc::self_h_obca;

std::vector<obca::ConvexObstacle> obstacles{
    obca::ConvexObstacle({{{1, 0}, -1.3}, {{0, 1}, 5.0}}),
    obca::ConvexObstacle({{{-1, 0}, -1.3}, {{0, 1}, 5.0}}),
    obca::ConvexObstacle({{{0, -1}, -11.0}}),
};
const obca::Scene scene({-15, 15, -1, 10}, obstacles);
const pc::TrajectoryPoint start{-6, 9.5, 0};
const pc::TrajectoryPoint goal{0, 1.3, pc::kPi / 2};
const auto config = obca::TrajectoryOptimizerConfig::Cdc2018(obca::ParkingManeuver::Reverse);
const auto plan = obca::ParkingPlanner::ForPaper(config).plan(scene, start, goal);
// plan.coarse is the Hybrid A* result. plan.optimized contains the timed trajectory.
```

Provide obstacles as convex polygons or intersections of half-planes of the form `normal.dot(p) <= offset`. Represent nonconvex obstacles as a union of convex pieces. Positions are in metres and headings are in radians. The optimized state is `(x, y, heading, speed)`. The steering and acceleration stored at knot `k` apply on the next interval. Collision constraints apply at the optimization knots.

## Cumulative obstacle constraints

Hard distance modes default to `ObstacleConstraintMode::Cumulative`. The optimizer seeds nearby knot–obstacle pairs from the guide, solves with the original full-rectangle OBCA block for each selected pair, and checks the full scene at every solved knot. Missing pairs near a violation are added over a time window, with the active set retained through retries. `Full` provides the dense-in-obstacle-pairs comparison. `FixedDistance` applies one initial screening pass and still checks every knot. Minimum-penetration mode uses every pair to preserve the sum of penetration slacks.

`OptimizationResult::obstacle_rounds` reports pair counts, dual variables, sparsity, timing and full-set fallbacks.

When a hard cumulative solve fails after entering IPOPT, `ParkingPlanner` can retry once with a smaller guide downsampling stride and the same sampling-time bounds. Both attempts share the caller's deadline. `ParkingPlan::retried_with_denser_guide` records the retry, and `optimized` reports the recovered result if it passed the native checks. The low-level optimizer continues to solve on the caller's configured grid. Run the validation script with `--group planner` to benchmark the planner entry point with this recovery enabled.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target self_h_obca_benchmark self_h_obca_improvement1_tests -j
ctest --test-dir build -R self_h_obca_improvement1_tests --output-on-failure
python3 examples/run_self_h_obca_validation.py --group planner --budget 15 \
  --tpcap-competition-limits --trajectories --output output/self_h_obca_tpcap2022_default15
```

See the [default planner benchmark](../../docs/self_h_obca_tpcap2022_default15.md) and the [constraint screening validation](../../docs/self_h_obca_improvement1_tpcap2022_results.md) for the two experiment configurations and results.

## Continuous sweep and local mesh refinement

The default hard-mode optimizer uses `MeshMode::Adaptive`. It solves on a uniform coarse grid with exact held-steering, held-acceleration bicycle dynamics. If continuous whole-vehicle replay finds a collision or cannot certify an interval, the optimizer inserts a knot into that interval, activates full-vehicle OBCA constraints for the offending convex piece and solves again. Refined intervals have individual durations. Read each duration from adjacent timestamps and use the preceding interval for steering command differences after the first knot. The first command uses the first interval. Adaptive success requires whole-trajectory certification, consistency with the optimized knots, and terminal and control checks.

`MeshMode::Fixed` retains the exact bicycle dynamics on a fixed uniform mesh. `MeshMode::Diagnose` attaches a replay report to the fixed-grid result. In these modes check `VerifyReplay(..., SteeringReplay::HeldCommandPreviousStep)` or the attached `replay.success` before execution. `MeshMode::Paper` preserves the original CDC and TCST discretizations used by the paper configuration factories. The legacy `--group planner` benchmark above uses that setting to reproduce the earlier constraint-screening experiment.

See the [TPCAP2022 mesh refinement validation](../../docs/self_h_obca_improvement3_tpcap2022_results.md) for the comparison and reproduction commands.

## Gear-preserving temporal warm start

The default hard optimizer uses `WarmStartMode::GearJerkHard` on the exact bicycle mesh. It uses the incoming gear label on each Hybrid A* pose, removes zero-length duplicates, and solves a fixed-time piecewise-jerk QP in nonnegative travel distance for each gear run. The resulting mesh keeps each gear change at an explicit zero-speed knot. The NLP keeps the starting and ending states fixed, imposes the gear sign along each run, and can move the interior stops. A split during sweep refinement inherits the interval's gear.

A failed timed solve can retry on the same guide with longer timing and a denser sampling of the original primitives. The retry retains the gear and hard terminal constraints and shares the planning deadline. `OptimizationResult::switch_knots` records the final mesh indices. `Legacy`, `GearTrapezoidal` and `GearJerk` provide the controlled comparisons. The paper presets use their original warm start.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --target self_h_obca_benchmark self_h_obca_improvement2_tests -j
ctest --test-dir build -R self_h_obca_improvement2_tests --output-on-failure
PYTHONDONTWRITEBYTECODE=1 python3 examples/run_self_h_obca_gear_validation.py \
  --output output/self_h_obca_improvement2_tpcap2022
```

See the [TPCAP2022 gear validation](../../docs/self_h_obca_improvement2_tpcap2022_results.md) for the acceptance results.

## Backend-triggered guide search

The default hard adaptive `ParkingPlanner` delivers the first guide that passes optimization and continuous replay. It resumes Hybrid A* after an unsuccessful solve and can try up to three distinct guides under the same task deadline. The auxiliary queue keeps arrival gear and steering labels near the goal. Local fine primitives and goal-side Reeds–Shepp connections help at tight entrances. Candidate guides must pass a full-rectangle sweep of their constant-steering arcs. Guide selection uses gear changes and the obstacle identified by a failed replay. `ParkingPlan::guides` records each candidate, the selection reason and the optimization outcome.

Set the fourth constructor argument to `GuideStrategy::LegacySingle`, `LabeledSingle`, `GeometricOrder` or `BackendFeedback` to reproduce the four ablations. Paper configurations use the legacy single guide. The validation script runs the official 20 TPCAP2022 cases and fixed start perturbations with independent replay.

```sh
python3 examples/run_self_h_obca_guide_validation.py --repeat 3 \
  --output output/self_h_obca_improvement4_tpcap2022
```

## Original paper regression

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target hobca_tests -j
ctest --test-dir build -R hobca_tests --output-on-failure
./build/hobca_tests --paper-grid
```

The last command exercises 57 start poses per layout for CDC 2018, and 84 per layout for each of the TCST 2021 formulations. The obstacle faces and terminal poses follow the authors' example coordinates. For parallel parking both examples use rear-axle goal `(-1.35, 4, 0, 0)`, also given in the CDC paper. TCST §V-D describes a goal at `X = 0`. With the example's parallel slot and rear-axle convention that coordinate would put the vehicle across the right wall at the goal heading and depth.
