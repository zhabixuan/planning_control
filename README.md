# planning_control

Standalone C++17 automatic-parking planning and control library (no ROS/ROS2
dependency).

## Algorithms

- `planning/self/hybrid_a_star`: a conventional Hybrid A* front end with bicycle-model
  motion primitives, a holonomic obstacle-aware heuristic, Reeds-Shepp analytic
  expansion, and collision checking along every primitive.
- `planning/self/trajectory_smooth`: the lightweight iterative framework in
  *Optimization-Based Trajectory Planning for Autonomous Parking With
  Irregularly Placed Obstacles* (IEEE T-ITS 2022). It implements the paper's
  two-disc representation (12)-(13), Algorithm 1/2 corridor construction,
  time-energy cost (10), infeasibility terms (17)-(20), box-constrained
  intermediate OCP (21)-(22), explicit first-order Runge-Kutta transcription,
  and outer-loop Algorithm 3.
- [`planning/tpckc`](planning/tpckc/README.md) implements Guo et al.'s
  *Fast Optimization-Based Trajectory Planning With Cumulative Key Constraints
  for Automated Parking in Unstructured Environments* (IEEE TVT 2025). It
  includes the Hybrid A* warm start and the cumulative V2P trajectory optimizer.
- [`planning/tdr_obca`](planning/tdr_obca/README.md) implements He et al.'s
  TDR-OBCA free-space planner (ACC 2021) with Hybrid A*, temporal and dual
  warm starts, and fixed-step nonlinear trajectory optimization.
- [`planning/h_obca`](planning/h_obca/README.md) and
  [`planning/self_h_obca`](planning/self_h_obca/README.md) provide separate
  H-OBCA planners. The latter links through `planning_self_h_obca`.
- `planning/liom` provides the independent LIOM implementation. Link
  `planning_liom` and include `planning_control/liom/parking_planner.hpp`.
- `control`: artificial-reference terminal-free nonlinear MPC from
  *Artificial Reference-Based Terminal-Free NMPC for Autonomous Parking Among
  Irregularly Placed Vehicles* (IEEE T-ASE 2026). It jointly optimizes actual
  and artificial trajectories and enforces the paper's dual-form explicit
  vehicle-to-obstacle distance constraints.

The default discretization and optimization parameters follow Table I: 50 finite
elements, `Delta s=0.1 m`, `L_limit=10 m`, `w=1e-2`, `w_penalty=1e9`,
`epsilon_tol=1e-6`, and `iter_max=10`.

`planning/self` implements innovations 1 and 3 from
`docs/planning_self_unstructured_parking_innovation.md`. Two-disc collision is
used as a fast conservative pre-check, exact rectangles decide final search
collision, and failed/conservative disc corridors are recovered with local
reference-induced rectangle half-spaces. The trajectory optimizer now uses an
event-driven non-uniform time mesh, independently validates the exact rectangle
between knots, and locally inserts knots and warm-starts the NLP when swept
collision or a large local defect is found. It also preserves the lowest-defect
continuously verified intermediate as a safety fallback if a later penalty
iteration reintroduces a swept collision; this fallback remains non-converged
unless it independently satisfies the original infeasibility tolerance.
Multi-seed search and the
penalty-schedule changes remain disabled.

## TPCAP planning defaults

All six planners default to the TPCAP competition motion limits. Forward and
reverse speeds are bounded at 2.5 m/s, acceleration at ±1.0 m/s², front steering
at ±0.75 rad, and steering rate at ±0.50 rad/s. The limits use each planner's
existing vehicle geometry. Pass `WithTpcapCompetitionLimits()` explicitly to
use the TPCAP benchmark vehicle geometry as well.

Each planning call shares a 15 s wall-clock budget across search and optimization,
including the TDR-OBCA temporal QP and subsequent solver stages. Callers may pass
an earlier `PlanningClock::time_point`. Explicitly supplied vehicle and optimizer
parameters remain available for reproducing paper configurations.

## Build and run

Dependencies: CMake, Eigen3, OMPL, IPOPT and ADOL-C.

```bash
cmake -S planning_control -B planning_control/build -DBUILD_TESTING=ON
cmake --build planning_control/build -j
ctest --test-dir planning_control/build --output-on-failure
planning_control/build/parking_planner_demo
```

Run every contiguous `CaseN.csv` in a benchmark directory and generate
SVG/CSV/HTML results:

```bash
planning_control/build/parking_benchmark \
  planning_control/ParkingBenchmarkCases \
  planning_control/output/parking_benchmark_hybrid_a_star \
  improvement3

planning_control/build/artificial_reference_nmpc_benchmark \
  planning_control/ParkingBenchmarkCases \
  planning_control/output/parking_benchmark_hybrid_a_star \
  planning_control/output/artificial_reference_nmpc \
  1 20 50

MPLCONFIGDIR=/tmp/matplotlib-control \
python3 planning_control/control/visualization/plot_artificial_reference_nmpc.py \
  --results planning_control/output/artificial_reference_nmpc --cases 1 20 50

```

## Benchmark datasets

- `ParkingBenchmarkCases/` contains the 115 scenes associated with the
  IEEE T-ITS 2022 lightweight iterative planning paper.
- `datasets/TPCAP2022/cases/` contains the 20 official preliminary-round
  scenes from the IEEE ITSC 2022 Trajectory Planning Competition of Automated
  Parking. They use the same single-row CSV schema and vehicle convention as
  `ParkingBenchmarkCases/`. Provenance, license, schema, and citation details
  are recorded in `datasets/TPCAP2022/README.md`.

Run the planner on TPCAP with:

```bash
planning_control/build/parking_benchmark \
  planning_control/datasets/TPCAP2022/cases \
  planning_control/output/tpcap2022_improvement4 \
  improvement4
```

The optional fourth argument is `improvement4` (default), `improvement3`,
`improvement1`, or `baseline`. `improvement4` adds dimensionless per-class
residual penalties, selective penalty growth, a geometry-change trust region,
and a strictly feasible anytime archive to improvement 3. `improvement3`
therefore provides the direct ablation for improvement 4; `improvement1` keeps
hybrid geometry but disables the adaptive mesh, and `baseline` disables the
implemented improvement modules.

The measured improvement-4 ablation and its limitations are recorded in
[`docs/improvement4_tpcap2022_validation.md`](docs/improvement4_tpcap2022_validation.md).

Run the TPCKC planner on the same dataset with `tpckc` mode. Append a case
number to run just that scene.

```bash
planning_control/build/parking_benchmark \
  planning_control/datasets/TPCAP2022/cases \
  planning_control/output/tpckc \
  tpckc
```

The public one-shot API is `planning_control::ParkingPlanner`. The occupancy
grid is deliberately middleware-neutral; populate it from a file, perception
output, or another application before calling `plan()`.

The benchmark visualization contains the Hybrid A* initial path, the trajectory
optimization corridors, and the optimized trajectory.

The control visualization contains the planned trajectory, online artificial
reference, closed-loop trajectory, vehicle footprints, tracking errors,
controls, explicit clearance, and IPOPT solve time.

`OptimizationResult::success` means IPOPT produced a usable intermediate
solution. With improvement 3 enabled, `OptimizationResult::converged` requires
both the paper's `psi_infeasibility < epsilon_tol` condition and an independent
collision-free, curvature-feasible swept validation. A result that reaches the
iteration or mesh-refinement limit remains explicitly marked non-converged.
With improvement 4 enabled, the legacy mixed-unit aggregate is retained for
comparison, while convergence is decided by every normalized residual class
passing its own tolerance. Each strictly feasible iterate is archived and the
lowest time-plus-comfort archive entry is returned if a later solve fails,
degrades, or exhausts the configured time/iteration budget.
