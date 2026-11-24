# Artificial-reference terminal-free NMPC

This directory implements the controller in *Artificial Reference-Based
Terminal-Free NMPC for Autonomous Parking Among Irregularly Placed Vehicles*
(IEEE T-ASE, 2026).

## Paper-to-code mapping

- `ArtificialReferenceNmpc::propagate`: the zero-order-hold nonlinear
  kinematic model in (1)-(3), with control `u = [v, omega]`.
- `ArtificialReferenceNlp`: optimization problem (7). Actual states/inputs and
  artificial-reference states/inputs are simultaneous decision variables.
- The objective is `Ja + Jb` with `Q`, `S`, `P`, and `H` exactly as printed in
  (7) and Table II. No terminal cost or terminal constraint is added.
- Each convex obstacle is represented as `Ai y <= bi`. The vehicle rectangle
  is represented as `Ao y <= bo`. The dual variables `nu >= 0` and `mu >= 0`
  implement the smooth differentiable distance constraints (7e)-(7h).
- On each successful control cycle, the second optimized artificial state is
  shifted to become the next cycle's initial artificial state, as stated in
  Remark 1.
- IPOPT solves the nonlinear program. The defaults reproduce Table II:
  `Ts=0.1 s`, `N=10`, `dmin=0.30 m`, `Q=P=diag(2,2,1)`, and
  `S=H=diag(0.5,0.5)`. The paper's Table I bounds
  `|v|<=0.3 m/s`, `|omega|<=0.105 rad/s` are also the defaults.

## Integration boundary

The project planner's optimized trajectory supplies `(xr, ur)`. Its steering
angle is converted to the paper's yaw-rate input by
`omega = v*tan(phi)/wheelbase`. Benchmark trajectories are globally retimed so
their peak speed is 0.25 m/s; their geometry is not changed.

The vehicle dimensions deliberately remain those in this project's
`VehicleParameters`, because using the paper test vehicle's 1.923 m wheelbase
inside a planner built for a 2.8 m-wheelbase vehicle would make collision and
motion models inconsistent. This is an integration parameter change, not a
change to the controller formulation.

The paper assumes convex obstacles. Input polygons are therefore replaced by
their convex hull before `Ai, bi` are constructed. Dynamic obstacles are out of
scope, as they are in the paper.

## Build, test, and visualize

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

./build/artificial_reference_nmpc_benchmark \
  ParkingBenchmarkCases \
  output/parking_benchmark_hybrid_a_star \
  output/artificial_reference_nmpc \
  1 20 50

MPLCONFIGDIR=/tmp/matplotlib-control \
python3 control/visualization/plot_artificial_reference_nmpc.py \
  --results output/artificial_reference_nmpc --cases 1 20 50
```

The benchmark writes raw closed-loop samples, obstacle vertices, aggregate
metrics, SVG/PNG figures, and `index.html`. The plots deliberately compute
their limits from trajectory and obstacle data, avoiding the blank-SVG failure
of the previous visualization.

## Evidence boundary

The deterministic benchmark uses the same kinematic plant as the controller;
it validates implementation, constraints, reverse-capable signed velocity,
and numerical integration, but it is not a replacement for actuator-delay,
localization-noise, or real-vehicle testing. Because the paper intentionally
removes terminal penalties and constraints, a short horizon can settle at a
nonzero pure-lateral terminal error in some cases; the benchmark reports this
rather than silently applying a non-paper terminal controller.
