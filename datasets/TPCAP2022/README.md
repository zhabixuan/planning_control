# TPCAP 2022 automated-parking benchmark cases

This directory contains the 20 preliminary-round scene definitions released for
the **Trajectory Planning Competition of Automated Parking (TPCAP)**, organized
with IEEE ITSC 2022. The files were copied without numerical modification from
the competition author's official Python demonstration repository.

## Provenance

- Competition page: <https://tpcap.github.io/benchmarks/>
- Official data/demo repository: <https://github.com/libai1943/TPCAP_demo_Python>
- Retrieved commit: `b7c232785b688fde4d85410020e699523dd66402`
- Retrieved on: 2026-11-23
- License: BSD 2-Clause; see `LICENSE`
- Cases: `cases/Case1.csv` through `cases/Case20.csv`

## CSV schema

Each case is one numeric CSV row using the same schema as the project's
`ParkingBenchmarkCases` directory:

```text
x0, y0, theta0, xf, yf, thetaf, m,
n1, ..., nm,
x11, y11, ..., x1n1, y1n1,
...,
xm1, ym1, ..., xmnm, ymnm
```

- `(x0, y0, theta0)`: initial rear-axle-center pose.
- `(xf, yf, thetaf)`: target rear-axle-center pose.
- `m`: number of static polygonal obstacles.
- `ni`: number of vertices in obstacle `i`.
- The remaining entries are ordered `(x, y)` polygon vertices.
- Positions are in metres and headings are in radians.

The official demonstration vehicle has a 2.8 m wheelbase, 0.96 m front
overhang, 0.929 m rear overhang, and 1.942 m width, matching this project's
default `VehicleParameters`.

`official_viewer.py` is the reader/viewer distributed by the data source. The
only adaptation on import changes its data path from `BenchmarkCases/` to the
local `cases/` directory resolved relative to the script; its parsing and
visualization logic are unchanged.

## Citation

When using these cases, cite the competition report:

```bibtex
@article{Li2023TPCAP,
  author  = {Bai Li and Lili Fan and Yakun Ouyang and Shiqi Tang and
             Xiao Wang and Dongpu Cao and Fei-Yue Wang},
  title   = {Online Competition of Trajectory Planning for Automated Parking:
             Benchmarks, Achievements, Learned Lessons, and Future Perspectives},
  journal = {IEEE Transactions on Intelligent Vehicles},
  volume  = {8},
  number  = {1},
  pages   = {16--21},
  year    = {2023},
  doi     = {10.1109/TIV.2022.3228963}
}
```
