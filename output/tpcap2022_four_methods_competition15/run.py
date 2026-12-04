"""Build and run the four native pipelines from the current checkout."""
import argparse
import csv
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
METHODS = ("h_obca", "liom", "tdr_obca", "tpckc")
FIELDS = ("guide", "native", "expanded", "optimized_points", "timeout",
          "search_ms", "optimization_ms", "total_ms", "message")


def build_adapter(build, destination):
    rules = build / "CMakeFiles/tpcap_planner_defaults_tests.dir"
    flags = dict(line.split(" = ", 1) for line in (rules / "flags.make").read_text().splitlines()
                 if " = " in line)
    link = shlex.split((rules / "link.txt").read_text())
    obj = destination / "benchmark.o"
    exe = destination / "benchmark"
    subprocess.run([link[0], *shlex.split(flags["CXX_INCLUDES"]), *shlex.split(flags["CXX_FLAGS"]),
                    "-c", str(OUT / "benchmark.cpp"), "-o", str(obj)], check=True)
    link[link.index("-o") - 1] = str(obj)
    link[link.index("-o") + 1] = str(exe)
    link.remove("libplanning_self_h_obca.a")
    subprocess.run(link, cwd=build, check=True)
    return exe


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=ROOT / "build/tpcap_all")
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--cpu", type=int, default=6)
    parser.add_argument("--repeat", type=int, default=3)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    subprocess.run(["cmake", "--build", str(args.build), "--parallel", "4"], check=True)
    environment = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
                       MKL_NUM_THREADS="1", BLIS_NUM_THREADS="1")
    with tempfile.TemporaryDirectory(prefix="tpcap-four-methods-") as temp:
        exe = build_adapter(args.build, Path(temp))
        os.sched_setaffinity(0, {args.cpu})
        with (args.output / "attempts.csv").open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("case", "method", "repeat", *FIELDS))
            for run in range(args.repeat):
                directory = args.output / "trajectories" / str(run + 1)
                directory.mkdir(parents=True, exist_ok=True)
                for case in range(1, 21):
                    dataset = ROOT / "datasets/TPCAP2022/cases" / f"Case{case}.csv"
                    shift = (case - 1 + run) % len(METHODS)
                    for method in METHODS[shift:] + METHODS[:shift]:
                        trace = directory / f"Case{case:02d}_{method}.csv"
                        command = [str(exe), method, str(dataset), str(trace)]
                        try:
                            output = subprocess.run(command, env=environment, capture_output=True,
                                                    text=True, timeout=16, check=True).stdout
                        except subprocess.TimeoutExpired:
                            values = ("", "", "", "", 1, "", "", "", "16 s process watchdog")
                        except subprocess.CalledProcessError as error:
                            raise RuntimeError(f"{case}, {method}: {error.stderr}") from error
                        else:
                            row = next(line for line in output.splitlines() if line.startswith("@result,"))
                            values = next(csv.reader([row]))[1:]
                            if len(values) != len(FIELDS):
                                raise ValueError(row)
                        writer.writerow((case, method, run + 1, *values))
                        stream.flush()
                    print(f"{run + 1}/{args.repeat} Case {case:02d}", flush=True)


if __name__ == "__main__":
    main()
