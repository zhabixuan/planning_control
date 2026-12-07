#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 2 ]]; then
  echo "usage: bash control/benchmark/run_acceptance.sh BUILD_DIR NEW_OUTPUT_DIR" >&2
  exit 2
fi
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
build_dir=$(realpath -m -- "$1")
result_dir=$(realpath -m -- "$2")
mkdir -- "$result_dir"
cpu_binding=()
if [[ -n "${PARKING_ACCEPTANCE_CPU:-}" ]]; then
  cpu_binding=(taskset -c "$PARKING_ACCEPTANCE_CPU")
fi
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cmake -S "$repo_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$build_dir" --parallel "${PARKING_ACCEPTANCE_BUILD_JOBS:-4}"
benchmark="$build_dir/artificial_reference_nmpc_benchmark"
cases=("$repo_dir"/datasets/TPCAP2022/cases/Case{1..20}.csv)

{
  date -Is
  uname -sr
  lscpu | sed -n '/Model name\|型号名称/p'
  pkg-config --modversion ipopt
  printf 'cpu_binding=%s\n' "${PARKING_ACCEPTANCE_CPU:-unbound}"
  printf 'OMP_NUM_THREADS=%s\nOPENBLAS_NUM_THREADS=%s\n' "$OMP_NUM_THREADS" "$OPENBLAS_NUM_THREADS"
} > "$result_dir/host.txt"

ctest --test-dir "$build_dir" --output-on-failure > "$result_dir/ctest.log" 2>&1 || true

run_suite() {
  local log=$1 status=0
  shift
  "${cpu_binding[@]}" "$benchmark" "$@" > "$result_dir/$log.console.log" 2>&1 || status=$?
  # Exit 1 carries measured failures, such as a planner that found no path.
  # The scorer still needs every suite's artifact.
  if (( status > 1 )); then
    cat -- "$result_dir/$log.console.log" >&2
    return "$status"
  fi
}

run_suite nominal "$result_dir/nominal_final" --repeat=3 "${cases[@]}"
run_suite frozen_reference "$result_dir/nominal_final" --audit-frozen-reference --repeat=3 "${cases[@]}"
run_suite fault "$result_dir/fault" --suite=fault --repeat=3
run_suite perturbation "$result_dir/perturbation" --suite=perturbation --repeat=3
python3 "$repo_dir/control/benchmark/evaluate_acceptance.py" "$result_dir"
