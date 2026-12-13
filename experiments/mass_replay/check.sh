#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
cache_root=$(bash experiments/mass_replay/prepare.sh)
export cache_root
"${CXX:-c++}" -DEIGEN_RUNTIME_NO_MALLOC -std=c++17 -I"$cache_root/include/Eigen" -I"$cache_root/src" tests/native_grid_api_unit.cpp "$cache_root"/src/tinympc/model_cache_grid.cpp -o build/grid_test
build/grid_test
bench=experiments/mass_replay/firmware_bench
bash "$bench/host_test.sh" >build/host.csv
"${PYTHON:-python3}" "$bench/analyze_host.py" build/host.csv
