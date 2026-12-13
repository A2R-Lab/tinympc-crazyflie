#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../../.."
cache_root=$(bash experiments/mass_replay/prepare.sh)
export cache_root
out=experiments/mass_replay/simulation
g++ -O3 -DNDEBUG -DTINY_USE_FLOAT -std=c++17 -I"$cache_root/include/Eigen" -I"$cache_root/src" "$out/benchmark.cpp" "$cache_root"/src/tinympc/admm.cpp "$cache_root"/src/tinympc/tiny_api.cpp "$cache_root"/src/tinympc/rho_benchmark.cpp "$cache_root"/src/tinympc/model_cache_grid.cpp -o "$out/mass_benchmark"
"$out/mass_benchmark" "$out"
