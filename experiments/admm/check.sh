#!/usr/bin/env bash
# Rebuild the reference QPs and run the three offline replays.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="$here/../../build/admm"
py="$(command -v "${PYTHON:-python3}")"
mkdir -p "$out"
for name in state_bounds saturation; do
  (
    mkdir -p "$out/$name"
    cd "$out/$name"
    cp -R "$here/$name/." .
    if [[ "$name" == state_bounds ]]; then
      cp "$here/../convergence/recorded/"{model,problems}.txt .
    else
      gzip -dc raw.jsonl.gz > raw.jsonl
    fi
    "$py" generate.py
    "${CC:-cc}" -std=c11 -DHOST -O3 apps/flip_mpc/src/bench.c -lm -o host
    ./host > host.csv
    if [[ "$name" == state_bounds ]]; then
      "$py" summarize.py > summary.txt
      echo "State and input constraints: $(wc -l < results.csv) rows including header"
    else
      "$py" analyze.py
      "$py" verify.py
    fi
  )
done
"${CC:-cc}" -std=c11 -O3 "$here/policy/policy.c" -lm -o "$out/policy"
"$out/policy" > "$out/local.csv"
"$py" "$here/policy/verify.py"
"$py" "$here/policy/verify.py" "$out/local.csv"
"$py" "$here/figures/make_figures.py"
echo "Rebuilt tables and figures under build/admm/"
