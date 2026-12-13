#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
out=build-tests
mkdir -p "$out"
src=src
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Strip the RTOS/platform headers and registration macros only.
sed -n '/^#include "scenario.h"/,/^PARAM_GROUP_START/{ /^PARAM_GROUP_START/!p; }' "$src/flip_controller.c" >"$tmp/controller_under_test.c"
cc -Wall -Werror -std=c11 -fsanitize=undefined,address -I"$src" tests/test_route.c -o "$tmp/test_route"
"$tmp/test_route" | tee "$out/route.log"
cc -Wall -Werror -Wno-unused-variable -std=c11 -fsanitize=undefined,address -I"$src" -I"$tmp" tests/test_live.c "$src/guard.c" -o "$tmp/test_live"
"$tmp/test_live" | tee "$out/callback.log"
