#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
pin=$(git rev-parse HEAD:TinyMPC)
if ! git -C TinyMPC cat-file -e "$pin:src/tinympc/types.hpp" 2>/dev/null; then
    echo "Run git submodule update --init TinyMPC from the project root." >&2
    exit 1
fi
mkdir -p build
stage=$(mktemp -d "$PWD/build/cache.XXXXXXXX")
git -C TinyMPC archive "$pin" src include | tar -x -C "$stage"
git apply --directory="${stage#"$PWD/"}" patches/tinympc-cache.patch
printf '%s\n' "$stage"
