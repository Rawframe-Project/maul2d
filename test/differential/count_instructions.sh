#!/usr/bin/env bash
# Counts the instructions Maul2D and Box2D v3 retire inside their step
# (m2World_Step, b2World_Step) on each speed scene, single-threaded,
# under callgrind: a measure the machine's load and clock do not move.
# docs/internals/performance.md keeps the results. It takes the Clang
# build: valgrind 3.22 cannot decode an AVX2 vmovq that GCC 14 emits.
#
#   test/differential/count_instructions.sh [build dir]   (default out/linux-differential-clang)
set -euo pipefail

build=${1:-out/linux-differential-clang}
speed="$build/differential_speed"
[ -x "$speed" ] || { echo "no $speed: build the linux-differential-clang preset first" >&2; exit 1; }
command -v valgrind >/dev/null || { echo "valgrind is not installed" >&2; exit 1; }

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

count() { # scene library step-function
    valgrind --tool=callgrind --toggle-collect="$3" --callgrind-out-file="$work/out" \
        "$speed" "$1" "$2" 1 >/dev/null 2>"$work/log"
    sed -n 's/^summary: *//p' "$work/out"
}

printf '%-14s %16s %16s %7s\n' scene "maul2d Ir/step" "box2d Ir/step" ratio
steps=300 # every speed scene's default
for scene in large_pyramid scatter joint_grid bullets; do
    maul=$(count "$scene" maul2d m2World_Step)
    box2d=$(count "$scene" box2d b2World_Step)
    awk -v s="$scene" -v m="$maul" -v b="$box2d" -v n="$steps" \
        'BEGIN { printf "%-14s %16.0f %16.0f %7.2f\n", s, m / n, b / n, m / b }'
done
