#!/usr/bin/env bash
# Build and run the host-side unit tests (no PlatformIO / hardware needed).
# Usage: native_test/run.sh   (run from repo root)
set -euo pipefail
cd "$(dirname "$0")/.."

CXX=${CXX:-g++}
FLAGS="-std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Isrc -Inative_test -Inative_test/vendor"
OUT=native_test/build
mkdir -p "$OUT"

echo "== Building core tests =="
$CXX $FLAGS native_test/test_core.cpp   -o "$OUT/test_core"
echo "== Building admit tests =="
$CXX $FLAGS native_test/test_admit.cpp  -o "$OUT/test_admit"
echo "== Building tracker tests =="
$CXX $FLAGS native_test/test_tracker.cpp -o "$OUT/test_tracker"
echo "== Building parser tests =="
$CXX $FLAGS native_test/test_parser.cpp -o "$OUT/test_parser"

echo "== Running =="
rc=0
"$OUT/test_core"    || rc=1
"$OUT/test_admit"   || rc=1
"$OUT/test_tracker" || rc=1
"$OUT/test_parser"  || rc=1
exit $rc
