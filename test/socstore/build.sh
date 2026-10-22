#!/usr/bin/env bash
# Build the SocStore Rin harness: the real src/SocStore.cpp against host shims
# (Preferences backed by a file, so NVS survives the harness's reboots).
# Usage: build.sh <out-dir>; then run <out-dir>/rin_harness <out-dir>.
set -eu
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$1"; CXX="${CXX:-g++}"
B="$OUT/build"; rm -rf "$B"; mkdir -p "$B"
# Every src header, then the shims OVER the Arduino-bound ones (Store.h among
# them): a quoted #include finds the includer's own directory first, so the
# overlay has to sit beside SocStore.cpp rather than earlier on the path.
cp "$ROOT"/src/*.h "$B"/
cp "$ROOT"/test/socstore/shim/*.h "$B"/
cp "$ROOT/src/SocStore.cpp" "$B/SocStore.cpp"
"$CXX" -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -I "$B" \
  "$B/SocStore.cpp" "$ROOT/test/socstore/rin_harness.cpp" -o "$OUT/rin_harness"
