#!/usr/bin/env bash
# Run every host-side test: the C++ vector suites, the Python script tests, and
# a C++11 syntax check over the pure headers.  scripts/run_host_tests.sh
#
# This is the gate CLAUDE.md names and CI runs on every pull request and before
# every publish.  It needs only g++ and python3 - no PlatformIO, no board.
#
# !! IT RUNS FROM THE REPO ROOT, WHATEVER DIRECTORY YOU CALL IT FROM. The Python
# tests assume root-relative paths, and `python3 -m unittest discover` fails on
# this layout, so each scripts/test_*.py is run as a script instead.
#
# !! THE C++ SUITES BUILD WITH gnu++17 BUT THE BOARD BUILDS WITH gnu++11.
# A header that quietly uses a C++14/17 feature passes every vector suite and
# then fails the ESP32 compile. The last step below compiles each pure header on
# its own as gnu++11, so that mistake is caught here, in seconds, on a host.
#
# Nothing is written into the tree: binaries go to a temp dir that is removed on
# exit, and Python bytecode is disabled so no __pycache__ appears.

set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 2
CXX="${CXX:-g++}"
export PYTHONDONTWRITEBYTECODE=1

OUT="$(mktemp -d "${TMPDIR:-/tmp}/bb-host-tests.XXXXXX")"
trap 'rm -rf "$OUT"' EXIT

failed=0
ran=0
fail() { echo "  FAIL $1"; failed=$((failed + 1)); }

echo "== [1/4] C++ vector suites (gnu++17, host)"
for f in test/*_vectors.cpp; do
  [ -e "$f" ] || continue
  name="$(basename "$f" .cpp)"
  ran=$((ran + 1))
  if ! "$CXX" -std=gnu++17 -O1 -Wall -Wextra -I src -I lib "$f" -o "$OUT/$name" 2>"$OUT/$name.build"; then
    fail "$name (build)"; sed -n '1,25p' "$OUT/$name.build" | sed 's/^/    /'; continue
  fi
  # A warning does not fail the suite, but it is shown: the suites are the only
  # place -Wextra sees the pure headers under a different compiler.
  if grep -q 'warning:' "$OUT/$name.build"; then
    echo "  WARN $name"; grep 'warning:' "$OUT/$name.build" | head -5 | sed 's/^/    /'
  fi
  if "$OUT/$name" >"$OUT/$name.run" 2>&1; then
    echo "  PASS $name"
  else
    fail "$name"; tail -20 "$OUT/$name.run" | sed 's/^/    /'
  fi
done
[ "$ran" -gt 0 ] || { echo "  FAIL no test/*_vectors.cpp found - wrong directory?"; failed=$((failed + 1)); }

echo "== [2/4] AddressSanitizer pass (only suites that parse stored bytes)"
# The crank-record migration reads a struct from flash bytes; an out-of-bounds
# read there is invisible to a plain build. Skipped until that suite exists.
if [ -e test/crankmigrate_vectors.cpp ]; then
  if "$CXX" -std=gnu++17 -O1 -g -fsanitize=address -fno-omit-frame-pointer \
       -I src -I lib test/crankmigrate_vectors.cpp -o "$OUT/crankmigrate_asan" 2>"$OUT/asan.build" \
     && "$OUT/crankmigrate_asan" >"$OUT/asan.run" 2>&1; then
    echo "  PASS crankmigrate_vectors (ASan)"
  else
    fail "crankmigrate_vectors (ASan)"
    cat "$OUT/asan.build" "$OUT/asan.run" 2>/dev/null | tail -25 | sed 's/^/    /'
  fi
else
  echo "  skipped: test/crankmigrate_vectors.cpp does not exist"
fi

echo "== [3/4] Python script tests (run as scripts, from the repo root)"
for t in scripts/test_*.py; do
  [ -e "$t" ] || continue
  if python3 "$t" >"$OUT/py.out" 2>&1; then
    echo "  PASS $(basename "$t")"
  else
    fail "$(basename "$t")"; tail -15 "$OUT/py.out" | sed 's/^/    /'
  fi
done

echo "== [4/4] pure headers compile as gnu++11 (the board's standard)"
# Each header is included by a one-line translation unit rather than compiled
# directly, because g++ warns about #pragma once in a main file. Headers that do
# not exist yet are skipped, so this list can run ahead of the code.
n11=0
for h in src/Estimate.h src/OcvWindows.h src/RestWindow.h src/VoltScale.h \
         src/CrankSlots.h src/Soc.h src/CarState.h src/Live.h \
         src/CrankRecord.h src/CrankGate.h src/CrankAnalysis.h \
         src/StorePolicy.h src/ClockMath.h src/OtaPolicy.h src/Crc32.h \
         src/LogSample.h src/LogCodec.h src/CrankLayouts.h src/CrashReport.h src/SocStore.h src/ZeroGuard.h \
         lib/Ble/src/BleWire.h lib/Ble/src/Opcodes.h lib/Ble/src/BulkStage.h; do
  [ -e "$h" ] || continue
  n11=$((n11 + 1))
  if printf '#include "%s"\n' "$ROOT/$h" \
       | "$CXX" -std=gnu++11 -fsyntax-only -Wall -Wextra -x c++ -I src -I lib -I lib/Ble/src - 2>"$OUT/h11.err"; then
    echo "  PASS $h"
  else
    fail "$h (gnu++11)"; sed -n '1,15p' "$OUT/h11.err" | sed 's/^/    /'
  fi
done
[ "$n11" -gt 0 ] || { echo "  FAIL no pure header found"; failed=$((failed + 1)); }

echo
if [ "$failed" -eq 0 ]; then
  echo "HOST TESTS: PASS"
else
  echo "HOST TESTS: FAIL ($failed)"
  exit 1
fi
