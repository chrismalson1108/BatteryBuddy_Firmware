#!/usr/bin/env bash
# Run every host-side test: the C++ vector suites, the Python script tests, a
# C++11 syntax check over the pure headers, the LittleFS storage harness and the
# SocStore Rin harness.
#   scripts/run_host_tests.sh
#
# This is the gate CLAUDE.md names and CI runs on every pull request and before
# every publish.  It needs only g++, gcc and python3 - no PlatformIO, no board.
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
CC="${CC:-gcc}"
export PYTHONDONTWRITEBYTECODE=1

OUT="$(mktemp -d "${TMPDIR:-/tmp}/bb-host-tests.XXXXXX")"
trap 'rm -rf "$OUT"' EXIT

failed=0
ran=0
fail() { echo "  FAIL $1"; failed=$((failed + 1)); }

echo "== [1/6] C++ vector suites (gnu++17, host)"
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

echo "== [2/6] AddressSanitizer pass (only suites that parse stored bytes)"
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

echo "== [3/6] Python script tests (run as scripts, from the repo root)"
for t in scripts/test_*.py; do
  [ -e "$t" ] || continue
  if python3 "$t" >"$OUT/py.out" 2>&1; then
    echo "  PASS $(basename "$t")"
  else
    fail "$(basename "$t")"; tail -15 "$OUT/py.out" | sed 's/^/    /'
  fi
done

echo "== [4/6] pure headers compile as gnu++11 (the board's standard)"
# Each header is included by a one-line translation unit rather than compiled
# directly, because g++ warns about #pragma once in a main file. Headers that do
# not exist yet are skipped, so this list can run ahead of the code.
n11=0
for h in src/Estimate.h src/OcvWindows.h src/RestWindow.h src/VoltScale.h \
         src/CrankSlots.h src/Soc.h src/CarState.h src/Live.h \
         src/CrankRecord.h src/CrankGate.h src/CrankAnalysis.h \
         src/StorePolicy.h src/ClockMath.h src/OtaPolicy.h src/Crc32.h \
         src/LogSample.h src/LogCodec.h src/CrankLayouts.h src/CrashReport.h src/SocStore.h src/ZeroGuard.h \
         src/FlashLayout.h src/RinTrend.h src/I2cRegs.h src/TempStuck.h src/OcvAnchor.h \
         src/CalibPolicy.h src/ZeroTemp.h src/CurrentGuard.h src/LogTrigger.h src/OcvSnapshot.h src/RestDespike.h \
         src/WifiPolicy.h src/UplinkPayload.h src/CaRoots.h src/PreSync.h \
         lib/Ble/src/BleWire.h lib/Ble/src/Opcodes.h lib/Ble/src/BulkStage.h lib/Ble/src/CalCmd.h \
         lib/Ble/src/RemoteConsole.h lib/Log/src/LogCapture.h; do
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

echo "== [5/6] the storage harness: src/Store.cpp on the board's littlefs (test/littlefs)"
# !! THE ONE TEST THAT RUNS A FILESYSTEM. Every other suite is pure; this builds
# the real Store.cpp against host shims and the vendored littlefs v2.9.1 - the
# version the board's core bundles, bug and all - on an emulated copy of the
# 896 KB partition, and runs the board's own state, migration, months of use,
# power cuts and a full partition. Running out of space there is the same
# integer divide by zero that PANICked the board (FlashLayout.h), so a layout
# change that can exhaust the flash fails here before it reaches a car.
if [ -e test/littlefs/build.sh ]; then
  if CXX="$CXX" CC="$CC" bash test/littlefs/build.sh "$OUT/storefs" >"$OUT/storefs.build" 2>&1; then
    if grep -q 'warning:' "$OUT/storefs.build"; then
      echo "  WARN storage harness build"; grep 'warning:' "$OUT/storefs.build" | head -5 | sed 's/^/    /'
    fi
    if "$OUT/storefs/store_harness" >"$OUT/storefs.run" 2>&1; then
      echo "  PASS store_harness - $(tail -1 "$OUT/storefs.run")"
      grep -E '^    [0-9]' "$OUT/storefs.run"
    else
      fail "store_harness"; tail -25 "$OUT/storefs.run" | sed 's/^/    /'
    fi
  else
    fail "store_harness (build)"; sed -n '1,25p' "$OUT/storefs.build" | sed 's/^/    /'
  fi
else
  echo "  skipped: test/littlefs/build.sh does not exist"
fi

echo "== [6/6] the SocStore Rin harness: src/SocStore.cpp across reboots and power cuts (test/socstore)"
# The Rin trend baseline (RinTrend.h) is only as good as what NVS gives back
# after a reset, and this board resets about once per app sync. This builds the
# real SocStore.cpp against a file-backed Preferences, runs one process per boot,
# and cuts the power after every NVS write of a battery swap (0.31.1).
if [ -e test/socstore/build.sh ]; then
  if CXX="$CXX" bash test/socstore/build.sh "$OUT/socstore" >"$OUT/socstore.build" 2>&1; then
    if grep -q 'warning:' "$OUT/socstore.build"; then
      echo "  WARN socstore harness build"; grep 'warning:' "$OUT/socstore.build" | head -5 | sed 's/^/    /'
    fi
    if "$OUT/socstore/rin_harness" "$OUT/socstore" >"$OUT/socstore.run" 2>&1; then
      echo "  PASS rin_harness - $(tail -1 "$OUT/socstore.run")"
    else
      fail "rin_harness"; grep -E 'FAIL|exited' "$OUT/socstore.run" | head -20 | sed 's/^/    /'
    fi
  else
    fail "rin_harness (build)"; sed -n '1,25p' "$OUT/socstore.build" | sed 's/^/    /'
  fi
else
  echo "  skipped: test/socstore/build.sh does not exist"
fi

echo "== RTC layout of the built ELF (scripts/check_rtc_layout.py), when one is built"
# The OTA reboot carries RTC_NOINIT memory from the old image to the new one,
# so no .rtc_noinit symbol may move (0.47.0, review R-F2). CI runs this after
# `pio run`; here it runs only when an ELF and the xtensa nm are present.
ELF=.pio/build/batterybuddy_wifi16/firmware.elf
if [ -e "$ELF" ] && python3 -c 'import sys; sys.path.insert(0, "scripts"); import check_rtc_layout as c; sys.exit(0 if c.find_nm() else 1)' 2>/dev/null; then
  if python3 scripts/check_rtc_layout.py "$ELF" >"$OUT/rtc.out" 2>&1; then
    echo "  PASS $(tail -1 "$OUT/rtc.out")"
  else
    fail "rtc layout"; sed 's/^/    /' "$OUT/rtc.out"
  fi
else
  echo "  skipped: no built ELF ($ELF) or no xtensa nm - CI checks it after pio run"
fi

echo
if [ "$failed" -eq 0 ]; then
  echo "HOST TESTS: PASS"
else
  echo "HOST TESTS: FAIL ($failed)"
  exit 1
fi
