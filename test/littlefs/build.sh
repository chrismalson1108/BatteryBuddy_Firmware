#!/usr/bin/env bash
# Build the storage harness: the real src/Store.cpp + lib/Log against the host
# shims and the vendored littlefs. Usage: build.sh <out-dir> [store.cpp]
# (the optional second argument builds a different Store.cpp - the pre-0.30
# one, to reproduce the crash this harness was written for).
set -eu
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$1"; STORE_CPP="${2:-$ROOT/src/Store.cpp}"
CXX="${CXX:-g++}"; CC="${CC:-gcc}"
B="$OUT/build"; rm -rf "$B"; mkdir -p "$B"
# Every src header, then the shims OVER the Arduino-bound ones: a quoted
# #include finds the includer's own directory first, so the overlay has to
# sit beside Store.cpp rather than earlier on the include path.
cp "$ROOT"/src/*.h "$B"/
cp "$STORE_CPP" "$B/Store.cpp"
cp "$ROOT"/test/littlefs/shim/*.h "$ROOT"/test/littlefs/shim/shim.cpp "$B"/
cp "$ROOT"/lib/Log/src/Log.h "$ROOT"/lib/Log/src/LogCapture.h "$ROOT"/lib/Log/src/Log.cpp "$B"/
LFS="$ROOT/test/third_party/littlefs"
"$CC" -std=gnu99 -O1 -c "$LFS/lfs.c" -o "$B/lfs.o" -I "$LFS" -DLFS_NO_DEBUG -DLFS_NO_WARN
"$CC" -std=gnu99 -O1 -c "$LFS/lfs_util.c" -o "$B/lfs_util.o" -I "$LFS"
# -Dtruncate: a direct POSIX truncate("/littlefs/...") lands on the emulated
# flash (shim.cpp, bb_vfs_truncate), as the board's VFS routes it.
"$CXX" -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -Dtruncate=bb_vfs_truncate -I "$B" -I "$LFS" \
  "$B/Store.cpp" "$B/shim.cpp" "$B/Log.cpp" "$ROOT/test/littlefs/store_harness.cpp" \
  "$B/lfs.o" "$B/lfs_util.o" -o "$OUT/store_harness"
