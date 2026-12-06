#!/bin/bash
# End-to-end proof that the in-process ngspice runner works in WebAssembly: compile
# tests/wasm_ngspice_smoke.cpp + src/NgspiceRunner.cpp with emcc, link the bundled WASM libngspice (ngspice 47
# + patches, built by cmake/BundledNgspice.cmake in an `emcmake cmake ... -DENABLE_NGSPICE=ON` build dir), and run
# it under node. Expected output: "RC v(out) = 10.0 V".
#
# Usage:  scripts/run_wasm_ngspice_smoke.sh [wasm_build_dir]   (default: build-wasm-ng)
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WB="${1:-$ROOT/build-wasm-ng}"
# The ngspice the build dir links (an older _deps/ngspice-* dir from before a patch change may still exist).
mapfile -t LIBS < <(grep -o '_deps/ngspice-[^ /]*/install/lib/libngspice\.so\.0\.0\.16' "$WB/build.ninja" 2>/dev/null | sort -u)
[ "${#LIBS[@]}" -eq 1 ] || { echo "expected one bundled ngspice linked in $WB/build.ninja, found ${#LIBS[@]}" >&2; exit 1; }
NG="$WB/${LIBS[0]%/lib/libngspice.so.0.0.16}"
EMSDK_ENV="${EMSDK_ENV:-/home/alf/emsdk/emsdk_env.sh}"
OUT="$ROOT/build-wasm/smoke"

LIB="$NG/lib/libngspice.so.0.0.16"
[ -f "$LIB" ] || { echo "WASM libngspice not found: $LIB (build the WASM build dir with -DENABLE_NGSPICE=ON)" >&2; exit 1; }
# shellcheck disable=SC1090
source "$EMSDK_ENV" >/dev/null 2>&1
mkdir -p "$OUT"; cd "$OUT"

echo "=== emcc compile (NgspiceRunner.cpp + smoke main + WASM libngspice) ==="
emcc -std=c++17 -DENABLE_NGSPICE -O2 -fwasm-exceptions -sSUPPORT_LONGJMP=wasm \
  -I "$ROOT/src" -I "$NG/include" \
  "$ROOT/tests/wasm_ngspice_smoke.cpp" "$ROOT/src/NgspiceRunner.cpp" "$LIB" \
  -sALLOW_MEMORY_GROWTH -sEXIT_RUNTIME=1 \
  -o smoke.js

echo "=== run under node ==="
node smoke.js
