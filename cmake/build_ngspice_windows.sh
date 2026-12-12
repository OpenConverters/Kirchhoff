#!/bin/bash
# Build Kirchhoff's bundled ngspice as a Windows DLL with MinGW-w64 (ABT #3584). Run by cmake/BundledNgspice.cmake in
# an MSYS2 MINGW64 shell; the same script cross-builds on Linux when MINGW_BIN holds x86_64-w64-mingw32-gcc.
#
#   build_ngspice_windows.sh <source dir> <build dir> <install prefix> <jobs> <configure switches...>
#
# What differs from the Linux build, and why:
#   * CPPFLAGS=-DSRW: ngspice's Windows locks are CRITICAL_SECTIONs that only ngSpice_Init initialises, but
#     ngSpice_nospinit() / ngSpice_nospiceinit() must run BEFORE it and already allocate: an access violation. SRW
#     locks are valid zero-initialised, and non-recursive like the pthread mutexes of the Linux build.
#   * LIBS: the C++ runtime and winpthread are linked in statically, so the DLL needs only Windows' own DLLs.
#   * the ac_cv_* answers are ngspice's own (cross-compile-shared.sh), plus /proc/meminfo, which MSYS2 emulates and a
#     Linux host has, but a Windows process cannot open.
set -euo pipefail
src=$1; bld=$2; prefix=$3; jobs=$4; shift 4
host_args=()
if [ -n "${MINGW_BIN:-}" ]; then
    export PATH="$MINGW_BIN:$PATH"
    host_args=(--build="$("$src/config.guess")")
else
    src=$(cygpath -u "$src"); bld=$(cygpath -u "$bld"); prefix=$(cygpath -u "$prefix")
fi
export ac_cv_header__proc_meminfo=no ac_cv_func_malloc_0_nonnull=yes ac_cv_func_realloc_0_nonnull=yes
libs="LIBS=-lm -lstdc++ -lpsapi -lshlwapi -Wl,-Bstatic,-lstdc++,-lwinpthread,-Bdynamic"
mkdir -p "$bld"
cd "$bld"
"$src/configure" "${host_args[@]}" --host=x86_64-w64-mingw32 "$@" CPPFLAGS=-DSRW --prefix="$prefix"
make -j"$jobs" "$libs"
make install "$libs"
