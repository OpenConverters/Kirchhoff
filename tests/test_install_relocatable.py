#!/usr/bin/env python3
"""ABT #3015: an installed Kirchhoff runtime tree is relocatable and loads ITS OWN bundled libngspice.

Guards, on a configured + built native build directory:
  1. `cmake --install <build> --component Kirchhoff_Runtime` puts PyKirchhoff (and libKirchhoffApi when built)
     next to libngspice.so.0, all in one directory.
  2. Every installed Kirchhoff module has RUNPATH exactly $ORIGIN (no build-tree path) and NEEDs libngspice.so.0;
     the installed libngspice.so.0 is byte-identical to the build's bundled library.
  3. After the tree is MOVED to another directory, a fresh Python process (LD_LIBRARY_PATH removed) imports
     PyKirchhoff from the moved tree, runs an RC deck in-process to COMPLETED with the right answer, and the
     ONLY libngspice mapped into that process is the moved tree's file (not the system libngspice.so.0, not the
     build tree's). libKirchhoffApi, when installed, is checked the same way through ctypes.

Run: python3 tests/test_install_relocatable.py <build-dir>     (exit 0 = pass, 1 = a guard failed)
The Python interpreter must be the one PyKirchhoff was built for.
"""
import filecmp
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


def dynamic(elf):
    out = subprocess.run(["readelf", "-d", str(elf)], check=True, capture_output=True, text=True).stdout
    needed = re.findall(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]", out)
    runpath = re.findall(r"\((?:RUNPATH|RPATH)\)\s+Library r(?:un)?path: \[([^\]]*)\]", out)
    return needed, runpath


CHILD = r'''
import ctypes, sys
from pathlib import Path
d = Path(sys.argv[1])
sys.path.insert(0, str(d))
import PyKirchhoff
assert Path(PyKirchhoff.__file__).resolve().parent == d.resolve(), PyKirchhoff.__file__
deck = """rc
V1 in 0 DC 10
R1 in out 1k
C1 out 0 1u
.tran 10u 10m
.control
run
meas tran vend FIND v(out) AT=10m
.endc
.end
"""
r = PyKirchhoff.run_ngspice_console_run(deck, 60.0)
print("STATUS", r["status"].name)
m = [l for l in r["console"].splitlines() if l.strip().startswith("vend")]
print("VEND", m[0].split("=")[1].split()[0] if m else "none")
if len(sys.argv) > 2:
    ctypes.CDLL(sys.argv[2])
maps = {l.split()[-1] for l in open("/proc/self/maps") if "libngspice" in l}
for p in sorted(maps):
    print("MAPPED", p)
'''


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    build = Path(sys.argv[1]).resolve()
    cache = (build / "CMakeCache.txt").read_text()
    m = re.search(r"^KIRCHHOFF_INSTALL_RUNTIME_DIR:STRING=(.*)$", cache, re.M)
    check(m is not None, "build cache defines KIRCHHOFF_INSTALL_RUNTIME_DIR (configured with the install rules)")
    if not m:
        return 1
    rel = m.group(1)
    bundled = sorted(build.glob("_deps/ngspice-*/install/lib/libngspice.so.0"))
    check(len(bundled) == 1, f"exactly one bundled libngspice.so.0 in the build tree ({len(bundled)})")
    if len(bundled) != 1:
        return 1

    with tempfile.TemporaryDirectory(prefix="kh-install-") as tmp:
        staged, moved = Path(tmp) / "staged", Path(tmp) / "elsewhere" / "moved"
        subprocess.run(["cmake", "--install", str(build), "--component", "Kirchhoff_Runtime",
                        "--prefix", str(staged)], check=True, capture_output=True, text=True)
        moved.parent.mkdir()
        shutil.move(str(staged), str(moved))
        d = moved / rel
        files = sorted(p.name for p in d.iterdir())
        print("installed:", files)
        py = [p for p in d.glob("PyKirchhoff*.so")]
        api = d / "libKirchhoffApi.so"
        ng = d / "libngspice.so.0"
        check(len(py) == 1, "PyKirchhoff installed")
        check(ng.is_file() and not ng.is_symlink(), "libngspice.so.0 installed as a regular file")
        if len(py) != 1 or not ng.is_file():
            return 1
        check(filecmp.cmp(ng, bundled[0].resolve(), shallow=False),
              "installed libngspice.so.0 == the build's bundled library (bytes)")
        for mod in py + ([api] if api.exists() else []):
            needed, runpath = dynamic(mod)
            check("libngspice.so.0" in needed, f"{mod.name} NEEDs libngspice.so.0")
            check(runpath == ["$ORIGIN"], f"{mod.name} RUNPATH is exactly $ORIGIN (got {runpath})")

        env = {k: v for k, v in os.environ.items() if k not in ("LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONPATH")}
        args = [sys.executable, "-c", CHILD, str(d)] + ([str(api)] if api.exists() else [])
        r = subprocess.run(args, capture_output=True, text=True, env=env, cwd=tmp)
        print(r.stdout, end="")
        if r.returncode != 0:
            print(r.stderr)
        check(r.returncode == 0, "moved PyKirchhoff imports and runs the deck in a fresh process")
        out = r.stdout
        check("STATUS COMPLETED" in out, "deck status COMPLETED")
        vend = re.search(r"^VEND (\S+)", out, re.M)
        ok = False
        if vend:
            try:
                ok = abs(float(vend.group(1)) - 10.0 * (1 - 2.718281828459045 ** -10)) < 1e-3
            except ValueError:
                ok = False
        check(ok, f"RC deck v(out) at 10 tau = 10*(1-e^-10) V (got {vend.group(1) if vend else None})")
        mapped = re.findall(r"^MAPPED (.+)$", out, re.M)
        check(mapped == [str(ng.resolve())],
              f"the only libngspice in the process is the moved tree's ({mapped})")
    print("PASS" if not FAILS else f"{len(FAILS)} guard(s) failed")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
