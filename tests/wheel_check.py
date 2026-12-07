#!/usr/bin/env python3
"""ABT #3015: check an INSTALLED PyKirchhoff wheel (the environment's only libngspice + libKirchhoffApi).

Guards, against the PyKirchhoff package the running interpreter imports (run it outside the source tree):
  1. site-packages/PyKirchhoff holds exactly one PyKirchhoff*.so, libKirchhoffApi.so, libngspice.so.0,
     include/KirchhoffApi.hpp and include/ngspice/sharedspice.h; no PyKirchhoff.libs/ graft (auditwheel added
     no second copy) and no other libngspice* file anywhere in the package.
  2. The extension and libKirchhoffApi.so have RUNPATH exactly $ORIGIN; libKirchhoffApi.so NEEDs libngspice.so.0;
     the extension NEEDs libKirchhoffApi.so and NOT libngspice.so.0.
  3. ONE ngspice runner in the package: libKirchhoffApi.so DEFINES and exports Kirchhoff's runner entry points
     (run_ngspice_in_process / _chunked / run_ngspice_console[_run]); the extension only IMPORTS them and
     references no ngSpice_* function, so every module of the process drives libngspice through the same
     runner (one initialisation state, one run lock).
  4. A fresh process (LD_LIBRARY_PATH / LD_PRELOAD removed) imports PyKirchhoff, runs an RC deck in-process to
     COMPLETED with v(out) = 10 V within 0.1 %, loads libKirchhoffApi.so through ctypes, and maps exactly one
     libngspice and one libKirchhoffApi: the package's files.

Run: python tests/wheel_check.py        (exit 0 = pass, 1 = a guard failed)
"""
import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


RUNNER = ("run_ngspice_in_process", "run_ngspice_in_process_chunked", "run_ngspice_console_run",
          "run_ngspice_console")


def dyn_syms(elf):
    """{demangled-ish name: defined?} of the dynamic symbol table (readelf --dyn-syms -W, C++ demangled)."""
    out = subprocess.run(["readelf", "--dyn-syms", "-W", "-C", str(elf)], check=True, capture_output=True,
                         text=True).stdout
    syms = []
    for line in out.splitlines():
        f = line.split(None, 7)
        if len(f) == 8 and f[0].endswith(":"):
            syms.append((f[7], f[6] != "UND", f[4], f[5]))   # name, defined, bind, visibility
    return syms


def runner_entries(syms, defined):
    """The runner entry points (Kirchhoff::<name>(...)) among `syms` that are defined (or undefined)."""
    found = set()
    for name, isdef, bind, vis in syms:
        for r in RUNNER:
            if name.startswith(f"Kirchhoff::{r}(") and isdef == defined and (not defined or
                                                                            (bind == "GLOBAL" and vis == "DEFAULT")):
                found.add(r)
    return found


def dynamic(elf):
    out = subprocess.run(["readelf", "-d", str(elf)], check=True, capture_output=True, text=True).stdout
    needed = re.findall(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]", out)
    runpath = re.findall(r"\((?:RUNPATH|RPATH)\)\s+Library r(?:un)?path: \[([^\]]*)\]", out)
    return needed, runpath


CHILD = r'''
import ctypes, sys
import PyKirchhoff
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
ctypes.CDLL(str(PyKirchhoff.kirchhoff_api_path()))
seen = set()
for l in open("/proc/self/maps"):
    p = l.split(None, 5)
    if len(p) == 6 and ("/libngspice" in p[5] or "/libKirchhoffApi" in p[5]):
        seen.add(p[5].strip())
for p in sorted(seen):
    print("MAPPED", p)
'''


def main():
    spec = importlib.util.find_spec("PyKirchhoff")
    check(spec is not None and bool(spec.submodule_search_locations), "PyKirchhoff is an installed package")
    if FAILS:
        return 1
    pkg = Path(spec.submodule_search_locations[0]).resolve()
    print("package", pkg)
    exts = sorted(pkg.glob("PyKirchhoff*.so"))
    check(len(exts) == 1, f"exactly one PyKirchhoff extension ({[e.name for e in exts]})")
    for rel in ("libKirchhoffApi.so", "libngspice.so.0", "include/KirchhoffApi.hpp", "include/ngspice/sharedspice.h"):
        check((pkg / rel).is_file(), f"package holds {rel}")
    ngs = sorted(str(p.relative_to(pkg)) for p in pkg.rglob("libngspice*"))
    check(ngs == ["libngspice.so.0"], f"exactly one libngspice file in the package ({ngs})")
    graft = pkg.parent / "PyKirchhoff.libs"
    check(not graft.exists(), f"no auditwheel graft dir {graft}")
    for elf in exts[:1] + [pkg / "libKirchhoffApi.so"]:
        if elf.is_file():
            needed, runpath = dynamic(elf)
            check(runpath == ["$ORIGIN"], f"{elf.name} RUNPATH is exactly $ORIGIN ({runpath})")
            if elf.name == "libKirchhoffApi.so":
                check("libngspice.so.0" in needed, f"{elf.name} NEEDs libngspice.so.0")
            else:
                check("libKirchhoffApi.so" in needed, f"{elf.name} NEEDs libKirchhoffApi.so ({needed})")
                check("libngspice.so.0" not in needed, f"{elf.name} does not NEED libngspice.so.0 ({needed})")
    if exts and (pkg / "libKirchhoffApi.so").is_file():
        api, ext = dyn_syms(pkg / "libKirchhoffApi.so"), dyn_syms(exts[0])
        check(runner_entries(api, True) == set(RUNNER),
              f"libKirchhoffApi.so defines and exports the runner ({sorted(runner_entries(api, True))})")
        check(runner_entries(ext, True) == set(), f"the extension defines no runner ({sorted(runner_entries(ext, True))})")
        check(runner_entries(ext, False) >= {"run_ngspice_console_run"},
              f"the extension imports the runner ({sorted(runner_entries(ext, False))})")
        ng = sorted({n for n, *_ in ext if n.startswith("ngSpice_")})
        check(ng == [], f"the extension references no ngSpice_* function ({ng})")
    env = {k: v for k, v in os.environ.items() if k not in ("LD_LIBRARY_PATH", "LD_PRELOAD")}
    out = subprocess.run([sys.executable, "-c", CHILD], capture_output=True, text=True, env=env, cwd="/")
    print(out.stdout.strip())
    check(out.returncode == 0, f"child rc 0 ({out.stderr.strip()[-2000:]})")
    check("STATUS COMPLETED" in out.stdout, "RC deck COMPLETED")
    v = re.search(r"^VEND (\S+)", out.stdout, re.M)
    try:
        vend = float(v.group(1)) if v else None
    except ValueError:
        vend = None
    check(vend is not None and abs(vend - 10.0) < 0.01, f"v(out) at 10 ms = 10 V ({vend})")
    mapped = sorted(l.split(" ", 1)[1] for l in out.stdout.splitlines() if l.startswith("MAPPED "))
    want = sorted([str(pkg / "libKirchhoffApi.so"), str(pkg / "libngspice.so.0")])
    check([str(Path(m).resolve()) for m in mapped] == want, f"maps exactly {want} ({mapped})")
    print("PASS" if not FAILS else f"{len(FAILS)} FAIL")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
