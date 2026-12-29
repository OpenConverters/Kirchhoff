"""Generates a dataset version: python run.py --kirchhoff-build DIR --mkf-python PYTHON --out DIR --per-wizard N

The dataset is written once: an existing --out is refused, a new engine version makes a new dataset version.
"""
import argparse
import datetime
import hashlib
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from importlib.metadata import version

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OPEN_PER_WIZARD = 16     # converters per wizard in the open part; the held-out ones are drawn after MKF is frozen


def _git(*args, cwd=ROOT):
    return subprocess.run(["git", "-C", cwd, *args], check=True, capture_output=True, text=True).stdout.strip()


def _start(build):
    sys.path.insert(0, build)
    import checks
    global VALIDATOR
    VALIDATOR = checks.make_schema_validator(os.path.join(ROOT, "deps"))


def _work(sample):
    import pipeline
    started = time.time()
    return sample, pipeline.process(sample, VALIDATOR), time.time() - started


def _ask_mkf(python, paths):
    """{path: error or None} and the PyOpenMagnetics version, from its own process."""
    run = subprocess.run([python, os.path.join(HERE, "mkf_check.py"), *paths], capture_output=True, text=True)
    lines = [json.loads(line) for line in run.stdout.splitlines() if line.startswith("{")]
    if run.returncode or len(lines) != len(paths) + 1:
        raise RuntimeError(f"mkf_check.py exit {run.returncode}, {len(lines) - 1} of {len(paths)} answers: {run.stderr[-2000:]}")
    return {a["file"]: a["error"] for a in lines[1:]}, lines[0]["PyOpenMagnetics"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--kirchhoff-build", required=True, help="the build directory that holds PyKirchhoff")
    p.add_argument("--mkf-python", required=True, help="the Python of an environment with the latest PyOpenMagnetics")
    p.add_argument("--out", required=True)
    p.add_argument("--per-wizard", type=int, required=True, help=f"1 to {OPEN_PER_WIZARD}; the pilot takes 3")
    p.add_argument("--jobs", type=int, default=3)
    a = p.parse_args()
    if not 1 <= a.per_wizard <= OPEN_PER_WIZARD:
        p.error("--per-wizard is out of range")
    import report
    from checks import Status
    from sampler import sample
    from wizards import WIZARDS
    with open(os.path.join(HERE, "ranges.json")) as f:
        ranges = json.load(f)
    # Always the whole open part, then its first converters: the pilot is a subset of the full run, not other specs.
    samples = [s for wizard in WIZARDS for s in sample(wizard, ranges, OPEN_PER_WIZARD)[:a.per_wizard]]
    os.makedirs(os.path.join(a.out, "inputs"))      # refuses an existing dataset
    started, rows, paths = time.time(), [], {}
    with ProcessPoolExecutor(a.jobs, initializer=_start, initargs=(os.path.abspath(a.kirchhoff_build),)) as pool:
        for s, records, seconds in pool.map(_work, samples):
            print(f"{s['id']:12} {seconds:6.1f} s  " + "  ".join(f"{r['magnetic']}:{r['status']}" for r, _ in records), flush=True)
            for row, inputs in records:
                row["part"] = "open"
                if inputs is not None:
                    path = os.path.join(a.out, "inputs", row["id"] + ".json")
                    data = json.dumps(inputs, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
                    with open(path, "xb") as f:
                        f.write(data)
                    row["sha256"] = hashlib.sha256(data).hexdigest()
                    paths[path] = row
                rows.append(row)
    errors, mkf_version = _ask_mkf(a.mkf_python, list(paths))
    for path, row in paths.items():
        row["mkfError"] = errors[path]
        if errors[path] is not None and row["status"] == Status.OK.value:
            row["status"] = Status.MKF_REFUSED.value
    with open(os.path.join(a.out, "specs.ndjson"), "x") as f:
        f.writelines(json.dumps(s, sort_keys=True) + "\n" for s in samples)
    with open(os.path.join(a.out, "index.ndjson"), "x") as f:
        f.writelines(json.dumps(r, sort_keys=True) + "\n" for r in rows)
    manifest = {"date": datetime.date.today().isoformat(), "part": "open", "convertersPerWizard": a.per_wizard,
                "seeds": {name: w.seed for name, w in WIZARDS.items()}, "seconds": round(time.time() - started, 1),
                "kirchhoff": _git("rev-parse", "HEAD"), "kirchhoffUncommittedChanges": bool(_git("status", "--porcelain")),
                **{r: _git("rev-parse", "HEAD", cwd=os.path.join(ROOT, "deps", r)) for r in ("MAS", "PEAS", "MKF")},
                "PyOpenMagnetics": mkf_version, "scipy": version("scipy"), "ranges": ranges}
    with open(os.path.join(a.out, "manifest.json"), "x") as f:
        json.dump(manifest, f, indent=1)
    with open(os.path.join(a.out, "REPORT.md"), "x") as f:
        f.write(report.write(samples, rows, manifest))


if __name__ == "__main__":
    main()
