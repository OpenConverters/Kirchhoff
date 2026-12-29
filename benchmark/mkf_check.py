"""Asks PyOpenMagnetics to process MAS inputs files. Runs in its OWN process and environment: PyOpenMagnetics loads its own
Kirchhoff, which must not share a process with the build under test.

    python mkf_check.py FILE...      -> one JSON line per file: {"file", "accepted", "error"}; the first line is the version
"""
import json
import sys
from importlib.metadata import version

import PyOpenMagnetics


def main():
    print(json.dumps({"PyOpenMagnetics": version("PyOpenMagnetics")}), flush=True)
    for path in sys.argv[1:]:
        with open(path) as f:
            inputs = json.load(f)
        error = None
        try:
            result = PyOpenMagnetics.process_inputs(inputs)
            if not isinstance(result, dict) or "operatingPoints" not in result:
                error = str(result)[:500]    # the binding reports some refusals as a string
        except Exception as e:               # the verdict of this process IS whether MKF refuses
            error = str(e)[:500]
        print(json.dumps({"file": path, "accepted": error is None, "error": error}), flush=True)


if __name__ == "__main__":
    main()
