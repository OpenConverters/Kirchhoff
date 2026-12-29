# Magnetics benchmark inputs

Generates realistic MAS inputs (design requirements plus an operating point with waveforms), one per magnetic, from sampled
converters. The benchmark compares MKF's models with FEM on designs made from them; no core or wire is chosen here.

| File | What it holds |
|---|---|
| `ranges.json` | Per converter, the sampled ranges with their sources (10 or more published designs) or the published designs themselves; `engineering choice` marks what has no source (approved by the maintainer 2026-12-29) |
| `wizards.py` | The converters, their variants, seeds and the ONE waveform source of each |
| `sampler.py` | Latin-hypercube specs, or one spec per published design; the same input and seed give the same specs, byte for byte |
| `pipeline.py` | Spec -> `PyKirchhoff.design_magnetics` -> checked records |
| `checks.py` | The checks and their fixed `Status` values |
| `mkf_check.py` | Asks PyOpenMagnetics to process a record, in its own process and environment |
| `run.py`, `report.py` | Write a dataset version and its report |

```
python benchmark/run.py --kirchhoff-build build --mkf-python <venv>/bin/python --out <new directory> --per-wizard 3
PYTHONPATH=build python -m pytest benchmark/test_benchmark.py
```

`--per-wizard 16` is the whole open part; a smaller number takes its first converters. The held-out converters are drawn
after MKF is frozen, with another seed (`sample(..., seed=)`). A refused spec stays in the dataset with its code and is
never redrawn. A dataset is written once: a new engine makes a new version. Data never goes in this repository.
