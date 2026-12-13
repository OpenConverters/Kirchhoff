#!/usr/bin/env python3
"""A DATASHEET chip bead reaches Python: assemble_ngspice(...)['chipBeads'] lists the model it was lowered with, and its
labels are names of PyKirchhoff.BeadCapacitorPlace, BeadDcResistanceSource and BeadDcCurrentEffect (the api's C++ side is
tests/test_chip_bead.cpp).

Real part: Murata BLM41PG600SH1 (TI PMP10111, FB1), in the inductor slot of a buck that is assembled, never simulated.

Run: KH_TAS_CATALOGUE_DIR=<TAS/data> PYTHONPATH=<build-dir> python3 tests/test_chip_bead.py   (or under pytest)
"""
import os

import PyKirchhoff

SPEC = {"designRequirements": {"inputVoltage": {"minimum": 20.0, "nominal": 24.0, "maximum": 28.0},
                               "switchingFrequency": {"nominal": 250e3},
                               "outputs": [{"name": "out", "voltage": {"nominal": 12.0}}]},
        "operatingPoints": [{"name": "op", "inputVoltage": 24.0, "ambientTemperature": 25.0,
                             "outputs": [{"name": "out", "power": 24.0}]}]}


def test_chip_bead_report():
    tas = PyKirchhoff.design_buck_tas(SPEC)
    slots = [(st, c) for st in tas["topology"]["stages"] if isinstance(st.get("circuit"), dict)
             for c in st["circuit"]["components"] if isinstance(c["data"], dict) and "magnetic" in c["data"]]
    assert len(slots) == 1
    stage, component = slots[0]
    component["data"] = "TAS/data/magnetics.ndjson?partNumber=BLM41PG600SH1"
    beads = PyKirchhoff.assemble_ngspice(tas, {"origin": "REQUIREMENTS"},
                                         catalogue_dir=os.environ["KH_TAS_CATALOGUE_DIR"])["chipBeads"]
    assert len(beads) == 1
    b = beads[0]
    assert (b["stage"], b["component"]) == (stage["name"], component["name"])
    assert b["capacitorPlace"] == PyKirchhoff.BeadCapacitorPlace.ACROSS_FIRST_SECTION.name
    assert b["dcResistanceSource"] == PyKirchhoff.BeadDcResistanceSource.STATED.name
    assert b["dcCurrentEffect"] == PyKirchhoff.BeadDcCurrentEffect.NO_DC_CURRENT_EFFECT.name
    assert b["withinTarget"] is True
    assert len(b["sections"]) == 2
    assert b["dcResistance"] == 0.009      # the record's stated value


if __name__ == "__main__":
    test_chip_bead_report()
    print("ok")
