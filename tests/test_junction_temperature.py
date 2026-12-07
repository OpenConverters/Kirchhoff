#!/usr/bin/env python3
"""The analysis junction temperature at the Python bindings (Alf 2026-12-08: the CALLER states it, no default).

component_waveforms and extract_operating_point take junction_temperature (degC) like tas_to_ngspice: None (the
default argument, i.e. not stated) -> SAS refuses every DATASHEET semiconductor, KirchhoffError code
SEMICONDUCTOR_CONVERSION_REFUSAL, data.reason SasErrorReason JunctionTemperatureNotStated; stated -> the part is
lowered from its datasheet at that temperature. The C++ forms are tests/test_lowering_requests.cpp [paths].

Real part: Vishay 1N5404 (TAS/data/diodes.ndjson, the record Kirchhoff's catalogue resolver matches) bound to D1 of
a 24 V -> 12 V / 24 W buck at 250 kHz. A missing catalogue FAILS the test, never skips it.

Run: PYTHONPATH=<build-dir> python3 tests/test_junction_temperature.py   (or under pytest)
"""
import json
import os

import PyKirchhoff

PSMA = os.environ.get("KIRCHHOFF_PSMA_ROOT", "/home/alf/PSMA")
REQ = {"origin": "REQUIREMENTS"}


def manufacturer_infos(rec):
    out = []
    for v in rec.values():
        if not isinstance(v, dict):
            continue
        if isinstance(v.get("manufacturerInfo"), dict):
            out.append(v["manufacturerInfo"])
        for v2 in v.values():
            if isinstance(v2, dict) and isinstance(v2.get("manufacturerInfo"), dict):
                out.append(v2["manufacturerInfo"])
    return out


def states_part_number(rec, pn):
    # The match CatalogueResolver.cpp states_part_number makes.
    for mi in manufacturer_infos(rec):
        if mi.get("reference") == pn:
            return True
        part = (mi.get("datasheetInfo") or {}).get("part") or {}
        if part.get("partNumber") == pn:
            return True
    return False


def diode_record(pn):
    path = f"{PSMA}/TAS/data/diodes.ndjson"
    found = []
    with open(path) as f:
        for line in f:
            if pn in line:
                rec = json.loads(line)
                if states_part_number(rec, pn):
                    found.append(rec)
    assert len(found) == 1, f"{pn}: {len(found)} records in {path}"
    return found[0]


def buck_with_datasheet_diode():
    spec = {
        "designRequirements": {
            "inputVoltage": {"minimum": 20.0, "nominal": 24.0, "maximum": 28.0},
            "switchingFrequency": {"nominal": 250e3},
            "outputs": [{"name": "out", "voltage": {"nominal": 12.0}}],
        },
        "operatingPoints": [{"name": "op", "inputVoltage": 24.0, "ambientTemperature": 25.0,
                             "outputs": [{"name": "out", "power": 24.0}]}],
    }
    tas = PyKirchhoff.design_buck_tas(spec)
    for st in tas["topology"]["stages"]:
        for c in (st.get("circuit") or {}).get("components", []):
            if c["name"] == "D1":
                c["data"] = diode_record("1N5404")
                return tas
    raise AssertionError("the buck has no D1")


def refused_without_tj(call):
    try:
        call()
    except PyKirchhoff.KirchhoffError as e:
        assert e.code == "SEMICONDUCTOR_CONVERSION_REFUSAL", e.code
        assert e.data["reason"] == PyKirchhoff.SasErrorReason.JunctionTemperatureNotStated.name, e.data
        assert e.data["fields"] == ["junctionTemperature"], e.data
        return
    raise AssertionError("expected a KirchhoffError")


def test_extract_operating_point_junction_temperature():
    tas = buck_with_datasheet_diode()
    refused_without_tj(lambda: PyKirchhoff.extract_operating_point(tas, "ngspice", "", REQ))
    refused_without_tj(lambda: PyKirchhoff.extract_operating_point(tas, "ngspice", "", REQ, junction_temperature=None))
    op = PyKirchhoff.extract_operating_point(tas, "ngspice", "", REQ, junction_temperature=25.0)
    assert op["excitationsPerWinding"], op


def test_component_waveforms_junction_temperature():
    tas = buck_with_datasheet_diode()
    refused_without_tj(lambda: PyKirchhoff.component_waveforms(tas, REQ))
    refused_without_tj(lambda: PyKirchhoff.component_waveforms(tas, REQ, {}, junction_temperature=None))
    w = PyKirchhoff.component_waveforms(tas, REQ, {}, junction_temperature=25.0)
    assert w["components"], w


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception as e:  # report every case, then exit non-zero
            failed += 1
            print(f"FAIL {t.__name__}: {type(e).__name__}: {e}")
    raise SystemExit(1 if failed else 0)
