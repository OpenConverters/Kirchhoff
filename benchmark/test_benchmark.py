"""Tests of the benchmark generator: python -m pytest benchmark/test_benchmark.py (PyKirchhoff on PYTHONPATH)."""
import copy
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import checks                       # noqa: E402
import operating_points             # noqa: E402
import pipeline                     # noqa: E402
import sampler                      # noqa: E402
from checks import Status           # noqa: E402
from sampler import sample          # noqa: E402
from wizards import ISOLATED, WIZARDS  # noqa: E402

with open(os.path.join(HERE, "ranges.json")) as f:
    RANGES = json.load(f)


@pytest.fixture(scope="module")
def validator():
    return checks.make_schema_validator(os.path.join(os.path.dirname(HERE), "deps"))


BUCK = {"designRequirements": {
            "efficiency": 0.95, "inputType": "dc", "inputVoltage": {"minimum": 43.2, "nominal": 48, "maximum": 52.8},
            "switchingFrequency": {"nominal": 200000},
            "outputs": [{"name": "out", "voltage": {"nominal": 12}, "regulation": "voltage"}]},
        "operatingPoints": [{"name": "op", "inputVoltage": 48, "ambientTemperature": 40,
                             "outputs": [{"name": "out", "power": 120}]}]}


def buck_record(current=10.0):
    """A hand-made buck inductor: 48 V to 12 V, 200 kHz, duty 0.25, 3 A of ripple on `current`."""
    period, n = 1 / 200000, 128
    time = [i * period / n for i in range(n)]
    volts = [36.0 if i < n // 4 else -12.0 for i in range(n)]
    amps = [current - 1.5 + 3 * i / (n / 4) if i < n // 4 else current + 1.5 - 3 * (i - n / 4) / (0.75 * n) for i in range(n)]
    return {"designRequirements": {"magnetizingInductance": {"nominal": 1.5e-5}, "turnsRatios": [], "topology": "buckConverter"},
            "operatingPoints": [{"conditions": {"ambientTemperature": 40}, "excitationsPerWinding": [
                {"frequency": 200000, "current": {"waveform": {"data": amps, "time": time}},
                 "voltage": {"waveform": {"data": volts, "time": time}}}]}]}


def context(validator, wizard="buck", magnetic="L1", spec=BUCK):
    return {"validator": validator, "wizard": wizard, "magnetic": magnetic, "spec": spec}


# ── sampler ──────────────────────────────────────────────────────────────────────────────────────────────────────────
@pytest.mark.parametrize("wizard", WIZARDS)
def test_same_seed_gives_the_same_specs_byte_for_byte(wizard):
    assert json.dumps(sample(wizard, RANGES, 16)) == json.dumps(sample(wizard, RANGES, 16))
    assert json.dumps(sample(wizard, RANGES, 16)) != json.dumps(sample(wizard, RANGES, 16, seed=1))


RANGED = [w for w in WIZARDS if w != "cmc" and "designs" not in RANGES[w]]


@pytest.mark.parametrize("wizard", [w for w in WIZARDS if "designs" in RANGES[w]])
def test_each_published_design_is_used_once_as_published(wizard):
    designs, samples = RANGES[wizard]["designs"], sample(wizard, RANGES, 16)
    assert [s["design"] for s in samples] == [d["design"] for d in designs] and len(designs) <= 16
    for s, d in zip(samples, designs, strict=True):
        dr, op = s["spec"]["designRequirements"], s["spec"]["operatingPoints"][0]
        assert (dr["inputVoltage"]["minimum"], dr["inputVoltage"]["maximum"]) == (d["inputVoltage"]["minimum"], d["inputVoltage"]["maximum"])
        assert dr["inputVoltage"]["minimum"] <= op["inputVoltage"] <= dr["inputVoltage"]["maximum"]
        assert dr["outputs"][-1]["voltage"]["nominal"] == d["outputVoltage"] and op["outputs"][-1]["power"] == d["power"]
        assert dr["switchingFrequency"]["nominal"] == d["switchingFrequency"]
        assert s["frequencyBorrowedFrom"] == d.get("frequencyBorrowedFrom") != s["design"]


@pytest.mark.parametrize("wizard", [w for w in RANGED if "currentLimits" in RANGES[w]])
def test_no_spec_asks_for_more_current_or_step_than_published(wizard):
    r = RANGES[wizard]
    for s in sample(wizard, RANGES, 16):
        dr, load = s["spec"]["designRequirements"], s["spec"]["operatingPoints"][0]["outputs"][-1]
        v, out = dr["inputVoltage"], dr["outputs"][-1]["voltage"]["nominal"]
        assert load["power"] <= 1.001 * r["currentLimits"]["input"] * v["minimum"]
        assert load["power"] <= 1.001 * r["currentLimits"]["output"] * out
        assert r["outputVoltage"]["minimumToHighestInput"] * v["maximum"] <= out <= r["outputVoltage"]["maximumToLowestInput"] * v["minimum"]


@pytest.mark.parametrize("wizard", RANGED)
def test_specs_stay_inside_the_ranges_and_spread_the_variants(wizard):
    r, specs = RANGES[wizard], [s["spec"] for s in sample(wizard, RANGES, 16)]
    for s in specs:
        d, op = s["designRequirements"], s["operatingPoints"][0]
        assert r["power"]["low"] * 0.999 <= op["outputs"][-1]["power"] <= r["power"]["high"] * 1.001
        f = d["switchingFrequency"]["nominal"]
        top = max(r["switchingFrequency"]["highAtLowPower"], r["switchingFrequency"]["highAtHighPower"])
        assert r["switchingFrequency"]["low"] * 0.999 <= f <= top * 1.001
        v = d["inputVoltage"]
        assert r["inputLimits"]["low"] * 0.999 <= v["minimum"] <= v["nominal"] <= v["maximum"] <= r["inputLimits"]["high"] * 1.001
        assert d["outputs"][0]["regulation"] == "voltage" and "ambientTemperature" in op
        if wizard == "buck":
            assert d["outputs"][0]["voltage"]["nominal"] <= 0.8 * d["inputVoltage"]["minimum"]
    counts = [sum(v.items() <= s.get("config", {}).items() for s in specs) for v in WIZARDS[wizard].variants]
    assert sum(counts) == 16 and max(counts) - min(counts) <= 1


# ── checks ───────────────────────────────────────────────────────────────────────────────────────────────────────────
def _no_schema(r): r["designRequirements"]["notInTheSchema"] = 1
def _null(r): r["operatingPoints"][0]["name"] = None
def _no_waveform(r): del r["operatingPoints"][0]["excitationsPerWinding"][0]["voltage"]["waveform"]
def _no_topology(r): del r["designRequirements"]["topology"]


def _dc_voltage(r):
    v = r["operatingPoints"][0]["excitationsPerWinding"][0]["voltage"]["waveform"]
    v["data"] = [x + 1.0 for x in v["data"]]


BREAKS = [(_no_schema, Status.SCHEMA_INVALID), (_null, Status.SCHEMA_INVALID), (_no_topology, Status.TOPOLOGY_MISSING),
          (_dc_voltage, Status.PHYSICS_SUSPECT)]


def test_a_good_record_is_ok(validator):
    assert checks.check(buck_record(), context(validator)) is Status.OK


@pytest.mark.parametrize("damage,expected", BREAKS)
def test_each_defect_has_its_status_and_only_its_check_finds_it(validator, monkeypatch, damage, expected):
    record = buck_record()
    damage(record)
    assert checks.check(record, context(validator)) is expected
    monkeypatch.setattr(checks, "CHECKS", [c for c in checks.CHECKS if c[0] is not expected])
    assert checks.check(record, context(validator)) is Status.OK      # without its check the defect goes unseen


def test_missing_waveform(validator, monkeypatch):
    record = buck_record()
    _no_waveform(record)
    monkeypatch.setattr(checks, "CHECKS", [c for c in checks.CHECKS if c[0] is not Status.SCHEMA_INVALID])
    assert checks.check(record, context(validator)) is Status.WAVEFORM_MISSING
    monkeypatch.setattr(checks, "CHECKS", [c for c in checks.CHECKS if c[0] is not Status.WAVEFORM_MISSING])
    with pytest.raises(KeyError):                                     # the next check needs what this one proves
        checks.check(record, context(validator))


def test_the_mean_inductor_current_is_the_load_current(validator):
    assert checks.check(buck_record(10.9), context(validator)) is Status.OK
    assert checks.check(buck_record(11.2), context(validator)) is Status.PHYSICS_SUSPECT
    doubler = copy.deepcopy(BUCK)
    doubler["config"] = {"rectifierType": "currentDoubler"}
    assert checks.mean_current_error(buck_record(5.0), context(validator, "psfb", "Lo2", doubler)) < 0.02
    assert checks.mean_current_error(buck_record(10.0), context(validator, "psfb", "Lout", doubler)) > 0.9
    assert checks.mean_current_error(buck_record(), context(validator, "llc", "T1")) is None


def test_a_transformer_delivers_the_power_it_takes(validator):
    """The PSFB current doubler once gave its secondary current the wrong way round; MKF's process_inputs took it."""
    period, n = 1 / 200000, 128
    time = [i * period / n for i in range(n)]
    square = [1.0 if i < n // 2 else -1.0 for i in range(n)]

    def record(secondary_current):
        winding = lambda v, i: {"frequency": 200000, "voltage": {"waveform": {"data": [v * s for s in square], "time": time}},
                                "current": {"waveform": {"data": [i * s for s in square], "time": time}}}
        return {"designRequirements": {"magnetizingInductance": {"nominal": 1e-3}, "turnsRatios": [{"nominal": 10}],
                                       "isolationSides": ["primary", "secondary"], "topology": "phaseShiftedFullBridgeConverter"},
                "operatingPoints": [{"conditions": {"ambientTemperature": 40},
                                     "excitationsPerWinding": [winding(400, 2), winding(40, secondary_current)]}]}

    ctx = context(validator, "psfb", "T1")
    assert checks.check(record(20), ctx) is Status.OK
    assert checks.check(record(-20), ctx) is Status.PHYSICS_SUSPECT
    assert checks.check(record(21), ctx) is Status.PHYSICS_SUSPECT
    flyback = context(validator, "flyback", "T1")      # its output current counts into the dot
    assert checks.check(record(-20), flyback) is Status.OK
    assert checks.check(record(20), flyback) is Status.PHYSICS_SUSPECT
    assert checks.power_balance_error(record(-20), context(validator, "cmc", "T1")) is None


def test_every_choke_operating_point_is_checked(validator):
    [sample_1] = sample("cmc", RANGES, 16)[:1]
    [(row, inputs)] = pipeline.process(sample_1, validator)
    assert row["status"] == "OK" and len(inputs["operatingPoints"]) == 2
    line = inputs["operatingPoints"][1]["excitationsPerWinding"][0]
    assert line["frequency"] == 50 and set(line["voltage"]["waveform"]["data"]) == {0.0}
    line["voltage"]["waveform"]["data"] = [1.0] * len(line["voltage"]["waveform"]["data"])
    assert checks.check(inputs, context(validator, "cmc", "cmc")) is Status.PHYSICS_SUSPECT


def test_period_mean_closes_an_open_grid_and_refuses_another_span():
    n, f = 128, 1000.0
    open_grid = {"data": [1 + math.sin(2 * math.pi * i / n) for i in range(n)], "time": [i / n / f for i in range(n)]}
    closed = {"data": open_grid["data"] + open_grid["data"][:1], "time": open_grid["time"] + [1 / f]}
    assert checks.period_mean(open_grid, f) == pytest.approx(1, abs=1e-12)
    assert checks.period_mean(closed, f) == pytest.approx(1, abs=1e-12)
    with pytest.raises(ValueError):
        checks.period_mean(open_grid, 2 * f)


# ── insulation and operating points ─────────────────────────────────────────────────────────────────────────────────
@pytest.mark.parametrize("wizard", [w for w in WIZARDS if w != "cmc"])
def test_every_isolated_converter_and_no_other_states_an_insulation_level(wizard):
    for s in sample(wizard, RANGES, 16):
        level = s["spec"].get("config", {}).get("insulationType")
        assert level in (("reinforced", "basic") if wizard in ISOLATED else (None,))


@pytest.mark.parametrize("stated, input_voltage, output_voltage, level", [
    (3000, 24, 12, "reinforced"), (2999, 400, 12, "basic"), (None, 60, 60, "basic"), (None, 60.1, 12, "reinforced"),
    (None, 24, 61, "reinforced")])
def test_the_insulation_level(stated, input_voltage, output_voltage, level):
    spec = {"designRequirements": {"inputVoltage": {"minimum": 10, "maximum": input_voltage},
                                   "outputs": [{"voltage": {"nominal": output_voltage}}]}}
    sampler._add_insulation("flyback", spec, stated)
    assert spec["config"]["insulationType"] == level
    assert spec["designRequirements"].get("isolationVoltage") == stated


def test_every_converter_says_how_its_parts_are_held():
    assert set(operating_points.HOLD) == set(WIZARDS) - {"cmc"}


def test_the_lowest_input_changes_the_input_only():
    other = operating_points.lowest_input(BUCK)
    assert other["operatingPoints"][0]["inputVoltage"] == BUCK["designRequirements"]["inputVoltage"]["minimum"]
    assert other["operatingPoints"][0]["outputs"] == BUCK["operatingPoints"][0]["outputs"]
    assert operating_points.lowest_input(other) is None


def test_another_inductance_or_turns_ratio_is_another_magnetic():
    one = {"T1": (1e-3, [4.0])}
    assert operating_points.same_magnetics(one, {"T1": (1.01e-3, [4.0])})
    for other in ({"T1": (1.02e-3, [4.0])}, {"T1": (1e-3, [4.1])}, {"T1": (1e-3, [])}, {"T2": (1e-3, [4.0])}):
        assert not operating_points.same_magnetics(one, other)


# ── with Kirchhoff ───────────────────────────────────────────────────────────────────────────────────────────────────
def test_a_psfb_record_straight_from_topology_waveforms_has_no_waveform(validator):
    import PyKirchhoff
    spec = copy.deepcopy(BUCK)
    spec["designRequirements"]["inputVoltage"] = {"minimum": 380, "nominal": 400, "maximum": 420}
    spec["operatingPoints"][0]["inputVoltage"] = 400
    tas = PyKirchhoff.design_tas_full("psfb", spec)["tas"]
    records = {m["name"]: m["inputs"] for m in PyKirchhoff.topology_waveforms(tas)}
    assert checks.check(records["Lout"], context(validator, "psfb", "Lout", spec)) is Status.WAVEFORM_MISSING


def test_a_good_spec_and_an_impossible_one(validator):
    rows = pipeline.process({"id": "buck-001", "wizard": "buck", "spec": BUCK}, validator)
    assert [(r["id"], r["status"]) for r, _ in rows] == [("buck-001-L1", "OK")]
    impossible = copy.deepcopy(BUCK)
    impossible["designRequirements"]["outputs"][0]["voltage"]["nominal"] = 60
    [(row, inputs)] = pipeline.process({"id": "buck-002", "wizard": "buck", "spec": impossible}, validator)
    assert (row["status"], row["code"], inputs) == ("DESIGN_REFUSED", "DESIGN_REFUSED", None)


def test_the_llc_runs_near_the_sampled_frequency(validator):
    """Kirchhoff ignores an LLC's switchingFrequency: without the band every sample ran at 127 kHz."""
    highest = max(sample("llc", RANGES, 16), key=lambda s: s["spec"]["designRequirements"]["switchingFrequency"]["nominal"])
    for row, _ in pipeline.process(highest, validator):
        assert row["requestedFrequency"] > 200e3 and row["frequency"] == pytest.approx(row["requestedFrequency"], rel=0.10)


def test_a_setting_kirchhoff_does_not_use_stops_the_run(validator):
    spec = copy.deepcopy(BUCK)
    spec["config"] = {"rectifierType": "fullBridge"}
    with pytest.raises(ValueError):
        pipeline.process({"id": "buck-003", "wizard": "buck", "spec": spec}, validator)


def test_a_buck_has_the_same_inductor_at_its_three_operating_points(validator):
    spec = copy.deepcopy(BUCK)
    [(row, inputs)] = pipeline.process({"id": "buck-004", "wizard": "buck", "spec": spec}, validator)
    assert (row["status"], len(row["operatingPointNames"]), row["operatingPointsLeftOut"]) == ("OK", 3, {})
    points = {p["name"]: p["excitationsPerWinding"][0] for p in inputs["operatingPoints"]}
    assert list(points)[1:] == ["lowest input, full load", "nominal input, half load"]
    load = spec["operatingPoints"][0]["outputs"][0]["power"] / spec["designRequirements"]["outputs"][0]["voltage"]["nominal"]
    means = [checks.period_mean(w["current"]["waveform"], w["frequency"]) for w in points.values()]
    assert means == pytest.approx([load, load, load / 2], rel=0.05)


def test_an_operating_point_that_would_change_the_magnetic_is_left_out(validator, monkeypatch):
    monkeypatch.setitem(operating_points.HOLD, "buck", [])       # nothing held: half the load gives another inductor
    [(row, inputs)] = pipeline.process({"id": "buck-005", "wizard": "buck", "spec": copy.deepcopy(BUCK)}, validator)
    assert (row["status"], len(row["operatingPointNames"]), len(inputs["operatingPoints"])) == ("OK", 2, 2)
    assert row["operatingPointsLeftOut"]["nominal input, half load"]["status"] == "OTHER_DESIGN"


def test_a_large_difference_between_the_engines_is_a_status():
    assert checks.with_engine_difference(Status.OK, 0.21) is Status.ENGINES_DISAGREE
    assert checks.with_engine_difference(Status.OK, 0.19) is Status.OK
    assert checks.with_engine_difference(Status.OK, None) is Status.OK
    assert checks.with_engine_difference(Status.PHYSICS_SUSPECT, 0.9) is Status.PHYSICS_SUSPECT
