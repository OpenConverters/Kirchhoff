#!/usr/bin/env python3
"""ABT #2730: a Kirchhoff / CTAS refusal reaches Python as PyKirchhoff.KirchhoffError with a fixed code and the
family's reason ENUM name in .data['reason'] (compared against PyKirchhoff.<Family>Reason.<X>.name, never message
text) and the refused fields in .data['fields'].

Cases (the same designs as tests/test_abt2730.cpp):
  1. TPS40200 driving a switching MOSFET through its error amplifier, record prints no COMP output levels
     -> ASSEMBLER_REFUSAL / ErrorAmplifierOutputUnclamped, fields [ctl.U1.COMP, ...errorAmplifier.outputLevels].
  2. LM3478 high-side shunt on a rail that is not the power stage's input port
     -> ASSEMBLER_REFUSAL / CurrentSenseShuntNotOnPowerInput.
  3. LM3478 R_T 5 kohm, below the R_T curve's 10 kohm start -> CONTROLLER_CONVERSION_REFUSAL / OutOfCurveRange.

Run: PYTHONPATH=<build-dir> python3 tests/test_refusal_codes.py   (or under pytest)
"""
import copy
import json
import os
import sys

import PyKirchhoff

PSMA = os.environ.get("KIRCHHOFF_PSMA_ROOT", "/home/alf/PSMA")
REQ = {"origin": "REQUIREMENTS"}


def ctas_fixture(name):
    with open(f"{PSMA}/CTAS/tests/fixtures/{name}") as f:
        return json.load(f)


def comp(name, data):
    return {"name": name, "data": data}


def net(name, pins, port=None):
    eps = [{"component": c, "pin": p} for c, p in pins]
    if port:
        eps.append({"port": port})
    return {"name": name, "endpoints": eps}


def resistor(r):
    return {"resistor": {}, "inputs": {"designRequirements": {"deviceType": "resistor", "resistance": {"nominal": r}}}}


def capacitor(c):
    return {"capacitor": {}, "inputs": {"designRequirements": {"capacitance": {"nominal": c}}}}


def mosfet():
    return {"semiconductor": {"mosfet": {}},
            "inputs": {"designRequirements": {"channel": "nChannel", "deviceType": "mosfet", "maximumOnResistance": 0.05,
                                              "ratedContinuousDrainCurrent": 2.0, "ratedDrainSourceVoltage": 60.0,
                                              "role": "mainSwitch", "onResistance": 0.01,
                                              "gateThresholdVoltage": 3.0}}}


def brick(name, ports, comps, conns):
    return {"name": name + "-brick", "ports": [{"name": p} for p in ports], "components": comps, "connections": conns}


def stage_net(name, kind, direction, eps):
    c = {"name": name, "kind": kind, "endpoints": [{"stage": s, "port": p} for s, p in eps]}
    if direction:
        c["direction"] = direction
    return c


def deck(vin, pc, pn, pports, cc, cn, cports, wires):
    return {
        "inputs": {
            "designRequirements": {"efficiency": 0.9, "inputType": "dc", "inputVoltage": {"nominal": vin},
                                   "outputs": [{"name": "out", "voltage": {"nominal": 5.0}, "regulation": "unregulated"}]},
            "operatingPoints": [{"name": "op", "inputVoltage": vin, "ambientTemperature": 25.0,
                                 "outputs": [{"name": "out", "power": 1e-3}]}]},
        "topology": {
            "stages": [
                {"name": "pwr", "role": "switchingCell", "circuit": brick("pwr", pports, pc, pn),
                 "inputPort": {"port": "VIN", "type": "dcBus"}, "outputPort": {"port": "VOUT", "type": "dcOutput"}},
                {"name": "ctl", "role": "control", "circuit": brick("ctl", cports, cc, cn)}],
            "interStageConnections": [
                stage_net("Vin", "externalPort", "input", [("pwr", "VIN"), ("ctl", "VSUP")]),
                stage_net("Vout", "externalPort", "output", [("pwr", "VOUT")]),
                stage_net("GND", "externalPort", "bidirectional", [("pwr", "GND"), ("ctl", "GND")]),
                stage_net("gate", "wire", "", [("pwr", "GATE"), ("ctl", "GATE")])]
            + [stage_net("w_" + p, "wire", "", [("pwr", p), ("ctl", c)]) for p, c in wires]},
        "simulation": {"analyses": [{"type": "transient", "stopTime": 2e-4, "maximumTimeStep": 5e-8}]},
    }


def electrical(d):
    return d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]


def tps40200_part():
    d = ctas_fixture("tps40200.json")
    # gateDrive.outputLevels in the array form as TPS40200's TAS row (ca7dff9) states it.
    electrical(d).setdefault("gateDrive", {})["outputLevels"] = [{
        "kind": "belowSupply", "supplyPin": "VDD", "swing": {"minimum": 6.0, "nominal": 8.0, "maximum": 10.0},
        "onLevel": "low", "output": {"kind": "single", "pin": "GDRV"}}]
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"] = [
        {"pin": "1", "name": "RC", "function": "rtct"}, {"pin": "2", "name": "SS", "function": "softStart"},
        {"pin": "3", "name": "COMP", "function": "compensation"}, {"pin": "4", "name": "FB", "function": "feedback"},
        {"pin": "5", "name": "GND", "function": "ground"}, {"pin": "6", "name": "GDRV", "function": "gate"},
        {"pin": "7", "name": "ISNS", "function": "currentSense"}, {"pin": "8", "name": "VDD", "function": "vin"}]
    return d


def tps_switching_deck():
    cc = [comp("U1", tps40200_part()), comp("R2", resistor(68.1e3)), comp("C3", capacitor(470e-12)),
          comp("Ra", resistor(200e3)), comp("Rb", resistor(10e3)), comp("Rfb", resistor(10e3))]
    cn = [net("vsup", [("U1", "VDD"), ("R2", "1"), ("Ra", "1")], "VSUP"),
          net("gnd", [("U1", "GND"), ("C3", "2"), ("Rb", "2")], "GND"), net("comp", [("U1", "COMP"), ("Rfb", "2")]),
          net("rc", [("U1", "RC"), ("R2", "2"), ("C3", "1")]),
          net("fb", [("U1", "FB"), ("Ra", "2"), ("Rb", "1"), ("Rfb", "1")]), net("gate", [("U1", "GDRV")], "GATE")]
    pc = [comp("Q1", mosfet()), comp("R2", resistor(1e3))]
    pn = [net("vin", [("R2", "1")], "VIN"), net("vout", [("R2", "2"), ("Q1", "drain")], "VOUT"),
          net("gnd", [("Q1", "source")], "GND"), net("g", [("Q1", "gate")], "GATE")]
    return deck(12.0, pc, pn, ["VIN", "VOUT", "GND", "GATE"], cc, cn, ["VSUP", "GND", "GATE"], [])


def lm3478_part():
    d = ctas_fixture("lm3478.json")
    e = electrical(d)
    e["oscillator"] = {"programming": "resistor", "programmingPin": "FA/SD",
                       "frequencyCurve": {"xData": [10e3, 40e3, 100e3], "yData": [1e6, 300e3, 120e3]}}
    e["referenceVoltage"] = {"minimum": 1.2416, "nominal": 1.26, "maximum": 1.2843}
    e["errorAmplifier"] = {"type": "transconductance", "transconductance": 0.0008, "outputSourceCurrent": 0.00011,
                           "outputSinkCurrent": 0.00014,
                           "outputLevels": {"high": {"referencePin": "AGND", "level": {"minimum": 1.8, "nominal": 2.2, "maximum": 2.4}},
                                            "low": {"referencePin": "AGND", "level": {"minimum": 0.2, "nominal": 0.56, "maximum": 1.0}}}}
    # gateDrive.outputLevels as LM3478's TAS row (ca7dff9) states it: DR high = min(V(VIN, PGND), 7.2 V).
    e.setdefault("gateDrive", {})["outputLevels"] = [{
        "kind": "regulatedCappedBySupply", "supplyPin": "VIN", "referencePin": "PGND", "level": {"nominal": 7.2},
        "onLevel": "high", "output": {"kind": "single", "pin": "DR", "pullUpResistance": {"nominal": 16.0},
                                      "pullDownResistance": {"nominal": 4.5}}}]
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["controlLaw"] = {
        "controlScheme": "peakCurrentMode", "currentSense": {"pin": "ISEN", "internalGain": 1.0}}
    # LM3478's printed ramp (SNVS085Y p.5, p.14 Eq 5)
    electrical(d)["slopeCompensation"] = {
        "source": "internal", "ramp": {"kind": "perCycle", "amplitude": 0.092, "pinCurrentAmplitude": 40e-6}}
    # From TI's own unencrypted model SNVMAW9 (LM3478_TRANS.lib line 111: 1.08 V(COMP) - 1.48 - ramp), not from the sheet,
    # which prints neither value.
    electrical(d)["controlInput"] = {"pin": "COMP", "offset": {"nominal": 1.48 / 1.08}, "gain": {"nominal": 1.08}}
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"] = [
        {"pin": "1", "name": "ISEN", "function": "currentSense"}, {"pin": "2", "name": "COMP", "function": "compensation"},
        {"pin": "3", "name": "FB", "function": "feedback"}, {"pin": "4", "name": "AGND", "function": "agnd"},
        {"pin": "5", "name": "PGND", "function": "pgnd"}, {"pin": "6", "name": "DR", "function": "gate"},
        {"pin": "7", "name": "FA/SD", "function": "frequencySet"}, {"pin": "8", "name": "VIN", "function": "vin"}]
    return d


def lm3478_ctl(rt=40e3, vin_port="VSUP"):
    cc = [comp("U1", lm3478_part()), comp("Ra", resistor(61e3)), comp("Rb", resistor(1e3)), comp("RT", resistor(rt)),
          comp("Rf", resistor(1e3))]
    cn = [net("vsup", [("Ra", "1")] + ([("U1", "VIN")] if vin_port == "VSUP" else []), "VSUP"),
          net("err", [("Ra", "2"), ("Rb", "1"), ("U1", "errP")]),
          net("gnd", [("Rb", "2"), ("RT", "2"), ("U1", "errM"), ("U1", "AGND"), ("U1", "PGND")], "GND"),
          net("fa", [("U1", "FA/SD"), ("RT", "1")]), net("gate", [("U1", "DR")], "GATE"),
          net("isen", [("U1", "ISEN"), ("Rf", "1")]), net("csf", [("Rf", "2")], "CS")]
    if vin_port != "VSUP":
        cn.append(net("vaux", [("U1", "VIN")], vin_port))
    return cc, cn


def lowside_deck(rt):
    cc, cn = lm3478_ctl(rt)
    pc = [comp("Q1", mosfet()), comp("R2", resistor(1e3)), comp("Rs1", resistor(10.0))]
    pn = [net("vin", [("R2", "1")], "VIN"), net("vout", [("R2", "2"), ("Q1", "drain")], "VOUT"),
          net("src", [("Q1", "source"), ("Rs1", "1")], "CS"), net("gnd", [("Rs1", "2")], "GND"),
          net("g", [("Q1", "gate")], "GATE")]
    return deck(12.0, pc, pn, ["VIN", "VOUT", "GND", "GATE", "CS"], cc, cn, ["VSUP", "GND", "GATE", "CS"], [("CS", "CS")])


def highside_aux_deck():
    cc, cn = lm3478_ctl(vin_port="VAUX")
    pc = [comp("Q1", mosfet()), comp("R2", resistor(1e3)), comp("Rs", resistor(10.0)), comp("Rx", resistor(10.0))]
    pn = [net("hs", [("Rs", "2"), ("Q1", "drain")], "CS"), net("vout", [("Q1", "source"), ("R2", "1")], "VOUT"),
          net("gnd", [("R2", "2")], "GND"), net("g", [("Q1", "gate")], "GATE"),
          net("vin", [("Rx", "1")], "VIN"), net("aux", [("Rx", "2"), ("Rs", "1")], "AUX")]
    return deck(12.0, pc, pn, ["VIN", "VOUT", "GND", "GATE", "CS", "AUX"], cc, cn,
                ["VSUP", "GND", "GATE", "CS", "VAUX"], [("CS", "CS"), ("AUX", "VAUX")])


def refusal(tas):
    try:
        PyKirchhoff.tas_to_ngspice(tas, REQ)
    except PyKirchhoff.KirchhoffError as e:
        return e
    raise AssertionError("expected a KirchhoffError")


def test_unclamped_error_amplifier():
    e = refusal(tps_switching_deck())
    assert e.code == "ASSEMBLER_REFUSAL"
    assert e.data["reason"] == PyKirchhoff.AssemblerErrorReason.ErrorAmplifierOutputUnclamped.name
    assert e.data["fields"] == ["ctl.U1.COMP", "manufacturerInfo.datasheetInfo.electrical.errorAmplifier.outputLevels"]


def test_shunt_not_on_power_input():
    e = refusal(highside_aux_deck())
    assert e.code == "ASSEMBLER_REFUSAL"
    assert e.data["reason"] == PyKirchhoff.AssemblerErrorReason.CurrentSenseShuntNotOnPowerInput.name


def test_ctas_out_of_curve_range():
    e = refusal(lowside_deck(5e3))
    assert e.code == "CONTROLLER_CONVERSION_REFUSAL"
    assert e.data["reason"] == PyKirchhoff.CtasConversionReason.OutOfCurveRange.name


def test_accepted_design_is_not_refused():
    # The control: the same low-side design at R_T 40 kohm assembles (so the refusals above are the design's).
    assert ".subckt ctl" in PyKirchhoff.tas_to_ngspice(lowside_deck(40e3), REQ)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception as ex:   # report every case, then fail the run
            failed += 1
            print(f"FAIL {t.__name__}: {type(ex).__name__}: {ex}")
    print(f"{len(tests) - failed}/{len(tests)} passed")
    sys.exit(1 if failed else 0)
