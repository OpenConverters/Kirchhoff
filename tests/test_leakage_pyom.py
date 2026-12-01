"""ABT #2705: a catalogue common-mode choke's leakage from real PyOpenMagnetics through PyKirchhoff's provider.

Würth 744824310 states no leakageInductance. PyKirchhoff asks the injected provider (scripts/pyom_leakage.py:
PyOpenMagnetics magnetic_autocomplete + calculate_leakage_inductance), which gives ~90.8 uH (winding 1 referred to
winding 0, energy method; the winding layout is MKF's assumption). The emitted K must carry exactly that value
(Lp*(1-k^2) with Lp = 10 mH), and the deck must run in Kirchhoff's in-process ngspice.

Needs: the built PyKirchhoff in ./build, the latest PyOpenMagnetics, and KH_TAS_CATALOGUE_DIR pointing at the TAS
catalogue directory (TAS/data). A missing catalogue directory FAILS this test; it never skips.

Run:  KH_TAS_CATALOGUE_DIR=/home/alf/PSMA/TAS/data python3 -m pytest tests/test_leakage_pyom.py -v
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "build"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import PyKirchhoff  # noqa: E402
from pyom_leakage import pyom_leakage_provider  # noqa: E402


def _catalogue_dir():
    d = os.environ.get("KH_TAS_CATALOGUE_DIR", "")
    assert d and os.path.isdir(d), "set KH_TAS_CATALOGUE_DIR to the TAS catalogue directory (TAS/data)"
    return d


def _line_filter_tas():
    def net(name, pins, port=None):
        eps = [{"component": c, "pin": p} for c, p in pins]
        if port:
            eps.append({"port": port})
        return {"name": name, "endpoints": eps}

    comps = [{"name": "L1", "data": "TAS/data/magnetics.ndjson?partNumber=744824310"}]
    conns = [net("a", [("L1", "primary_start")], "LINE"), net("b", [("L1", "primary_end")], "VOUT"),
             net("c", [("L1", "secondary1_start")], "NEUTRAL"), net("d", [("L1", "secondary1_end")], "GND")]
    ports = [{"name": p} for p in ("LINE", "NEUTRAL", "VOUT", "GND")]

    def ext(name, port, direction):
        return {"name": name, "kind": "externalPort", "direction": direction,
                "endpoints": [{"stage": "front", "port": port}]}

    return {
        "inputs": {
            "designRequirements": {
                "efficiency": 0.9, "inputType": "acSinglePhase", "inputVoltage": {"nominal": 10.0},
                "lineFrequency": {"nominal": 50.0}, "switchingFrequency": {"nominal": 100e3},
                "outputs": [{"name": "out", "voltage": {"nominal": 9.0}, "regulation": "unregulated"}]},
            "operatingPoints": [{"inputVoltage": 10.0, "outputs": [{"name": "out", "power": 9.0}]}]},
        "topology": {
            "stages": [{"name": "front", "role": "lineFilter",
                        "inputPort": {"port": "LINE", "type": "acLine"},
                        "outputPort": {"port": "VOUT", "type": "dcBus"},
                        "circuit": {"name": "front", "ports": ports, "components": comps, "connections": conns}}],
            "interStageConnections": [ext("LINE", "LINE", "input"), ext("NEUTRAL", "NEUTRAL", "input"),
                                      ext("Vout", "VOUT", "output"), ext("GND", "GND", "bidirectional")]},
        "simulation": {"analyses": [{"type": "transient", "stopTime": 0.06, "maximumTimeStep": 2e-5}]},
    }


def _k_card(deck, comp):
    for line in deck.splitlines():
        if line.startswith("K" + comp + "_01 "):
            return float(line.split()[3])
    raise AssertionError("no K%s_01 card in the deck" % comp)


def test_cmc_leakage_from_pyopenmagnetics():
    calls = []

    def provider(record, frequency):
        out = pyom_leakage_provider(record, frequency)
        calls.append((frequency, out))
        return out

    tas = _line_filter_tas()
    deck = PyKirchhoff.tas_to_ngspice(tas, {"origin": "requirements"}, catalogue_dir=_catalogue_dir(),
                                      leakage_provider=provider)
    assert len(calls) == 1
    frequency, leakage = calls[0]
    assert frequency == 100e3
    assert len(leakage) == 1
    assert math.isclose(leakage[0], 90.8e-6, rel_tol=0.01)
    k = _k_card(deck, "L1")
    lp = 0.01   # the record's per-line common-mode inductance
    assert math.isclose(lp * (1.0 - k * k), leakage[0], rel_tol=1e-6)

    res = PyKirchhoff.simulate_ngspice(tas, {"origin": "requirements"}, catalogue_dir=_catalogue_dir(),
                                       leakage_provider=pyom_leakage_provider)
    assert res["success"], res.get("error")

