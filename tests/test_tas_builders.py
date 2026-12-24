#!/usr/bin/env python3
"""Every TAS builder emits a schema-valid, topology-valid document (Shannon WP0 B, the per-builder test).

For each case below, one per `build_*_tas` (reached through its `design_*_tas` entry point) and per config variant that
selects a different builder or stage set:
  1. the whole document validates against TAS.json (JSON Schema Draft 2020-12, over the registry of every sibling
     schema repo found under KIRCHHOFF_PSMA_ROOT: no stubs);
  2. TAS `scripts/validate_topology.py` (`validate_tas`) reports zero errors.

KIRCHHOFF_PSMA_ROOT must point at a directory holding the latest `main` of the schema repos (TAS, PEAS, SAS, CAS, MAS,
CIAS, CTAS, RAS, AAS, CONAS, ...), each as <root>/<REPO>/schemas and TAS also with scripts/validate_topology.py.
It is required: there is no built-in path.

Run: PYTHONPATH=<build-dir> KIRCHHOFF_PSMA_ROOT=<schemas-root> python3 tests/test_tas_builders.py
"""
import glob
import json
import os
import sys

if "KIRCHHOFF_PSMA_ROOT" not in os.environ:
    print("FAIL: KIRCHHOFF_PSMA_ROOT is not set (the directory holding the latest-main schema repos)")
    sys.exit(2)
PSMA = os.environ["KIRCHHOFF_PSMA_ROOT"]
sys.path.insert(0, os.path.join(PSMA, "TAS", "scripts"))

try:
    import PyKirchhoff as P
    from jsonschema import Draft202012Validator
    from referencing import Registry, Resource
    import validate_topology
except Exception as e:  # report and stop: a missing dependency is not a pass
    print(f"FAIL: cannot import dependencies ({e}). Need PyKirchhoff on PYTHONPATH, jsonschema, referencing, "
          f"and validate_topology.py under $KIRCHHOFF_PSMA_ROOT/TAS/scripts.")
    sys.exit(2)

resources = {}
for path in glob.glob(f"{PSMA}/*/schemas/**/*.json", recursive=True):
    with open(path) as f:
        schema = json.load(f)
    if isinstance(schema, dict) and "$id" in schema:
        resources[schema["$id"]] = Resource.from_contents(schema)
if "https://psma.com/tas/TAS.json" not in resources:
    print(f"FAIL: no TAS.json under {PSMA}/TAS/schemas")
    sys.exit(2)
registry = Registry().with_resources(resources.items())
TAS_VALIDATOR = Draft202012Validator(resources["https://psma.com/tas/TAS.json"].contents, registry=registry)


def dc(vmin, vnom, vmax, fsw, vout, power, config=None, isolation=None):
    d = {"designRequirements": {"efficiency": 0.95, "inputType": "dc",
                                "inputVoltage": {"minimum": vmin, "nominal": vnom, "maximum": vmax},
                                "switchingFrequency": {"nominal": fsw},
                                "outputs": [{"name": "out", "voltage": {"nominal": vout}, "regulation": "voltage"}]},
         "operatingPoints": [{"name": "op", "inputVoltage": vnom, "ambientTemperature": 25,
                              "outputs": [{"name": "out", "power": power}]}]}
    if isolation is not None:
        d["designRequirements"]["isolationVoltage"] = isolation
    if config is not None:
        d["config"] = config
    return d


def two_outputs(vin, v1, p1, v2, p2):
    return {"designRequirements": {"efficiency": 0.95, "inputType": "dc",
                                   "inputVoltage": {"minimum": vin * 0.95, "nominal": vin, "maximum": vin * 1.05},
                                   "switchingFrequency": {"nominal": 200000}, "isolationVoltage": 1500,
                                   "outputs": [{"name": "vpri", "voltage": {"nominal": v1}},
                                               {"name": "vsec", "voltage": {"nominal": v2}}]},
            "operatingPoints": [{"inputVoltage": vin, "outputs": [{"power": p1}, {"power": p2}]}]}


def ac(kind, vrms, vout, power, config=None):
    d = {"designRequirements": {"efficiency": 1.0, "inputType": kind, "inputVoltage": {"nominal": vrms},
                                "lineFrequency": {"nominal": 50}, "switchingFrequency": {"nominal": 65000},
                                "outputs": [{"name": "out", "voltage": {"nominal": vout}}]},
         "operatingPoints": [{"inputVoltage": vrms, "outputs": [{"power": power}]}]}
    if config is not None:
        d["config"] = config
    return d


def resonant(direction):
    return dc(380, 400, 420, 200000, 48, 1000, {"powerFlowDirection": direction}, isolation=3000)


BRIDGE = lambda cfg: dc(380, 400, 420, 100000, 12, 500, cfg)
HB = lambda cfg: dc(360, 400, 440, 100000, 24, 240, cfg)

# (case label, builder reached, thunk). The builder column names the C++ build_*_tas the case exercises.
CASES = [
    ("acf", "build_acf_tas", lambda: P.design_acf_tas(dc(38, 40, 42, 100000, 5, 25))),
    ("active_clamp_flyback-complementary-high", "build_active_clamp_flyback_tas",
     lambda: P.design_active_clamp_flyback_tas(dc(170, 200, 230, 150000, 20, 65,
                                                  {"mode": "complementary", "clampSide": "high"}))),
    ("active_clamp_flyback-nonComplementary-low", "build_active_clamp_flyback_tas",
     lambda: P.design_active_clamp_flyback_tas(dc(170, 200, 230, 150000, 20, 65,
                                                  {"mode": "nonComplementary", "clampSide": "low"}))),
    ("ahb-centerTapped", "build_ahb_tas", lambda: P.design_ahb_tas(BRIDGE({"rectifierType": "centerTapped"}))),
    ("ahb-ahbFlyback", "build_ahb_tas", lambda: P.design_ahb_tas(BRIDGE({"rectifierType": "ahbFlyback"}))),
    ("boost", "build_boost_tas", lambda: P.design_boost_tas(dc(11.4, 12, 12.6, 100000, 24, 24))),
    ("boost-interleaved3", "build_boost_interleaved_tas",
     lambda: P.design_boost_tas(dc(180, 200, 220, 100000, 500, 500, {"phaseCount": 3}))),
    ("boost-fcml3", "build_fcml_tas", lambda: P.design_boost_tas(dc(180, 200, 220, 100000, 500, 500, {"levels": 3}))),
    ("buck", "build_buck_tas", lambda: P.design_buck_tas(dc(43.2, 48, 52.8, 200000, 12, 120))),
    ("buck-synchronous", "build_buck_tas",
     lambda: P.design_buck_tas(dc(43.2, 48, 52.8, 200000, 12, 120, {"rectifier": "synchronous"}))),
    ("buck-interleaved3", "build_buck_interleaved_tas",
     lambda: P.design_buck_tas(dc(43.2, 48, 52.8, 200000, 12, 120, {"phaseCount": 3}))),
    ("buck-fcml4", "build_fcml_tas", lambda: P.design_buck_tas(dc(43.2, 48, 52.8, 200000, 12, 120, {"levels": 4}))),
    ("cllc-forward", "build_cllc_tas", lambda: P.design_cllc_tas(resonant("forward"))),
    ("cllc-reverse", "build_cllc_tas", lambda: P.design_cllc_tas(resonant("reverse"))),
    ("clllc-forward", "build_clllc_tas", lambda: P.design_clllc_tas(resonant("forward"))),
    ("clllc-reverse", "build_clllc_tas", lambda: P.design_clllc_tas(resonant("reverse"))),
    ("cuk", "build_cuk_tas", lambda: P.design_cuk_tas(dc(19.2, 24, 28.8, 200000, -12, 24))),
    ("dab", "build_dab_tas", lambda: P.design_dab_tas(dc(380, 400, 420, 100000, 48, 1000, isolation=3000))),
    ("flyback", "build_flyback_tas", lambda: P.design_flyback_tas(dc(36, 48, 60, 100000, 12, 24, isolation=1500))),
    ("forward", "build_forward_tas", lambda: P.design_forward_tas(dc(38, 40, 42, 100000, 5, 25))),
    ("fsbb", "build_fsbb_tas", lambda: P.design_fsbb_tas(dc(11, 12, 13, 300000, 12, 24))),
    ("fsbb-interleaved2", "build_fsbb_interleaved_tas",
     lambda: P.design_fsbb_tas(dc(11, 12, 13, 300000, 12, 24, {"phaseCount": 2}))),
    ("full_bridge-currentDoubler", "build_full_bridge_tas -> build_bridge_tas",
     lambda: P.design_full_bridge_tas(HB({"rectifierType": "currentDoubler"}))),
    ("half_bridge-centerTapped", "build_half_bridge_tas -> build_bridge_tas",
     lambda: P.design_half_bridge_tas(HB({"rectifierType": "centerTapped"}))),
    ("inverting_buck_boost", "build_inverting_buck_boost_tas",
     lambda: P.design_inverting_buck_boost_tas(dc(19.2, 24, 28.8, 200000, -12, 24))),
    ("isolated_buck", "build_isolated_buck_tas", lambda: P.design_isolated_buck_tas(two_outputs(48, 12, 10, 12, 5))),
    ("isolated_buck_boost", "build_isolated_buck_boost_tas",
     lambda: P.design_isolated_buck_boost_tas(two_outputs(48, -12, 10, 12, 5))),
    ("lcc-secondary-halfBridge", "build_lcc_tas",
     lambda: P.design_lcc_tas(dc(380, 400, 420, 100000, 2000, 200,
                                 {"parallelCapacitorSide": "secondary", "bridgeType": "halfBridge"}))),
    ("lcc-primary-fullBridge", "build_lcc_tas",
     lambda: P.design_lcc_tas(dc(380, 400, 420, 100000, 2000, 200,
                                 {"parallelCapacitorSide": "primary", "bridgeType": "fullBridge"}))),
    ("llc-centerTapped", "build_llc_tas", lambda: P.design_llc_tas(BRIDGE({"rectifierType": "centerTapped"}))),
    ("llc-voltageDoubler", "build_llc_tas", lambda: P.design_llc_tas(BRIDGE({"rectifierType": "voltageDoubler"}))),
    ("pfc-boost", "build_pfc_tas", lambda: P.design_pfc_tas(ac("acSinglePhase", 230, 400, 300))),
    ("pfc-totemPole", "build_pfc_totempole_tas",
     lambda: P.design_pfc_tas(ac("acSinglePhase", 230, 400, 300, {"topologyVariant": "totemPole", "mode": "crm"}))),
    ("pfc-interleaved", "build_pfc_interleaved_tas",
     lambda: P.design_pfc_tas(ac("acSinglePhase", 230, 400, 300, {"topologyVariant": "interleaved"}))),
    ("pfc-sepic", "build_pfc_buckboost_tas",
     lambda: P.design_pfc_tas(ac("acSinglePhase", 230, 400, 300, {"topologyVariant": "sepic"}))),
    ("psfb-currentDoubler", "build_psfb_tas", lambda: P.design_psfb_tas(BRIDGE({"rectifierType": "currentDoubler"}))),
    ("pshb-fullBridge", "build_pshb_tas", lambda: P.design_pshb_tas(BRIDGE({"rectifierType": "fullBridge"}))),
    ("push_pull", "build_push_pull_tas", lambda: P.design_push_pull_tas(dc(22, 24, 26, 100000, 12, 50))),
    ("sepic", "build_sepic_tas", lambda: P.design_sepic_tas(dc(9, 12, 15, 200000, 12, 24))),
    ("src-fullBridge", "build_src_tas", lambda: P.design_src_tas(BRIDGE({"rectifierType": "fullBridge"}))),
    ("two_switch_flyback", "build_two_switch_flyback_tas",
     lambda: P.design_two_switch_flyback_tas(dc(320, 375, 400, 65000, 12, 60))),
    ("two_switch_forward", "build_two_switch_forward_tas",
     lambda: P.design_two_switch_forward_tas(dc(38, 40, 42, 100000, 5, 25))),
    ("vienna", "build_vienna_tas", lambda: P.design_vienna_tas(ac("acThreePhase", 230, 800, 10000))),
    ("weinberg-classic", "build_weinberg_tas",
     lambda: P.design_weinberg_tas(dc(45, 50, 55, 50000, 150, 1500, {"variant": "classic"}))),
    ("weinberg-bridge-SR", "build_weinberg_tas",
     lambda: P.design_weinberg_tas(dc(45, 50, 55, 50000, 150, 1500,
                                      {"variant": "bridge", "synchronousRectifier": True}))),
    ("zeta", "build_zeta_tas", lambda: P.design_zeta_tas(dc(9, 12, 15, 200000, 12, 24))),
]

def terminal_pair_errors(doc):
    """Every power-stage binding typed dcBus or dcOutput whose port sits on an external net names a returnPort
    that also sits on an external net on the same side of the isolation barrier, so the converter's terminal pairs
    are typed in the document (Shannon WP3 reads them; no net name is interpreted). A dcBus binding sits on an external
    net of direction input and a dcOutput binding on one of direction output: the stage and the converter's terminals
    say the same about where the power comes from. Returns (errors, bindings checked)."""
    topology = doc["topology"]
    external = {}
    for net in topology["interStageConnections"]:
        if net["kind"] == "externalPort":
            for e in net["endpoints"]:
                external[(e["stage"], e["port"])] = net["direction"]
    errors, checked = [], 0
    for st in topology["stages"]:
        bindings = [st[k] for k in ("inputPort", "outputPort") if k in st] + st.get("outputPorts", [])
        for b in bindings:
            if b["type"] not in ("dcBus", "dcOutput") or (st["name"], b["port"]) not in external:
                continue
            checked += 1
            stated, needed = external[(st["name"], b["port"])], {"dcBus": "input", "dcOutput": "output"}[b["type"]]
            if stated != needed:
                errors.append(f"{st['name']}.{b['port']} is typed {b['type']} but its external net's direction is {stated}")
            r = b.get("returnPort")
            if r is None:
                errors.append(f"{st['name']}.{b['port']} ({b['type']}) states no returnPort")
            elif (st["name"], r) not in external:
                errors.append(f"{st['name']}.{b['port']}: returnPort {r} is not on an external net")
            elif not same_side(topology, (st["name"], b["port"]), (st["name"], r)):
                errors.append(f"{st['name']}.{b['port']}: returnPort {r} is on the other side of the isolation barrier")
    return errors, checked


def same_side(topology, terminal_a, terminal_b):
    """Whether two stage terminals are joined by a DC path through the power stages: a net, one winding of a
    magnetic, a resistor, or a semiconductor between its power pins. Windings are not joined to each other, and a
    capacitor is no DC path, so the two sides of a transformer stay apart."""
    parent = {}

    def root(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            x = parent[x]
        return x

    def join(nodes):
        for n in nodes[1:]:
            parent[root(n)] = root(nodes[0])

    for net in topology["interStageConnections"]:
        join([("port", e["stage"], e["port"]) for e in net["endpoints"]])
    for st in topology["stages"]:
        if st["role"] == "control":
            continue
        name = st["name"]
        family = {c["name"]: c["data"] for c in st["circuit"]["components"]}
        for conn in st["circuit"]["connections"]:
            join([("port", name, e["port"]) if "port" in e else ("pin", name, e["component"], e["pin"])
                  for e in conn["endpoints"]])
        paths = {}
        for conn in st["circuit"]["connections"]:
            for e in conn["endpoints"]:
                if "port" in e:
                    continue
                data, pin = family[e["component"]], e["pin"]
                if "magnetic" in data:
                    key = pin.rsplit("_", 1)[0]
                elif "resistor" in data or ("semiconductor" in data and pin != "gate"):
                    key = ""
                else:
                    continue
                paths.setdefault((e["component"], key), []).append(("pin", name, e["component"], pin))
        for pins in paths.values():
            join(pins)
    return root(("port", *terminal_a)) == root(("port", *terminal_b))


failures = []
builders_seen = set()
pairs_checked = 0
for label, builder, thunk in CASES:
    builders_seen.add(builder)
    try:
        doc = thunk()
    except Exception as e:  # a builder that throws on its own case is a failure of this test, reported by type
        failures.append(label)
        print(f"FAIL {label}: builder threw {type(e).__name__}: {e}")
        continue
    if isinstance(doc, str):
        doc = json.loads(doc)
    schema_errors = sorted(TAS_VALIDATOR.iter_errors(doc), key=lambda e: list(e.absolute_path))
    topology_errors, _notes = validate_topology.validate_tas(doc)
    pair_errors, checked = terminal_pair_errors(doc)
    pairs_checked += checked
    topology_errors = list(topology_errors) + pair_errors
    if schema_errors or topology_errors:
        failures.append(label)
        print(f"FAIL {label} ({builder}): {len(schema_errors)} schema error(s), "
              f"{len(topology_errors)} validate_topology error(s)")
        for e in schema_errors[:3]:
            print(f"     schema   @ {'/'.join(map(str, e.absolute_path))}: {e.message[:140]}")
        for e in topology_errors[:3]:
            print(f"     topology {e[:160]}")
    else:
        print(f"ok   {label} ({builder})")

print(f"\n{len(CASES)} case(s), {len(builders_seen)} builder path(s), {pairs_checked} terminal pair(s), "
      f"{len(failures)} failing")
if not pairs_checked:
    print("FAIL: no terminal pair was checked")
    sys.exit(1)
if not CASES:
    print("FAIL: no cases ran")
    sys.exit(1)
sys.exit(1 if failures else 0)
