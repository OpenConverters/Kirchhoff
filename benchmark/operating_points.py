"""The other operating points of one converter: the lowest input at full load, and the nominal input at half load.

Kirchhoff sizes parts over the input range, so another input voltage gives the same design. It sizes them from the load too:
at half load every part is held at the full-load design's value, either pinned or with its ripple setting doubled. The caller
checks that the magnetics did come back the same (`same_magnetics`).
"""
import copy

LIGHT_LOAD = 0.5
LOWEST_INPUT, HALF_LOAD = OTHER_POINTS = ("lowest input, full load", "nominal input, half load")
SAME_PART = 0.015    # an inductance or turns ratio may differ this much: some follow the load a little and cannot be pinned

# wizard -> what holds its parts. ("requirement" | "config", Kirchhoff's key, the part it takes the value of), or
# ("ripple", key, Kirchhoff's default of it): the same inductor has twice the relative ripple at half the current.
MAIN, RATIO = ("inductance",), ("turnsRatios",)
_FLYBACK = [MAIN, RATIO, ("config", "outputCapacitance", "Cout")]
_FORWARD = [MAIN, RATIO, ("config", "outputInductance", "Lout")]
_BRIDGE = [MAIN, RATIO, ("ripple", "inductorRippleRatio", 0.3)]
_SHIFTED = [MAIN, RATIO, ("requirement", "desiredSeriesInductance", "Lr"), ("config", "outputInductance", "Lout")]
_TANK = [MAIN, RATIO, ("requirement", "desiredResonantInductance", "Lr"), ("requirement", "desiredResonantCapacitance", "Cr")]
HOLD = {
    "buck": [MAIN], "boost": [MAIN, ("config", "outputCapacitance", "Cout")], "fsbb": [MAIN], "pfc": [MAIN],
    "inverting_buck_boost": [("ripple", "rippleRatio", 0.4)], "vienna": [("ripple", "inductorRippleRatio", 0.3)],
    "sepic": [("ripple", "l1RippleRatio", 0.4), ("config", "inductanceL2", "L2"), ("config", "couplingCapacitance", "Cs")],
    "zeta": [("ripple", "l1RippleRatio", 0.4), ("config", "inductanceL2", "L2"), ("config", "couplingCapacitance", "Cc")],
    "cuk": [("ripple", "l1RippleRatio", 0.4), ("config", "inductanceL2", "L2"), ("config", "couplingCapacitance", "C1")],
    "flyback": _FLYBACK, "two_switch_flyback": _FLYBACK, "active_clamp_flyback": _FLYBACK,
    "isolated_buck": [MAIN, RATIO], "isolated_buck_boost": [MAIN, RATIO],
    "forward": _FORWARD, "two_switch_forward": _FORWARD, "acf": _FORWARD,
    "push_pull": [MAIN, RATIO, ("ripple", "inductorRippleRatio", 0.4)], "half_bridge": _BRIDGE, "full_bridge": _BRIDGE,
    "weinberg": [MAIN, RATIO, ("config", "inputInductance", "L1")],
    "ahb": [MAIN, RATIO, ("config", "outputInductance", "Lout"), ("config", "dcBlockingCapacitance", "Cb")],
    "psfb": _SHIFTED, "pshb": _SHIFTED, "dab": [MAIN, RATIO, ("requirement", "desiredSeriesInductance", "Lr")],
    "llc": _TANK, "src": _TANK,
    "cllc": [MAIN, RATIO, ("requirement", "desiredResonantInductance", "Lr1"), ("requirement", "desiredResonantCapacitance", "Cr1"),
             ("requirement", "desiredSecondaryResonantInductance", "Lr2"),
             ("requirement", "desiredSecondaryResonantCapacitance", "Cr2")],
    "clllc": [MAIN, RATIO, ("config", "primarySeriesInductance", "Lr1"), ("config", "primaryResonantCapacitance", "Cr1")],
    "llc_mhz": _TANK, "flyback_mhz": _FLYBACK, "full_bridge_mhz": _BRIDGE,
    "lcc": [],       # Kirchhoff sizes its whole tank at the operating point and refuses pinned parts
}


def value(dimension):
    """The one value Kirchhoff designed for: the nominal, or the only bound it states."""
    for key in ("nominal", "minimum", "maximum"):
        if dimension.get(key) is not None:
            return dimension[key]
    raise ValueError(f"no value in {dimension}")


def magnetics(records):
    """{name: (inductance, [turns ratios])} of design_magnetics' records."""
    out = {}
    for m in records:
        requirements = m["inputs"]["designRequirements"]
        out[m["name"]] = (value(requirements["magnetizingInductance"]), [value(r) for r in requirements.get("turnsRatios") or []])
    return out


def same_magnetics(a, b):
    def near(x, y):
        return abs(x / y - 1) <= SAME_PART
    return a.keys() == b.keys() and all(
        near(a[n][0], b[n][0]) and len(a[n][1]) == len(b[n][1]) and all(map(near, a[n][1], b[n][1])) for n in a)


def _capacitors(node, out):
    if isinstance(node, dict):
        if "name" in node and "capacitor" in (node.get("data") or {}):
            requirement = node["data"].get("inputs", {}).get("designRequirements", {}).get("capacitance")
            if requirement:
                out[node["name"]] = value(requirement)
        for child in node.values():
            _capacitors(child, out)
    elif isinstance(node, list):
        for child in node:
            _capacitors(child, out)
    return out


def lowest_input(spec):
    """The spec at the lowest input voltage, or None when it already runs there."""
    lowest = spec["designRequirements"]["inputVoltage"]["minimum"]
    if spec["operatingPoints"][0]["inputVoltage"] <= lowest:
        return None
    other = copy.deepcopy(spec)
    other["operatingPoints"][0].update(name=LOWEST_INPUT, inputVoltage=lowest)
    return other


def half_load(wizard, spec, records, tas):
    """The spec at half load, with the parts of the full-load design (`records`, `tas`) held."""
    other = copy.deepcopy(spec)
    point = other["operatingPoints"][0]
    point["name"] = HALF_LOAD
    for output in point["outputs"]:
        output["power"] *= LIGHT_LOAD
    found, capacitors = magnetics(records), _capacitors(tas, {})
    [main] = [m["name"] for m in records if m["isMain"]]
    requirements = other["designRequirements"]
    for kind, *rest in HOLD[wizard]:
        if kind == "inductance":
            requirements["magnetizingInductance"] = {"nominal": found[main][0]}
        elif kind == "turnsRatios":
            # A push-pull reads one ratio per output, after the primary's own; the others read the transformer's list.
            ratios = found[main][1][:2] if wizard == "push_pull" else found[main][1]
            requirements["turnsRatios"] = [{"nominal": r} for r in ratios]
        elif kind == "ripple":
            key, default = rest
            config = other.setdefault("config", {})
            config[key] = config.get(key, default) / LIGHT_LOAD
        else:
            key, part = rest
            held = found[part][0] if part in found else capacitors.get(part)
            if held is not None:     # a variant without that part
                (requirements if kind == "requirement" else other.setdefault("config", {}))[key] = held
    return other
