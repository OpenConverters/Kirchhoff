"""Converter specs: Latin-hypercube samples of ranges, or published designs. Same input, seed and count, same specs, byte for byte."""
import math

from scipy.stats import qmc

from wizards import ISOLATED, WIZARDS

DIMENSIONS = 6


def _round(x, digits=4):
    return float(f"{x:.{digits}g}")


def _scaled(u, r):
    """u in [0, 1) mapped onto a range {low, high, scale: log | linear}."""
    if r["scale"] == "log":
        return r["low"] * (r["high"] / r["low"]) ** u
    if r["scale"] == "linear":
        return r["low"] + (r["high"] - r["low"]) * u
    raise ValueError(f"unknown scale {r['scale']!r}")


def _pick(u, values):
    if not values:
        raise ValueError("no value to pick from")
    return values[int(u * len(values))]


def _frequency(u, power_position, r):
    """Power and frequency are linked: the upper limit falls (log scale) from low to high power."""
    top = r["highAtLowPower"] * (r["highAtHighPower"] / r["highAtLowPower"]) ** power_position
    return r["low"] * (top / r["low"]) ** u


REINFORCED_FROM = 3000      # [V] of the isolation voltage the designs state; below it basic insulation
TOUCHABLE = 60              # [V] DC: the limit of a circuit a person may touch (IEC 62368-1, ES1)


def _add_insulation(wizard, spec, stated):
    """The level an isolated converter's transformer must meet. Engineering choice (approved by the maintainer 2026-12-30):
    by the stated isolation voltage; where none is stated, reinforced when a side can exceed TOUCHABLE, else basic."""
    if wizard not in ISOLATED:
        return
    requirements = spec["designRequirements"]
    if stated is not None:
        requirements["isolationVoltage"], reinforced = stated, stated >= REINFORCED_FROM
    else:
        highest = max([requirements["inputVoltage"]["maximum"], *(o["voltage"]["nominal"] for o in requirements["outputs"])])
        reinforced = highest > TOUCHABLE
    spec.setdefault("config", {})["insulationType"] = "reinforced" if reinforced else "basic"


def _add_primary_rail(spec, rail):
    """The Fly-Buck family regulates a rail on the primary side; the isolated one follows it."""
    requirements, load = spec["designRequirements"], spec["operatingPoints"][0]["outputs"][0]
    isolated = requirements["outputs"][0]
    voltage = _round(min(isolated["voltage"]["nominal"], rail["highestToLowestInput"] * requirements["inputVoltage"]["minimum"]))
    requirements["outputs"].insert(0, {"name": "primary", "voltage": {"nominal": voltage}, "regulation": "voltage"})
    isolated["name"] = load["name"] = "isolated"
    spec["operatingPoints"][0]["outputs"] = [{"name": "primary", "power": _round(rail["powerShare"] * load["power"])}, load]


def _design_spec(wizard, d, u, r):
    """One published design. Its operating point is the middle of its input range; a mains rectifier's, the highest line."""
    low, high, mains = d["inputVoltage"]["minimum"], d["inputVoltage"]["maximum"], wizard == "vienna"
    nominal = high if mains else _round((low + high) / 2)
    requirements = {
        "efficiency": r["efficiency"]["value"], "inputType": "acThreePhase" if mains else "dc",
        "inputVoltage": {"minimum": low, "nominal": nominal, "maximum": high},
        "switchingFrequency": {"nominal": d["switchingFrequency"]},
        "outputs": [{"name": "out", "voltage": {"nominal": d["outputVoltage"]}, "regulation": "voltage"}]}
    if mains:
        requirements["lineFrequency"] = {"nominal": 50}
    spec = {"designRequirements": requirements,
            "operatingPoints": [{"name": "nominal input, full load", "inputVoltage": nominal,
                                 "ambientTemperature": _round(_scaled(u[5], r["ambientTemperature"])),
                                 "outputs": [{"name": "out", "power": d["power"]}]}]}
    if "config" in d:
        spec["config"] = dict(d["config"])
    if "primaryRail" in r:
        _add_primary_rail(spec, r["primaryRail"])
    _add_insulation(wizard, spec, d.get("isolationVoltage"))
    return spec


def _converter_spec(wizard, u, r, variant):
    ambient = _round(_scaled(u[5], r["ambientTemperature"]))
    power = _round(_scaled(u[3], r["power"]))
    frequency = _round(_frequency(u[4], u[3], r["switchingFrequency"]))
    if wizard == "pfc":
        nominal = _pick(u[0], r["inputVoltage"]["values"])
        voltage, kind = {"minimum": r["inputLimits"]["low"], "nominal": nominal, "maximum": r["inputLimits"]["high"]}, "acSinglePhase"
        outputs = r["outputVoltage"]["values"]
    else:
        nominal = _round(_scaled(u[0], r["inputVoltage"]))
        # Width and voltage are linked: no design's input goes below the lowest or above the highest one found.
        width, limits = r["inputHalfRange"], r["inputLimits"]
        widest = min(width["high"], 1 - limits["low"] / nominal, limits["high"] / nominal - 1)
        if widest < width["low"]:
            raise ValueError(f"{wizard}: the input limits leave no range at {nominal} V")
        half = _scaled(u[1], {**width, "high": widest})
        voltage, kind = {"minimum": _round(nominal * (1 - half)), "nominal": nominal,
                         "maximum": _round(nominal * (1 + half))}, "dc"
        outputs = r["outputVoltage"]["values"]
        if "maximumStepRatio" in r["outputVoltage"]:
            outputs = [v for v in outputs if v <= r["outputVoltage"]["maximumStepRatio"] * voltage["minimum"]]
        if "minimumToHighestInput" in r["outputVoltage"]:
            outputs = [v for v in outputs if v >= r["outputVoltage"]["minimumToHighestInput"] * voltage["maximum"]
                       and v <= r["outputVoltage"]["maximumToLowestInput"] * voltage["minimum"]]
    output = _pick(u[2], outputs)
    if "currentLimits" in r:
        # No published design of this converter carries more current: the power stops there, on the same scale.
        limits = r["currentLimits"]
        top = min(r["power"]["high"], limits["input"] * voltage["minimum"], limits["output"] * output)
        power = _round(_scaled(u[3], {**r["power"], "high": top}))
        position = math.log(power / r["power"]["low"]) / math.log(r["power"]["high"] / r["power"]["low"])
        frequency = _round(_frequency(u[4], position, r["switchingFrequency"]))
    requirements = {
        "efficiency": r["efficiency"]["value"], "inputType": kind, "inputVoltage": voltage,
        "switchingFrequency": {"nominal": frequency},
        "outputs": [{"name": "out", "voltage": {"nominal": output}, "regulation": "voltage"}]}
    if wizard == "pfc":
        requirements["lineFrequency"] = {"nominal": r["lineFrequency"]["value"]}
    spec = {"designRequirements": requirements,
            "operatingPoints": [{"name": "nominal input, full load", "inputVoltage": nominal, "ambientTemperature": ambient,
                                 "outputs": [{"name": "out", "power": power}]}]}
    if variant:
        spec["config"] = dict(variant)
    if "primaryRail" in r:
        _add_primary_rail(spec, r["primaryRail"])
    _add_insulation(wizard, spec, r["isolationVoltage"]["value"] if "isolationVoltage" in r else None)
    if wizard == "llc":
        # The regulation band Kirchhoff takes by default (docs/SPEC.md, llc), stated so that a spec does not depend on it.
        frequency = requirements["switchingFrequency"]["nominal"]
        spec["config"].update(resonantBandMin=_round(frequency / math.sqrt(2.5)), resonantBandMax=_round(frequency * math.sqrt(2.5)))
    return spec


def _choke_spec(u, r):
    current = _round(_scaled(u[1], r["operatingCurrent"]))
    impedance = next(b for b in r["impedance"]["byCurrent"] if current < b["below"])     # larger chokes offer less
    return {"operatingVoltage": _pick(u[0], r["operatingVoltage"]["values"]),
            "operatingCurrent": current,
            "lineFrequency": r["lineFrequency"]["value"],
            "ambientTemperature": _round(_scaled(u[5], r["ambientTemperature"])),
            "parasiticCap_pF": _round(_scaled(u[2], r["parasiticCapacitance"])),
            "dvdt_V_ns": _round(_scaled(u[3], r["dvdt"])),
            "minimumImpedance": [{"frequency": r["impedanceFrequency"]["value"],
                                  "impedance": _round(_scaled(u[4], impedance))}]}


def sample(wizard, ranges, count, seed=None, first_index=1):
    """`count` specs of one wizard: [{id, wizard, spec}]. `seed` defaults to the open part's.

    A wizard listed by its published designs gives each of them once, at most `count`, with the design it comes from.
    """
    points = qmc.LatinHypercube(d=DIMENSIONS, seed=WIZARDS[wizard].seed if seed is None else seed).random(count)
    if not all(math.isfinite(x) for row in points for x in row):
        raise ValueError("non-finite sample")
    r, variants, out = ranges[wizard], WIZARDS[wizard].variants, []
    for i, u in enumerate(points):
        u = [float(x) for x in u]
        if "designs" in r:
            if i < len(r["designs"]):
                d = r["designs"][i]
                out.append({"id": f"{wizard}-{first_index + i:03d}", "wizard": wizard, "spec": _design_spec(wizard, d, u, r),
                            "design": d["design"], "frequencyBorrowedFrom": d.get("frequencyBorrowedFrom")})
            continue
        spec = _choke_spec(u, r) if wizard == "cmc" else _converter_spec(wizard, u, r, variants[i % len(variants)])
        out.append({"id": f"{wizard}-{first_index + i:03d}", "wizard": wizard, "spec": spec})
    return out
