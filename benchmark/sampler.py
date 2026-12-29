"""Latin-hypercube converter specs. The same ranges, seed and count give the same specs, byte for byte."""
import math

from scipy.stats import qmc

from wizards import WIZARDS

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
    requirements = {
        "efficiency": r["efficiency"]["value"], "inputType": kind, "inputVoltage": voltage,
        "switchingFrequency": {"nominal": frequency},
        "outputs": [{"name": "out", "voltage": {"nominal": _pick(u[2], outputs)}, "regulation": "voltage"}]}
    if wizard == "pfc":
        requirements["lineFrequency"] = {"nominal": r["lineFrequency"]["value"]}
    if "isolationVoltage" in r:
        requirements["isolationVoltage"] = r["isolationVoltage"]["value"]
    spec = {"designRequirements": requirements,
            "operatingPoints": [{"name": "nominal input, full load", "inputVoltage": nominal, "ambientTemperature": ambient,
                                 "outputs": [{"name": "out", "power": power}]}]}
    if variant:
        spec["config"] = dict(variant)
    if wizard == "llc":
        # Kirchhoff tunes the tank to the geometric middle of the regulation band, 80 to 200 kHz unless stated, and does
        # not read switchingFrequency (docs/SPEC.md, llc). Same band proportions, centred on the sampled frequency.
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
    """`count` specs of one wizard: [{id, wizard, spec}]. `seed` defaults to the open part's."""
    points = qmc.LatinHypercube(d=DIMENSIONS, seed=WIZARDS[wizard].seed if seed is None else seed).random(count)
    if not all(math.isfinite(x) for row in points for x in row):
        raise ValueError("non-finite sample")
    r, variants, out = ranges[wizard], WIZARDS[wizard].variants, []
    for i, u in enumerate(points):
        u = [float(x) for x in u]
        spec = _choke_spec(u, r) if wizard == "cmc" else _converter_spec(wizard, u, r, variants[i % len(variants)])
        out.append({"id": f"{wizard}-{first_index + i:03d}", "wizard": wizard, "spec": spec})
    return out
