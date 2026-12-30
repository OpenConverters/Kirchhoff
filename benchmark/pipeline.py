"""One converter spec -> Kirchhoff design -> every magnetic as a checked MAS inputs record."""
import checks
import operating_points
from checks import Status
from wizards import WIZARDS

# Kirchhoff's fixed error codes that say a run or its waveforms failed; every other code is a refusal of the design.
SIMULATION_CODES = {"WAVEFORM_EXTRACTION_FAILED", "NOT_STEADY_STATE", "STEADY_STATE_NOT_REACHED"}


def _winding_rms(inputs):
    return [w["current"]["processed"]["rms"] for w in inputs["operatingPoints"][0]["excitationsPerWinding"]]


def _design(wizard, spec):
    """(design, None) or (None, (status, code, message)) when Kirchhoff refuses."""
    import PyKirchhoff
    w = WIZARDS[wizard]
    try:
        design = PyKirchhoff.design_magnetics(w.topology, spec, w.engine)
    except PyKirchhoff.KirchhoffError as e:
        status = (Status.WAVEFORM_MISSING if e.code == "WAVEFORM_MISSING" else
                  Status.SIMULATION_FAILED if e.code in SIMULATION_CODES else Status.DESIGN_REFUSED)
        return None, (status.value, e.code, str(e)[:500])
    if design["unusedSettings"]:
        raise ValueError(f"Kirchhoff did not use the settings {design['unusedSettings']}")
    return design, None


def _checked(wizard, spec, m, validator):
    """(status, context, simulated RMS, analytical RMS, their difference) of one magnetic at one operating point."""
    context = {"validator": validator, "wizard": wizard, "magnetic": m["name"], "spec": spec}
    status = checks.check(m["inputs"], context)
    rms, analytical, difference = _winding_rms(m["inputs"]), m.get("analyticalCurrentRms"), None
    if WIZARDS[wizard].engine != "analytical" and analytical is not None:
        difference = max(abs(a / b - 1) for a, b in zip(analytical, rms, strict=True))
    return checks.with_engine_difference(status, difference), context, rms, analytical, difference


def _other_points(wizard, spec, records, validator):
    """[(operating point's name, {magnetic: operating point}, {magnetic: why it is left out})] beyond the first one."""
    import PyKirchhoff
    if wizard == "cmc":      # the choke's design has its own two
        return []
    tas = PyKirchhoff.design_tas_full(WIZARDS[wizard].topology, spec)["tas"]
    out, reference = [], operating_points.magnetics(records)
    for other in (operating_points.lowest_input(spec), operating_points.half_load(wizard, spec, records, tas)):
        if other is None:
            continue
        name = other["operatingPoints"][0]["name"]
        design, refusal = _design(wizard, other)
        if refusal or not operating_points.same_magnetics(operating_points.magnetics(design["magnetics"]), reference):
            reason = refusal or (Status.OTHER_DESIGN.value, None, "its magnetics are not those of the first operating point")
            out.append((name, {}, {n: dict(zip(("status", "code", "message"), reason)) for n in reference}))
            continue
        good, left = {}, {}
        for m in design["magnetics"]:
            status, *_ = _checked(wizard, other, m, validator)
            if status is Status.OK:
                [good[m["name"]]] = m["inputs"]["operatingPoints"]
            else:
                left[m["name"]] = {"status": status.value, "code": None, "message": None}
        out.append((name, good, left))
    return out


def process(sample, validator):
    """[(index row, inputs or None)] of one sample. A refused spec gives one row without a magnetic.

    A record is designed and judged at its first operating point; the others are added when they pass the same checks with the
    same magnetics, and listed in `operatingPointsLeftOut` when they do not.
    """
    wizard, spec = sample["wizard"], sample["spec"]
    row = {"converter": sample["id"], "wizard": wizard, "waveformSource": WIZARDS[wizard].engine}
    design, refusal = _design(wizard, spec)
    if refusal:
        status, code, message = refusal
        return [({**row, "id": sample["id"], "magnetic": None, "status": status, "code": code, "message": message}, None)]
    others, rows = _other_points(wizard, spec, design["magnetics"], validator), []
    for m in design["magnetics"]:
        inputs, name = m["inputs"], m["name"]
        status, context, rms, analytical, difference = _checked(wizard, spec, m, validator)
        errors = {"voltSecondError": checks.volt_second_error(inputs),
                  "meanCurrentError": checks.mean_current_error(inputs, context),
                  "powerBalanceError": checks.power_balance_error(inputs, context)}
        points = [spec["operatingPoints"][0]["name"]] if "operatingPoints" in spec else [None] * len(inputs["operatingPoints"])
        for point, good, _ in others:
            if name in good:
                inputs["operatingPoints"].append(good[name])
                points.append(point)
        for operating_point, point in zip(inputs["operatingPoints"], points, strict=True):
            if point:
                operating_point["name"] = point
        if others and status is Status.OK and not checks.schema_ok(inputs, context):
            status = Status.SCHEMA_INVALID
        rows.append(({**row, "id": sample["id"] if wizard == "cmc" else f"{sample['id']}-{name}", "magnetic": name,
                      "isMain": m["isMain"], "status": status.value, "waveformSamples": m["waveformSamples"],
                      "frequency": inputs["operatingPoints"][0]["excitationsPerWinding"][0]["frequency"],
                      "requestedFrequency": spec.get("designRequirements", {}).get("switchingFrequency", {}).get("nominal"),
                      "currentRms": rms, "analyticalCurrentRms": analytical, "rmsDifference": difference,
                      "rmsDifferenceFlag": difference is not None and difference > checks.RMS_DIFFERENCE_FLAG,
                      "operatingPointNames": points,
                      "operatingPointsLeftOut": {point: left[name] for point, _, left in others if name in left},
                      **errors}, inputs))
    return rows
