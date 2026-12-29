"""One converter spec -> Kirchhoff design -> every magnetic as a checked MAS inputs record."""
import checks
from checks import Status
from wizards import WIZARDS

# Kirchhoff's fixed error codes that say a run or its waveforms failed; every other code is a refusal of the design.
SIMULATION_CODES = {"WAVEFORM_EXTRACTION_FAILED", "NOT_STEADY_STATE", "STEADY_STATE_NOT_REACHED"}


def _winding_rms(inputs):
    return [w["current"]["processed"]["rms"] for w in inputs["operatingPoints"][0]["excitationsPerWinding"]]


def process(sample, validator):
    """[(index row, inputs or None)] of one sample. A refused spec gives one row without a magnetic."""
    import PyKirchhoff
    wizard, spec = sample["wizard"], sample["spec"]
    w = WIZARDS[wizard]
    row = {"converter": sample["id"], "wizard": wizard, "waveformSource": w.engine}
    try:
        design = PyKirchhoff.design_magnetics(w.topology, spec, w.engine)
    except PyKirchhoff.KirchhoffError as e:
        status = (Status.WAVEFORM_MISSING if e.code == "WAVEFORM_MISSING" else
                  Status.SIMULATION_FAILED if e.code in SIMULATION_CODES else Status.DESIGN_REFUSED)
        return [({**row, "id": sample["id"], "magnetic": None, "status": status.value, "code": e.code,
                  "message": str(e)[:500]}, None)]
    if design["unusedSettings"]:
        raise ValueError(f"{sample['id']}: Kirchhoff did not use the settings {design['unusedSettings']}")
    rows = []
    for m in design["magnetics"]:
        inputs, name = m["inputs"], m["name"]
        context = {"validator": validator, "wizard": wizard, "magnetic": name, "spec": spec}
        status = checks.check(inputs, context)
        rms, analytical = _winding_rms(inputs), m.get("analyticalCurrentRms")
        difference = None
        if w.engine != "analytical" and analytical is not None:
            difference = max(abs(a / b - 1) for a, b in zip(analytical, rms, strict=True))
        status = checks.with_engine_difference(status, difference)
        rows.append(({**row, "id": sample["id"] if wizard == "cmc" else f"{sample['id']}-{name}", "magnetic": name,
                      "isMain": m["isMain"], "status": status.value, "waveformSamples": m["waveformSamples"],
                      "frequency": inputs["operatingPoints"][0]["excitationsPerWinding"][0]["frequency"],
                      "requestedFrequency": spec.get("designRequirements", {}).get("switchingFrequency", {}).get("nominal"),
                      "currentRms": rms, "analyticalCurrentRms": analytical, "rmsDifference": difference,
                      "rmsDifferenceFlag": difference is not None and difference > checks.RMS_DIFFERENCE_FLAG,
                      "voltSecondError": checks.volt_second_error(inputs),
                      "meanCurrentError": checks.mean_current_error(inputs, context),
                      "powerBalanceError": checks.power_balance_error(inputs, context)}, inputs))
    return rows
