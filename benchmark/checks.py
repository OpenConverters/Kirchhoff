"""The checks of one MAS inputs record. Each answers with a fixed Status; the first that fails is the record's."""
import glob
import json
import os
from enum import Enum


class Status(str, Enum):
    OK = "OK"
    DESIGN_REFUSED = "DESIGN_REFUSED"
    SIMULATION_FAILED = "SIMULATION_FAILED"
    SCHEMA_INVALID = "SCHEMA_INVALID"
    WAVEFORM_MISSING = "WAVEFORM_MISSING"
    TOPOLOGY_MISSING = "TOPOLOGY_MISSING"
    PHYSICS_SUSPECT = "PHYSICS_SUSPECT"
    ENGINES_DISAGREE = "ENGINES_DISAGREE"
    MKF_REFUSED = "MKF_REFUSED"
    OTHER_DESIGN = "OTHER_DESIGN"       # an operating point only: Kirchhoff could not keep the same magnetics there


VOLT_SECOND_LIMIT = 0.01        # |mean winding voltage| over its peak
MEAN_CURRENT_LIMIT = 0.10       # mean inductor current against the load's share
POWER_BALANCE_LIMIT = 0.02      # power into the primary against the power out of the other windings
RMS_DIFFERENCE_FLAG = 0.10      # information only: engines disagree on a winding's RMS current
RMS_DIFFERENCE_LIMIT = 0.20     # beyond it one of the two is wrong: ENGINES_DISAGREE, not for the FEM comparison
# Their outputs draw from the core's field, so MAS counts the current into the dot (MAS docs/inputs.md, "Flyback outputs").
FIELD_FED_OUTPUTS = {"flyback", "flyback_mhz", "active_clamp_flyback", "two_switch_flyback", "isolated_buck", "isolated_buck_boost"}


def windings(inputs):
    for operating_point in inputs["operatingPoints"]:
        yield from operating_point["excitationsPerWinding"]


def mean(waveform):
    """Mean over one period. Kirchhoff's grids either repeat the first instant at the end or stop one step before it."""
    data, time = waveform["data"], waveform["time"]
    if len(data) != len(time) or len(data) < 2:
        raise ValueError("a waveform needs one time per sample and at least two samples")
    return sum(0.5 * (data[i] + data[i + 1]) * (time[i + 1] - time[i]) for i in range(len(data) - 1)) / (time[-1] - time[0])


def period_mean(waveform, frequency):
    """mean(), closing a grid that stops one step short of the period (128 uniform samples)."""
    data, time, period = waveform["data"], waveform["time"], 1.0 / frequency
    span, step = time[-1] - time[0], time[-1] - time[-2]
    if abs(span + step - period) < 0.5 * step:
        return mean({"data": data + [data[0]], "time": time + [time[0] + period]})
    if abs(span - period) < 0.5 * step or abs(span - period) < 1e-6 * period:
        return mean(waveform)
    raise ValueError(f"the waveform spans {span} s, not the period {period} s")


def make_schema_validator(psma_root):
    """The MAS inputs validator with the PEAS and MAS schemas under `psma_root` (Kirchhoff's deps/)."""
    from jsonschema import Draft202012Validator
    from referencing import Registry, Resource
    resources = {}
    for repository in ("MAS", "PEAS"):
        for path in glob.glob(os.path.join(psma_root, repository, "schemas", "**", "*.json"), recursive=True):
            with open(path) as f:
                schema = json.load(f)
            if "$id" in schema:
                resources[schema["$id"]] = Resource.from_contents(schema)
    root = resources["https://psma.com/mas/inputs.json"].contents
    return Draft202012Validator(root, registry=Registry().with_resources(resources.items()))


def schema_ok(inputs, context):
    return next(iter(context["validator"].iter_errors(inputs)), None) is None


def waveforms_ok(inputs, context):
    return all(len(w.get(signal, {}).get("waveform", {}).get("data", [])) >= 2 and
               len(w[signal]["waveform"].get("time", [])) == len(w[signal]["waveform"]["data"])
               for w in windings(inputs) for signal in ("current", "voltage"))


def topology_ok(inputs, context):
    return bool(inputs["designRequirements"].get("topology"))


def volt_second_error(inputs):
    """The largest |mean voltage| / peak voltage of any winding.

    A winding without voltage is balanced: the differential line current makes none in an ideal common-mode choke.
    """
    errors = []
    for w in windings(inputs):
        average, peak = period_mean(w["voltage"]["waveform"], w["frequency"]), max(map(abs, w["voltage"]["waveform"]["data"]))
        errors.append(abs(average) / peak if peak > 0 else 0.0)
    return max(errors)


def mean_current_error(inputs, context):
    """|mean / expected - 1| of an inductor that carries the load current; None for any other magnetic."""
    wizard, name, spec = context["wizard"], context["magnetic"], context["spec"]
    if (wizard, name) not in {("buck", "L1"), ("psfb", "Lout"), ("psfb", "Lo2")}:
        return None
    load = spec["operatingPoints"][0]["outputs"][0]["power"] / spec["designRequirements"]["outputs"][0]["voltage"]["nominal"]
    if spec.get("config", {}).get("rectifierType") == "currentDoubler":
        load /= 2      # two inductors share it
    w = next(windings(inputs))
    return abs(period_mean(w["current"]["waveform"], w["frequency"]) / load - 1)


def power_balance_error(inputs, context):
    """|power out of the other windings / power into the primary - 1|, the worst operating point; None without a transfer.

    MAS counts a primary current into its dot and every other current out of its dot, except FIELD_FED_OUTPUTS, which
    count into it (MAS docs/inputs.md, sign convention); a wrong sign, scale or turns ratio shows here. A common-mode choke's windings carry the line current and transfer no power.
    """
    sides = inputs["designRequirements"].get("isolationSides", [])
    if context["wizard"] == "cmc" or len(set(sides)) < 2:
        return None
    output_sign = -1 if context["wizard"] in FIELD_FED_OUTPUTS else 1
    errors = []
    for operating_point in inputs["operatingPoints"]:
        into, out = 0.0, 0.0
        for side, w in zip(sides, operating_point["excitationsPerWinding"], strict=True):
            v, i = w["voltage"]["waveform"], w["current"]["waveform"]
            if v["time"] != i["time"]:
                raise ValueError("the winding's voltage and current have different time grids")
            power = period_mean({"data": [a * b for a, b in zip(v["data"], i["data"])], "time": v["time"]}, w["frequency"])
            into, out = (into + power, out) if side == "primary" else (into, out + output_sign * power)
        errors.append(abs(out / into - 1))
    return max(errors)


def physics_ok(inputs, context):
    current, power = mean_current_error(inputs, context), power_balance_error(inputs, context)
    return (volt_second_error(inputs) <= VOLT_SECOND_LIMIT and (current is None or current <= MEAN_CURRENT_LIMIT)
            and (power is None or power <= POWER_BALANCE_LIMIT))


# In order: a later check may rely on what the earlier ones proved. MKF is asked separately (mkf_check.py).
CHECKS = [(Status.SCHEMA_INVALID, schema_ok), (Status.WAVEFORM_MISSING, waveforms_ok),
          (Status.TOPOLOGY_MISSING, topology_ok), (Status.PHYSICS_SUSPECT, physics_ok)]


def check(inputs, context):
    for status, passes in CHECKS:
        if not passes(inputs, context):
            return status
    return Status.OK


def with_engine_difference(status, difference):
    """The record's status once the simulated and the analytical RMS currents are compared (None: one source only)."""
    disagree = status is Status.OK and difference is not None and difference > RMS_DIFFERENCE_LIMIT
    return Status.ENGINES_DISAGREE if disagree else status
