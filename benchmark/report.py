"""REPORT.md of a dataset, from its specs, index rows and manifest."""
from collections import Counter

from checks import MEAN_CURRENT_LIMIT, POWER_BALANCE_LIMIT, VOLT_SECOND_LIMIT, Status
from operating_points import OTHER_POINTS


def _table(header, rows):
    return "\n".join(["| " + " | ".join(header) + " |", "|" + "---|" * len(header)] +
                     ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]) + "\n"


def _span(values, unit, scale=1.0):
    values = sorted(v * scale for v in values)
    return f"{values[0]:.3g} / {values[len(values) // 2]:.3g} / {values[-1]:.3g} {unit}" if values else "-"


def _grouped(pairs):
    out = {}
    for key, value in pairs:
        out.setdefault(key, []).append(value)
    return out


def write(samples, rows, manifest):
    wizards = list(dict.fromkeys(s["wizard"] for s in samples))
    statuses = [s.value for s in Status]
    by = Counter((r["wizard"], r["status"]) for r in rows)
    out = [f"# Magnetics benchmark inputs, {manifest['date']}\n",
           f"{len(samples)} converters, {sum(r['magnetic'] is not None for r in rows)} magnetics, {manifest['seconds']} s. "
           f"Kirchhoff `{manifest['kirchhoff'][:7]}`{' with uncommitted changes' if manifest['kirchhoffUncommittedChanges'] else ''}, "
           f"MAS `{manifest['MAS'][:7]}`, PyOpenMagnetics {manifest['PyOpenMagnetics']}.\n",
           "## Records by status\n",
           _table(["Wizard", *statuses], [[w, *(by[w, s] or "" for s in statuses)] for w in wizards])]
    refused = Counter(r["wizard"] for r in rows if r["magnetic"] is None)
    total = Counter(s["wizard"] for s in samples)
    over = [w for w in wizards if refused[w] > 0.2 * total[w]]
    out.append("**More than 20 % of the specs were refused: " + ", ".join(over) + ".**\n" if over
               else "No wizard had more than 20 % of its specs refused.\n")
    failures = [r for r in rows if r["status"] != Status.OK.value]
    if failures:
        out += ["## Records that are not OK\n",
                _table(["Record", "Status", "Code", "Detail"],
                       [[r["id"], r["status"], r.get("code", ""), str(r.get("message") or r.get("mkfError") or
                         (f"simulated and analytical RMS current differ by {r['rmsDifference']:.0%}"
                          if r["status"] == Status.ENGINES_DISAGREE.value else None) or
                         f"volt-second error {r['voltSecondError']:.2%}, mean current error {r['meanCurrentError']}, "
                         f"power balance error {r['powerBalanceError']}")
                         .replace("|", "/").replace("\n", " ")[:220]] for r in failures])]
    made = [r for r in rows if r["magnetic"] is not None]
    out += ["## How close the physics checks are to firing\n",
            _table(["Wizard", f"Volt-second error, limit {VOLT_SECOND_LIMIT:.0%} (min / median / max)",
                    f"Mean current error, limit {MEAN_CURRENT_LIMIT:.0%}", f"Power balance error, limit {POWER_BALANCE_LIMIT:.0%}", "Over the volt-second limit"],
                   [[w, _span([r["voltSecondError"] for r in made if r["wizard"] == w], "%", 100),
                     _span([r["meanCurrentError"] for r in made if r["wizard"] == w and r["meanCurrentError"] is not None], "%", 100),
                     _span([r["powerBalanceError"] for r in made if r["wizard"] == w and r["powerBalanceError"] is not None], "%", 100),
                     f"{sum(r['voltSecondError'] > VOLT_SECOND_LIMIT for r in made if r['wizard'] == w)} of "
                     f"{sum(r['wizard'] == w for r in made)}"] for w in wizards]),
            "## Operating points\n",
            "Each magnetic is designed at its nominal input and full load. The other points use the same magnetics; a point is left "
            "out when Kirchhoff cannot keep them the same there or when it fails a check.\n",
            _table(["Operating point", "Magnetics", "Left out"],
                   [["designed at", len(made), 0]] +
                   [[p, sum(p in r["operatingPointNames"] for r in made), sum(p in r["operatingPointsLeftOut"] for r in made)] for p in OTHER_POINTS]),
            _table(["Wizard", "Operating point", "Left out", "Reason", "Example"],
                   [[w, p, len(g), code, g[0]] for (w, p, code), g in _grouped(
                       ((r["wizard"], p, x["code"] or x["status"]), r["id"])
                       for r in made for p, x in r["operatingPointsLeftOut"].items()).items()]),
            "## Analytical against ngspice RMS current\n",
            _table(["Magnetic", "Records", "Largest difference per record (min / median / max)", "Flagged above 10 %"],
                   [[f"{w} {m}", len(g), _span([r["rmsDifference"] for r in g], "%", 100), sum(r["rmsDifferenceFlag"] for r in g)]
                    for w, m in dict.fromkeys((r["wizard"], r["magnetic"]) for r in made if r["rmsDifference"] is not None)
                    for g in [[r for r in made if (r["wizard"], r["magnetic"]) == (w, m)]]]),
            "## Frequency of the record against the requested one\n",
            _table(["Magnetic", "Record / requested (min / median / max)"],
                   [[f"{w} {m}", _span([r["frequency"] / r["requestedFrequency"] for r in made if (r["wizard"], r["magnetic"]) == (w, m)], "")]
                    for w, m in dict.fromkeys((r["wizard"], r["magnetic"]) for r in made) if w not in ("cmc", "pfc", "vienna")]),
            "The PFC and Vienna records span one line cycle; the choke has no switching frequency. The output inductor of a full-wave "
            "rectifier is fed twice per switching period, so its record is at twice the requested frequency.\n",
            "## Sampled ranges (min / median / max)\n"]
    converters = [s for s in samples if s["wizard"] != "cmc"]
    first = lambda s: s["spec"]["operatingPoints"][0]
    out.append(_table(["Wizard", "Input", "Power", "Switching frequency"],
                      [[w, _span([first(s)["inputVoltage"] for s in g], "V"), _span([sum(o["power"] for o in first(s)["outputs"]) for s in g], "W"),
                        _span([s["spec"]["designRequirements"]["switchingFrequency"]["nominal"] for s in g], "kHz", 1e-3)]
                       for w in wizards if w != "cmc" for g in [[s for s in converters if s["wizard"] == w]]]))
    borrowed = [s for s in samples if s.get("frequencyBorrowedFrom")]
    noted = [(w, d) for w, r in manifest["ranges"].items() for d in r.get("designs", []) if d.get("note")]
    out += ["## Published designs that needed a choice\n", _table(["Wizard", "Design", "Choice"], [[w, d["design"], d["note"]] for w, d in noted])]
    insulation = Counter(s["spec"]["config"]["insulationType"] for s in converters if "insulationType" in s["spec"].get("config", {}))
    out += ["## Insulation of the isolated converters\n",
            "The type is an engineering choice: reinforced from 3000 V of stated isolation voltage, basic below it; where none is stated, "
            "reinforced when a side can exceed 60 V DC, else basic.\n",
            _table(["Type", "Converters"], sorted(insulation.items()))]
    out += [f"## Published designs without a stated switching frequency ({len(borrowed)})\n",
            _table(["Converter", "Design", "Frequency taken from"], [[s["id"], s["design"], s["frequencyBorrowedFrom"]] for s in borrowed])]
    unsourced = [f"{w}.{k}" for w, r in manifest["ranges"].items() for k, v in r.items()
                 if k != "designs" and v["source"].startswith("engineering choice")]
    out += ["## Ranges without a source (engineering choice)\n", "\n".join(f"- {u}" for u in unsourced) or "None.", ""]
    return "\n".join(out)
