"""PyOpenMagnetics as Kirchhoff's leakage provider (ABT #2705, Alf's decision round 3).

Kirchhoff does not compute magnetics. When a catalogue common-mode choke states no leakageInductance, the
TAS -> SPICE assembler asks a caller-injected provider for it. This module builds that provider from
PyOpenMagnetics (MKF): magnetic_autocomplete on the record's core + coil, then calculate_leakage_inductance with
winding 0 (the primary / first line) as the source.

Provider contract (PyKirchhoff `leakage_provider=` keyword on tas_to_ngspice / tas_to_ltspice / simulate_ngspice):
    provider(record: dict, frequency: float) -> list[float]
`record` is the whole PEAS component document ({"magnetic": {...}}), `frequency` in Hz. The return value holds one
leakage inductance per secondary winding (secondary 1..n), in henries, each referred to the primary: the
short-circuit inductance Lp*(1 - k^2) that MKF's energy method returns and that the CIAS emitter turns into K.
A provider that cannot compute it must RAISE; it never returns a guess.

The winding layout is MKF's assumption (magnetic_autocomplete fills in what the catalogue record does not state).

Usage:
    import PyKirchhoff
    from pyom_leakage import pyom_leakage_provider
    deck = PyKirchhoff.tas_to_ngspice(tas, {"origin": "requirements"}, catalogue_dir="/home/alf/PSMA/TAS/data",
                                      leakage_provider=pyom_leakage_provider)
"""
import PyOpenMagnetics


class PyomLeakageError(RuntimeError):
    """MKF could not produce the leakage for this record (autocomplete or leakage computation failed)."""


def pyom_leakage_provider(record, frequency):
    mag = record["magnetic"]
    if "core" not in mag or "coil" not in mag:
        raise PyomLeakageError("the magnetic record states no core and coil; MKF has nothing to compute from")
    full = PyOpenMagnetics.magnetic_autocomplete({"core": mag["core"], "coil": mag["coil"]}, {})
    if not isinstance(full, dict):
        raise PyomLeakageError("magnetic_autocomplete failed: " + str(full)[:500])
    out = PyOpenMagnetics.calculate_leakage_inductance(full, float(frequency), 0)
    if not isinstance(out, dict) or "leakageInductancePerWinding" not in out:
        raise PyomLeakageError("calculate_leakage_inductance failed: " + str(out)[:500])
    per = out["leakageInductancePerWinding"]
    # Entry 0 is the source winding itself (0 H); entries 1..n are the secondaries referred to it.
    return [float(w["nominal"]) for w in per[1:]]
