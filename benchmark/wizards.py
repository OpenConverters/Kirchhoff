"""The converters the benchmark samples, and the ONE waveform source of each (never switched at run time)."""
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Wizard:
    topology: str                 # Kirchhoff's topology name
    engine: str                   # waveform source: "ngspice" | "analytical"
    seed: int                     # of the open part
    variants: tuple = field(default=({},))   # config blocks, spread evenly over the samples


WIZARDS = {
    # ngspice: the only source with a waveform for every magnetic of these converters.
    "buck": Wizard("buck", "ngspice", 20270101),
    "flyback": Wizard("flyback", "ngspice", 20270102, ({"mode": "ccm"}, {"mode": "dcm"})),
    "llc": Wizard("llc", "ngspice", 20270103, ({"rectifierType": "fullBridge"}, {"rectifierType": "centerTapped"})),
    "psfb": Wizard("psfb", "ngspice", 20270104, ({"rectifierType": "fullBridge"}, {"rectifierType": "centerTapped"},
                                                 {"rectifierType": "currentDoubler"})),
    "dab": Wizard("dab", "ngspice", 20270105),
    # analytical: MKF refuses the simulated line-cycle records with their switching ripple (ABT #4293). The two sources
    # agree within 4 % RMS on the 16 PFC converters. Vienna, below, for the same reason.
    "pfc": Wizard("pfc", "analytical", 20270106),
    # a component, not a converter: Kirchhoff's simulation (simulate_cmc_ideal_waveforms) drives the choke with the same
    # current as the analytical model, so it is no independent source.
    "cmc": Wizard("cmc", "analytical", 20270107),
    # version 2: every other converter Kirchhoff designs. From "cuk" on, each spec is a published design (ranges.json).
    "boost": Wizard("boost", "ngspice", 20270108),
    "inverting_buck_boost": Wizard("inverting_buck_boost", "ngspice", 20270109),
    "sepic": Wizard("sepic", "ngspice", 20270110),
    "fsbb": Wizard("fsbb", "ngspice", 20270111),
    "active_clamp_flyback": Wizard("active_clamp_flyback", "ngspice", 20270112),
    "isolated_buck": Wizard("isolated_buck", "ngspice", 20270113),
    "forward": Wizard("forward", "ngspice", 20270114),
    "two_switch_forward": Wizard("two_switch_forward", "ngspice", 20270115),
    "acf": Wizard("acf", "ngspice", 20270116),
    "half_bridge": Wizard("half_bridge", "ngspice", 20270117),
    "full_bridge": Wizard("full_bridge", "ngspice", 20270118),
    "cuk": Wizard("cuk", "ngspice", 20270119),
    "zeta": Wizard("zeta", "ngspice", 20270120),
    "two_switch_flyback": Wizard("two_switch_flyback", "ngspice", 20270121),
    "isolated_buck_boost": Wizard("isolated_buck_boost", "ngspice", 20270122),
    "push_pull": Wizard("push_pull", "ngspice", 20270123),
    "ahb": Wizard("ahb", "ngspice", 20270124),
    "pshb": Wizard("pshb", "ngspice", 20270125),
    "weinberg": Wizard("weinberg", "ngspice", 20270126),
    "src": Wizard("src", "ngspice", 20270127),
    "lcc": Wizard("lcc", "ngspice", 20270128),
    "cllc": Wizard("cllc", "ngspice", 20270129),
    "clllc": Wizard("clllc", "ngspice", 20270130),
    "vienna": Wizard("vienna", "analytical", 20270131),
    # version 4: published designs whose transformer switches from 500 kHz to 1.6 MHz.
    "llc_mhz": Wizard("llc", "ngspice", 20270132),
    "flyback_mhz": Wizard("flyback", "ngspice", 20270133),
    "full_bridge_mhz": Wizard("full_bridge", "ngspice", 20270134),
}

# The converters with a barrier between input and output: their transformer has an insulation requirement.
ISOLATED = set(WIZARDS) - {"buck", "boost", "inverting_buck_boost", "fsbb", "sepic", "zeta", "cuk", "pfc", "vienna", "cmc"}
