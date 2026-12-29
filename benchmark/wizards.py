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
    # analytical: the ngspice extraction keeps 128 samples per line cycle and loses the switching ripple.
    "pfc": Wizard("pfc", "analytical", 20270106),
    # a component, not a converter: Kirchhoff has the analytical engine only.
    "cmc": Wizard("cmc", "analytical", 20270107),
}
