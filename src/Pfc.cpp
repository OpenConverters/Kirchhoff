#include "Pfc.hpp"
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include "CurrentSenseFilter.hpp"
#include "IdealGateDrive.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>
#include <stdexcept>
#include <string>
#include <cctype>

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kSenseResistance   = 0.1;     // input-current sense [Ω]
constexpr double kRippleFraction    = 0.30;    // hysteretic current ripple as a fraction of peak iL
constexpr double kPi                = 3.14159265358979323846;
constexpr double kInductanceTolerance = 0.2;  // tolerance every PFC inductor is ordered with
// Zero-current detector threshold of the CrM latch, as a fraction of the local line-current reference (the
// boost diode holds the current at zero once it gets there, so the switch turns on within a few ns of it).
// 1 %. It was 0.1 % while CIAS's TDAS latch held an analog V(q): the switch's own turn-off released the reset
// before q settled, q froze between 0 and 1, and with the hard turn-on at 1 % ngspice drained ~0.7 J from Cout
// in 46 ns after a line zero crossing (~65 W numerical loss every other half line cycle of the 284 µH web
// design). CIAS 66526f0 made the latch hold regenerative (ABT #2148); at 1 % the CrM deck loses 2.7 W again.
constexpr double kZeroCurrentFraction = 1e-2;
// Width of the DCM set clock's pulse, as a fraction of the switching period: short against any on-time, so
// the reset-dominant latch cannot re-arm inside one pulse.
constexpr double kClockPulseDuty    = 0.01;

// Junction capacitance of the input-bridge rectifier diodes D1..D4 of the bridge-fed PFC decks (bridged
// boost, interleaved, SEPIC/Cuk), a DESIGN REQUIREMENT of the not-yet-selected bridge diodes (SAS
// designRequirements.junctionCapacitance at junctionCapacitanceVr). ASSUMPTION, not a selected part's
// datasheet value: a typical catalogue figure for 600-650 V, 16-40 A line rectifiers, e.g. Vishay BYV42-600:
// 100 pF at VR = 10 V; Vishay BYV34-600: 70 pF. Physically every rectifier has it; numerically it limits
// dV/dt at the bridge nodes when all four diodes turn off near a line zero crossing. Without it (the ideal
// diode has no capacitance) the transient collapses there with "timestep too small" in the WASM engine.
// The diodes stay requirement seeds (ideal fidelity): the CIAS emitter puts the capacitance on the ideal
// diode card as CJO = Cj * (1 + VR/VJ)^M, so the deck has 100 pF at 10 V. A bound part's own datasheet
// junction capacitance supersedes it.
constexpr double kBridgeDiodeJunctionCapacitance   = 100e-12;   // [F]
constexpr double kBridgeDiodeJunctionCapacitanceVr = 10.0;      // [V] reverse bias the figure is quoted at

// Design requirements of a bridge rectifier diode D1..D4: the rectifier requirements plus the junction
// capacitance above.
json bridge_diode_requirements(double ratedVr, double ratedIf, double drop) {
    json r = req::diode(ratedVr, ratedIf, drop);
    r["junctionCapacitance"]   = kBridgeDiodeJunctionCapacitance;
    r["junctionCapacitanceVr"] = kBridgeDiodeJunctionCapacitanceVr;
    return r;
}

std::string to_lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

// Normalize the conduction-mode knob to the canonical {ccm, dcm, crm, transition}. crm and transition
// are the SAME boundary-conduction sizing (MKF process_design_requirements :283 folds them together);
// they are kept distinct only as design intent. Throws on an unrecognised mode (no silent CCM fallback).
std::string normalize_pfc_mode(const std::string& raw) {
    const std::string m = to_lower(raw);
    if (m == "ccm" || m == "continuous" || m == "continuousconductionmode") return "ccm";
    if (m == "dcm" || m == "discontinuous" || m == "discontinuousconductionmode") return "dcm";
    if (m == "crm" || m == "critical" || m == "criticalconductionmode") return "crm";
    if (m == "transition" || m == "transitionmode" || m == "boundary" || m == "bcm" || m == "tm")
        return "transition";
    throw std::invalid_argument("design_pfc: unknown mode '" + raw +
                                "' (expected ccm | dcm | crm | transition)");
}

// Normalize the topology-variant knob to the canonical name. Throws on an unrecognised variant.
std::string normalize_pfc_variant(const std::string& raw) {
    const std::string v = to_lower(raw);
    if (v == "boost" || v.empty()) return "boost";
    // Bridgeless (dual-boost) and semi-bridgeless boost PFC remove (or halve) the input rectifier bridge
    // to cut conduction loss, but the BOOST INDUCTOR still sees the identical rectified-sine (unipolar,
    // |sin|-enveloped) current of a classic boost PFC: only the return-path devices differ. From the
    // magnetic's standpoint they ARE boost — same inductance sizing, same waveforms, same unipolar
    // switching deck — which is how MKF modelled them before the converter models moved here (MKF
    // 944152fc, PowerFactorCorrection::validate_topology_variant). Unlike totem-pole (also bridgeless, but
    // with the inductor on the AC side carrying BIPOLAR current) they need no separate deck. The variant
    // keeps its own name; is_unipolar_boost_family() routes it to the boost sizing and deck.
    if (v == "bridgeless" || v == "bridgelessboost" || v == "dualboost") return "bridgeless";
    if (v == "semibridgeless" || v == "semi-bridgeless" || v == "semi_bridgeless") return "semiBridgeless";
    if (v == "totempole" || v == "totem-pole" || v == "totem_pole") return "totemPole";
    if (v == "interleaved" || v == "interleavedboost" || v == "interleaved-boost" ||
        v == "interleaved_boost") return "interleaved";
    if (v == "sepic") return "sepic";
    if (v == "cuk" || v == "ćuk" || v == "cúk") return "cuk";
    throw std::invalid_argument("design_pfc: unknown topologyVariant '" + raw +
                                "' (expected boost | bridgeless | semiBridgeless | totemPole | interleaved | "
                                "sepic | cuk)");
}
} // namespace

// Boost and the two boost-equivalent bridgeless variants: one unipolar boost inductor on the rectified
// side, sized and simulated identically (see normalize_pfc_variant).
// The inner current law the boost-family deck runs (ABT #2146): the conduction mode's own controller, and
// for a CCM-mode design the hysteretic band unless the inductance is too small for continuous conduction at
// the line peak (half the ripple above the line-peak current: the band's lower edge would sit below zero,
// where the diode never lets the current go, and the loop would stall).
PfcCurrentLaw pfc_inner_current_law(const PfcDesign& d) {
    if (d.mode == "crm" || d.mode == "transition") return PfcCurrentLaw::CRITICAL;
    if (d.mode == "dcm") return PfcCurrentLaw::DISCONTINUOUS;
    if (d.mode != "ccm") throw std::invalid_argument("pfc_inner_current_law: unknown mode '" + d.mode + "'");
    const double iPeakSense = d.inputVoltageRms * std::sqrt(2.0) * d.referenceGain;   // line-peak iL·Rsense
    return (d.currentHysteresis > iPeakSense) ? PfcCurrentLaw::AVERAGE_CURRENT : PfcCurrentLaw::HYSTERETIC;
}

bool is_unipolar_boost_family(const std::string& topologyVariant) {
    return topologyVariant == "boost" || topologyVariant == "bridgeless" || topologyVariant == "semiBridgeless";
}

PfcDesign design_pfc(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "PFC");
    PfcDesign d{};
    d.config = cfg::object_of(tasInputs);
    // The stage is DESIGNED at the spec's nominal line voltage (inductor, compensator, current band) and RUNS at the
    // operating point's line voltage (operatingPoints[0].inputVoltage, same RMS convention): one design evaluated
    // at every line voltage of the range (ABT #2160). Without an operating point, it runs at the nominal.
    d.designInputVoltageRms = nominal(dr.at("inputVoltage"));
    d.inputVoltageRms = d.designInputVoltageRms;
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty()) {
        const json& op = tasInputs.at("operatingPoints").at(0);
        if (!op.contains("inputVoltage") || !op.at("inputVoltage").is_number())
            throw std::invalid_argument("pfc design: operatingPoints[0].inputVoltage (the RMS line voltage) is missing");
        d.inputVoltageRms = op.at("inputVoltage").get<double>();
        if (!(d.inputVoltageRms > 0.0))
            throw std::invalid_argument("pfc design: operatingPoints[0].inputVoltage must be > 0 V RMS, got " +
                                        std::to_string(d.inputVoltageRms));
    }
    d.lineFrequency      = nominal(dr.at("lineFrequency"));
    d.outputVoltage      = nominal(dr.at("outputs").at(0).at("voltage"));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency         = req::conversion_efficiency(dr);
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty())
        d.outputPower = tasInputs.at("operatingPoints").at(0).at("outputs").at(0).at("power").get<double>();
    else
        d.outputPower = nominal(dr.at("outputs").at(0).at("power"));

    // ── Conduction mode + topology variant (ABT #92) ─────────────────────────────────────────────────
    d.mode            = normalize_pfc_mode(cfg::get_str(d.config, "mode", "ccm"));
    d.topologyVariant = normalize_pfc_variant(cfg::get_str(d.config, "topologyVariant", "boost"));
    d.bipolar         = (d.topologyVariant == "totemPole");
    // MAS powerFactorCorrection.wideBandgapSwitch: a CCM totem-pole needs wide-bandgap switches (Si body-diode
    // reverse recovery on the slow leg is prohibitive), so the combination is refused.
    if (cfg::has(d.config, "wideBandgapSwitch") && !cfg::get_bool(d.config, "wideBandgapSwitch", false) &&
        d.topologyVariant == "totemPole" && d.mode == "ccm")
        throw std::invalid_argument("design_pfc: a CCM totem-pole PFC requires wideBandgapSwitch=true");
    // Supported-variant gate (mirrors MKF PowerFactorCorrection::validate_topology_variant :46). An
    // unsupported variant THROWS here — never a silent boost fallback.
    if (d.topologyVariant == "interleaved") {
        d.numberOfPhases = static_cast<int>(std::llround(cfg::get(d.config, "numberOfPhases", 2.0)));
        if (d.numberOfPhases < 2 || d.numberOfPhases > 3)   // MKF :71-83 (2 or 3 phases only)
            throw std::invalid_argument("design_pfc: interleaved topologyVariant requires numberOfPhases "
                                        "in {2,3}, got " + std::to_string(d.numberOfPhases));
    } else {
        if (cfg::has(d.config, "numberOfPhases") && std::llround(cfg::get(d.config, "numberOfPhases", 1.0)) != 1)
            throw std::invalid_argument("design_pfc: numberOfPhases " +
                                        std::to_string(cfg::get(d.config, "numberOfPhases", 1.0)) +
                                        " needs topologyVariant interleavedBoost; the '" + d.topologyVariant +
                                        "' variant is single-phase");
        d.numberOfPhases = 1;
        // totemPole (bipolar true-sine, bridgeless) and sepic/cuk (buck-boost class) each have their own
        // deck builder below; boost is the default. The buck-boost front ends are sized in continuous
        // conduction only — the DCM/CrM formulas below are boost-specific derivations, so reject a non-CCM
        // request rather than apply a wrong-topology formula (no silent mis-sizing).
        if ((d.topologyVariant == "sepic" || d.topologyVariant == "cuk") && d.mode != "ccm")
            throw std::invalid_argument("design_pfc: '" + d.topologyVariant + "' PFC is sized in CCM only; "
                                        "mode '" + d.mode + "' is not supported for the buck-boost class");
    }
    const bool buckBoost = (d.topologyVariant == "sepic" || d.topologyVariant == "cuk");

    const double pin   = d.outputPower / std::max(d.efficiency, 1e-6);
    // Sizing quantities at the DESIGN line voltage; the reference gain below follows the operating line.
    const double vpeak = d.designInputVoltageRms * std::sqrt(2.0);
    const double rEmul = d.designInputVoltageRms * d.designInputVoltageRms / pin;  // emulated input resistance (total)
    const double iPeak = vpeak / rEmul;                                // total peak inductor/line current
    const double rEmulOperating = d.inputVoltageRms * d.inputVoltageRms / pin;

    d.senseResistance = cfg::get(d.config, "senseResistance", kSenseResistance);
    // i_ref voltage = kref·V(busP) must equal the PER-PHASE target sense voltage iL_phase·Rsense. Each of the
    // N interleaved phases carries 1/N of the line current, so its emulated resistance is N·rEmul → the
    // per-phase reference gain is Rsense/(N·rEmul). N = 1 for boost/totem-pole (unchanged).
    d.referenceGain = d.senseResistance / (rEmulOperating * d.numberOfPhases);

    // ── Conduction mode drives the boost-inductor sizing (MKF PowerFactorCorrection::calculate_inductance_
    // ccm/dcm/crcm, :171/205/218). CCM and CrM evaluate at the peak of the nominal line voltage. For
    // an INTERLEAVED PFC each of the N phases carries 1/N of the line current, so the per-phase inductor is
    // sized to the per-phase power/current (MKF per_phase_power :163); N = 1 for boost/totem-pole.
    // Duty at the line peak: boost-class D = 1 − Vpk/Vout; buck-boost-class (SEPIC/Ćuk) D = Vout/(Vout+Vpk).
    // A boost-class PFC can only pump the rail UP: at the line peak the duty is 1 − Vpk/Vout, which goes
    // to zero and then negative as Vout approaches and falls below the peak — and every inductance formula
    // below then produces a zero or negative L, so the failure surfaced downstream as the useless
    // "analytical_pfc: boostInductance must be > 0". Say which requirement is impossible instead.
    if (!buckBoost && d.outputVoltage <= vpeak)
        throw std::invalid_argument(
            "pfc design: a boost-class PFC needs an output above the line PEAK — asked for "
            + std::to_string(d.outputVoltage) + " V out against a peak line voltage of "
            + std::to_string(vpeak) + " V");
    if (!buckBoost && d.outputVoltage <= d.inputVoltageRms * std::sqrt(2.0))
        throw std::invalid_argument(
            "pfc design: a boost-class PFC needs an output above the line PEAK — at the operating line voltage of "
            + std::to_string(d.inputVoltageRms) + " V RMS the peak is " + std::to_string(d.inputVoltageRms * std::sqrt(2.0))
            + " V, not below the " + std::to_string(d.outputVoltage) + " V output");
    const double dutyPeak   = buckBoost ? d.outputVoltage / (d.outputVoltage + vpeak)
                                        : 1.0 - vpeak / d.outputVoltage;
    const double pinPhase   = pin   / d.numberOfPhases;        // per-phase input power
    const double iPeakPhase = iPeak / d.numberOfPhases;        // per-phase peak inductor current
    const double ripple     = cfg::get(d.config, "currentRippleFraction", kRippleFraction);
    // "I know the design": a pinned inductance (designRequirements.magnetizingInductance, the key every
    // other topology reads through provided_inductance) IS the boost inductor; only an unpinned design is
    // sized from the conduction mode. It was ignored, so the web PFC wizard's inductance changed nothing.
    const std::optional<double> pinnedInductance = req::provided_inductance(dr);
    if (pinnedInductance) {
        if (!(*pinnedInductance > 0))
            throw std::invalid_argument("pfc design: the pinned inductance must be > 0 H, got "
                                        + std::to_string(*pinnedInductance));
        d.boostInductance = *pinnedInductance;
    } else if (d.mode == "ccm") {
        // ΔiL = ripple·iLpeak; L = Vpk·D / (ΔiL·fsw) ≡ the original Vpk·(Vout−Vpk)/(ΔiL·fsw·Vout).
        d.boostInductance = vpeak * dutyPeak / (ripple * iPeakPhase * d.switchingFrequency);
    } else if (d.mode == "dcm") {
        // One inductor over the whole line range: the limit at which the current still returns to zero in every
        // switching cycle is lowest at an end of the range, so L is the lower of the two, less the tolerance the
        // inductor is ordered with (a part at its top still sits in the mode).
        const json& line = dr.at("inputVoltage");
        double limit = std::numeric_limits<double>::max();
        for (double vrms : {PEAS::resolve_dimensional_values(line, PEAS::DimensionalValues::MINIMUM),
                            PEAS::resolve_dimensional_values(line, PEAS::DimensionalValues::MAXIMUM), d.inputVoltageRms})
            limit = std::min(limit, Kirchhoff::analytical::pfc_discontinuous_inductance_limit(
                vrms, d.outputVoltage, d.outputPower / d.numberOfPhases, d.lineFrequency, d.switchingFrequency,
                d.efficiency, req::analytical_rectifier_drop(d.config), d.bipolar));
        d.boostInductance = limit / (1.0 + kInductanceTolerance);
    } else {   // "crm" || "transition" — boundary conduction (MKF calculate_inductance_crcm :229)
        // L = Vpk·D / (2·iLpeak·fsw): the boundary where ΔiL = 2·iLpeak (the valley just touches zero).
        d.boostInductance = vpeak * dutyPeak / (2.0 * iPeakPhase * d.switchingFrequency);
    }
    // Comparator hysteresis = half the ACTUAL peak ripple the sized (L, D) produce at the line peak, so the
    // hysteretic current band stays self-consistent with the mode's inductor. For CCM this collapses to
    // exactly ripple·iLpeak (byte-identical to the original boost/CCM band).
    const double dILactual = vpeak * dutyPeak / (d.boostInductance * d.switchingFrequency);
    d.currentHysteresis = 0.5 * dILactual * d.senseResistance;   // half-band on the i·Rsense signal
    // Bus capacitor: at unity power factor the line delivers P(1 - cos 2wt), so the bus moves P/(w*C*V) peak to peak
    // at twice the line frequency.
    d.outputCapacitance = cfg::pinned_part(d.config, "outputCapacitance", "design_pfc").value_or(cfg::bus_capacitance(
        d.config, d.outputPower / (2.0 * kPi * d.lineFrequency * cfg::bus_ripple_fraction(d.config, "design_pfc") *
                                   d.outputVoltage * d.outputVoltage),
        d.outputPower, d.outputVoltage, "design_pfc"));
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;

    // ── SEPIC / Ćuk second inductor L2 + energy-transfer cap Cs. L2 is taken equal to the input inductor L1
    // (a standard SEPIC/Ćuk choice; the two carry comparable ripple). Cs is placed so the L2–Cs resonance
    // sits a decade below fsw — large enough to hold ~constant over a switching cycle, low enough that its
    // resonance does not beat the current loop. Populated only for the buck-boost class (0 otherwise).
    if (buckBoost) {
        d.coupledInductance = d.boostInductance;                       // L2 = L1
        const double fRes = d.switchingFrequency / 10.0;               // resonance a decade below fsw
        d.couplingCapacitance = 1.0 / (std::pow(2.0 * kPi * fRes, 2.0) * d.coupledInductance);
    } else {
        d.coupledInductance = 0.0;
        d.couplingCapacitance = 0.0;
    }

    // ── Outer voltage loop: a DESIGNED PI compensator (derived from the plant, not hand-tuned). ──
    // The inner hysteretic current loop makes the stage emulate a conductance Ge = (1−gv)/Rsense, so the
    // small-signal plant from the control gv to the bus voltage is a SINGLE pole — the bus cap loaded by
    // Rload:   P(s) = −K0/(s+ωp),  K0 = Vrms²/(Rsense·C·Vbus),  ωp = 2/(Rload·C)  (the load pole).
    // A PI controller gv = g0 + kp·e + ki·∫e dt  (e = kv·(Vout−Vtarget)) places its zero ωz = ki/kp at the
    // load pole ωp, cancelling it and leaving a clean single-integrator loop → ~90° phase margin, robust
    // across line and load. Crossover ωc is set a DECADE BELOW the line frequency so the voltage loop does
    // not fight the inherent 2·fline bus ripple (which would distort the |Vac| current reference and spoil
    // the power factor). Unity loop gain at ωc fixes kp; ki = kp·ωp closes the pole/zero cancellation:
    //     kp = ωc·Rsense·C·Vbus / (kv·Vrms²) = ωc/(kv·K0),   ki = kp·ωp.
    d.outputDividerGain = 0.01;                                   // kv: V(voutScaled)=kv·Vout (~4 V at 400 V)
    const double kv = d.outputDividerGain;
    // N interleaved phases each present conductance (1−gv)/Rsense, so the total control-to-power gain scales
    // by N (the plant pole/zero placement is otherwise identical). N = 1 for boost/totem-pole (unchanged).
    const double K0 = d.numberOfPhases * d.designInputVoltageRms * d.designInputVoltageRms
                      / (d.senseResistance * d.outputCapacitance * d.outputVoltage);
    const double wp = 2.0 / (d.loadResistance * d.outputCapacitance);   // load pole
    const double wc = 2.0 * kPi * d.lineFrequency / 10.0;               // crossover (ripple-safe)
    d.proportionalGain = wc / (kv * K0);
    d.integralGain     = d.proportionalGain * wp;
    return d;
}

// The deck's largest time step: 0.2 us, or a tenth of the switch's on-time at the line peak when that is shorter.
// The on-time is shortest there, and a low-power high-frequency design left only 4 steps for it (0.85 us at
// 195 kHz): the integration then lost charge every cycle, the bus drooped and the inductor current came out wrong.
static double line_cycle_maximum_time_step(const PfcDesign& d) {
    constexpr double kLongestStep = 2e-7;
    constexpr double kStepsPerOnTime = 10.0;
    const double linePeak = d.inputVoltageRms * std::sqrt(2.0);
    const bool buckBoost = d.topologyVariant == "sepic" || d.topologyVariant == "cuk";
    const double duty = buckBoost ? d.outputVoltage / (d.outputVoltage + linePeak) : 1.0 - linePeak / d.outputVoltage;
    if (!(duty > 0.0))
        throw std::invalid_argument("pfc deck: the duty at the line peak must be > 0, got " + std::to_string(duty));
    return std::min(kLongestStep, duty / d.switchingFrequency / kStepsPerOnTime);
}

// Variant deck builders (ABT #92) — defined after build_pfc_tas.
static json build_pfc_totempole_tas(const PfcDesign& d);
static json build_pfc_interleaved_tas(const PfcDesign& d);
static json build_pfc_buckboost_tas(const PfcDesign& d);   // sepic + cuk

json build_pfc_tas(const PfcDesign& d) {
    // Deck router (ABT #92). The topology VARIANT changes the switching cell, so it selects the builder. The
    // mode (ccm/dcm/crm/transition) sizes the boost inductor and, in this boost-family deck, selects the inner
    // current law (pfc_inner_current_law, ABT #2146).
    if (d.topologyVariant == "totemPole") return build_pfc_totempole_tas(d);
    if (d.topologyVariant == "interleaved") return build_pfc_interleaved_tas(d);
    if (d.topologyVariant == "sepic" || d.topologyVariant == "cuk") return build_pfc_buckboost_tas(d);
    if (!is_unipolar_boost_family(d.topologyVariant))
        throw std::invalid_argument("build_pfc_tas: topologyVariant '" + d.topologyVariant +
                                    "' deck is not implemented");
    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const std::string& p, const std::string& type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const std::string& p, const std::string& r, const std::string& type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](const json& reqs) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto diode  = [](const json& reqs) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    auto indBrick = [&](double L, const json& excitation) { json j; j["magnetic"] = json::object();
        j["inputs"] = req::magnetic_inputs(L, kInductanceTolerance, /*single winding*/ {}, {"primary"},
            std::nullopt, 25.0, {excitation}); return j; };
    auto resBrick = [&](double r, double powerW = -1.0) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = r;
        // Power rating = the resistor's ACTUAL dissipation, passed by the caller (series I^2R, divider
        // share, or reference floor). A bare call defaults to a shunt across the full bus (V^2/R). Using
        // V^2/R with the FULL bus for a high-value divider/reference leg over-rates it by orders of
        // magnitude (a 1k divider bottom is a 16 mW part, not 160 W).
        dr["powerRating"] = (powerW >= 0.0 ? powerW : d.outputVoltage * d.outputVoltage / r);
        return j; };
    auto comparator = [&](double hyst) { json j; json& e = j["analog"]["comparator"]["behavioral"];
        e["outputHigh"] = 5.0; e["outputLow"] = 0.0; e["threshold"] = 0.0; e["hysteresis"] = hyst; return j; };
    auto multiplier = [&]() { json j; j["analog"]["multiplier"]["behavioral"]["gain"] = 1.0; return j; };
    auto summer = [&](double gA, double gB) { json j; json& e = j["analog"]["summer"]["behavioral"];
        e["gainA"] = gA; e["gainB"] = gB; return j; };
    auto integrator = [&](double gain, double initial, double ref, double lo, double hi) {
        json j; json& e = j["analog"]["integrator"]["behavioral"];
        e["gain"] = gain; e["initial"] = initial; e["reference"] = ref;
        e["outputLow"] = lo; e["outputHigh"] = hi; return j; };

    // ───────────── POWER stage: diode bridge + boost + inductor-current sense ─────────────
    // Rsense is in SERIES with the inductor (busP -> Rsense -> nL -> L), so V(busP)-V(nL) = iL·Rsense is
    // the true input/inductor current (a return-side resistor would sense the load return, not iL). The
    // boost return is clean ground.
    // Boost-inductor excitation: the current is a rectified-sine ENVELOPE (peak iPeak at the line peak)
    // with HF switching ripple riding on it. Saturation is set by the line-peak instantaneous peak; heating
    // by the line-rms input current (plus the HF ripple); flux swing (core loss) by the HF voltage at the
    // boost rate. (No DC bias — the envelope returns to ~0 each line zero-crossing; offset = line average.)
    // Boost-inductor excitation from the SINGLE FHA source (the SPICE-validated analytical PFC line-cycle
    // solver): the rectified-sine current envelope + HF ripple, as processed peak/rms/offset. PFC has ONE
    // AC operating point (fixed line rms), so the same op feeds both the embedded excitation and the ratings.
    namespace AN = Kirchhoff::analytical;
    const MAS::OperatingPoint aopPfc = AN::analytical_pfc(d.inputVoltageRms, d.outputVoltage, d.outputPower,
                                                          d.lineFrequency, d.switchingFrequency,
                                                          d.boostInductance, AN::pfc_conduction_mode(d.mode), d.efficiency,
                                                          req::analytical_rectifier_drop(d.config));
    const double IpkL  = AN::winding_current(aopPfc, 0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkL, "build_pfc_tas");
    const double IrmsL = AN::winding_current(aopPfc, 0, "rms");
    const double IavgL = AN::winding_current(aopPfc, 0, "offset");
    const json indExc = AN::excitations_processed(aopPfc, "L").at(0);

    // ── semiconductor requirements (worst-case corner) ──
    // The boost MOSFET SW and the boost diode D5 both block the DC bus Vout. The four bridge
    // diodes D1..D4 rectify the AC line; the off diode blocks ~Vout (the bus rail sits across the
    // off-side bridge legs). All carry the boost-inductor / line current envelope already computed.
    const double ratedVdsP = d.outputVoltage / cfg::v_derate_mosfet(d.config);   // SW blocks Vout
    const double ratedVrBoost = d.outputVoltage / cfg::v_derate_diode(d.config);// D5 blocks Vout
    const double ratedVrBridge = d.outputVoltage / cfg::v_derate_diode(d.config);// bridge diode blocks Vbus
    const double maxRdsOnP = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IrmsL * IrmsL);
    // Bridge diodes carry the full rectified line current (avg of |i_line|); the boost diode carries
    // the output-side average current. Size both to the line current envelope (peak->continuous rating).
    const double IfBridge = IavgL / cfg::i_derate_diode(d.config);   // line-current average
    const double IfBoost  = IavgL / cfg::i_derate_diode(d.config);   // boost-diode average current (= mean inductor current)
    const json reqSW = req::mosfet("mainSwitch", ratedVdsP, IpkL, maxRdsOnP);
    const json reqD5 = req::diode(ratedVrBoost, IfBoost, req::rectifier_drop(d.config, IavgL));
    const json reqBridge = bridge_diode_requirements(ratedVrBridge, IfBridge, SAS::ideal_diode_drop(IavgL));

    json pcell; pcell["name"] = "pfc-power";
    pcell["ports"] = json::array({port("acLine"), port("acNeutral"), port("gnd"), port("vout"),
                                  port("busP"), port("nL"), port("g")});
    pcell["components"] = json::array({
        comp("D1", diode(reqBridge)), comp("D2", diode(reqBridge)), comp("D3", diode(reqBridge)), comp("D4", diode(reqBridge)),
        comp("Rsense", resBrick(d.senseResistance, d.outputPower / (d.inputVoltageRms * d.efficiency) * d.outputPower / (d.inputVoltageRms * d.efficiency) * d.senseResistance * 2.0)),   // inductor-current sense (in series with L)
        comp("L", indBrick(d.boostInductance, indExc)), comp("SW", mosfet(reqSW)), comp("D5", diode(reqD5)),
        comp("Cout", capBrick(d.outputCapacitance, d.outputVoltage * 2)),
        comp("Rref", resBrick(10e3, 0.25))});                 // floating-mains common-mode reference
    pcell["connections"] = json::array({
        // Full bridge: A=acLine, B=acNeutral, top rail busP, bottom rail = ground.
        conn("acLine",  {pin("D1","anode"), pin("D3","cathode"), prt("acLine")}),
        conn("acNeutral", {pin("D2","anode"), pin("D4","cathode"), pin("Rref","1"), prt("acNeutral")}),
        conn("busP",    {pin("D1","cathode"), pin("D2","cathode"), pin("Rsense","1"), prt("busP")}),
        conn("nL",      {pin("Rsense","2"), pin("L","primary_start"), prt("nL")}),
        conn("gnd_net", {pin("D3","anode"), pin("D4","anode"), pin("SW","source"),
                         pin("Cout","2"), pin("Rref","2"), prt("gnd")}),
        // Boost: nL -> L -> swNode -> D5 -> vout ; SW shunts swNode to ground.
        conn("swNode",  {pin("L","primary_end"), pin("SW","drain"), pin("D5","anode")}),
        conn("vout_net",{pin("D5","cathode"), pin("Cout","1"), prt("vout")}),
        conn("g_net",   {pin("SW","gate"), prt("g")})});

    // ──────────────── CONTROL stage (swappable): current loop + outer VOLTAGE loop ────────────────
    // INNER current loop: the comparator gates the switch on V(nL)−V(vth), where vth = V(busP)·gv. That
    // holds iL ≈ V(busP)·(1−gv)/Rsense ∝ |Vac| → unity PF (the differential sense cancels the busP common
    // mode). OUTER voltage loop: a DESIGNED PI compensator drives gv from the bus error (see design_pfc):
    //     gv = Iv + kp·voutScaled,   Iv = clamp(ivInit + ki·∫(voutScaled − vref)dt)
    // The integrator Iv is the integral path (ki, zero placed at the load pole); the summer Sgv adds the
    // proportional path kp·voutScaled. The constant kp·vref is folded into the integrator's initial so gv
    // starts at g0, and the integrator clamp is the anti-windup rail (gv held to ~0.1×–4× the design
    // conductance). A multiplier forms vth = busP·gv. Bus low → gv falls → more current; high → less.
    const double kref = d.referenceGain;
    const double g0   = 1.0 - kref;                                  // nominal current-loop gain
    const double kv   = d.outputDividerGain;
    const double kp   = d.proportionalGain;
    const double vref = kv * d.outputVoltage;                        // scaled bus setpoint
    const double ivInit = g0 - kp * vref;                            // so gv(0)=g0 at the precharge point
    const double gvLo = 1.0 - 4.0 * kref, gvHi = 1.0 - 0.1 * kref;   // gv draw-range rails (0.1×–4× design)
    const double ivLo = gvLo - kp * vref, ivHi = gvHi - kp * vref;   // integrator clamp = gv rail − offset
    const double rv2 = 1e3, rv1 = rv2 * (1.0 - kv) / kv;
    json ccell; ccell["name"] = "pfc-voltage-current-control";
    ccell["ports"] = json::array({port("busP"), port("nL"), port("vout"), port("gnd"), port("g")});
    ccell["components"] = json::array({
        comp("Rv1", resBrick(rv1, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv1)), comp("Rv2", resBrick(rv2, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv2)),
        comp("Iv", integrator(d.integralGain, ivInit, vref, ivLo, ivHi)),
        comp("Sgv", summer(1.0, kp)),     // gv = Iv + kp·voutScaled (PI: integral + proportional paths)
        comp("Mv", multiplier())});
    ccell["connections"] = json::array({
        conn("vout",      {pin("Rv1","1"), prt("vout")}),
        conn("voutScaled",{pin("Rv1","2"), pin("Rv2","1"), pin("Iv","in"), pin("Sgv","inB")}),
        conn("gnd",       {pin("Rv2","2"), prt("gnd")}),
        conn("ivout",     {pin("Iv","out"), pin("Sgv","inA")}),
        conn("gv",        {pin("Sgv","out"), pin("Mv","inB")})});
    // INNER current loop by conduction mode (ABT #2146). Every law below tracks the same per-cycle line
    // current reference i_ref = V(busP)·(1−gv)/Rsense, so the outer voltage loop above is common.
    json& ccomps = ccell["components"];
    json& cconns = ccell["connections"];
    auto latch = [&](double setThreshold) { json j; json& e = j["timeBase"]["latch"]["behavioral"];
        e["setThreshold"] = setThreshold; e["resetThreshold"] = 0.0; e["outputHigh"] = 5.0; e["outputLow"] = 0.0;
        e["dominance"] = "reset";
        j["inputs"]["designRequirements"]["deviceType"] = "latch";   // PEAS seed (TDAS designRequirements)
        return j; };
    const double vpeakLine = d.inputVoltageRms * std::sqrt(2.0);
    switch (pfc_inner_current_law(d)) {
    case PfcCurrentLaw::HYSTERETIC:
        // A hysteretic comparator on V(nL)−V(vth) = Rsense·(i_ref − iL), band ±currentHysteresis: holds iL
        // within the design ripple of the reference (continuous conduction).
        ccomps.push_back(comp("Cmp", comparator(d.currentHysteresis)));
        cconns.push_back(conn("busP", {pin("Mv","inA"), prt("busP")}));
        cconns.push_back(conn("vth",  {pin("Mv","out"), pin("Cmp","inMinus")}));
        cconns.push_back(conn("nL",   {pin("Cmp","inPlus"), prt("nL")}));
        cconns.push_back(conn("g",    {pin("Cmp","out"), prt("g")}));
        break;
    case PfcCurrentLaw::CRITICAL:
    case PfcCurrentLaw::DISCONTINUOUS: {
        // Peak-current latch: the switch turns OFF when iL·Rsense reaches kpk·V(busP)·(1−gv). The inductor
        // current rises from zero at V(busP)/L, so that peak is reached after the CONSTANT on-time
        // kpk·L·(1−gv)/Rsense over the whole line cycle (the voltage loop sets it through gv).
        //   CRITICAL: kpk = 2 (peak = twice the line current, t_on = 2·L·I_linePeak/Vpk at gv = g0); the switch
        //   turns ON again when the inductor current is back at zero (zero-current detection), so the
        //   switching frequency varies over the line cycle.
        //   DISCONTINUOUS: kpk from the power-balance on-time at gv = g0 (pfc_discontinuous_on_time), the
        //   switch turned ON by a fixed-frequency clock.
        // Reset (turn-off) on V(ipk) − V(nL) = iL·Rsense − kpk·V(busP)·(1−gv) > 0, with V(ipk) = kpk·vth +
        // (1−kpk)·V(busP); reset dominates, so at a line zero crossing (reference ≈ 0) the switch stays off.
        const bool critical = pfc_inner_current_law(d) == PfcCurrentLaw::CRITICAL;
        double kpk = 2.0;
        if (!critical) {
            const double tOn = AN::pfc_discontinuous_on_time(d.inputVoltageRms, d.outputVoltage, d.outputPower,
                                                             d.lineFrequency, d.switchingFrequency,
                                                             d.boostInductance, d.efficiency,
                                                             req::analytical_rectifier_drop(d.config), false);
            kpk = d.senseResistance * tOn / (d.boostInductance * kref);
        }
        ccomps.push_back(comp("Spk", summer(kpk, 1.0 - kpk)));
        if (critical) {
            // Zero-current detection: set while iL < kZeroCurrentFraction·i_ref, i.e. V(nL) − V(izc) =
            // kz·V(busP)·(1−gv) − iL·Rsense > 0 with V(izc) = kz·vth + (1−kz)·V(busP). The threshold follows the
            // reference (a fixed fraction of the LOCAL line current, not of its peak), so near a line zero
            // crossing, where the commanded peak is tiny, the detector still waits for the current to come back
            // down to (nearly) zero instead of re-arming at once from a current above the peak — that re-arm
            // chatters the switch at the latch's own nanosecond delay. The diode holds iL at 0 once it gets there.
            ccomps.push_back(comp("Szc", summer(kZeroCurrentFraction, 1.0 - kZeroCurrentFraction)));
            ccomps.push_back(comp("Lat", latch(0.0)));
            cconns.push_back(conn("busP", {pin("Mv","inA"), pin("Spk","inB"), pin("Szc","inB"), prt("busP")}));
            cconns.push_back(conn("vth",  {pin("Mv","out"), pin("Spk","inA"), pin("Szc","inA")}));
            cconns.push_back(conn("ipk",  {pin("Spk","out"), pin("Lat","resetPlus")}));
            cconns.push_back(conn("izc",  {pin("Szc","out"), pin("Lat","setMinus")}));
            cconns.push_back(conn("nL",   {pin("Lat","resetMinus"), pin("Lat","setPlus"), prt("nL")}));
        } else {
            json clk; json& e = clk["timeBase"]["timer"]["behavioral"];
            e["mode"] = "astable"; e["period"] = 1.0 / d.switchingFrequency; e["dutyCycle"] = kClockPulseDuty;
            e["outputHigh"] = 5.0; e["outputLow"] = 0.0;
            clk["inputs"]["designRequirements"]["deviceType"] = "timer";
            ccomps.push_back(comp("Clk", clk));
            ccomps.push_back(comp("Lat", latch(2.5)));
            cconns.push_back(conn("busP", {pin("Mv","inA"), pin("Spk","inB"), prt("busP")}));
            cconns.push_back(conn("vth",  {pin("Mv","out"), pin("Spk","inA")}));
            cconns.push_back(conn("ipk",  {pin("Spk","out"), pin("Lat","resetPlus")}));
            cconns.push_back(conn("nL",   {pin("Lat","resetMinus"), prt("nL")}));
            cconns.push_back(conn("clk",  {pin("Clk","outPlus"), pin("Lat","setPlus")}));
            cconns[2]["endpoints"].push_back(pin("Clk","outMinus"));
            cconns[2]["endpoints"].push_back(pin("Lat","setMinus"));
        }
        cconns[2]["endpoints"].push_back(pin("Lat","outMinus"));
        cconns.push_back(conn("g", {pin("Lat","outPlus"), prt("g")}));
        break;
    }
    case PfcCurrentLaw::AVERAGE_CURRENT: {
        // Average-current control at the fixed switching frequency: an integrating current amplifier
        // drives Ve = Ki·∫Rsense·(i_ref − iL)dt and a trailing-edge PWM comparator turns the switch on at
        // each sawtooth reset and off when the sawtooth (0..1 V) crosses Ve, so every switching cycle
        // averages i_ref. Used for a CCM-mode design whose inductance is too small for continuous conduction
        // at the line peak (the hysteretic band cannot reach below zero there): every cycle is then
        // discontinuous, its average a static function of the duty, and the integrator alone closes a
        // first-order loop. Ki puts its crossover a decade and a half below fsw: d(i_avg)/dVe = 2·i_avg/Ve
        // for a discontinuous cycle; with Ve at most the continuous duty (1 − Vpk/Vout) at the line peak,
        // Ki = ωc·D/(2·Rsense·I_pk) keeps the crossover at or below ωc = 2π·fsw/20.
        const double rampAmplitude = 1.0;
        const double dutyPeak = 1.0 - vpeakLine / d.outputVoltage;
        const double iPeakPhase = vpeakLine * kref / d.senseResistance;
        const double wc = 2.0 * kPi * d.switchingFrequency / 20.0;
        const double ki = wc * rampAmplitude * dutyPeak / (2.0 * d.senseResistance * iPeakPhase);
        json osc; json& e = osc["timeBase"]["oscillator"]["behavioral"];
        e["shape"] = "sawtooth"; e["frequency"] = d.switchingFrequency; e["amplitude"] = rampAmplitude;
        e["offset"] = 0.0;
        osc["inputs"]["designRequirements"]["deviceType"] = "oscillator";
        ccomps.push_back(comp("Se", summer(1.0, -1.0)));      // e = V(nL) − vth = Rsense·(i_ref − iL)
        ccomps.push_back(comp("Ic", integrator(ki, 0.0, 0.0, 0.0, rampAmplitude)));
        ccomps.push_back(comp("Osc", osc));
        ccomps.push_back(comp("Cpwm", comparator(0.0)));
        cconns.push_back(conn("busP", {pin("Mv","inA"), prt("busP")}));
        cconns.push_back(conn("vth",  {pin("Mv","out"), pin("Se","inB")}));
        cconns.push_back(conn("nL",   {pin("Se","inA"), prt("nL")}));
        cconns.push_back(conn("ierr", {pin("Se","out"), pin("Ic","in")}));
        cconns.push_back(conn("ve",   {pin("Ic","out"), pin("Cpwm","inPlus")}));
        cconns.push_back(conn("saw",  {pin("Osc","outPlus"), pin("Cpwm","inMinus")}));
        cconns[2]["endpoints"].push_back(pin("Osc","outMinus"));
        cconns.push_back(conn("g",    {pin("Cpwm","out"), prt("g")}));
        break;
    }
    }

    // The control law reads the inductor current through the current-sense filter (ABT #2524, see
    // CurrentSenseFilter.hpp): every law above sees V(busP) − LPF[iL·Rsense] in place of V(nL).
    req::insert_current_sense_filter(ccell, "busP", "nL", req::current_sense_filter_time_constant(d.switchingFrequency));

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "acSinglePhase";
    dreq["inputVoltage"]["nominal"] = d.designInputVoltageRms;
    dreq["lineFrequency"]["nominal"] = d.lineFrequency;
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltageRms; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pfcController"),
        pstage("pfcPower", "switchingCell", pcell, bind("acLine", "acLine"), bindr("vout", "gnd", "dcOutput")),
        req::law_control_stage("pfcControl", ccell, {bind("busP", "pulsatingDc"), bind("nL", "control"),
                                                     bind("vout", "dcOutput"), bind("g", "control")})});
    tas["topology"]["interStageConnections"] = json::array({
        isc("AcLine", "externalPort", "input", {sp("pfcPower", "acLine")}),
        isc("AcNeutral", "externalPort", "input", {sp("pfcPower", "acNeutral")}),
        isc("GND", "externalPort", "input", {sp("pfcPower", "gnd"), sp("pfcControl", "gnd")}),
        isc("Vout", "externalPort", "output", {sp("pfcPower", "vout"), sp("pfcControl", "vout")}),
        isc("busP", "wire", "", {sp("pfcPower", "busP"), sp("pfcControl", "busP")}),
        isc("nL", "wire", "", {sp("pfcPower", "nL"), sp("pfcControl", "nL")}),
        isc("drive", "wire", "", {sp("pfcControl", "g"), sp("pfcPower", "g")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.06); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, line_cycle_maximum_time_step(d));
    tas["simulation"]["analyses"] = json::array({an});
    // The controller drives the switch (closed loop) — no open-loop stimulus. Precharge the bus so steady
    // state is reached in a few line cycles (the bus-cap RC is far longer than the sim window).
    { json ic; ic["node"] = "Vout"; ic["voltage"] = d.outputVoltage;
      tas["simulation"]["initialConditions"] = json::array({ic}); }
    req::finalize_control_seeds(tas, Topology::POWER_FACTOR_CORRECTION);  // CTAS seed: topology+fsw for switching controllers
    wire_controller_seeds(tas, {{"pfcPower", "g", "SW"}});
    return tas;
}

// TOTEM-POLE bridgeless PFC (ABT #92) — the highest-value non-boost variant. There is NO diode bridge: the
// boost inductor L sits directly on the AC line and sees a TRUE bipolar sine (analytical_pfc bipolar=true).
// Two legs share the bus node `vout` (top of Cout) and ground:
//   • FAST (HF) leg  : Q1 (high, vout↔SW) + Q2 (low, SW↔gnd), each with an anti-parallel free-wheel diode
//     DQ1/DQ2 (real MOSFET body diodes — functional rectifiers, NOT numerical aids). L feeds the SW midpoint.
//   • SLOW (line-freq) leg: two ordinary diodes Da (acNeutral→vout) + Db (gnd→acNeutral) return the neutral
//     to whichever rail matches the line polarity (Db≈gnd on the positive half, Da≈vout on the negative).
// Only ONE fast switch is actively PWM'd per half-cycle (the other leg free-wheels through its body diode):
//   • positive half (V(acLine)>V(acNeutral)): Q2 is the boost switch; DQ1 rectifies to the bus.
//   • negative half: Q1 is the boost switch; DQ2 free-wheels from ground.
// The SAME hysteretic current law drives both: with iRefV = vLineClean·(1−gv) [a bipolar reference, the
// analog of the bridged boost's busP·(1−gv)] and iSenseV = iL·Rsense (both ground-referenced via summers
// with perfect common-mode rejection), Q2 turns ON when iRefV−iSenseV>+hyst (energise) and Q1 turns ON when
// iSenseV−iRefV>+hyst — each gated by the line polarity so exactly one is active. The OUTER voltage loop is
// BYTE-IDENTICAL to the boost's (same Iv integrator + Sgv summer producing gv); the totem-pole's sign
// inversion lives entirely in forming (1−gv) against the SIGNED line voltage, not in the compensator.
static json build_pfc_totempole_tas(const PfcDesign& d) {
    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const std::string& p, const std::string& type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const std::string& p, const std::string& r, const std::string& type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](const json& reqs) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto diode  = [](const json& reqs) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    auto indBrick = [&](double L, const json& excitation) { json j; j["magnetic"] = json::object();
        j["inputs"] = req::magnetic_inputs(L, kInductanceTolerance, /*single winding*/ {}, {"primary"},
            std::nullopt, 25.0, {excitation}); return j; };
    auto resBrick = [&](double r, double powerW = -1.0) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor"; dr["resistance"]["nominal"] = r;
        // Power from the resistor's actual dissipation (caller-supplied); bare = shunt across the bus.
        dr["powerRating"] = (powerW >= 0.0 ? powerW : d.outputVoltage * d.outputVoltage / r);
        return j; };
    auto comparator = [&](double hyst, double lo, double hi) { json j; json& e = j["analog"]["comparator"]["behavioral"];
        e["outputHigh"] = hi; e["outputLow"] = lo; e["threshold"] = 0.0; e["hysteresis"] = hyst; return j; };
    auto multiplier = [&](double gain) { json j; j["analog"]["multiplier"]["behavioral"]["gain"] = gain; return j; };
    auto summer = [&](double gA, double gB) { json j; json& e = j["analog"]["summer"]["behavioral"];
        e["gainA"] = gA; e["gainB"] = gB; return j; };
    auto integrator = [&](double gain, double initial, double ref, double lo, double hi) {
        json j; json& e = j["analog"]["integrator"]["behavioral"];
        e["gain"] = gain; e["initial"] = initial; e["reference"] = ref;
        e["outputLow"] = lo; e["outputHigh"] = hi; return j; };

    // Bipolar boost-inductor excitation from the SPICE-validated line-cycle solver (analytical_pfc
    // bipolar=true): a TRUE bipolar sine current envelope (zero mean, ±I_pk) + HF ripple. PFC has ONE AC
    // operating point, so the same op feeds both the embedded excitation and the semiconductor ratings.
    namespace AN = Kirchhoff::analytical;
    const MAS::OperatingPoint aopPfc = AN::analytical_pfc(d.inputVoltageRms, d.outputVoltage, d.outputPower,
                                                          d.lineFrequency, d.switchingFrequency,
                                                          d.boostInductance, AN::pfc_conduction_mode(d.mode), d.efficiency,
                                                          req::analytical_rectifier_drop(d.config), /*bipolar*/ true);
    const double IpkL  = AN::winding_current(aopPfc, 0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkL, "build_pfc_tas");
    const double IrmsL = AN::winding_current(aopPfc, 0, "rms");
    const double IavgL = AN::winding_current(aopPfc, 0, "offset");   // ~0 for a true bipolar sine
    const json indExc = AN::excitations_processed(aopPfc, "L").at(0);

    // ── semiconductor requirements (worst-case corner) ──  Every device blocks the DC bus Vout; the fast
    // switches / free-wheel diodes carry the full inductor current; the slow-leg diodes carry the line-
    // current envelope (peak of |i_line| per half-cycle). RMS heating uses the inductor RMS.
    const double ratedVdsP  = d.outputVoltage / cfg::v_derate_mosfet(d.config);
    const double ratedVrD   = d.outputVoltage / cfg::v_derate_diode(d.config);
    const double maxRdsOnP  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IrmsL * IrmsL);
    const double IfFast     = IrmsL / cfg::i_derate_diode(d.config);                       // fast free-wheel diode: inductor current
    const double IfSlow     = (IavgL > 0.0 ? IavgL : IrmsL) / cfg::i_derate_diode(d.config);  // slow-leg line-return current
    const json reqSW   = req::mosfet("mainSwitch", ratedVdsP, IpkL, maxRdsOnP);
    const json reqDfw  = req::diode(ratedVrD, IfFast, req::rectifier_drop(d.config, IrmsL));  // fast free-wheel
    const json reqDslow = req::diode(ratedVrD, IfSlow, SAS::ideal_diode_drop((IavgL > 0.0 ? IavgL : IrmsL)));  // line-freq return

    // ───────────── POWER stage: bridgeless totem-pole (fast leg + slow-diode return leg) ─────────────
    // Rsense is in series with L on the AC-LINE side: acLine -> Rsense -> nL -> L -> SW. V(acLine)-V(nL) =
    // iL·Rsense (signed) is the true bipolar inductor current; the control summer differences it to ground.
    json pcell; pcell["name"] = "pfc-power-totempole";
    pcell["ports"] = json::array({port("acLine"), port("acNeutral"), port("gnd"), port("vout"),
                                  port("nL"), port("gHi"), port("gLo")});
    pcell["components"] = json::array({
        comp("Rsense", resBrick(d.senseResistance, d.outputPower / (d.inputVoltageRms * d.efficiency) * d.outputPower / (d.inputVoltageRms * d.efficiency) * d.senseResistance * 2.0)),
        comp("L", indBrick(d.boostInductance, indExc)),
        comp("Q1", mosfet(reqSW)), comp("Q2", mosfet(reqSW)),               // fast leg (high, low)
        comp("DQ1", diode(reqDfw)), comp("DQ2", diode(reqDfw)),             // anti-parallel free-wheel
        comp("Da", diode(reqDslow)), comp("Db", diode(reqDslow)),          // slow-leg line return
        comp("Cout", capBrick(d.outputCapacitance, d.outputVoltage * 2)),
        comp("Rref", resBrick(10e3, 0.25))});                                     // floating-mains reference
    pcell["connections"] = json::array({
        conn("acLine",  {pin("Rsense","1"), prt("acLine")}),
        conn("nL",      {pin("Rsense","2"), pin("L","primary_start"), prt("nL")}),
        // Fast-leg midpoint SW = L end + Q1 source + Q2 drain + both free-wheel diodes.
        conn("swNode",  {pin("L","primary_end"), pin("Q1","source"), pin("Q2","drain"),
                         pin("DQ1","anode"), pin("DQ2","cathode")}),
        // Bus rail vout: Cout top, Q1 drain, DQ1 cathode, slow-leg Da cathode.
        conn("vout_net",{pin("Q1","drain"), pin("DQ1","cathode"), pin("Da","cathode"),
                         pin("Cout","1"), prt("vout")}),
        // Ground rail: Q2 source, DQ2 anode, slow-leg Db anode, Cout bottom.
        conn("gnd_net", {pin("Q2","source"), pin("DQ2","anode"), pin("Db","anode"),
                         pin("Cout","2"), pin("Rref","2"), prt("gnd")}),
        // Slow-leg neutral node: Da anode + Db cathode + Rref + the AC neutral terminal.
        conn("acNeutral", {pin("Da","anode"), pin("Db","cathode"), pin("Rref","1"), prt("acNeutral")}),
        conn("gHi_net", {pin("Q1","gate"), prt("gHi")}),
        conn("gLo_net", {pin("Q2","gate"), prt("gLo")})});
    // The control stage's gHi is measured from ground (gnd_net); the high-side Q1 has its source on swNode, so it
    // takes that signal through an ideal isolated gate driver (Alf 2026-12-03). Q2's source is ground: driven directly.
    insert_ideal_isolated_gate_driver(pcell, "Q1", "gnd_net");

    // ──────────────── CONTROL stage: bipolar current loop + polarity steering + boost voltage loop ───────
    // Voltage loop (IDENTICAL to the bridged boost): a designed PI produces gv from the bus error.
    const double kref = d.referenceGain;
    const double g0   = 1.0 - kref;
    const double kv   = d.outputDividerGain;
    const double kp   = d.proportionalGain;
    const double vref = kv * d.outputVoltage;
    const double ivInit = g0 - kp * vref;
    const double gvLo = 1.0 - 4.0 * kref, gvHi = 1.0 - 0.1 * kref;
    const double ivLo = gvLo - kp * vref, ivHi = gvHi - kp * vref;
    const double rv2 = 1e3, rv1 = rv2 * (1.0 - kv) / kv;
    const double hyst = d.currentHysteresis;

    json ccell; ccell["name"] = "pfc-totempole-control";
    ccell["ports"] = json::array({port("acLine"), port("acNeutral"), port("nL"),
                                  port("vout"), port("gnd"), port("gHi"), port("gLo")});
    ccell["components"] = json::array({
        // Outer voltage loop → gv (boost-identical).
        comp("Rv1", resBrick(rv1, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv1)), comp("Rv2", resBrick(rv2, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv2)),
        comp("Iv", integrator(d.integralGain, ivInit, vref, ivLo, ivHi)),
        comp("Sgv", summer(1.0, kp)),
        // Bipolar current reference iRefV = vLineClean·(1−gv):
        comp("Sline", summer(1.0, -1.0)),      // vLineClean = V(acLine) − V(acNeutral) (source-enforced sine)
        comp("Mgv", multiplier(1.0)),          // vLineClean·gv
        comp("Sref", summer(1.0, -1.0)),       // iRefV = vLineClean − vLineClean·gv
        // Ground-referenced bipolar current sense iSenseV = V(acLine) − V(nL) = iL·Rsense:
        comp("Ssense", summer(1.0, -1.0)),
        // Line polarity (0/1) — steers which fast switch is active this half-cycle:
        comp("Cpol", comparator(0.0, 0.0, 1.0)),   // 1 on the positive half (acLine>acNeutral)
        comp("Cpoln", comparator(0.0, 0.0, 1.0)),  // 1 on the negative half (acNeutral>acLine)
        // Hysteretic current comparators (0/1). cA: energise the LOW switch; cB: energise the HIGH switch:
        comp("CcA", comparator(hyst, 0.0, 1.0)),   // 1 when iRefV − iSenseV > +hyst
        comp("CcB", comparator(hyst, 0.0, 1.0)),   // 1 when iSenseV − iRefV > +hyst
        // Gate = polarity AND current-demand, scaled to a 5 V drive (gain 5 → 5 V only when both are 1):
        comp("MgLo", multiplier(5.0)),             // Q2 gate = 5·Cpol·CcA
        comp("MgHi", multiplier(5.0))});           // Q1 gate = 5·Cpoln·CcB
    ccell["connections"] = json::array({
        // Voltage divider + PI (boost-identical).
        conn("vout",      {pin("Rv1","1"), prt("vout")}),
        conn("voutScaled",{pin("Rv1","2"), pin("Rv2","1"), pin("Iv","in"), pin("Sgv","inB")}),
        conn("gnd",       {pin("Rv2","2"), prt("gnd")}),
        conn("ivout",     {pin("Iv","out"), pin("Sgv","inA")}),
        conn("gv",        {pin("Sgv","out"), pin("Mgv","inB")}),
        // Bipolar reference chain.
        conn("acLineC",   {pin("Sline","inA"), pin("Ssense","inA"), pin("Cpol","inPlus"),
                           pin("Cpoln","inMinus"), prt("acLine")}),
        conn("acNeutralC",{pin("Sline","inB"), pin("Cpol","inMinus"), pin("Cpoln","inPlus"), prt("acNeutral")}),
        conn("vLineClean",{pin("Sline","out"), pin("Mgv","inA"), pin("Sref","inA")}),
        conn("vLineGv",   {pin("Mgv","out"), pin("Sref","inB")}),
        conn("iRefV",     {pin("Sref","out"), pin("CcA","inPlus"), pin("CcB","inMinus")}),
        // Bipolar current sense.
        conn("nLC",       {pin("Ssense","inB"), prt("nL")}),
        conn("iSenseV",   {pin("Ssense","out"), pin("CcA","inMinus"), pin("CcB","inPlus")}),
        // Polarity + current-demand → gates.
        conn("pol",       {pin("Cpol","out"), pin("MgLo","inA")}),
        conn("poln",      {pin("Cpoln","out"), pin("MgHi","inA")}),
        conn("cA",        {pin("CcA","out"), pin("MgLo","inB")}),
        conn("cB",        {pin("CcB","out"), pin("MgHi","inB")}),
        conn("gLo",       {pin("MgLo","out"), prt("gLo")}),
        conn("gHi",       {pin("MgHi","out"), prt("gHi")})});

    // Current-sense filter on the bipolar shunt voltage V(acLine) − V(nL) (ABT #2524, CurrentSenseFilter.hpp).
    req::insert_current_sense_filter(ccell, "acLine", "nL", req::current_sense_filter_time_constant(d.switchingFrequency));

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "acSinglePhase";
    dreq["inputVoltage"]["nominal"] = d.designInputVoltageRms;
    dreq["lineFrequency"]["nominal"] = d.lineFrequency;
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltageRms; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pfcController"),
        pstage("pfcPower", "switchingCell", pcell, bind("acLine", "acLine"), bindr("vout", "gnd", "dcOutput")),
        req::law_control_stage("pfcControl", ccell, {bind("acLine", "acLine"), bind("acNeutral", "acLine"),
                                                     bind("nL", "control"), bind("vout", "dcOutput"),
                                                     bind("gHi", "control"), bind("gLo", "control")})});
    tas["topology"]["interStageConnections"] = json::array({
        isc("AcLine", "externalPort", "input", {sp("pfcPower", "acLine"), sp("pfcControl", "acLine")}),
        isc("AcNeutral", "externalPort", "input", {sp("pfcPower", "acNeutral"), sp("pfcControl", "acNeutral")}),
        isc("GND", "externalPort", "input", {sp("pfcPower", "gnd"), sp("pfcControl", "gnd")}),
        isc("Vout", "externalPort", "output", {sp("pfcPower", "vout"), sp("pfcControl", "vout")}),
        isc("nL", "wire", "", {sp("pfcPower", "nL"), sp("pfcControl", "nL")}),
        isc("driveHi", "wire", "", {sp("pfcControl", "gHi"), sp("pfcPower", "gHi")}),
        isc("driveLo", "wire", "", {sp("pfcControl", "gLo"), sp("pfcPower", "gLo")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.06);
    an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, line_cycle_maximum_time_step(d));
    tas["simulation"]["analyses"] = json::array({an});
    { json ic; ic["node"] = "Vout"; ic["voltage"] = d.outputVoltage;
      tas["simulation"]["initialConditions"] = json::array({ic}); }
    req::finalize_control_seeds(tas, Topology::POWER_FACTOR_CORRECTION);
    wire_controller_seeds(tas, {{"pfcPower", "gHi", "Q1"}, {"pfcPower", "gLo", "Q2"}});
    return tas;
}

// INTERLEAVED boost PFC (ABT #92): N phase-shifted boost legs share ONE input bridge and ONE bus cap. Each
// leg carries 1/N of the line current (design_pfc sizes L and the per-phase reference gain accordingly), so
// N smaller inductors replace the single boost inductor. This REUSES the proven single-phase boost cell and
// its hysteretic current loop per phase, all driven by the ONE shared outer voltage loop (the phases self-
// oscillate hysteretically and share the load). MKF PowerFactorCorrection INTERLEAVED_BOOST (per_phase_power
// :163). N = 2 or 3 (validated in design_pfc, mirroring MKF :71-83).
static json build_pfc_interleaved_tas(const PfcDesign& d) {
    const int N = d.numberOfPhases;
    auto port = [](const std::string& n) { json p; p["name"] = n; return p; };
    auto pin  = [](const std::string& c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const std::string& p) { json e; e["port"] = p; return e; };
    auto conn = [](const std::string& name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const std::string& name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const std::string& p, const std::string& type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const std::string& p, const std::string& r, const std::string& type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const std::string& po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const std::string& name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](const json& reqs) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto diode  = [](const json& reqs) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    auto indBrick = [&](double L, const json& excitation) { json j; j["magnetic"] = json::object();
        j["inputs"] = req::magnetic_inputs(L, kInductanceTolerance, /*single winding*/ {}, {"primary"},
            std::nullopt, 25.0, {excitation}); return j; };
    auto resBrick = [&](double r, double powerW = -1.0) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor"; dr["resistance"]["nominal"] = r;
        // Power from the resistor's actual dissipation (caller-supplied); bare = shunt across the bus.
        dr["powerRating"] = (powerW >= 0.0 ? powerW : d.outputVoltage * d.outputVoltage / r);
        return j; };
    auto comparator = [&](double hyst) { json j; json& e = j["analog"]["comparator"]["behavioral"];
        e["outputHigh"] = 5.0; e["outputLow"] = 0.0; e["threshold"] = 0.0; e["hysteresis"] = hyst; return j; };
    auto multiplier = [&]() { json j; j["analog"]["multiplier"]["behavioral"]["gain"] = 1.0; return j; };
    auto summer = [&](double gA, double gB) { json j; json& e = j["analog"]["summer"]["behavioral"];
        e["gainA"] = gA; e["gainB"] = gB; return j; };
    auto integrator = [&](double gain, double initial, double ref, double lo, double hi) {
        json j; json& e = j["analog"]["integrator"]["behavioral"];
        e["gain"] = gain; e["initial"] = initial; e["reference"] = ref;
        e["outputLow"] = lo; e["outputHigh"] = hi; return j; };
    auto nL = [](int p) { return "nL" + std::to_string(p); };
    auto gp = [](int p) { return "g"  + std::to_string(p); };

    // Per-PHASE inductor excitation: analytical_pfc at the per-phase power (Pout/N) and the per-phase L.
    namespace AN = Kirchhoff::analytical;
    const double poutPhase = d.outputPower / N;
    const MAS::OperatingPoint aopPfc = AN::analytical_pfc(d.inputVoltageRms, d.outputVoltage, poutPhase,
                                                          d.lineFrequency, d.switchingFrequency,
                                                          d.boostInductance, AN::pfc_conduction_mode(d.mode), d.efficiency,
                                                          req::analytical_rectifier_drop(d.config));
    const double IpkL  = AN::winding_current(aopPfc, 0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkL, "build_pfc_tas");
    const double IrmsL = AN::winding_current(aopPfc, 0, "rms");
    const double IavgL = AN::winding_current(aopPfc, 0, "offset");
    // Every phase inductor L1..LN carries this per-phase excitation; each is captured under its own TAS name
    // (below, where the phases are built), so the registry names components the TAS has.

    // Ratings: each phase switch/diode carries the PER-PHASE current; the shared bridge carries the TOTAL
    // (sum of all N phases). All block the DC bus.
    const double ratedVdsP     = d.outputVoltage / cfg::v_derate_mosfet(d.config);
    const double ratedVrBoost  = d.outputVoltage / cfg::v_derate_diode(d.config);
    const double ratedVrBridge = d.outputVoltage / cfg::v_derate_diode(d.config);
    const double maxRdsOnP     = cfg::rds_on_loss_fraction(d.config) * poutPhase / (IrmsL * IrmsL);
    const double IfBridge = N * IavgL / cfg::i_derate_diode(d.config);   // bridge carries the sum of the phase currents
    const double IfBoost  = IavgL / cfg::i_derate_diode(d.config);       // per-phase boost-diode average current
    const json reqSW = req::mosfet("mainSwitch", ratedVdsP, IpkL, maxRdsOnP);
    const json reqD5 = req::diode(ratedVrBoost, IfBoost, req::rectifier_drop(d.config, IavgL));
    const json reqBridge = bridge_diode_requirements(ratedVrBridge, IfBridge, SAS::ideal_diode_drop(N * IavgL));

    // ───────────── POWER stage: one bridge + N boost legs sharing busP / vout / gnd ─────────────
    json pcell; pcell["name"] = "pfc-power-interleaved";
    std::vector<json> pports = {port("acLine"), port("acNeutral"), port("gnd"), port("vout"), port("busP")};
    for (int p = 1; p <= N; ++p) { pports.push_back(port(nL(p))); pports.push_back(port(gp(p))); }
    pcell["ports"] = pports;

    std::vector<json> pcomps = {
        comp("D1", diode(reqBridge)), comp("D2", diode(reqBridge)),
        comp("D3", diode(reqBridge)), comp("D4", diode(reqBridge)),
        comp("Cout", capBrick(d.outputCapacitance, d.outputVoltage * 2)),
        comp("Rref", resBrick(10e3, 0.25))};
    for (int p = 1; p <= N; ++p) {
        pcomps.push_back(comp("Rsense" + std::to_string(p), resBrick(d.senseResistance, d.outputPower / (d.inputVoltageRms * d.efficiency) * d.outputPower / (d.inputVoltageRms * d.efficiency) * d.senseResistance * 2.0)));
        const std::string phaseInductor = "L" + std::to_string(p);
        pcomps.push_back(comp(phaseInductor, indBrick(d.boostInductance,
                                                      AN::excitations_processed(aopPfc, phaseInductor).at(0))));
        pcomps.push_back(comp("SW" + std::to_string(p), mosfet(reqSW)));
        pcomps.push_back(comp("D5" + std::to_string(p), diode(reqD5)));
    }
    pcell["components"] = pcomps;

    // Shared nets: busP (all Rsense_p.1), gnd (all SW_p.source), vout (all D5_p.cathode).
    std::vector<json> busPeps  = {pin("D1","cathode"), pin("D2","cathode"), prt("busP")};
    std::vector<json> gndEps   = {pin("D3","anode"), pin("D4","anode"), pin("Cout","2"), pin("Rref","2"), prt("gnd")};
    std::vector<json> voutEps  = {pin("Cout","1"), prt("vout")};
    for (int p = 1; p <= N; ++p) {
        busPeps.push_back(pin("Rsense" + std::to_string(p), "1"));
        gndEps.push_back(pin("SW" + std::to_string(p), "source"));
        voutEps.push_back(pin("D5" + std::to_string(p), "cathode"));
    }
    std::vector<json> pconns = {
        conn("acLine",    {pin("D1","anode"), pin("D3","cathode"), prt("acLine")}),
        conn("acNeutral", {pin("D2","anode"), pin("D4","cathode"), pin("Rref","1"), prt("acNeutral")}),
        conn("busP",    busPeps),
        conn("gnd_net", gndEps),
        conn("vout_net",voutEps)};
    for (int p = 1; p <= N; ++p) {
        const std::string ps = std::to_string(p);
        pconns.push_back(conn(nL(p),      {pin("Rsense"+ps,"2"), pin("L"+ps,"primary_start"), prt(nL(p))}));
        pconns.push_back(conn("swNode"+ps,{pin("L"+ps,"primary_end"), pin("SW"+ps,"drain"), pin("D5"+ps,"anode")}));
        pconns.push_back(conn(gp(p),      {pin("SW"+ps,"gate"), prt(gp(p))}));
    }
    pcell["connections"] = pconns;

    // ──────────────── CONTROL stage: ONE outer voltage loop + N per-phase current comparators ───────────
    const double kref = d.referenceGain;            // PER-PHASE reference gain (Rsense/(N·rEmul))
    const double g0   = 1.0 - kref;
    const double kv   = d.outputDividerGain;
    const double kp   = d.proportionalGain;
    const double vref = kv * d.outputVoltage;
    const double ivInit = g0 - kp * vref;
    const double gvLo = 1.0 - 4.0 * kref, gvHi = 1.0 - 0.1 * kref;
    const double ivLo = gvLo - kp * vref, ivHi = gvHi - kp * vref;
    const double rv2 = 1e3, rv1 = rv2 * (1.0 - kv) / kv;
    json ccell; ccell["name"] = "pfc-voltage-current-control-interleaved";
    std::vector<json> cports = {port("busP"), port("vout"), port("gnd")};
    for (int p = 1; p <= N; ++p) { cports.push_back(port(nL(p))); cports.push_back(port(gp(p))); }
    ccell["ports"] = cports;
    std::vector<json> ccomps = {
        comp("Rv1", resBrick(rv1, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv1)), comp("Rv2", resBrick(rv2, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv2)),
        comp("Iv", integrator(d.integralGain, ivInit, vref, ivLo, ivHi)),
        comp("Sgv", summer(1.0, kp)),
        comp("Mv", multiplier())};
    for (int p = 1; p <= N; ++p)
        ccomps.push_back(comp("Cmp" + std::to_string(p), comparator(d.currentHysteresis)));
    ccell["components"] = ccomps;
    // Shared reference vth = busP·gv fans out to every phase comparator's inMinus.
    std::vector<json> vthEps = {pin("Mv","out")};
    for (int p = 1; p <= N; ++p) vthEps.push_back(pin("Cmp" + std::to_string(p), "inMinus"));
    std::vector<json> cconns = {
        conn("vout",      {pin("Rv1","1"), prt("vout")}),
        conn("voutScaled",{pin("Rv1","2"), pin("Rv2","1"), pin("Iv","in"), pin("Sgv","inB")}),
        conn("gnd",       {pin("Rv2","2"), prt("gnd")}),
        conn("ivout",     {pin("Iv","out"), pin("Sgv","inA")}),
        conn("gv",        {pin("Sgv","out"), pin("Mv","inB")}),
        conn("busP",      {pin("Mv","inA"), prt("busP")}),
        conn("vth",       vthEps)};
    for (int p = 1; p <= N; ++p) {
        cconns.push_back(conn(nL(p), {pin("Cmp"+std::to_string(p),"inPlus"), prt(nL(p))}));
        cconns.push_back(conn(gp(p), {pin("Cmp"+std::to_string(p),"out"),    prt(gp(p))}));
    }
    ccell["connections"] = cconns;

    // Current-sense filter on every phase shunt V(busP) − V(nL_p) (ABT #2524, CurrentSenseFilter.hpp).
    for (int p = 1; p <= N; ++p)
        req::insert_current_sense_filter(ccell, "busP", nL(p), req::current_sense_filter_time_constant(d.switchingFrequency));

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "acSinglePhase";
    dreq["inputVoltage"]["nominal"] = d.designInputVoltageRms;
    dreq["lineFrequency"]["nominal"] = d.lineFrequency;
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltageRms; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    std::vector<json> interleaved_control_ports = {bind("busP", "pulsatingDc"), bind("vout", "dcOutput")};
    for (int p = 1; p <= N; ++p) {
        interleaved_control_ports.push_back(bind(nL(p), "control"));
        interleaved_control_ports.push_back(bind(gp(p), "control"));
    }
    tas["topology"]["stages"] = json::array({
        req::control_stage("pfcController"),
        pstage("pfcPower", "switchingCell", pcell, bind("acLine", "acLine"), bindr("vout", "gnd", "dcOutput")),
        req::law_control_stage("pfcControl", ccell, interleaved_control_ports)});
    std::vector<json> iscs = {
        isc("AcLine", "externalPort", "input", {sp("pfcPower", "acLine")}),
        isc("AcNeutral", "externalPort", "input", {sp("pfcPower", "acNeutral")}),
        isc("GND", "externalPort", "input", {sp("pfcPower", "gnd"), sp("pfcControl", "gnd")}),
        isc("Vout", "externalPort", "output", {sp("pfcPower", "vout"), sp("pfcControl", "vout")}),
        isc("busP", "wire", "", {sp("pfcPower", "busP"), sp("pfcControl", "busP")})};
    for (int p = 1; p <= N; ++p) {
        iscs.push_back(isc(nL(p), "wire", "", {sp("pfcPower", nL(p)), sp("pfcControl", nL(p))}));
        iscs.push_back(isc("drive" + std::to_string(p), "wire", "",
                           {sp("pfcControl", gp(p)), sp("pfcPower", gp(p))}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.06);
    an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, line_cycle_maximum_time_step(d));
    tas["simulation"]["analyses"] = json::array({an});
    { json ic; ic["node"] = "Vout"; ic["voltage"] = d.outputVoltage;
      tas["simulation"]["initialConditions"] = json::array({ic}); }
    req::finalize_control_seeds(tas, Topology::POWER_FACTOR_CORRECTION);
    {
        std::vector<SeedDrive> drives;
        for (int p = 1; p <= N; ++p) drives.push_back({"pfcPower", gp(p), "SW" + std::to_string(p)});
        wire_controller_seeds(tas, drives);
    }
    return tas;
}

// SEPIC / Ćuk PFC (ABT #92) — a BUCK-BOOST-class front end (Vout may sit above OR below the line peak).
// The input side (bridge → Rsense → L1 → SW-to-ground) and its hysteretic current loop are IDENTICAL to the
// bridged boost: L1's current is sensed across Rsense and driven to track busP·(1−gv) ∝ |Vac|, so the same
// designed voltage/current loops apply unchanged. Only the OUTPUT cell differs:
//   • SEPIC (non-inverting): Cs from the switch node to nB; L2 nB→gnd; D5 nB→vout(+); Cout vout→gnd.
//   • Ćuk  (inverting):      Cs from the switch node to nB; L2 nB→vout(−); D5 gnd→nB; Cout vout→gnd.
// For Ćuk the bus is NEGATIVE, so the voltage-loop sense is a summer negator voutScaled = −kv·Vout (the
// resistive divider used for the positive SEPIC/boost bus would feed the PI a negative signal); the rest of
// the compensator — Iv integrator, Sgv summer, Mv=busP·gv, hysteretic comparator — is byte-identical.
static json build_pfc_buckboost_tas(const PfcDesign& d) {
    const bool inverting = (d.topologyVariant == "cuk");
    const double vbusSign = inverting ? -1.0 : 1.0;
    const double vbus = vbusSign * d.outputVoltage;   // signed bus rail (SEPIC +Vout, Ćuk −Vout)

    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const std::string& p, const std::string& type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const std::string& p, const std::string& r, const std::string& type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](const json& reqs) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto diode  = [](const json& reqs) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    auto indBrick = [&](double L, const json& excitation) { json j; j["magnetic"] = json::object();
        j["inputs"] = req::magnetic_inputs(L, kInductanceTolerance, /*single winding*/ {}, {"primary"},
            std::nullopt, 25.0, {excitation}); return j; };
    auto resBrick = [&](double r, double powerW = -1.0) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor"; dr["resistance"]["nominal"] = r;
        // Power from the resistor's actual dissipation (caller-supplied); bare = shunt across the bus.
        dr["powerRating"] = (powerW >= 0.0 ? powerW : d.outputVoltage * d.outputVoltage / r);
        return j; };
    auto comparator = [&](double hyst) { json j; json& e = j["analog"]["comparator"]["behavioral"];
        e["outputHigh"] = 5.0; e["outputLow"] = 0.0; e["threshold"] = 0.0; e["hysteresis"] = hyst; return j; };
    auto multiplier = [&]() { json j; j["analog"]["multiplier"]["behavioral"]["gain"] = 1.0; return j; };
    auto summer = [&](double gA, double gB) { json j; json& e = j["analog"]["summer"]["behavioral"];
        e["gainA"] = gA; e["gainB"] = gB; return j; };
    auto integrator = [&](double gain, double initial, double ref, double lo, double hi) {
        json j; json& e = j["analog"]["integrator"]["behavioral"];
        e["gain"] = gain; e["initial"] = initial; e["reference"] = ref;
        e["outputLow"] = lo; e["outputHigh"] = hi; return j; };

    // Input-inductor L1 excitation from the (unipolar, bridged) analytical PFC solver with the buck-boost power
    // stage: its current is the rectified-sine line-current envelope + HF ripple as for the boost (L1 IS the PFC
    // inductor), but it discharges at −(Vout + Vd) (the energy-transfer capacitor Cs holds the line voltage), so
    // the duty is the buck-boost one design_pfc sized L1 with. Captured under L1, its TAS name.
    namespace AN = Kirchhoff::analytical;
    const MAS::OperatingPoint aopPfc = AN::analytical_pfc(d.inputVoltageRms, d.outputVoltage, d.outputPower,
                                                          d.lineFrequency, d.switchingFrequency,
                                                          d.boostInductance, AN::pfc_conduction_mode(d.mode), d.efficiency,
                                                          req::analytical_rectifier_drop(d.config), /*bipolar*/ false,
                                                          AN::PfcPowerStage::BUCK_BOOST);
    const double IpkL  = AN::winding_current(aopPfc, 0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkL, "build_pfc_tas");
    const double IrmsL = AN::winding_current(aopPfc, 0, "rms");
    const double IavgL = AN::winding_current(aopPfc, 0, "offset");
    const json indExc = AN::excitations_processed(aopPfc, "L1").at(0);

    // ── semiconductor requirements. The switch SW and diode D5 block Vout + the peak line voltage
    // (buck-boost stress = Vout + Vpk); the bridge diodes block the bus; all carry the L1/line current. ──
    const double vpeak = d.inputVoltageRms * std::sqrt(2.0);
    const double vSwStress = d.outputVoltage + vpeak;
    const double ratedVdsP     = vSwStress / cfg::v_derate_mosfet(d.config);
    const double ratedVrD5     = vSwStress / cfg::v_derate_diode(d.config);
    const double ratedVrBridge = d.outputVoltage / cfg::v_derate_diode(d.config);
    const double maxRdsOnP     = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IrmsL * IrmsL);
    const double IfBridge = IavgL / cfg::i_derate_diode(d.config);
    const double IfD5     = (d.outputPower / d.outputVoltage) / cfg::i_derate_diode(d.config);   // output-side average current
    const json reqSW = req::mosfet("mainSwitch", ratedVdsP, IpkL, maxRdsOnP);
    const json reqD5 = req::diode(ratedVrD5, IfD5, req::rectifier_drop(d.config, d.outputPower / d.outputVoltage));
    const json reqBridge = bridge_diode_requirements(ratedVrBridge, IfBridge, SAS::ideal_diode_drop(IavgL));

    // ───────────── POWER stage: diode bridge + SEPIC/Ćuk front end + L1-current sense ─────────────
    json pcell; pcell["name"] = inverting ? "pfc-power-cuk" : "pfc-power-sepic";
    pcell["ports"] = json::array({port("acLine"), port("acNeutral"), port("gnd"), port("vout"),
                                  port("busP"), port("nL"), port("g")});
    std::vector<json> pcomps = {
        comp("D1", diode(reqBridge)), comp("D2", diode(reqBridge)),
        comp("D3", diode(reqBridge)), comp("D4", diode(reqBridge)),
        comp("Rsense", resBrick(d.senseResistance, d.outputPower / (d.inputVoltageRms * d.efficiency) * d.outputPower / (d.inputVoltageRms * d.efficiency) * d.senseResistance * 2.0)),
        comp("L1", indBrick(d.boostInductance, indExc)),
        comp("SW", mosfet(reqSW)),
        comp("Cs", capBrick(d.couplingCapacitance, vSwStress * 2)),
        comp("L2", indBrick(d.coupledInductance, indExc)),
        comp("D5", diode(reqD5)),
        comp("Cout", capBrick(d.outputCapacitance, d.outputVoltage * 2)),
        comp("Rref", resBrick(10e3, 0.25))};
    pcell["components"] = pcomps;
    // The input side (bridge + Rsense + L1 + SW-to-gnd + Cs on the switch node nA) is common; only the
    // output cell (L2 / D5 orientation and the bus sign) differs between SEPIC and Ćuk.
    if (!inverting) {
        // SEPIC (non-inverting): L2 nB→gnd; D5 nB(anode)→vout(+)(cathode); Cout vout(+)→gnd.
        pcell["connections"] = json::array({
            conn("acLine",  {pin("D1","anode"), pin("D3","cathode"), prt("acLine")}),
            conn("acNeutral", {pin("D2","anode"), pin("D4","cathode"), pin("Rref","1"), prt("acNeutral")}),
            conn("busP",    {pin("D1","cathode"), pin("D2","cathode"), pin("Rsense","1"), prt("busP")}),
            conn("nL",      {pin("Rsense","2"), pin("L1","primary_start"), prt("nL")}),
            conn("gnd_net", {pin("D3","anode"), pin("D4","anode"), pin("SW","source"),
                             pin("L2","primary_end"), pin("Cout","2"), pin("Rref","2"), prt("gnd")}),
            conn("nA",      {pin("L1","primary_end"), pin("SW","drain"), pin("Cs","1")}),
            conn("nB",      {pin("Cs","2"), pin("L2","primary_start"), pin("D5","anode")}),
            conn("vout_net",{pin("D5","cathode"), pin("Cout","1"), prt("vout")}),
            conn("g_net",   {pin("SW","gate"), prt("g")})});
    } else {
        // Ćuk (inverting): Cs on the switch node; D5 nB(anode)→gnd(cathode) freewheels when SW is off;
        // L2 nB→vout(−); Cout vout(−)→gnd. The bus is negative (precharged to −Vout).
        pcell["connections"] = json::array({
            conn("acLine",  {pin("D1","anode"), pin("D3","cathode"), prt("acLine")}),
            conn("acNeutral", {pin("D2","anode"), pin("D4","cathode"), pin("Rref","1"), prt("acNeutral")}),
            conn("busP",    {pin("D1","cathode"), pin("D2","cathode"), pin("Rsense","1"), prt("busP")}),
            conn("nL",      {pin("Rsense","2"), pin("L1","primary_start"), prt("nL")}),
            conn("gnd_net", {pin("D3","anode"), pin("D4","anode"), pin("SW","source"),
                             pin("D5","cathode"), pin("Cout","2"), pin("Rref","2"), prt("gnd")}),
            conn("nA",      {pin("L1","primary_end"), pin("SW","drain"), pin("Cs","1")}),
            conn("nB",      {pin("Cs","2"), pin("L2","primary_start"), pin("D5","anode")}),
            conn("vout_net",{pin("L2","primary_end"), pin("Cout","1"), prt("vout")}),
            conn("g_net",   {pin("SW","gate"), prt("g")})});
    }

    // ──────────────── CONTROL stage: boost current loop + outer voltage loop (Ćuk: negated sense) ─────────
    const double kref = d.referenceGain;
    const double g0   = 1.0 - kref;
    const double kv   = d.outputDividerGain;
    const double kp   = d.proportionalGain;
    const double vref = kv * d.outputVoltage;
    const double ivInit = g0 - kp * vref;
    const double gvLo = 1.0 - 4.0 * kref, gvHi = 1.0 - 0.1 * kref;
    const double ivLo = gvLo - kp * vref, ivHi = gvHi - kp * vref;
    const double rv2 = 1e3, rv1 = rv2 * (1.0 - kv) / kv;

    json ccell; ccell["name"] = inverting ? "pfc-cuk-control" : "pfc-sepic-control";
    ccell["ports"] = json::array({port("busP"), port("nL"), port("vout"), port("gnd"), port("g")});
    std::vector<json> ccomps = {
        comp("Iv", integrator(d.integralGain, ivInit, vref, ivLo, ivHi)),
        comp("Sgv", summer(1.0, kp)),
        comp("Mv", multiplier()),
        comp("Cmp", comparator(d.currentHysteresis))};
    // Voltage sense → voutScaled (always positive). SEPIC: resistive divider. Ćuk (negative bus): a summer
    // negator voutScaled = −kv·V(vout) (inA=vout gain −kv; inB=gnd gain 0).
    if (!inverting) {
        ccomps.push_back(comp("Rv1", resBrick(rv1, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv1)));
        ccomps.push_back(comp("Rv2", resBrick(rv2, d.outputVoltage / (rv1 + rv2) * d.outputVoltage / (rv1 + rv2) * rv2)));
    } else {
        ccomps.push_back(comp("Svo", summer(-kv, 0.0)));
    }
    ccell["components"] = ccomps;
    std::vector<json> cconns = {
        conn("ivout",     {pin("Iv","out"), pin("Sgv","inA")}),
        conn("gv",        {pin("Sgv","out"), pin("Mv","inB")}),
        conn("busP",      {pin("Mv","inA"), prt("busP")}),
        conn("vth",       {pin("Mv","out"), pin("Cmp","inMinus")}),
        conn("nL",        {pin("Cmp","inPlus"), prt("nL")}),
        conn("g",         {pin("Cmp","out"), prt("g")})};
    if (!inverting) {
        cconns.push_back(conn("vout",      {pin("Rv1","1"), prt("vout")}));
        cconns.push_back(conn("voutScaled",{pin("Rv1","2"), pin("Rv2","1"), pin("Iv","in"), pin("Sgv","inB")}));
        cconns.push_back(conn("gnd",       {pin("Rv2","2"), prt("gnd")}));
    } else {
        cconns.push_back(conn("vout",      {pin("Svo","inA"), prt("vout")}));
        cconns.push_back(conn("gnd",       {pin("Svo","inB"), prt("gnd")}));
        cconns.push_back(conn("voutScaled",{pin("Svo","out"), pin("Iv","in"), pin("Sgv","inB")}));
    }
    ccell["connections"] = cconns;

    // Current-sense filter on the L1 shunt V(busP) − V(nL) (ABT #2524, CurrentSenseFilter.hpp).
    req::insert_current_sense_filter(ccell, "busP", "nL", req::current_sense_filter_time_constant(d.switchingFrequency));

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "acSinglePhase";
    dreq["inputVoltage"]["nominal"] = d.designInputVoltageRms;
    dreq["lineFrequency"]["nominal"] = d.lineFrequency;
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltageRms; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pfcController"),
        pstage("pfcPower", "switchingCell", pcell, bind("acLine", "acLine"), bindr("vout", "gnd", "dcOutput")),
        req::law_control_stage("pfcControl", ccell, {bind("busP", "pulsatingDc"), bind("nL", "control"),
                                                     bind("vout", "dcOutput"), bind("g", "control")})});
    tas["topology"]["interStageConnections"] = json::array({
        isc("AcLine", "externalPort", "input", {sp("pfcPower", "acLine")}),
        isc("AcNeutral", "externalPort", "input", {sp("pfcPower", "acNeutral")}),
        isc("GND", "externalPort", "input", {sp("pfcPower", "gnd"), sp("pfcControl", "gnd")}),
        isc("Vout", "externalPort", "output", {sp("pfcPower", "vout"), sp("pfcControl", "vout")}),
        isc("busP", "wire", "", {sp("pfcPower", "busP"), sp("pfcControl", "busP")}),
        isc("nL", "wire", "", {sp("pfcPower", "nL"), sp("pfcControl", "nL")}),
        isc("drive", "wire", "", {sp("pfcControl", "g"), sp("pfcPower", "g")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.06);
    an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, line_cycle_maximum_time_step(d));
    tas["simulation"]["analyses"] = json::array({an});
    // Precharge the SIGNED bus (SEPIC +Vout, Ćuk −Vout) so steady state is reached in a few line cycles.
    { json ic; ic["node"] = "Vout"; ic["voltage"] = vbus;
      tas["simulation"]["initialConditions"] = json::array({ic}); }
    req::finalize_control_seeds(tas, Topology::POWER_FACTOR_CORRECTION);
    wire_controller_seeds(tas, {{"pfcPower", "g", "SW"}});
    return tas;
}

} // namespace Kirchhoff
