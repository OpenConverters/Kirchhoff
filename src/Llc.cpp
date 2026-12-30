#include "Llc.hpp"
#include "RangeTurnsRatio.hpp"
#include "RectifiedRipple.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "CommutationLeakage.hpp"
#include "KirchhoffConfig.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include <cmath>
#include <limits>
#include <algorithm>
#include <vector>
#include <stdexcept>
#include <sstream>
#include <string>
#include <utility>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
// MKF Llc defaults (the rectifier-test / smoke-test config): half-bridge, Q=0.4, Ln=5, fr from an
// 80–200 kHz band (geometric mean), center-tapped rectifier.
constexpr double kBridgeFactor   = 0.5;   // half-bridge: tank sees ±Vbus/2 -> Vo_fha = 0.5·Vin
constexpr double kQualityFactor  = 0.4;
constexpr double kInductanceRatio = 5.0;  // Ln = Lm/Lr
constexpr double kFmin           = 80e3;
constexpr double kFmax           = 200e3;
constexpr double kTransformerCoupling = 0.999;   // MKF
constexpr double kBusSplitCap    = 10e-6;
constexpr double kSwitchDuty     = 0.45;  // ~50% minus dead time (MKF on-time 4.5µs of 10µs)
} // namespace

// Numbers in the operating-frequency messages: 6 significant digits (std::to_string prints 1.294e-07 F as 0.000000).
static std::string num(double v) { std::ostringstream o; o << v; return o.str(); }

// The V/I a rail presents at its transformer WINDING terminal: a voltage doubler's winding feeds one of the two stacked
// capacitors per half period (Vo/2 and 2·Iout); the others feed the output itself (a current doubler's output inductors
// are part of the tank's circuit).
static std::pair<double, double> llc_winding_terminal(const LlcDesign& d, const LlcOutputLeg& leg) {
    const double iout = leg.power / leg.voltage;
    if (d.rectifierType == RectifierType::VoltageDoubler) return {leg.voltage / 2.0, 2.0 * iout};
    return {leg.voltage, iout};
}

// The circuit around the tank as build_llc_tas emits it into the deck, from the same values: T1's magnetizing inductance
// and coupling, the half bridge's split bus capacitors, the main rail's diode drop and the current doubler's inductors.
// The leakage is part of Lr;
// an integrated resonant inductor (T1's leakage alone) is solved as the discrete one it stands for.
analytical::SrcCircuit llc_tank_circuit(const LlcDesign& d) {
    analytical::SrcCircuit c;
    c.magnetizingInductance = d.magnetizingInductance;
    c.leakageWithinSeriesInductance = !cfg::get_bool(d.config, "integratedResonantInductor", false);
    c.transformerCoupling = c.leakageWithinSeriesInductance
        ? commutation::resonant_transformer(d.config, d.magnetizingInductance, d.resonantInductance, kTransformerCoupling, "LLC: ").coupling
        : cfg::get(d.config, "transformerCoupling", kTransformerCoupling);
    if (!d.fullBridge) c.bridgeSeriesCapacitance = 2.0 * cfg::get(d.config, "busSplitCap", kBusSplitCap);
    switch (d.rectifierType) {
        case RectifierType::CenterTapped:
        case RectifierType::VoltageDoubler: c.rectifier = analytical::SrcRectifier::CENTER_TAPPED; break;   // one diode conducts
        case RectifierType::FullBridge:     c.rectifier = analytical::SrcRectifier::FULL_BRIDGE; break;
        case RectifierType::CurrentDoubler: c.rectifier = analytical::SrcRectifier::CURRENT_DOUBLER;
                                            c.outputInductance = d.outputs.at(0).outputInductance; break;
    }
    c.diodeDrop = d.outputs.at(0).diodeDrop;
    return c;
}

// The tank normalised for the exact solution (ABT #4084), driven at ±bridgeVoltage.
namespace {
struct LlcTank {
    double resonantFrequency, impedance, loadConductance;
    analytical::SrcTankNetwork network;
};
LlcTank llc_tank(const LlcDesign& d, double bridgeVoltage) {
    std::vector<double> ratios;
    double conductance = 0.0;
    for (const auto& leg : d.outputs) {
        const auto [v, i] = llc_winding_terminal(d, leg);
        ratios.push_back(leg.turnsRatio);
        conductance += i / (v * leg.turnsRatio * leg.turnsRatio);
    }
    const double impedance = std::sqrt(d.resonantInductance / d.resonantCapacitance);
    return {1.0 / (2.0 * M_PI * std::sqrt(d.resonantInductance * d.resonantCapacitance)), impedance, impedance * conductance,
            analytical::src_tank_network(llc_tank_circuit(d), d.resonantInductance, d.resonantCapacitance, bridgeVoltage, ratios)};
}
// The rectifier's clamp on a rail's winding: the winding terminal voltage and the diodes in its path.
double llc_clamp(const LlcDesign& d, const LlcOutputLeg& leg) {
    return llc_winding_terminal(d, leg).first + (d.rectifierType == RectifierType::FullBridge ? 2.0 : 1.0) * leg.diodeDrop;
}
}  // namespace

LlcDesign design_llc(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    LlcDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    // Rail polarity (ABT #904): design math on |Vout|; the sign only relabels terminals.
    d.outputVoltage = std::fabs(nominal(dr.at("outputs").at(0).at("voltage")));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = req::conversion_efficiency(dr);
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty()) {
        const json& op = tasInputs.at("operatingPoints").at(0);
        d.inputVoltage = op.at("inputVoltage").get<double>();
        d.outputPower = op.at("outputs").at(0).at("power").get<double>();
    } else {
        d.inputVoltage = nominal(dr.at("inputVoltage"));
        d.outputPower = nominal(dr.at("outputs").at(0).at("power"));
    }
    const json& iv = dr.at("inputVoltage");
    const double vinMax = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    const double vinMin = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    d.inputVoltageMin = vinMin;
    d.inputVoltageMax = vinMax;

    // Stated efficiency: margin in the input current and the parts that carry it. The turns ratio takes none, so the tank runs
    // at the frequency asked for (ABT #2762, #4267).

    const double Vin = d.inputVoltage, Vo = d.outputVoltage;
    const double Iout = d.outputPower / Vo;

    // Rectifier variant (CT default, matching MKF Llc + the equivalence fixture). Selected from the
    // optional config override — no schema change. See Rectifier.hpp / docs/MKF_MIGRATION.md.
    d.rectifierType = parse_rectifier_type(cfg::get_str(d.config, "rectifierType", "centerTapped"),
                                           RectifierType::CenterTapped);
    // Primary bridge topology (MKF LlcBridgeType HALF | FULL). Half-bridge (default, matching the MKF
    // Llc fixture) is a split-cap leg that drives the tank at ±Vin/2 (bridge factor 0.5); full-bridge is a
    // 4-MOSFET primary driving at ±Vin (factor 1.0) — so for the SAME turns ratio it delivers ~2x the output
    // (config.bridgeType, ABT #91).
    d.fullBridge = cfg::full_bridge_selected(d.config);

    // Turns ratio per secondary winding: n = Vo_fha/(Vout+Vd), Vo_fha = k_bridge·Vin_nom. The +Vd
    // compensates the rectifier drop so the settled output (unity gain at fr) meets spec — a 0.85 V
    // DIDEAL drop is ~7% of a 12 V rail but negligible at 48 V (diverges from MKF's Vd=0). Per variant:
    // CT conducts through ONE diode (Vout+Vd); FB stacks TWO (Vout+2Vd); VD's stacked-cap output delivers
    // 2·Vsec_pk so the ratio DOUBLES (n = 2·Vo_fha/(Vout+2Vd)); CD's inductor averaging delivers Vsec_pk/2
    // so the ratio HALVES (n = Vo_fha/(2·(Vout+Vd)) — the dual of VD: double current, half voltage).
    const double Vd = req::rectifier_drop(d.config, Iout);
    // Bridge factor: half-bridge tank sees ±Vin/2 (0.5), full-bridge ±Vin (1.0). The full-bridge default
    // (1.0) doubles Vo_fha, so n doubles to hold the same output spec (ABT #91). Still overridable verbatim.
    const double kBridge = d.fullBridge ? 1.0 : kBridgeFactor;
    const double Vbridge = cfg::get(d.config, "bridgeFactor", kBridge) * Vin;   // Vo_fha
    // The ratios are sized at the NOMINAL input of the range, not at the operating one: the converter is one design at
    // every input voltage and regulates by frequency (ABT #4006).
    const bool ranged = vinMin < vinMax;
    const double vinNom = ranged ? PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::NOMINAL) : Vin;
    const double VbridgeNom = Vbridge * vinNom / Vin;
    auto nForRail = [&](double Vo_i, double Vd_i) -> double {
        switch (d.rectifierType) {
            case RectifierType::FullBridge:     return VbridgeNom / (Vo_i + 2.0 * Vd_i);
            case RectifierType::VoltageDoubler: return 2.0 * VbridgeNom / (Vo_i + 2.0 * Vd_i);
            case RectifierType::CurrentDoubler:
                // CD delivers ~half the winding peak; the REALIZED factor (≈0.465) sits a bit below the ideal 0.5
                // from rectifier conduction + sinusoidal averaging at fr. Documented + config-overridable
                // (cdOutputFactor), in the spirit of the KirchhoffConfig numerical constants.
                return cfg::get(d.config, "cdOutputFactor", 0.465) * VbridgeNom / (Vo_i + Vd_i);
            case RectifierType::CenterTapped:   return VbridgeNom / (Vo_i + Vd_i);
        }
        throw std::runtime_error("Kirchhoff LLC: unreachable rectifier type");
    };
    const double n = nForRail(Vo, Vd);   // the main rail at unity gain, at the nominal input
    // Resonant tank (FHA / Runo Nielsen TDA): Rac = 8n²/π²·Rload, Zr = Q·Rac, fr = √(fmin·fmax),
    // Lr = Zr/(2π·fr), Cr = 1/(2π·fr·Zr), Lm = Ln·Lr.   (MKF Llc::process_design_requirements)
    const double Rload = Vo / Iout;
    // With neither a band nor a resonant frequency stated: the default band's proportions, centred on the requested
    // switching frequency (ABT #4267). With driveAtSwitchingFrequency that frequency is the drive's, not the tank's.
    const bool tuningStated = cfg::has(d.config, "resonantBandMin") || cfg::has(d.config, "resonantBandMax") ||
                              cfg::has(d.config, "resonantFrequency") ||
                              cfg::get_bool(d.config, "driveAtSwitchingFrequency", false);
    const double bandScale = tuningStated ? 1.0 : d.switchingFrequency / std::sqrt(kFmin * kFmax);
    const double bandMin = cfg::get(d.config, "resonantBandMin", kFmin * bandScale);
    const double bandMax = cfg::get(d.config, "resonantBandMax", kFmax * bandScale);
    if (!(bandMin > 0.0) || !(bandMax >= bandMin))
        throw std::invalid_argument("design_llc: the switching-frequency band [" + std::to_string(bandMin) + ", " +
                                    std::to_string(bandMax) + "] Hz is not a band (need 0 < min <= max)");
    // Tank resonance: the caller's resonant frequency when it states one (the wizard's "Resonant frequency",
    // ABT #1503 — it was never forwarded, so the tank always resonated at the band's geometric mean), else the
    // geometric mean of the band.
    double fr = std::sqrt(bandMin * bandMax);
    if (cfg::has(d.config, "resonantFrequency")) {
        fr = cfg::get(d.config, "resonantFrequency", fr);
        if (!(fr > 0.0))
            throw std::invalid_argument("design_llc: config.resonantFrequency must be > 0; got " + std::to_string(fr));
    }
    d.resonantFrequency = fr;
    // Driven at the operating point's switching frequency (MAS operating points state it), that frequency must
    // lie inside the regulation band [resonantBandMin, resonantBandMax].
    if (cfg::get_bool(d.config, "driveAtSwitchingFrequency", false) &&
        (cfg::has(d.config, "resonantBandMin") || cfg::has(d.config, "resonantBandMax"))) {
        const double fmin = cfg::get(d.config, "resonantBandMin", kFmin), fmax = cfg::get(d.config, "resonantBandMax", kFmax);
        if (!(d.switchingFrequency >= fmin && d.switchingFrequency <= fmax))
            throw std::invalid_argument("design_llc: the operating switching frequency " +
                                        std::to_string(d.switchingFrequency) + " Hz lies outside the band [" +
                                        std::to_string(fmin) + ", " + std::to_string(fmax) + "] Hz");
    }
    const auto pinnedLm = req::provided_inductance(dr);
    // della-Pollock resonant tank CO-DESIGN (the closed-loop realize pins Lm to the REALIZED magnetizing
    // inductance of the chosen transformer core — typically larger than the duty-derived Ln·Lr because the
    // core is sized for a saturation margin). Once Lm is fixed it no longer equals Ln·Lr, so the tank is
    // DETUNED: Ln=Lm/Lr drifts, the FHA gain curve shifts, and the regulator is forced far off resonance
    // (high circulating current → poor efficiency, or simply unable to reach target Vout). Re-size the
    // SERIES tank around the pinned Lm to PRESERVE the design Ln AND keep Lr–Cr resonant at fr:
    //   Lr = Lm/Ln,  Cr = 1/((2π·fr)²·Lr).
    // Lr is its OWN freshly-designed magnetic and Cr a near-nominal (role="resonant") sourced cap, so both
    // track the new values; only the pinned transformer is fixed. (No pin → original Q·Rac sizing stands,
    // so the ideal-deck mkf_equivalence path is unchanged.)
    // Advanced flow: an EXPLICIT resonant Lr/Cr pin (desiredResonantInductance/Capacitance) overrides the
    // sizing above — the caller has already chosen the tank (e.g. from a realized MKF magnetic + a catalog
    // cap), so KH honors it verbatim instead of re-deriving from Q·Rac. Lm stays whatever was pinned/derived
    // above; Ln = Lm/Lr then simply reflects the pinned tank (mirrors AdvancedLlc's independent pins).
    d.switchDuty = cfg::get(d.config, "switchDutyFraction", kSwitchDuty);
    d.loadResistance = Rload;
    // CURRENT_DOUBLER output inductors Lo1/Lo2 (each carries Iout/2, ripple cancels at 2·fr): MKF sizing
    // Lo = Vout/(4·fr·ΔI·Iout). Harmless to compute for the other variants (unused).
    d.outputInductance = d.outputVoltage /
        (4.0 * d.resonantFrequency * cfg::ripple_ratio(d.config, 0.30) * Iout);

    // ── Per-output legs (multi-output: N isolated secondaries, ABT #86) ──
    // Every rail hangs off the SAME series Lr–Cr tank + transformer primary (Lm). The per-rail turns ratio
    // uses the identical rectifier-variant formula as the main rail (with that rail's Vout_i, Vd_i), so each
    // secondary reflects to the same primary clamp (the coupled-winding condition that makes multi-output
    // work). outputs[0] reproduces the scalars above byte-for-byte.
    const int wpoDesign = rectifier_windings_per_output(d.rectifierType);   // 2 (CT) | 1 (FB/CD/VD)
    const size_t nOut = dr.at("outputs").size();
    for (size_t i = 0; i < nOut; ++i) {
        LlcOutputLeg leg{};
        const double vSigned = nominal(dr.at("outputs").at(i).at("voltage"));
        leg.voltage  = std::fabs(vSigned);
        leg.polarity = (vSigned < 0) ? -1 : 1;
        if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty())
            leg.power = tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>();
        else
            leg.power = nominal(dr.at("outputs").at(i).at("power"));
        const double iout_i = leg.power / leg.voltage;
        leg.diodeDrop = req::rectifier_drop(d.config, iout_i);
        if (i == 0) {
            leg.outputInductance = d.outputInductance;
        } else {
            leg.outputInductance = leg.voltage /
                (4.0 * d.resonantFrequency * cfg::ripple_ratio(d.config, 0.30) * iout_i);
        }
        leg.loadResistance = leg.voltage / iout_i;
        d.outputs.push_back(leg);
    }

    // Shared tank re-sizing for N reflected loads (ABT #86): each rail reflects Rac_i = 8·n_i²/π²·Rload_i to
    // the primary; the tank sees them in PARALLEL, so size Zr = Q·Rac_total, Rac_total = 1/Σ(1/Rac_i). fr is
    // unchanged, so the tank still resonates at fr. Only applied to the DEFAULT (un-pinned) Q·Rac sizing —
    // a pinned Lm or an advanced Lr/Cr pin already fixes the tank and wins. Guarded on nOut>1 so single
    // output stays byte-identical.
    // The converter built around the main rail's ratio. A pinned one is taken as given; one sized here is rounded for the
    // winding, the tank taking it unrounded, and moves the other unpinned rails' ratios with it.
    const auto pinnedN = req::provided_turns_ratio(dr, 0);
    const bool pinnedTank = pinnedLm || req::provided_resonant_inductance(dr) || req::provided_resonant_capacitance(dr);
    // The load a doubler's winding sees, over the output's (ABT #4090): a voltage doubler's is half the output voltage at
    // twice its current; a current doubler's twice the voltage at half the current.
    const double windingLoad = d.rectifierType == RectifierType::VoltageDoubler ? 0.25
                             : d.rectifierType == RectifierType::CurrentDoubler ? 4.0 : 1.0;
    auto build_around = [&](LlcDesign& s, double ratio) {
        // A single stated frequency leaves nothing to take up the rounding: the ratio is then kept as solved.
        auto wound = [&](double x) { return bandMin < bandMax ? std::round(x * 100.0) / 100.0 : x; };
        s.turnsRatio = pinnedN ? *pinnedN : wound(ratio);
        double conductance = 0.0;   // Σ 1/Rac_i
        for (size_t i = 0; i < s.outputs.size(); ++i) {
            auto& leg = s.outputs[i];
            leg.turnsRatio = i == 0 ? s.turnsRatio
                : req::provided_turns_ratio(dr, wpoDesign * i).value_or(wound(nForRail(leg.voltage, leg.diodeDrop) * ratio / n));
            conductance += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * leg.loadResistance * windingLoad);
        }
        const double Rac = s.outputs.size() > 1 && !pinnedTank ? 1.0 / conductance : (8.0 * ratio * ratio) / (M_PI * M_PI) * Rload * windingLoad;
        const double Zr = cfg::get(d.config, "qualityFactor", kQualityFactor) * Rac, wr = 2.0 * M_PI * fr;
        s.resonantInductance = Zr / wr;
        s.resonantCapacitance = 1.0 / (wr * Zr);
        const double Ln = cfg::get(d.config, "inductanceRatio", kInductanceRatio);
        s.magnetizingInductance = pinnedLm.value_or(Ln * s.resonantInductance);
        if (pinnedLm) {
            s.resonantInductance = *pinnedLm / Ln;
            s.resonantCapacitance = 1.0 / (wr * wr * s.resonantInductance);
        }
        if (const auto pinnedLr = req::provided_resonant_inductance(dr)) s.resonantInductance = *pinnedLr;
        if (const auto pinnedCr = req::provided_resonant_capacitance(dr)) s.resonantCapacitance = *pinnedCr;
    };
    // ── Operating frequency (ABT #1503) ──
    // The LLC regulates by frequency: the main rail needs the tank gain M = n·clamp/Vbridge, and the frequency is the
    // one in the band at which the tank delivers it, solved through the deck's own circuit (ABT #4084; the first-harmonic
    // model it replaces is exact only at the resonance: below it the deck delivered up to 13 % more than designed).
    // One converter for the whole input range (ABT #4006): the unity-gain ratio of the nominal input, moved only as far as
    // the tank needs to regulate every input inside the band; a range no ratio covers is refused. Without a range, with a
    // pinned ratio, or driven at a stated frequency (the output is then a result), the unity-gain ratio is kept.
    namespace AN = Kirchhoff::analytical;
    const bool driveAtFsw = cfg::get_bool(d.config, "driveAtSwitchingFrequency", false);
    auto required_gain = [&](const LlcDesign& s, double bridge) { return s.turnsRatio * llc_clamp(s, s.outputs[0]) / bridge; };
    // One converter (a main-rail ratio) at one input voltage: its tank and regulation branch, kept, since the ratio's
    // choice, the operating point and the capacitor currents ask for the same ones.
    struct Operating { double ratio, vin; LlcDesign design; LlcTank tank; AN::LlcRegulationBranch branch; };
    std::vector<Operating> solved;
    auto operating = [&](double candidate, double vin) -> const Operating& {
        for (const auto& o : solved) if (o.ratio == candidate && o.vin == vin) return o;
        LlcDesign s = d;
        build_around(s, candidate);
        const LlcTank at = llc_tank(s, Vbridge * vin / Vin);
        solved.push_back({candidate, vin, s, at, AN::LlcRegulationBranch(bandMin / at.resonantFrequency, bandMax / at.resonantFrequency,
                                                                       at.loadConductance, at.network)});
        return solved.back();
    };
    double ratio = n;
    if (ranged && !pinnedN && !driveAtFsw) {
        RangeTurnsRatioRequest request{"design_llc", Vo, vinMin, vinNom, vinMax, n,
                                       "unity gain at the nominal " + num(vinNom) + " V"};
        ratio = range_turns_ratio(request, [&](double candidate, double vin) {
            const Operating& o = operating(candidate, vin);
            return TwoSidedRegulationCheck{candidate / o.design.turnsRatio * required_gain(o.design, Vbridge * vin / Vin),
                                           o.branch.gains()};
        });
    }
    // One stated frequency: only the ratio sets the output, so it is the one whose tank gives the voltage there.
    constexpr double kRatioTolerance = 1e-6;   // finer than a winding can be made
    const bool singleFrequency = !(bandMin < bandMax) && !pinnedN && !driveAtFsw && !ranged;
    if (singleFrequency)
        for (int it = 0; it < 20; ++it) {
            const Operating& o = operating(ratio, Vin);
            const auto reached = o.branch.gains();
            if (!reached) break;
            const double next = ratio * reached->maximum / required_gain(o.design, Vbridge);
            const bool done = std::abs(next - ratio) <= kRatioTolerance * ratio;
            if (done) break;
            ratio = next;
        }
    build_around(d, ratio);
    const LlcTank tank = llc_tank(d, Vbridge);
    std::optional<AN::SrcExactTank> operatingTank;
    if (driveAtFsw) {
        // Explicit open-loop request ("I know the design I want", ABT #1539): drive the tank at exactly the
        // requested frequency. The output voltage is then a RESULT of the tank gain there, not the target: the
        // embedded excitations, the stresses and the TAS outputs all carry the rail the tank delivers into the
        // design load (the load resistance is kept; the power follows V²/R). No re-solve and no throw for missing the
        // target; only a non-physical point (capacitive tank input, or a rail that cannot be positive) throws.
        d.operatingFrequency = d.switchingFrequency;
        const double at = d.operatingFrequency / tank.resonantFrequency;
        const auto point = AN::llc_exact_tank(at, tank.loadConductance, tank.network);
        if (!(point.initialCurrent < 0.0))
            throw std::invalid_argument(
                "design_llc: driven at " + num(d.operatingFrequency) + " Hz the tank input is capacitive (Lm " +
                num(d.magnetizingInductance) + " H, Lr " + num(d.resonantInductance) + " H, Cr " +
                num(d.resonantCapacitance) + " F, reflected load " + num(tank.impedance / tank.loadConductance) +
                " ohm): the bridge loses ZVS. Raise the operating frequency");
        const double M = point.gain;
        operatingTank = point;
        d.requiredGain = M;
        // The rail each secondary delivers at gain M: its winding is clamped at M·Vbridge/n_i.
        for (size_t i = 0; i < d.outputs.size(); ++i) {
            auto& leg = d.outputs[i];
            const double drop = llc_clamp(d, leg) - llc_winding_terminal(d, leg).first;
            const double delivered = (d.rectifierType == RectifierType::VoltageDoubler ? 2.0 : 1.0) *
                                     (M * Vbridge / leg.turnsRatio - drop);
            if (!(delivered > 0.0))
                throw std::invalid_argument(
                    "design_llc: driven at " + num(d.operatingFrequency) + " Hz the tank gain is " + num(M) +
                    ", which leaves output " + std::to_string(i + 1) + " (turns ratio " + num(leg.turnsRatio) +
                    ") no positive voltage above its rectifier drop");
            leg.voltage = delivered;
            leg.power = delivered * delivered / leg.loadResistance;
        }
        d.outputVoltage = d.outputs.at(0).voltage;
        d.outputPower = d.outputs.at(0).power;
    } else {
        d.requiredGain = required_gain(d, Vbridge);
        const auto& branch = operating(ratio, Vin).branch;
        operatingTank = branch.at_gain(d.requiredGain);
        if (const auto only = branch.lowest(); !operatingTank && singleFrequency && only &&
                                               std::abs(only->gain - d.requiredGain) <= kRatioTolerance * d.requiredGain)
            operatingTank = only;
        if (!operatingTank) {
            const auto reached = branch.gains();
            throw std::invalid_argument(
                std::string("design_llc: the ") + (pinnedN ? "pinned " : "") + "turns ratio " + num(d.turnsRatio) + " cannot deliver " +
                num(Vo) + " V from " + num(Vin) + " V (" + (d.fullBridge ? "full" : "half") + "-bridge primary): it needs a tank gain of " +
                num(d.requiredGain) + ", but the tank over the switching band [" + num(bandMin) + ", " + num(bandMax) + "] Hz " +
                (reached ? "only reaches [" + num(reached->minimum) + ", " + num(reached->maximum) + "]"
                         : std::string("has a capacitive input at the band's top")) +
                " (Lm " + num(d.magnetizingInductance) + " H, Lr " + num(d.resonantInductance) + " H, Cr " +
                num(d.resonantCapacitance) + " F, reflected load " + num(tank.impedance / tank.loadConductance) +
                " ohm). A turns ratio of " + num(n * Vin / vinNom) + " gives the output at the tank resonance (" + num(fr) + " Hz)");
        }
        d.operatingFrequency = operatingTank->frequencyRatio * tank.resonantFrequency;
    }
    // Output capacitors, at the lowest frequency this converter runs at: the band's lower end, or the one it is driven
    // at. A current doubler's come after its inductors, whose ripples cancel only while the two halves are equal: one
    // inductor's ripple. Pinned (config.outputCapacitance, one value per output): as given.
    const double lowestFrequency = std::min({bandMin, d.operatingFrequency, d.resonantFrequency});
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "LLC");
    // What a rectified output's capacitor carries, per ampere of load: the tank's current less the magnetizing one, less
    // its mean, at the worst input voltage of the range. And the time for which one ampere would move the charge it takes
    // in while that is positive: the magnetizing current makes the pulses sharper than the half sines of the tank.
    // From the same tanks, the resonant capacitor's peak voltage at the worst input.
    CapacitorCurrent perAmpere{};
    double chargeTime = 0.0;
    {
        d.resonantCapacitorPeakVoltage = operatingTank->capacitorPeak * Vbridge / d.efficiency;
        RectifiedRipple ripple = rectified_ripple(*operatingTank, tank.resonantFrequency);
        if (!driveAtFsw)
            for (double vin : {vinMin, vinMax}) {
                if (vin == Vin) continue;
                const auto at = operating(ratio, vin).branch.at_gain(required_gain(d, Vbridge * vin / Vin));
                if (!at) continue;   // refused when run there
                ripple = worst_of(ripple, rectified_ripple(*at, tank.resonantFrequency));
                d.resonantCapacitorPeakVoltage = std::max(d.resonantCapacitorPeakVoltage, at->capacitorPeak * Vbridge * vin / Vin / d.efficiency);
            }
        perAmpere = ripple.perAmpere;
        chargeTime = ripple.chargeTime;
    }
    for (size_t i = 0; i < d.outputs.size(); ++i) {
        auto& leg = d.outputs[i];
        leg.outputCapacitorCurrent = d.rectifierType == RectifierType::CurrentDoubler
            ? inductor_fed(leg.voltage / (2.0 * lowestFrequency * leg.outputInductance))
            : CapacitorCurrent{perAmpere.rms * leg.voltage / leg.loadResistance, perAmpere.peakToPeak * leg.voltage / leg.loadResistance};
        leg.outputCapacitance = pinnedCout ? (*pinnedCout)[i]
            : d.rectifierType == RectifierType::CurrentDoubler
                ? cfg::capacitance_for_ripple_current(d.config, leg.voltage / (2.0 * lowestFrequency * leg.outputInductance),
                                                      lowestFrequency, leg.voltage)
                : std::max(cfg::capacitance_for_resonant_pulses(d.config, leg.voltage / leg.loadResistance, lowestFrequency,
                                                                d.resonantFrequency, leg.voltage),
                           cfg::capacitance_for_unfed_time(d.config, leg.voltage / leg.loadResistance, chargeTime, leg.voltage));
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    return d;
}

json build_llc_tas(const LlcDesign& d) {
    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const char* p, const char* type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const char* p, const char* r, const char* type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    // Bare seeds (no designRequirements). Body diodes (anti-parallel to a FET) use these as-is — the HS
    // fill DEFERS a requirement-less diode as a FET body diode. REAL switches/rectifiers take a `req`.
    auto diode  = [&]() { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = req::body_diode(d.inputVoltage, d.outputPower / d.inputVoltage); return j; };
    auto mosfetReq = [](const json& r) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = r; return j; };
    auto diodeReq  = [](const json& r) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = r; return j; };

    const double n = d.turnsRatio;

    // --- resonant-tank stresses: the exact tank solution (ABT #4084), the one analytical_llc emits the transformer's
    // windings from, so the ratings, the windings and the deck describe one current. The bridge presents a ±Vdrive square
    // (Vdrive = Vin/2 half-bridge, Vin full-bridge, ABT #91). Evaluated at the frequency design_llc settled.
    namespace AN = Kirchhoff::analytical;
    const double fr   = d.operatingFrequency, Tfr = 1.0 / fr;
    const double Vdrive = d.fullBridge ? d.inputVoltage : d.inputVoltage / 2.0;   // bridge-leg amplitude
    const double Iout = d.outputPower / d.outputVoltage;
    const LlcTank tankCircuit = llc_tank(d, Vdrive);
    const AN::SrcExactTank tank = AN::llc_exact_tank(fr / tankCircuit.resonantFrequency, tankCircuit.loadConductance, tankCircuit.network);
    const double ItankRms  = tank.currentRms() * Vdrive / tankCircuit.impedance / d.efficiency;   // primary winding current, with its margin
    const double ItankPk   = tank.currentPeak() * Vdrive / tankCircuit.impedance / d.efficiency;
    const double ItankPkPk = 2.0 * ItankPk;
    const int wpo = rectifier_windings_per_output(d.rectifierType);  // 2 (CT) | 1 (FB/CD/VD)
    // Secondary rectifier current peak: a rectified half-sine of the reflected tank current, pk=(π/2)·Iout
    // (same for every rectifier variant — only the diode reverse-block level and winding count differ, both
    // handled elsewhere). Feeds the output-diode rating below.
    const double IsecPk = (M_PI / 2.0) * Iout;
    // Resonant-inductor winding voltage (sinusoidal at fr): i·Zr, Zr=2π·fr·Lr. The TRANSFORMER winding
    // voltages come from the embedded analytical-LLC excitations below, not from an inline reflected-clamp
    // calc, so no vPri/vSec stresses are computed here.
    // Integrated: the whole resonant inductance is the transformer's leakage, and the separate part is folded out below.
    const bool integrated = cfg::get_bool(d.config, "integratedResonantInductor", false);
    const auto transformer = integrated ? commutation::ResonantTransformer{0.0, d.resonantInductance, d.resonantInductance}
        : commutation::resonant_transformer(d.config, d.magnetizingInductance, d.resonantInductance, kTransformerCoupling, "build_llc_tas: ");
    const double Zr     = 2.0 * M_PI * fr * transformer.separateInductance;
    const double vLrPk  = ItankPk * Zr, vLrRms = vLrPk / std::sqrt(2.0), vLrPkPk = 2.0 * vLrPk;

    // --- semiconductor requirements (sourceable) ---
    // Primary half-bridge MOSFETs Q1/Q2 each block the full bus Vin when off and carry the resonant
    // tank current (peak ItankPk, rms ItankRms — the same primary current that drives the magnetic).
    const double ratedVdsQ = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOnQ  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (ItankRms * ItankRms);
    const json reqQ = req::mosfet("mainSwitch", ratedVdsQ, ItankPk, maxRdsOnQ);
    // Center-tapped rectifier diodes D1/D2: each non-conducting half is reverse-biased to ~2·Vout (its own
    // Vout plus the conducting half's Vout), and conducts a rectified half-sine of the reflected tank
    // current (peak IsecPk, avg current Iout). NOT a body diode — an independent output rectifier.
    const double ratedVrD = 2.0 * d.outputVoltage / cfg::v_derate_diode(d.config);
    const json reqD = req::diode(ratedVrD, IsecPk, req::rectifier_drop(d.config, d.outputPower / d.outputVoltage));

    json cr; cr["capacitor"] = json::object();
    cr["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.resonantCapacitance;
    cr["inputs"]["designRequirements"]["ratedVoltage"] = d.resonantCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config);
    cr["inputs"]["designRequirements"]["minimumRippleCurrent"] = ItankRms;
    // RESONANT cap: its value sets the tank frequency, so it must be sourced CLOSE to nominal — the
    // default fill treats capacitance as a ripple MINIMUM and oversizes up to 2x, which detuned the LLC
    // tank (6.7nF design -> 12nF sourced -> fr 126->105kHz -> 0V output). role=resonant tells the HS
    // fill to pick the NEAREST value, not oversize (abt #54).
    cr["inputs"]["designRequirements"]["role"] = "resonant";

    // Resonant inductor Lr: its OWN single-winding magnetic (carries the full sinusoidal tank current).
    json lr; lr["magnetic"] = json::object();
    lr["inputs"] = req::magnetic_inputs(transformer.separateInductance, 0.2, /*single winding*/ {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("sinusoidal", fr, ItankPk, ItankRms, 0.0, ItankPkPk, std::nullopt,
                                    vLrPk, vLrRms, 0.0, vLrPkPk)});

    // Transformer: primary Lpri = Lm; CT has TWO secondary half-windings per output (turnsRatios=[n,n,…]),
    // the single-winding variants (FB/CD/VD) ONE ([n,…]). K=0.999 (MKF). windings = primary + wpo·nOut
    // secondaries. Multi-output (ABT #86): rail i's windings reuse isolationSide ordinal 1+i (CT halves
    // share a centre tap). Single-output produces exactly [n]/[n,n] + [primary,secondary(,secondary)].
    const size_t nOut = d.outputs.size();
    std::vector<std::string> isoSides{"primary"};
    std::vector<double> turnsRatios;
    for (size_t i = 0; i < nOut; ++i) {
        const std::string side = req::isolation_side(1 + i);
        for (int w = 0; w < wpo; ++w) { isoSides.push_back(side); turnsRatios.push_back(d.outputs[i].turnsRatio); }
    }
    // Transformer (T1) EMBEDDED excitations from the same exact tank solution (analytical_llc). bridgeVoltageFactor = 0.5
    // half-bridge | 1.0 full-bridge (ABT #91), at the operating frequency.
    const AN::SrcRectifier rect = (d.rectifierType == RectifierType::CenterTapped)
                                  ? AN::SrcRectifier::CENTER_TAPPED : AN::SrcRectifier::FULL_BRIDGE;
    // analytical_llc's turnsRatios/V/I are PER OUTPUT; the CENTER_TAPPED rectifier splits each into two
    // secondary half-windings internally.
    std::vector<double> vEmbeds, iEmbeds, nEmbeds;
    for (const auto& leg : d.outputs) {
        const auto [vE, iE] = llc_winding_terminal(d, leg);
        vEmbeds.push_back(vE); iEmbeds.push_back(iE); nEmbeds.push_back(leg.turnsRatio);
    }
    const MAS::OperatingPoint aopT1 = AN::analytical_llc(d.inputVoltage, vEmbeds, iEmbeds, nEmbeds, fr,
                                                         d.magnetizingInductance, d.resonantInductance,
                                                         d.resonantCapacitance, d.fullBridge ? 1.0 : 0.5, rect, llc_tank_circuit(d),
                                                         d.efficiency);
    const std::vector<json> windings = AN::excitations_processed(aopT1, "T1");
    json t1; t1["magnetic"] = json::object();
    t1["inputs"] = req::magnetic_inputs(d.magnetizingInductance, 0.1, turnsRatios, isoSides,
        std::nullopt, 25.0, windings);
    req::set_insulation_requirement(t1["inputs"], d.isolationVoltage, d.config);
    // One leakage entry PER SECONDARY winding (ABT #172): the CIAS emitter maps entry i to secondary i+1 and takes a missing
    // one as near-ideal, which made a centre tap's halves unequal. MAS llcResonant.integratedResonantInductor: the
    // transformer realises Lr; else it may have up to Lr, and the separate inductor is what its leakage leaves (ABT #4227).
    if (integrated) req::set_leakage_requirement(t1["inputs"], std::vector<double>(turnsRatios.size(), transformer.leakage), "nominal");
    else req::set_leakage_requirement(t1["inputs"], turnsRatios.size(), transformer.leakage, d.resonantInductance);

    // Bus split caps (establish the Vbus/2 midpoint the tank returns to).
    auto busCap = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::get(d.config, "busSplitCap", kBusSplitCap);
        c["inputs"]["designRequirements"]["ratedVoltage"] = (0.5 * d.inputVoltageMax +
            0.5 * d.resonantCapacitance * d.resonantCapacitorPeakVoltage / cfg::get(d.config, "busSplitCap", kBusSplitCap)) / cfg::v_derate_capacitor(d.config);   // half the bus, moved by half the tank capacitor's charge
        // each takes half of the tank current, one way and the other
        req::state_capacitor_current(c["inputs"]["designRequirements"], {0.5 * ItankRms, ItankPk}, 0.5 * d.inputVoltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
        return c; };

    json cout; cout["capacitor"] = json::object();
    cout["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cout["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cout["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Rectifier-diode RC snubbers: a SERIES RC (100 Ω + 100 pF) across each snubbed diode, as the CLLC / CLLLC decks
    // carry theirs. MKF's LLC deck put the 100 Ω directly ACROSS the diode, in parallel with the 100 pF: that loaded
    // the secondary with a resistor on every half cycle (6.2 W of 135 W entering T1 on the nrmse_gate design) and
    // distorted the tank current away from the circuit it models (ABT #2721; the SRC deck had the same defect,
    // ABT #2179). Without any R the deck does not converge, so the series R stays as the damper.
    auto snubC = [&](double vSwing) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::rectifier_snubber_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = vSwing / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c); return c; };   // rectifier dV/dt aid — tagged for the real strip (ABT #96)
    // vSwing: the snubbed diode's voltage step (its reverse voltage): 2·Vrail centre-tapped, Vrail full bridge.
    auto snubR = [&](double vSwing) { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::snubber_res(d.config);
        // Series RC: each diode transition (two per period) charges or discharges C through R by vSwing, and R
        // dissipates ½·C·vSwing² per transition: P = C·vSwing²·f.
        dr["powerRating"] = cfg::rectifier_snubber_cap(d.config) * vSwing * vSwing * fr;
        dr["role"] = "snubber"; cfg::mark_numerical_aid(c); return c; };   // RC-snubber R paired with snubC — tagged (ABT #96)
    // Cap-divider BALANCING resistors. The bus-split midpoint msplit (Chi/Clo junction, = Vbus/2)
    // otherwise has NO DC path — only the two caps (open at DC) and the transformer primary inductor —
    // so ngspice's MNA matrix is SINGULAR at that node ("singular matrix: check node msplit"). At the
    // design fsw it recovers, but at other frequencies the floating midpoint produces garbage Vout
    // (e.g. 139 V), so the regulator never converges (abt #54). Two equal high-value balancing
    // resistors give msplit a DC reference at exactly Vbus/2 without disturbing the AC operation.
    auto balR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = 100000.0;   // 100 kΩ: negligible loss (V²/R ≈ mW), defines msplit
        dr["powerRating"] = 0.5;
        dr["role"] = "bleed"; return c; };   // RAS has no "balancing" role: a split-cap bleeder (ABT #1674)
    // Half-bridge switching-node numerical dV/dt snubber (Csw -> stripped when the FET carries real Coss).
    // The IDEAL switch slews sw_node infinitely fast; at off-unity gain (e.g. 400->48, Ln/Q put the tank
    // far from the drive) ngspice can't resolve the edge and aborts ("Timestep too small ... node sw_node")
    // — the rectifier snubber alone doesn't reach the primary node. A small cap to ground mimics Coss and
    // makes the ideal deck converge across operating points (100 pF lands Vout within <0.1% of the MKF
    // reference). Named Csw* so the assembler drops it once a real FET's Coss (>= this cap) does the
    // limiting physically, leaving the DATASHEET/MKF_MODEL deck untouched (abt #54).
    auto swSnub = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = 100e-12;
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltageMax / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c); return c; };   // sw-node dV/dt aid — tagged for the real strip (ABT #96)
    // CURRENT_DOUBLER output inductor: a single-winding magnetic carrying Iout/2 DC with 2·fr ripple
    // (the two inductors' ripples cancel at the output). Lo = d.outputInductance (sized in design_llc).
    auto outInductor = [&]() { json m; m["magnetic"] = json::object();
        const double Idc = Iout / 2.0, Irip = cfg::ripple_ratio(d.config, 0.30) * Idc;
        m["inputs"] = req::magnetic_inputs(d.outputInductance, 0.3, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", 2.0 * fr, Idc + Irip / 2.0, Idc, Idc, Irip, std::nullopt,
                                    d.outputVoltage, d.outputVoltage / std::sqrt(2.0), 0.0, 2.0 * d.outputVoltage)});
        return m; };
    // VOLTAGE_DOUBLER stacked output cap: two in series across the output, each holds ~Vout/2. Sized
    // 2·Cout so the series pair ≈ the nominal output filter; rated > Vout/2 with margin.
    auto vdCap = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = 2.0 * d.outputCapacitance;
        c["inputs"]["designRequirements"]["ratedVoltage"] = 0.5 * d.outputVoltage / cfg::v_derate_capacitor(d.config);
        // Each is charged by one half-sine pulse per period, which carries the load current's charge.
        const double pulses = std::max(d.operatingFrequency, d.resonantFrequency) / d.operatingFrequency;
        const double pulsePeak = M_PI * pulses * Iout;
        req::state_capacitor_current(c["inputs"]["designRequirements"], pulse_fed(0.5 * pulsePeak / std::sqrt(pulses), pulsePeak, Iout), 0.5 * d.outputVoltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
        return c; };
    // VOLTAGE_DOUBLER midpoint balancing R: defines the cap-stack midpoint vout_mid at DC (otherwise it
    // floats on the two caps + the secondary winding → singular node, same failure mode as msplit, abt #54).
    auto vdBalR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = 100000.0; dr["powerRating"] = 0.5; dr["role"] = "bleed"; return c; };
    // CURRENT_DOUBLER loop-breaker R: the secondary winding + Lo1 + Lo2 form an all-inductor loop whose
    // mesh current is undefined at DC → ngspice "singular matrix". A tiny series resistance (a fraction
    // of the reflected load, ~mΩ) in one output-inductor leg breaks it without dissipating (abt #33-style).
    auto loopBreakR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::loop_breaker_res(d.config, d.loadResistance);
        dr["powerRating"] = 0.25; return c; };   // no RAS role fits a loop breaker; role is optional (ABT #1674)

    json cell; cell["name"] = "llc-cell";
    // Cell ports: vin/gnd/vout/g1/g2 for the main rail; extra isolated rails append a vout<i> port below.
    // sgnd is the isolated secondary return (ABT #778)
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1"), port("g2")};

    // Primary side: series resonant tank + either a split-cap half-bridge or a 4-MOSFET full bridge
    // (config.bridgeType, ABT #91). Identical secondary rectifier for both. NOTE: the resonant deck is
    // numerically fragile (abt #54) — ngspice's operating point is sensitive to element/node order, so the
    // half-bridge branch + the CT rectifier below reproduce the original card ORDER exactly (Csw1 between Cout
    // and the snubbers; gate nets last) to stay on the validated solution.
    std::vector<json> comps;
    std::vector<json> conns;
    std::vector<json> gndPrimary;
    if (!d.fullBridge) {
        // Half-bridge: Q1 (vbus->sw), Q2 (sw->gnd) complementary; Dq1/Dq2 are the ZVS body diodes; the split
        // caps Chi/Clo set the midpoint msplit (= Vbus/2) the tank returns to: sw_node -> Cr -> Lr -> Lpri(=Lm)
        // -> msplit. Csw1 (the sw-node dV/dt snubber) is declared with the rectifier below (card order).
        comps = {
            comp("Q1", mosfetReq(reqQ)), comp("Q2", mosfetReq(reqQ)),
            comp("Dq1", diode()), comp("Dq2", diode()),   // Dq1/Dq2 = Q1/Q2 body diodes -> bare seed (deferred)
            comp("Chi", busCap()), comp("Clo", busCap()),
            comp("Rbal_hi", balR()), comp("Rbal_lo", balR()),   // define the bus-split midpoint at DC (abt #54)
            comp("Cr", cr), comp("Lr", lr), comp("T1", t1)};
        conns = {
            conn("vin_net",  {pin("Q1", "drain"), pin("Dq1", "cathode"), pin("Chi", "1"),
                              pin("Rbal_hi", "1"), prt("vin")}),
            conn("sw_node",  {pin("Q1", "source"), pin("Q2", "drain"),
                              pin("Dq1", "anode"), pin("Dq2", "cathode"), pin("Cr", "1"), pin("Csw1", "1")}),
            conn("msplit",   {pin("Chi", "2"), pin("Clo", "1"), pin("T1", "primary_end"),
                              pin("Rbal_hi", "2"), pin("Rbal_lo", "1")}),
            conn("cr_mid",   {pin("Cr", "2"), pin("Lr", "primary_start")}),
            conn("pri_top",  {pin("Lr", "primary_end"), pin("T1", "primary_start")})};
        gndPrimary = {pin("Q2", "source"), pin("Dq2", "anode"), pin("Clo", "2"),
                      pin("Rbal_lo", "2"), pin("Csw1", "2")};
    } else {
        // Full bridge (ABT #91): 4 MOSFETs Q1..Q4 + ZVS body diodes drive the tank at ±Vin between the two leg
        // midpoints node_a/node_b — no split cap. Diagonal pairs (Q1,Q4) and (Q2,Q3) switch together, so the tank sees
        // +Vin then −Vin (bridge factor 1.0). Tank: node_a -> Cr -> Lr -> Lpri(=Lm) -> node_b. Each switching
        // node carries its own numerical dV/dt snubber: Csw1 on node_a (declared with the rectifier below to
        // keep the shared card order), Csw2 on node_b (declared here).
        comps = {
            comp("Q1", mosfetReq(reqQ)), comp("Q2", mosfetReq(reqQ)),
            comp("Q3", mosfetReq(reqQ)), comp("Q4", mosfetReq(reqQ)),
            comp("Dq1", diode()), comp("Dq2", diode()), comp("Dq3", diode()), comp("Dq4", diode()),
            comp("Csw2", swSnub()),
            comp("Cr", cr), comp("Lr", lr), comp("T1", t1)};
        conns = {
            conn("vin_net",  {pin("Q1", "drain"), pin("Q3", "drain"),
                              pin("Dq1", "cathode"), pin("Dq3", "cathode"), prt("vin")}),
            conn("node_a",   {pin("Q1", "source"), pin("Q2", "drain"),
                              pin("Dq1", "anode"), pin("Dq2", "cathode"), pin("Cr", "1"), pin("Csw1", "1")}),
            conn("node_b",   {pin("Q3", "source"), pin("Q4", "drain"),
                              pin("Dq3", "anode"), pin("Dq4", "cathode"), pin("T1", "primary_end"),
                              pin("Csw2", "1")}),
            conn("cr_mid",   {pin("Cr", "2"), pin("Lr", "primary_start")}),
            conn("pri_top",  {pin("Lr", "primary_end"), pin("T1", "primary_start")})};
        gndPrimary = {pin("Q2", "source"), pin("Dq2", "anode"), pin("Q4", "source"), pin("Dq4", "anode"),
                      pin("Csw1", "2"), pin("Csw2", "2")};
    }

    if (cfg::get_bool(d.config, "integratedResonantInductor", false))
        req::fold_series_inductor(comps, conns, "Lr");   // realised as T1's leakage (set above)

    // --- secondary rectifier (per variant; see Rectifier.hpp) ---
    // Shared ground-return endpoints: primary side first, then each rail appends its own returns; pushed as
    // ONE gnd_net after the extra-rail loop (prt("gnd") last). Single-output reproduces the original
    // [gndPrimary…, rail-0 returns, gnd] byte-for-byte (no extra rails append anything).
    std::vector<json> gndEps = gndPrimary;
    // Primary return and secondary return are DIFFERENT nodes (ABT #778): one gnd_net put both
    // sides of T1 on a single net, so the isolation the drawing shows was absent from the netlist.
    std::vector<json> sgndEps;
    std::vector<json> railEps, secGndEps;
    // Rail polarity (ABT #904). Unlike the buck-derived topologies (forward family, push-pull), a
    // capacitor-output rectifier has no output inductor: its centre tap / return IS the symmetry
    // point, so the mirror is done by REVERSING the rectifier diodes rather than by relabelling the
    // output terminals. (Relabelling here makes the deck diverge; reversing gives an exact mirror —
    // measured +11.9548 V -> -11.9548 V on the LLC centre-tapped reference point.)
    const bool negativeRail = (d.outputs[0].polarity < 0);
    const char* rA = negativeRail ? "cathode" : "anode";    // diode end facing the winding
    const char* rK = negativeRail ? "anode"   : "cathode";  // diode end facing the rail
    if (negativeRail && (d.rectifierType == RectifierType::CurrentDoubler ||
                         d.rectifierType == RectifierType::VoltageDoubler)) {
        throw std::invalid_argument(
            "Kirchhoff LLC: a negative output rail is only supported for the centerTapped and fullBridge "
            "rectifiers. The current/voltage-doubler variants add output inductors / a capacitor "
            "stack, whose mirror is not the same transformation and has not been verified — refusing "
            "rather than emitting a deck that would silently regulate to the wrong polarity.");
    }
    switch (d.rectifierType) {
    case RectifierType::CenterTapped: {
        // Two half-windings -> 2 diodes -> vout; secondary CT = gnd. Series RC snubber across each diode
        // (winding -> Rsn -> rc_sn_mid -> Csn -> vout). Card order: [D1,D2,Cout], Csw1, [Rsn1,Csn1,Rsn2,Csn2].
        comps.insert(comps.end(), {comp("D1", diodeReq(reqD)), comp("D2", diodeReq(reqD)), comp("Cout", cout),
            comp("Csw1", swSnub()),   // half-bridge sw_node dV/dt snubber (stripped when Coss is real)
            comp("Rsn1", snubR(2.0 * d.outputVoltage)), comp("Csn1", snubC(2.0 * d.outputVoltage)),
            comp("Rsn2", snubR(2.0 * d.outputVoltage)), comp("Csn2", snubC(2.0 * d.outputVoltage))});
        conns.push_back(conn("sec_top", {pin("T1", "secondary1_start"), pin("D1", rA), pin("Rsn1", "1")}));
        conns.push_back(conn("sec_bot", {pin("T1", "secondary2_end"), pin("D2", rA), pin("Rsn2", "1")}));
        conns.push_back(conn("rc_sn1_mid", {pin("Rsn1", "2"), pin("Csn1", "1")}));
        conns.push_back(conn("rc_sn2_mid", {pin("Rsn2", "2"), pin("Csn2", "1")}));
        railEps = {pin("D1", rK), pin("D2", rK), pin("Csn1", "2"), pin("Csn2", "2"), pin("Cout", "1")};
        secGndEps = {pin("T1", "secondary1_end"), pin("T1", "secondary2_start"), pin("Cout", "2")};
        break; }
    case RectifierType::FullBridge: {
        // One secondary winding (sec_a=secondary1_start, sec_b=secondary1_end) into a 4-diode bridge:
        // DH1/DH2 cathodes = vout, DL1/DL2 anodes = gnd; sec_a between DH1/DL1, sec_b between DH2/DL2.
        comps.insert(comps.end(), {comp("DH1", diodeReq(reqD)), comp("DH2", diodeReq(reqD)),
            comp("DL1", diodeReq(reqD)), comp("DL2", diodeReq(reqD)), comp("Cout", cout),
            comp("Csw1", swSnub()),
            comp("Rsn1", snubR(d.outputVoltage)), comp("Csn1", snubC(d.outputVoltage)), comp("Rsn2", snubR(d.outputVoltage)),
            comp("Csn2", snubC(d.outputVoltage)), comp("Rsn3", snubR(d.outputVoltage)), comp("Csn3", snubC(d.outputVoltage)),
            comp("Rsn4", snubR(d.outputVoltage)), comp("Csn4", snubC(d.outputVoltage))});
        // The LOW-side pair is the mirror of the high-side pair, so it uses the
        // aliases the other way round: a bridge's return diode conducts GROUND ->
        // winding, which puts its winding-facing end at rK and its ground-facing
        // end at rA. Written with rA on the winding (copied from the DH lines just
        // above) both DL diodes point winding -> ground instead, and every positive
        // half-cycle is shorted to ground through one of them: the output never
        // charges. That is what it did — Vout settled at -0.07 V, one diode drop
        // below ground, at an efficiency of 8e-05.
        // A series RC across EVERY bridge diode (winding -> Rsn -> rc_snN_mid -> Csn -> rail / ground): Rsn1/Rsn2
        // across DH1/DH2, Rsn3/Rsn4 across DL1/DL2. With one across DH1 only, sec_b had no finite dV/dt while the
        // bridge was off and the run died at 0.36 ms ("Timestep too small", pri_top); one RC across the winding
        // (sec_a - sec_b, the CLLC placement) leaves the winding's common mode floating and died at 0.7 ns (ABT #2721).
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_start"), pin("DH1", rA),
                                       pin("DL1", rK), pin("Rsn1", "1"), pin("Rsn3", "1")}));
        conns.push_back(conn("sec_b", {pin("T1", "secondary1_end"), pin("DH2", rA),
                                       pin("DL2", rK), pin("Rsn2", "1"), pin("Rsn4", "1")}));
        conns.push_back(conn("rc_sn1_mid", {pin("Rsn1", "2"), pin("Csn1", "1")}));   // series RC across DH1
        conns.push_back(conn("rc_sn2_mid", {pin("Rsn2", "2"), pin("Csn2", "1")}));   // across DH2
        conns.push_back(conn("rc_sn3_mid", {pin("Rsn3", "2"), pin("Csn3", "1")}));   // across DL1
        conns.push_back(conn("rc_sn4_mid", {pin("Rsn4", "2"), pin("Csn4", "1")}));   // across DL2
        railEps = {pin("DH1", rK), pin("DH2", rK), pin("Csn1", "2"), pin("Csn2", "2"), pin("Cout", "1")};
        secGndEps = {pin("DL1", rA), pin("DL2", rA), pin("Csn3", "2"), pin("Csn4", "2"), pin("Cout", "2")};
        break; }
    case RectifierType::CurrentDoubler: {
        // One winding -> 2 catch diodes (cathode at each winding end, anode at gnd) + 2 output inductors
        // Lo1 (node_a -> vout), Lo2 (node_b -> vout). When node_a is driven high, Lo1 delivers and Lo2
        // freewheels through D2 (gnd -> node_b); roles swap each half. Each Lo carries Iout/2.
        comps.insert(comps.end(), {comp("D1", diodeReq(reqD)), comp("D2", diodeReq(reqD)),
            comp("Lo1", outInductor()), comp("Lo2", outInductor()), comp("Rlb", loopBreakR()),
            comp("Cout", cout), comp("Csw1", swSnub())});
        conns.push_back(conn("node_a", {pin("T1", "secondary1_start"), pin("D1", rK),
                                        pin("Lo1", "primary_start")}));
        conns.push_back(conn("node_b", {pin("T1", "secondary1_end"), pin("D2", rK),
                                        pin("Lo2", "primary_start")}));
        // Rlb (tiny) sits between Lo2's output and vout to break the winding+Lo1+Lo2 all-inductor loop.
        conns.push_back(conn("lo2_out", {pin("Lo2", "primary_end"), pin("Rlb", "1")}));
        railEps = {pin("Lo1", "primary_end"), pin("Rlb", "2"), pin("Cout", "1")};
        secGndEps = {pin("D1", rA), pin("D2", rA), pin("Cout", "2")};
        break; }
    case RectifierType::VoltageDoubler: {
        // One winding: end A = the diode junction (Dh.anode / Dl.cathode), end B = the cap-stack midpoint
        // vout_mid. Dh charges Cohi (vout -> vout_mid) on the positive half, Dl charges Colo (vout_mid ->
        // gnd) on the negative half; the load sees the full stack (vout -> gnd, ~2·Vsec_pk, n is doubled).
        comps.insert(comps.end(), {comp("Dh", diodeReq(reqD)), comp("Dl", diodeReq(reqD)),
            comp("Cohi", vdCap()), comp("Colo", vdCap()),
            comp("Rvd_hi", vdBalR()), comp("Rvd_lo", vdBalR()), comp("Csw1", swSnub())});
        conns.push_back(conn("node_a", {pin("T1", "secondary1_start"), pin("Dh", "anode"),
                                        pin("Dl", "cathode")}));
        conns.push_back(conn("vout_mid", {pin("T1", "secondary1_end"), pin("Cohi", "2"),
                          pin("Colo", "1"), pin("Rvd_hi", "2"), pin("Rvd_lo", "1")}));
        railEps = {pin("Dh", "cathode"), pin("Cohi", "1"), pin("Rvd_hi", "1")};
        secGndEps = {pin("Dl", "anode"), pin("Colo", "2"), pin("Rvd_lo", "2")};
        break; }
    }

    // Rail polarity (ABT #904): a NEGATIVE rail is the same rectifier with its two output terminals
    // relabelled — what was the rail becomes secondary ground and vice versa. Nothing is reversed, so
    // every variant above (including the doublers) mirrors correctly without variant-specific code.
    railEps.push_back(prt("vout"));
    conns.push_back(conn("vout_net", railEps));
    sgndEps.insert(sgndEps.end(), secGndEps.begin(), secGndEps.end());

    // ── Extra isolated rails (outputs[1..], ABT #86) ──
    // Each hangs its own diode rectifier + output cap on its dedicated transformer secondary winding(s) and
    // exposes an external vout<i> port (the assembler synthesizes that rail's load). Rail i's secondary
    // windings are secondary(base)/secondary(base+1) (1-based over ALL secondaries) with base = wpo·i+1.
    // Only the pure-diode rectifiers (CT/FB) are generalized to N rails; the current/voltage-doubler variants
    // add per-rail inductors/cap-stacks (not yet ported), so a multi-output CD/VD spec throws loudly.
    for (size_t i = 1; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const double iout_i = leg.power / leg.voltage;
        const std::string sfx = std::to_string(i + 1);                 // "2", "3", …
        const size_t base = wpo * i + 1;                               // 1-based first secondary winding
        const std::string voutP = "vout" + sfx;
        const double ratedVrDi = 2.0 * leg.voltage / cfg::v_derate_diode(d.config);
        const json reqDi = req::diode(ratedVrDi, (M_PI / 2.0) * iout_i, leg.diodeDrop);
        json couti; couti["capacitor"] = json::object();
        couti["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.outputCapacitance;
        couti["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage / cfg::v_derate_capacitor(d.config);
        req::state_capacitor_current(couti["inputs"]["designRequirements"], leg.outputCapacitorCurrent, leg.voltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
        const std::string wA = "secondary" + std::to_string(base) + "_start";
        const std::string wAe = "secondary" + std::to_string(base) + "_end";
        const std::string wB = "secondary" + std::to_string(base + 1) + "_start";
        const std::string wBe = "secondary" + std::to_string(base + 1) + "_end";
        // Per-rail terminal groups, so a negative rail (ABT #904) just exchanges them.
        std::vector<json> legRail, legGnd;
        switch (d.rectifierType) {
        case RectifierType::CenterTapped: {
            const std::string D1 = "D1_" + sfx, D2 = "D2_" + sfx, Co = "Cout_" + sfx,
                Rs1 = "Rsn1_" + sfx, Cs1 = "Csn1_" + sfx, Rs2 = "Rsn2_" + sfx, Cs2 = "Csn2_" + sfx;
            comps.insert(comps.end(), {comp(D1.c_str(), diodeReq(reqDi)), comp(D2.c_str(), diodeReq(reqDi)),
                comp(Co.c_str(), couti), comp(Rs1.c_str(), snubR(2.0 * leg.voltage)), comp(Cs1.c_str(), snubC(2.0 * leg.voltage)),
                comp(Rs2.c_str(), snubR(2.0 * leg.voltage)), comp(Cs2.c_str(), snubC(2.0 * leg.voltage))});
            conns.push_back(conn(("sec_top" + sfx).c_str(), {pin("T1", wA.c_str()), pin(D1.c_str(), "anode"),
                                                             pin(Rs1.c_str(), "1")}));
            conns.push_back(conn(("sec_bot" + sfx).c_str(), {pin("T1", wBe.c_str()), pin(D2.c_str(), "anode"),
                                                             pin(Rs2.c_str(), "1")}));
            conns.push_back(conn(("rc_sn1_mid" + sfx).c_str(), {pin(Rs1.c_str(), "2"), pin(Cs1.c_str(), "1")}));
            conns.push_back(conn(("rc_sn2_mid" + sfx).c_str(), {pin(Rs2.c_str(), "2"), pin(Cs2.c_str(), "1")}));
            legRail = {pin(D1.c_str(), "cathode"), pin(D2.c_str(), "cathode"),
                       pin(Cs1.c_str(), "2"), pin(Cs2.c_str(), "2"), pin(Co.c_str(), "1")};
            legGnd  = {pin("T1", wAe.c_str()), pin("T1", wB.c_str()), pin(Co.c_str(), "2")};
            break; }
        case RectifierType::FullBridge: {
            const std::string DH1 = "DH1_" + sfx, DH2 = "DH2_" + sfx, DL1 = "DL1_" + sfx, DL2 = "DL2_" + sfx,
                Co = "Cout_" + sfx, Rs1 = "Rsn1_" + sfx, Cs1 = "Csn1_" + sfx, Rs2 = "Rsn2_" + sfx,
                Cs2 = "Csn2_" + sfx, Rs3 = "Rsn3_" + sfx, Cs3 = "Csn3_" + sfx, Rs4 = "Rsn4_" + sfx,
                Cs4 = "Csn4_" + sfx;
            comps.insert(comps.end(), {comp(DH1.c_str(), diodeReq(reqDi)), comp(DH2.c_str(), diodeReq(reqDi)),
                comp(DL1.c_str(), diodeReq(reqDi)), comp(DL2.c_str(), diodeReq(reqDi)), comp(Co.c_str(), couti),
                comp(Rs1.c_str(), snubR(leg.voltage)), comp(Cs1.c_str(), snubC(leg.voltage)),
                comp(Rs2.c_str(), snubR(leg.voltage)), comp(Cs2.c_str(), snubC(leg.voltage)),
                comp(Rs3.c_str(), snubR(leg.voltage)), comp(Cs3.c_str(), snubC(leg.voltage)),
                comp(Rs4.c_str(), snubR(leg.voltage)), comp(Cs4.c_str(), snubC(leg.voltage))});
            // A series RC across every bridge diode, as on the main output.
            conns.push_back(conn(("sec_a" + sfx).c_str(), {pin("T1", wA.c_str()), pin(DH1.c_str(), "anode"),
                                                           pin(DL1.c_str(), "cathode"), pin(Rs1.c_str(), "1"),
                                                           pin(Rs3.c_str(), "1")}));
            conns.push_back(conn(("sec_b" + sfx).c_str(), {pin("T1", wAe.c_str()), pin(DH2.c_str(), "anode"),
                                                           pin(DL2.c_str(), "cathode"), pin(Rs2.c_str(), "1"),
                                                           pin(Rs4.c_str(), "1")}));
            conns.push_back(conn(("rc_sn1_mid" + sfx).c_str(), {pin(Rs1.c_str(), "2"), pin(Cs1.c_str(), "1")}));
            conns.push_back(conn(("rc_sn2_mid" + sfx).c_str(), {pin(Rs2.c_str(), "2"), pin(Cs2.c_str(), "1")}));
            conns.push_back(conn(("rc_sn3_mid" + sfx).c_str(), {pin(Rs3.c_str(), "2"), pin(Cs3.c_str(), "1")}));
            conns.push_back(conn(("rc_sn4_mid" + sfx).c_str(), {pin(Rs4.c_str(), "2"), pin(Cs4.c_str(), "1")}));
            legRail = {pin(DH1.c_str(), "cathode"), pin(DH2.c_str(), "cathode"),
                       pin(Cs1.c_str(), "2"), pin(Cs2.c_str(), "2"), pin(Co.c_str(), "1")};
            legGnd  = {pin(DL1.c_str(), "anode"), pin(DL2.c_str(), "anode"),
                       pin(Cs3.c_str(), "2"), pin(Cs4.c_str(), "2"), pin(Co.c_str(), "2")};
            break; }
        default:
            throw std::invalid_argument("Kirchhoff LLC multi-output: rectifierType '" +
                cfg::get_str(d.config, "rectifierType", "centerTapped") +
                "' is not supported for outputs[1..]; only centerTapped and fullBridge are (ABT #86)");
        }
        legRail.push_back(prt(voutP.c_str()));
        conns.push_back(conn((voutP + "_net").c_str(), legRail));
        sgndEps.insert(sgndEps.end(), legGnd.begin(), legGnd.end());
        cports.push_back(port(voutP.c_str()));
    }
    gndEps.push_back(prt("gnd"));
    conns.push_back(conn("gnd_net", gndEps));
    sgndEps.push_back(prt("sgnd"));
    conns.push_back(conn("sgnd_net", sgndEps));
    // Gate nets: Q1->g1, Q2->g2. Full bridge (ABT #91): the diagonal partners Q4 (with Q1) and Q3 (with Q2) switch
    // together with them but sit on other sources (Q1 on node_a, Q4 on gnd), and a switch is controlled by its
    // gate-to-source voltage, so each has its OWN gate net and port (gate_Q4, gate_Q3), driven by its own pwm stimulus.
    conns.push_back(conn("g1_net", {pin("Q1", "gate"), prt("g1")}));
    conns.push_back(conn("g2_net", {pin("Q2", "gate"), prt("g2")}));
    if (d.fullBridge) {
        cports.push_back(port("gate_Q4"));
        conns.push_back(conn("gate_Q4_net", {pin("Q4", "gate"), prt("gate_Q4")}));
        cports.push_back(port("gate_Q3"));
        conns.push_back(conn("gate_Q3_net", {pin("Q3", "gate"), prt("gate_Q3")}));
    }
    cell["ports"] = cports;
    cell["components"] = comps;
    cell["connections"] = conns;

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    // The frequency the converter actually switches at, so the diagnostics report the operating point that was
    // computed rather than the request (they printed the requested 180 kHz while the deck ran at 173 kHz).
    dreq["switchingFrequency"]["nominal"] = d.operatingFrequency;
    // Per-rail designRequirements.outputs + operatingPoints.outputs (main = "out"/Vout; extras "out2"/Vout2…).
    // Single-output emits exactly {out} — byte-identical to the original.
    dreq["outputs"] = json::array();
    json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltage; op["ambientTemperature"] = 25.0;
    op["outputs"] = json::array();
    for (size_t i = 0; i < nOut; ++i) {
        const std::string oname = (i == 0) ? "out" : "out" + std::to_string(i + 1);
        // Signed: the TAS states where the rail actually sits, so the synthesized load and
        // the deck's .meas see -|Vout| (same convention as flyback / forward / cuk).
        json o; o["name"] = oname;
        o["voltage"]["nominal"] = d.outputs[i].polarity * d.outputs[i].voltage;
        o["regulation"] = "voltage";
        dreq["outputs"].push_back(o);
        json oo; oo["name"] = oname; oo["power"] = d.outputs[i].power; op["outputs"].push_back(oo);
    }
    tas["inputs"]["operatingPoints"] = json::array({op});

    tas["topology"]["stages"] = json::array({
        req::control_stage("llcController"),
        pstage("llcCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "sgnd", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("llcCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("llcCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("llcCell", "sgnd")}),
        isc("Vout", "externalPort", "output", {sp("llcCell", "vout")})};
    for (size_t i = 1; i < nOut; ++i) {
        const std::string g = "Vout" + std::to_string(i + 1), pt = "vout" + std::to_string(i + 1);
        iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("llcCell", pt.c_str())}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Diagonal drive: Q1 phase 0, Q2 phase 180, each ~45% duty (complementary with dead time for ZVS). Full bridge:
    // Q4 repeats Q1's timing and Q3 repeats Q2's, each on its own gate net, referenced to its own source.
    auto stim = [&](const char* sw, double phaseDeg) {
        json st; st["stage"] = "llcCell"; st["component"] = sw; st["signal"] = "gate";
        // Drive at the operating frequency fr: at the tank resonance (default) M(fn=1)=1 (load-independent) so
        // Vout = k_bridge·Vin/n = spec (MKF's off-resonance rectifier-test config ran at the requirement fsw
        // and floated ~12% high; KH delivers spec by operating at resonance — an intended improvement). With
        // config.driveAtSwitchingFrequency, fr = switchingFrequency, producing above/below-resonance points.
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = fr;
        // Each switch conducts switchDuty from its phase; the rest of its half period is the dead time before the
        // other switch turns on, stated as the drive's deadTime (DriveTiming.hpp).
        drive_timing::set_pwm_timing(st["waveform"], d.switchDuty, phaseDeg, 0.5 - d.switchDuty, fr);
        return st; };
    tas["simulation"]["stimulus"] = d.fullBridge
        ? json::array({stim("Q1", 0.0), stim("Q2", 180.0), stim("Q4", 0.0), stim("Q3", 180.0)})
        : json::array({stim("Q1", 0.0), stim("Q2", 180.0)});
    req::finalize_control_seeds(tas, Topology::LLC_RESONANT_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
