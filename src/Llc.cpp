#include "Llc.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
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
constexpr double kSwitchDuty     = 0.45;  // ~50% minus dead time (MKF on-time 4.5µs of 10µs)
} // namespace

// The V/I a rail presents at its transformer WINDING terminal: the doublers reflect the winding through their
// output stage (VD: Vo/2 and 2·Iout; CD: Vo/cdF and cdF·Iout); FB/CT are the output itself. The FHA solve and
// the embedded analytical excitations both use it, so they see the same reflected load.
// Numbers in the operating-frequency messages: 6 significant digits (std::to_string prints 1.294e-07 F as 0.000000).
static std::string num(double v) { std::ostringstream o; o << v; return o.str(); }

static std::pair<double, double> llc_winding_terminal(const LlcDesign& d, const LlcOutputLeg& leg) {
    const double iout = leg.power / leg.voltage;
    if (d.rectifierType == RectifierType::VoltageDoubler) return {leg.voltage / 2.0, 2.0 * iout};
    if (d.rectifierType == RectifierType::CurrentDoubler) {
        const double cdF = cfg::get(d.config, "cdOutputFactor", 0.465);
        return {leg.voltage / cdF, cdF * iout};
    }
    return {leg.voltage, iout};
}

LlcDesign design_llc(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    LlcDesign d{};
    d.config = cfg::object_of(tasInputs);
    // Rail polarity (ABT #904): design math on |Vout|; the sign only relabels terminals.
    d.outputVoltage = std::fabs(nominal(dr.at("outputs").at(0).at("voltage")));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = dr.value("efficiency", 1.0);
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

    // Stated efficiency: the transformer must deliver (Vo+Vd)/η, so the conversion ratio is compensated.
    const double etaConv = req::conversion_efficiency(dr);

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
    double n;
    switch (d.rectifierType) {
        case RectifierType::FullBridge:     n = etaConv * Vbridge / (Vo + 2.0 * Vd);       break;
        case RectifierType::VoltageDoubler: n = 2.0 * etaConv * Vbridge / (Vo + 2.0 * Vd); break;
        case RectifierType::CurrentDoubler:
            // CD delivers ~half the winding peak; the REALIZED factor (≈0.465) sits a bit below the
            // ideal 0.5 from rectifier conduction + sinusoidal averaging at fr. Documented + config-
            // overridable (cdOutputFactor), in the spirit of the KirchhoffConfig numerical constants.
            n = cfg::get(d.config, "cdOutputFactor", 0.465) * etaConv * Vbridge / (Vo + Vd); break;
        case RectifierType::CenterTapped:   n = etaConv * Vbridge / (Vo + Vd);             break;
    }
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(std::round(n * 100.0) / 100.0);
    // Resonant tank (FHA / Runo Nielsen TDA): Rac = 8n²/π²·Rload, Zr = Q·Rac, fr = √(fmin·fmax),
    // Lr = Zr/(2π·fr), Cr = 1/(2π·fr·Zr), Lm = Ln·Lr.   (MKF Llc::process_design_requirements)
    const double Rload = Vo / Iout;
    const double Rac = (8.0 * n * n) / (M_PI * M_PI) * Rload;
    const double bandMin = cfg::get(d.config, "resonantBandMin", kFmin);
    const double bandMax = cfg::get(d.config, "resonantBandMax", kFmax);
    if (!(bandMin > 0.0) || !(bandMax >= bandMin))
        throw std::invalid_argument("design_llc: the switching-frequency band [" + std::to_string(bandMin) + ", " +
                                    std::to_string(bandMax) + "] Hz is not a band (need 0 < min <= max)");
    // Tank resonance: the caller's resonant frequency when it states one (the wizard's "Resonant frequency",
    // ABT #1503 — it was never forwarded, so the tank always resonated at the band's geometric mean), else the
    // geometric mean of the band.
    double fr = std::sqrt(bandMin * bandMax);
    if (d.config.contains("resonantFrequency")) {
        fr = cfg::get(d.config, "resonantFrequency", fr);
        if (!(fr > 0.0))
            throw std::invalid_argument("design_llc: config.resonantFrequency must be > 0; got " + std::to_string(fr));
    }
    const double Zr = cfg::get(d.config, "qualityFactor", kQualityFactor) * Rac;
    d.resonantFrequency = fr;
    // Driven at the operating point's switching frequency (MAS operating points state it), that frequency must
    // lie inside the regulation band [resonantBandMin, resonantBandMax].
    if (cfg::get_bool(d.config, "driveAtSwitchingFrequency", false) &&
        (d.config.contains("resonantBandMin") || d.config.contains("resonantBandMax"))) {
        const double fmin = cfg::get(d.config, "resonantBandMin", kFmin), fmax = cfg::get(d.config, "resonantBandMax", kFmax);
        if (!(d.switchingFrequency >= fmin && d.switchingFrequency <= fmax))
            throw std::invalid_argument("design_llc: the operating switching frequency " +
                                        std::to_string(d.switchingFrequency) + " Hz lies outside the band [" +
                                        std::to_string(fmin) + ", " + std::to_string(fmax) + "] Hz");
    }
    d.resonantInductance = Zr / (2.0 * M_PI * fr);
    d.resonantCapacitance = 1.0 / (2.0 * M_PI * fr * Zr);
    const auto pinnedLm = req::provided_inductance(dr);
    d.magnetizingInductance = pinnedLm.value_or(
        cfg::get(d.config, "inductanceRatio", kInductanceRatio) * d.resonantInductance);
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
    if (pinnedLm) {
        const double Ln = cfg::get(d.config, "inductanceRatio", kInductanceRatio);
        const double wr = 2.0 * M_PI * fr;
        d.resonantInductance = *pinnedLm / Ln;
        d.resonantCapacitance = 1.0 / (wr * wr * d.resonantInductance);
    }
    // Advanced flow: an EXPLICIT resonant Lr/Cr pin (desiredResonantInductance/Capacitance) overrides the
    // sizing above — the caller has already chosen the tank (e.g. from a realized MKF magnetic + a catalog
    // cap), so KH honors it verbatim instead of re-deriving from Q·Rac. Lm stays whatever was pinned/derived
    // above; Ln = Lm/Lr then simply reflects the pinned tank (mirrors AdvancedLlc's independent pins).
    if (auto pinnedLr = req::provided_resonant_inductance(dr)) d.resonantInductance = *pinnedLr;
    if (auto pinnedCr = req::provided_resonant_capacitance(dr)) d.resonantCapacitance = *pinnedCr;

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
    auto nForRail = [&](double Vo_i, double Vd_i) -> double {
        switch (d.rectifierType) {
            case RectifierType::FullBridge:     return etaConv * Vbridge / (Vo_i + 2.0 * Vd_i);
            case RectifierType::VoltageDoubler: return 2.0 * etaConv * Vbridge / (Vo_i + 2.0 * Vd_i);
            case RectifierType::CurrentDoubler:
                return cfg::get(d.config, "cdOutputFactor", 0.465) * etaConv * Vbridge / (Vo_i + Vd_i);
            case RectifierType::CenterTapped:   return etaConv * Vbridge / (Vo_i + Vd_i);
        }
        throw std::runtime_error("Kirchhoff LLC: unreachable rectifier type");
    };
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
            leg.turnsRatio = d.turnsRatio;               // preserve the main rail's exact scalar
            leg.outputInductance = d.outputInductance;
        } else {
            const double ni = std::round(nForRail(leg.voltage, leg.diodeDrop) * 100.0) / 100.0;
            leg.turnsRatio = req::provided_turns_ratio(dr, wpoDesign * i).value_or(ni);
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
    if (nOut > 1 && !pinnedLm && !req::provided_resonant_inductance(dr) &&
        !req::provided_resonant_capacitance(dr)) {
        double gac = 0.0;   // Σ 1/Rac_i  (parallel reflected conductance)
        for (const auto& leg : d.outputs)
            gac += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * leg.loadResistance);
        const double RacTotal = 1.0 / gac;
        const double ZrTotal = cfg::get(d.config, "qualityFactor", kQualityFactor) * RacTotal;
        d.resonantInductance = ZrTotal / (2.0 * M_PI * fr);
        d.resonantCapacitance = 1.0 / (2.0 * M_PI * fr * ZrTotal);
        d.magnetizingInductance =
            cfg::get(d.config, "inductanceRatio", kInductanceRatio) * d.resonantInductance;
    }

    // ── Operating frequency (ABT #1503) ──
    // The tank gain the main rail needs is the pinned ratio over the unity-gain ratio n computed above from the
    // same rectifier-variant formula: M = n_pinned·(Vout+Vd_total)/(η·k_bridge·Vin·c_variant). An engine-sized
    // ratio IS the unity-gain ratio, so it runs at fr (M(fr) = 1 for any load). A PINNED ratio generally is not:
    // driving it at fr anyway clamped the transformer to ±n·Vout while the tank current came from a drive that
    // delivers a different voltage — n=3, full bridge, 425 V -> 90 V gave a primary v·i of 5.2 kW against a
    // 3.3 kW output. The LLC regulates by frequency, so solve the frequency in the band where the FHA gain meets
    // the requirement, and refuse (throw) when none does.
    d.requiredGain = d.turnsRatio / n;
    const bool driveAtFsw = cfg::get_bool(d.config, "driveAtSwitchingFrequency", false);
    if (driveAtFsw) {
        // Explicit open-loop request ("I know the design I want", ABT #1539): drive the tank at exactly the
        // requested frequency. The output voltage is then a RESULT of the tank gain there, not the target: the
        // embedded excitations, the stresses and the TAS outputs all carry the rail the tank delivers into the
        // design load (the load resistance is kept; the power follows V²/R). Embedding the target Vout instead
        // left the analytical point power-inconsistent off resonance. No re-solve and no throw for missing the
        // target; only a non-physical point (capacitive tank input, or a rail that cannot be positive) throws.
        d.operatingFrequency = d.switchingFrequency;
        namespace AN = Kirchhoff::analytical;
        double reflectedConductance = 0.0;
        for (const auto& leg : d.outputs) {
            const auto [vE, iE] = llc_winding_terminal(d, leg);
            reflectedConductance += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * (vE / iE));
        }
        const double RacDrive = 1.0 / reflectedConductance;
        const auto tank = AN::llc_fha_tank(d.operatingFrequency, d.magnetizingInductance, d.resonantInductance,
                                           d.resonantCapacitance, RacDrive);
        if (!(tank.zinIm > 0.0))
            throw std::invalid_argument(
                "design_llc: driven at " + num(d.operatingFrequency) + " Hz the tank input is capacitive (Lm " +
                num(d.magnetizingInductance) + " H, Lr " + num(d.resonantInductance) + " H, Cr " +
                num(d.resonantCapacitance) + " F, reflected load " + num(RacDrive) +
                " ohm): the bridge loses ZVS and the FHA operating point is not physical. Raise the operating "
                "frequency above the gain peak");
        const double M = tank.gain();
        d.requiredGain = M;
        // The rail each secondary delivers at gain M: the rectified winding fundamental matches the reflected
        // drive, n_i·(Vo_i + k·Vd_i) = c·M·η·Vbridge — the same per-variant relation the unity-gain ratio above
        // solves for M = 1 (CT: c 1, k 1; FB: c 1, k 2; VD: c 2, k 2; CD: c cdOutputFactor, k 1).
        for (size_t i = 0; i < d.outputs.size(); ++i) {
            auto& leg = d.outputs[i];
            double c = 1.0, k = 1.0;
            switch (d.rectifierType) {
                case RectifierType::FullBridge:     c = 1.0; k = 2.0; break;
                case RectifierType::VoltageDoubler: c = 2.0; k = 2.0; break;
                case RectifierType::CurrentDoubler: c = cfg::get(d.config, "cdOutputFactor", 0.465); k = 1.0; break;
                case RectifierType::CenterTapped:   c = 1.0; k = 1.0; break;
            }
            const double delivered = c * M * etaConv * Vbridge / leg.turnsRatio - k * leg.diodeDrop;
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
    } else if (req::provided_turns_ratio(dr, 0)) {
        double reflectedConductance = 0.0;
        for (const auto& leg : d.outputs) {
            const auto [vE, iE] = llc_winding_terminal(d, leg);
            reflectedConductance += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * (vE / iE));
        }
        const double Rac = 1.0 / reflectedConductance;
        try {
            d.operatingFrequency = solve_llc_operating_frequency(d.requiredGain, bandMin, bandMax,
                                                                 d.magnetizingInductance, d.resonantInductance,
                                                                 d.resonantCapacitance, Rac);
        } catch (const std::invalid_argument& e) {
            throw std::invalid_argument(
                "design_llc: the pinned turns ratio " + num(d.turnsRatio) + " cannot deliver " +
                num(Vo) + " V from " + num(Vin) + " V (" +
                (d.fullBridge ? "full" : "half") + "-bridge primary): " + e.what() +
                ". A turns ratio of " + num(n) + " gives the output at the tank resonance (" +
                num(fr) + " Hz)");
        }
    } else {
        d.operatingFrequency = fr;
    }
    // Output capacitors, at the lowest frequency this converter runs at: the band's lower end, or the one it is driven
    // at. A current doubler's come after its inductors, whose ripples cancel only while the two halves are equal: one
    // inductor's ripple. Pinned (config.outputCapacitance, one value per output): as given.
    const double lowestFrequency = std::min({bandMin, d.operatingFrequency, d.resonantFrequency});
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "LLC");
    for (size_t i = 0; i < d.outputs.size(); ++i) {
        auto& leg = d.outputs[i];
        leg.outputCapacitorCurrent = d.rectifierType == RectifierType::CurrentDoubler
            ? inductor_fed(leg.voltage / (2.0 * lowestFrequency * leg.outputInductance))
            : resonant_fed(leg.voltage / leg.loadResistance, lowestFrequency, d.resonantFrequency);
        leg.outputCapacitance = pinnedCout ? (*pinnedCout)[i]
            : d.rectifierType == RectifierType::CurrentDoubler
                ? cfg::capacitance_for_ripple_current(d.config, leg.voltage / (2.0 * lowestFrequency * leg.outputInductance),
                                                      lowestFrequency, leg.voltage)
                : cfg::capacitance_for_resonant_pulses(d.config, leg.voltage / leg.loadResistance, lowestFrequency,
                                                       d.resonantFrequency, leg.voltage);
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    return d;
}

double solve_llc_operating_frequency(double requiredGain, double fmin, double fmax, double magnetizingInductance,
                                     double seriesResonantInductance, double resonantCapacitance,
                                     double reflectedLoadResistance) {
    namespace AN = Kirchhoff::analytical;
    // The scan/bisect/refuse logic is shared with CLLC/CLLLC (AN::solve_fha_operating_frequency); the LLC tank
    // model is llc_fha_tank.
    return AN::solve_fha_operating_frequency(
        requiredGain, fmin, fmax,
        [&](double f) {
            const auto t = AN::llc_fha_tank(f, magnetizingInductance, seriesResonantInductance, resonantCapacitance,
                                            reflectedLoadResistance);
            return AN::FhaTankPoint{t.gain(), t.zinIm > 0.0};
        },
        "Lm " + num(magnetizingInductance) + " H, Lr " + num(seriesResonantInductance) + " H, Cr " +
            num(resonantCapacitance) + " F, reflected load " + num(reflectedLoadResistance) + " ohm");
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

    // --- resonant-tank stresses (FHA, evaluated at the nominal point, driven at the operating frequency) ---
    // The LLC tank is SINUSOIDAL, so every magnetic excitation here is a sine (label "sinusoidal",
    // vRms=vPk/√2, vPkPk=2·vPk, offset 0). The bridge presents a ±Vdrive square (Vdrive = Vin/2 half-bridge,
    // Vin full-bridge — ABT #91); its fundamental peak is (4/π)·Vdrive, rms 2√2·Vdrive/π. The primary/tank
    // current carries the real load power (Pin/Vtank1_rms) plus the reactive magnetizing current (triangular,
    // peak Vdrive·(T/4)/Lm).
    // Operating frequency: LLC runs AT the tank resonance fr by default (M(fn=1)=1 -> spec, KH's intended
    // improvement over MKF's off-resonance rectifier-test config). config.driveAtSwitchingFrequency=true
    // instead drives at the REQUESTED switchingFrequency, so above/below-resonance operating points are
    // produced — the embedded FHA gain, the tank/switch stresses and the gate stimulus all follow it (ABT #91).
    // The operating frequency design_llc settled (fr, the FHA-solved frequency for a pinned ratio, or the
    // requested switchingFrequency under driveAtSwitchingFrequency) — ABT #1503.
    const double fr   = d.operatingFrequency, Tfr = 1.0 / fr;
    const double Vdrive = d.fullBridge ? d.inputVoltage : d.inputVoltage / 2.0;   // bridge-leg amplitude
    const double Pin  = d.outputPower / d.efficiency;
    const double Iout = d.outputPower / d.outputVoltage;
    // The rectifiers turn the tank's sine into the load currents whatever the tank's gain, so its real part follows from
    // them (power over the bridge's voltage is that only at unity gain). A sine's rms is pi/(2*sqrt(2)) of its rectified
    // mean, which is the load current; a voltage doubler takes it twice (one capacitor per half period), a current doubler
    // half of it (its two inductors share it).
    double rectifiedMean = 0.0;
    for (const auto& leg : d.outputs) rectifiedMean += leg.power / leg.voltage / leg.turnsRatio;
    if (d.rectifierType == RectifierType::VoltageDoubler) rectifiedMean *= 2.0;
    if (d.rectifierType == RectifierType::CurrentDoubler) rectifiedMean *= 0.5;
    const double IloadRms  = M_PI / (2.0 * std::sqrt(2.0)) * rectifiedMean / d.efficiency;   // real (in-phase) tank current
    const double ImagPk    = Vdrive * (Tfr / 4.0) / d.magnetizingInductance;  // Lm triangle pk
    const double ImagRms   = ImagPk / std::sqrt(3.0);
    const double ItankRms  = std::sqrt(IloadRms * IloadRms + ImagRms * ImagRms);  // primary winding current
    const double ItankPk   = std::sqrt(2.0) * ItankRms;                 // sinusoidal peak
    const double ItankPkPk = 2.0 * ItankPk;
    const int wpo = rectifier_windings_per_output(d.rectifierType);  // 2 (CT) | 1 (FB/CD/VD)
    // Secondary rectifier current peak: a rectified half-sine of the reflected tank current, pk=(π/2)·Iout
    // (same for every rectifier variant — only the diode reverse-block level and winding count differ, both
    // handled elsewhere). Feeds the output-diode rating below.
    const double IsecPk = (M_PI / 2.0) * Iout;
    // Resonant-inductor winding voltage (sinusoidal at fr): i·Zr, Zr=2π·fr·Lr. The TRANSFORMER winding
    // voltages come from the embedded analytical-LLC excitations below, not from an inline reflected-clamp
    // calc, so no vPri/vSec stresses are computed here.
    const double Zr     = 2.0 * M_PI * fr * d.resonantInductance;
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
    const double maxVfD    = (ratedVrD < 100.0) ? 0.6 : 1.2;
    const json reqD = req::diode(ratedVrD, IsecPk, maxVfD, 0.05 * Tfr);

    json cr; cr["capacitor"] = json::object();
    cr["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.resonantCapacitance;
    cr["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltage * 2;
    cr["inputs"]["designRequirements"]["minimumRippleCurrent"] = ItankRms;
    // RESONANT cap: its value sets the tank frequency, so it must be sourced CLOSE to nominal — the
    // default fill treats capacitance as a ripple MINIMUM and oversizes up to 2x, which detuned the LLC
    // tank (6.7nF design -> 12nF sourced -> fr 126->105kHz -> 0V output). role=resonant tells the HS
    // fill to pick the NEAREST value, not oversize (abt #54).
    cr["inputs"]["designRequirements"]["role"] = "resonant";

    // Resonant inductor Lr: its OWN single-winding magnetic (carries the full sinusoidal tank current).
    json lr; lr["magnetic"] = json::object();
    lr["inputs"] = req::magnetic_inputs(d.resonantInductance, 0.2, /*single winding*/ {}, {"primary"},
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
    // Transformer (T1) EMBEDDED excitations from the SINGLE FHA source (the SPICE-validated analytical LLC
    // solver): its default rectifier is CENTER_TAPPED, matching the LLC default, so the winding structure
    // (primary + wpo secondaries per output) lines up. bridgeVoltageFactor = 0.5 half-bridge | 1.0 full-bridge
    // (ABT #91), evaluated at the operating frequency fr (= switchingFrequency when driveAtSwitchingFrequency
    // is set, so the embedded winding excitations carry the actual off-resonance FHA gain). The resonant
    // inductor Lr and the switch/diode ratings keep the inline tank FHA.
    namespace AN = Kirchhoff::analytical;
    const AN::SrcRectifier rect = (d.rectifierType == RectifierType::CenterTapped)
                                  ? AN::SrcRectifier::CENTER_TAPPED : AN::SrcRectifier::FULL_BRIDGE;
    // analytical_llc's turnsRatios/V/I are PER OUTPUT; the CENTER_TAPPED rectifier splits each into two
    // secondary half-windings internally.
    // CD/VD reflect the winding through an output doubler, so n was sized against the WINDING terminal, not
    // the output terminal (VD doubles n, CD ~halves it). The solver reflects n·Vout_arg, so it must be fed
    // the winding-terminal V/I (VD: Vo/2 & 2·Iout; CD: Vo/cdF & cdF·Iout) — passing the raw output V/I would
    // solve the embedded tank/windings at 2×/~0.47× the real reflected operating point. FB/CT feed directly.
    std::vector<double> vEmbeds, iEmbeds, nEmbeds;
    for (const auto& leg : d.outputs) {
        const auto [vE, iE] = llc_winding_terminal(d, leg);
        vEmbeds.push_back(vE); iEmbeds.push_back(iE); nEmbeds.push_back(leg.turnsRatio);
    }
    const MAS::OperatingPoint aopT1 = AN::analytical_llc(d.inputVoltage, vEmbeds, iEmbeds, nEmbeds, fr,
                                                         d.magnetizingInductance, d.resonantInductance,
                                                         d.resonantCapacitance, d.fullBridge ? 1.0 : 0.5, rect);
    const std::vector<json> windings = AN::excitations_processed(aopT1, "T1");
    json t1; t1["magnetic"] = json::object();
    t1["inputs"] = req::magnetic_inputs(d.magnetizingInductance, 0.1, turnsRatios, isoSides,
        std::nullopt, 25.0, windings);
    // Leakage requirement (MAS field) instead of a raw coupling: L_leak = L_mag*(1-k^2) referred to
    // the magnetizing winding; the emitter recovers k = sqrt(1 - L_leak/L_mag).
    { const double kCpl = cfg::get(d.config, "transformerCoupling", 0.999);
      // ABT #172: ONE leakage entry PER SECONDARY winding — the CIAS emitter maps entry i to
      // secondary i+1 and defaults missing entries to near-ideal coupling, so the old single
      // entry gave a center-tapped transformer asymmetric halves (KT1_01=0.999, KT1_02≈1).
      // Symmetric halves are the physical intent; each entry carries the same referred leakage.
      // MAS llcResonant.integratedResonantInductor: the resonant inductor IS the transformer's leakage — each
      // secondary pair then carries Ls (primary-referred) and the discrete Lr is folded out of the stage below.
      const bool integrated = cfg::get_bool(d.config, "integratedResonantInductor", false);
      json leaks = json::array();
      for (size_t w = 0; w < turnsRatios.size(); ++w)
          leaks.push_back(json{{"nominal", integrated ? d.resonantInductance
                                                      : (1.0 - kCpl*kCpl) * d.magnetizingInductance}});
      t1["inputs"]["designRequirements"]["leakageInductance"] = leaks; }

    // Bus split caps (establish the Vbus/2 midpoint the tank returns to).
    auto busCap = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::get(d.config, "busSplitCap", 10e-6);
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltage * 2; 
        // each takes half of the tank current, one way and the other
        req::state_capacitor_current(c["inputs"]["designRequirements"], {0.5 * ItankRms, ItankPk}, 0.5 * d.inputVoltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
        return c; };

    json cout; cout["capacitor"] = json::object();
    cout["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cout["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage * 2;
    req::state_capacitor_current(cout["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Rectifier-diode RC snubbers: a SERIES RC (100 Ω + 100 pF) across each snubbed diode, as the CLLC / CLLLC decks
    // carry theirs. MKF's LLC deck put the 100 Ω directly ACROSS the diode, in parallel with the 100 pF: that loaded
    // the secondary with a resistor on every half cycle (6.2 W of 135 W entering T1 on the nrmse_gate design) and
    // distorted the tank current away from the circuit it models (ABT #2721; the SRC deck had the same defect,
    // ABT #2179). Without any R the deck does not converge, so the series R stays as the damper.
    auto snubC = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::rectifier_snubber_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage * 3;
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
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltage * 2;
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
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage; 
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
            comp("Rsn1", snubR(2.0 * d.outputVoltage)), comp("Csn1", snubC()),
            comp("Rsn2", snubR(2.0 * d.outputVoltage)), comp("Csn2", snubC())});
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
            comp("Rsn1", snubR(d.outputVoltage)), comp("Csn1", snubC()), comp("Rsn2", snubR(d.outputVoltage)),
            comp("Csn2", snubC()), comp("Rsn3", snubR(d.outputVoltage)), comp("Csn3", snubC()),
            comp("Rsn4", snubR(d.outputVoltage)), comp("Csn4", snubC())});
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
        const double maxVfDi   = (ratedVrDi < 100.0) ? 0.6 : 1.2;
        const json reqDi = req::diode(ratedVrDi, (M_PI / 2.0) * iout_i, maxVfDi, 0.05 * Tfr);
        json couti; couti["capacitor"] = json::object();
        couti["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.outputCapacitance;
        couti["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage * 2;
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
                comp(Co.c_str(), couti), comp(Rs1.c_str(), snubR(2.0 * leg.voltage)), comp(Cs1.c_str(), snubC()),
                comp(Rs2.c_str(), snubR(2.0 * leg.voltage)), comp(Cs2.c_str(), snubC())});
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
                comp(Rs1.c_str(), snubR(leg.voltage)), comp(Cs1.c_str(), snubC()),
                comp(Rs2.c_str(), snubR(leg.voltage)), comp(Cs2.c_str(), snubC()),
                comp(Rs3.c_str(), snubR(leg.voltage)), comp(Cs3.c_str(), snubC()),
                comp(Rs4.c_str(), snubR(leg.voltage)), comp(Cs4.c_str(), snubC())});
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
