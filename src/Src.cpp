#include "Src.hpp"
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
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
std::string num(double v) { std::ostringstream o; o << v; return o.str(); }
constexpr double kBridgeFactor  = 0.5;   // half-bridge: Vo_fha = 0.5·Vin
constexpr double kQualityFactor = 0.8;   // broader, lower-loss tank (was 2.0: a sharp high-Q tank carries
                                         // large circulating current -> heavy loss-driven Vout sag, abt #62)
constexpr double kLmRatio       = 10.0;  // Lm = 10·Lr (large, keeps Lm out of the resonance)
constexpr double kGainHeadroom  = 1.0;   // extra margin in the turns ratio, on top of the stated efficiency; none unless
                                         // config.gainHeadroom asks for it (Alf 2027-01-01, ABT #4397; 1.08 before)
constexpr double kSwitchDuty    = 0.45;
constexpr double kTransformerCoupling = 0.999;   // T1 primary-to-secondary coupling (config transformerCoupling)
constexpr double kBusSplitCap   = 10e-6;   // each half-bridge split bus capacitor (config busSplitCap)

double bus_split_cap(const json& config) { return cfg::get(config, "busSplitCap", kBusSplitCap); }

} // namespace

// A designed turns ratio: two decimals, but never fewer than three significant digits. A step-up ratio of 0.0068 rounded to
// 0.01 lost a third of the output voltage (ABT #4288).
static double windable_scale(double ratio) { return std::max(100.0, std::pow(10.0, 2.0 - std::floor(std::log10(ratio)))); }
static double windable_ratio(double ratio) {
    const double scale = windable_scale(ratio);
    return std::round(ratio * scale) / scale;
}
// The main rail's ratio is rounded to the nearest step, but never past the ratio that just reaches the output at the lowest
// input, `highest`: the tank cannot step up, so beyond it the output is missed there (ABT #4397). The 1e-9 keeps a ratio that
// is already a whole step from losing one to its last bits.
static double windable_main_ratio(double ratio, double highest) {
    const double scale = windable_scale(ratio);
    return std::min(std::round(ratio * scale), std::floor(highest * scale * (1.0 + 1e-9))) / scale;
}

// The circuit around the series tank exactly as build_src_tas emits it into the deck (ABT #2179), from the same
// values: T1's magnetizing inductance and coupling, the half bridge's split bus capacitors (Chi + Clo in series with
// Cr for the tank current), the main rail's diode drop and, for the current doubler, its two output inductors. The deck's convergence aids (Csw, the rectifier node caps
// Cja/Cjb, the bus bleeders) are not modelled; it carries no rectifier snubbers (Alf 2026-10-31: "Real circuit; fix
// the deck" — the 100 Ω ∥ 100 pF numerical snubbers across the rectifier diodes loaded the tank by 4-7 % above
// resonance).
namespace {
// The circuit for a design whose main-rail diode drop is `diodeDrop` (design_src sizes the current doubler's ratio
// through it before the rails are built).
analytical::SrcCircuit tank_circuit(const SrcDesign& d, double diodeDrop) {
    analytical::SrcCircuit c;
    c.magnetizingInductance = d.magnetizingInductance;
    c.transformerCoupling = commutation::resonant_transformer(d.config, d.magnetizingInductance, d.resonantInductance,
                                                              kTransformerCoupling, "SRC: ").coupling;
    c.leakageWithinSeriesInductance = true;
    if (!d.fullBridge) c.bridgeSeriesCapacitance = 2.0 * bus_split_cap(d.config);
    switch (d.rectifierType) {
        case RectifierType::CenterTapped:   c.rectifier = analytical::SrcRectifier::CENTER_TAPPED; break;
        case RectifierType::FullBridge:     c.rectifier = analytical::SrcRectifier::FULL_BRIDGE; break;
        case RectifierType::CurrentDoubler: c.rectifier = analytical::SrcRectifier::CURRENT_DOUBLER; break;
        case RectifierType::VoltageDoubler:
            throw std::runtime_error("Kirchhoff SRC: voltageDoubler rectifier not supported");
    }
    c.diodeDrop = diodeDrop;
    // The current doubler's two output inductors are part of its rectifier (Lo1 = Lo2, the main rail's).
    if (d.rectifierType == RectifierType::CurrentDoubler) c.outputInductance = d.outputInductance;
    return c;
}
} // namespace

analytical::SrcCircuit src_tank_circuit(const SrcDesign& d) { return tank_circuit(d, d.outputs.at(0).diodeDrop); }

namespace {
std::vector<double> leg_turns_ratios(const SrcDesign& d) {
    std::vector<double> n;
    for (const auto& leg : d.outputs) n.push_back(leg.turnsRatio);
    return n;
}
} // namespace

SrcDesign design_src(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    SrcDesign d{};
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
    // Stated efficiency: margin in the turns ratio, the input current and the parts. The running frequency is solved without it, for the losses that
    // are modelled, so the simulated output is the one asked for (ABT #2762).
    const double etaConv = req::conversion_efficiency(dr);


    const double Vin = d.inputVoltage, Vo = d.outputVoltage;
    const double Iout = d.outputPower / Vo;

    // Turns ratio: n = k_bridge·Vin/(Vo+Vd). The SRC tank gain PEAKS at unity at fr (it can only step
    // DOWN off resonance — there is no parallel Lm to boost like the LLC), so the realized output at fr is
    // 0.5·Vin/n MINUS the rectifier drop Vd. Without the +Vd compensation the converter tops out at Vo−Vd
    // and can NEVER regulate to Vo (at 12 V the 0.85 V CT-rectifier drop is ~7% — the closed-loop search
    // lands ~11.1 V and reports regulated=False). Compensating Vd puts the fr peak at Vo so the regulator
    // can hit target just off resonance. (Mirrors the LLC n; Vd is negligible at 48 V, ~7% at 12 V.)
    // Rectifier variant (CT default, matching MKF Src + the fixture). SRC has no voltage-doubler.
    d.rectifierType = parse_rectifier_type(cfg::get_str(d.config, "rectifierType", "centerTapped"),
                                           RectifierType::CenterTapped);
    // Primary bridge topology (MKF SrcBridgeType HALF_BRIDGE | FULL_BRIDGE; the FULL_BRIDGE_PHASE_SHIFT
    // variant is a P2 nuance not modelled here). Half-bridge (default, matching the MKF Src fixture) drives
    // the tank at ±Vin/2 (bridge factor 0.5); full-bridge at ±Vin (1.0), so n doubles to hold spec (ABT #91).
    if (cfg::get_str(d.config, "bridgeType", "halfBridge") == "fullBridgePhaseShift")
        throw std::invalid_argument("design_src: bridgeType 'fullBridgePhaseShift' (phase-shift regulated full bridge) "
                                    "is not modelled; Kirchhoff's SRC runs a half or full bridge at 50 % duty");
    d.fullBridge = cfg::full_bridge_selected(d.config);
    const double Vd = req::rectifier_drop(d.config, Iout);
    // The SRC tank peaks at M=1 at fr and can only step DOWN, so the ratio carries the losses at the lowest input: the
    // stated efficiency (ABT #4397), and config.gainHeadroom on top when a design asks for more. Per variant:
    // CT one diode drop (Vo+Vd); FB two (Vo+2Vd); CD one (Vo+Vd), at the gain its own circuit delivers at resonance
    // (below). All keep the headroom divisor.
    const double kBridge = d.fullBridge ? 1.0 : kBridgeFactor;   // half-bridge ±Vin/2 (0.5) | full-bridge ±Vin (1.0)
    const double Vbridge = cfg::get(d.config, "bridgeFactor", kBridge) * Vin;
    // The turns ratio is sized at the LOWEST input of the range (ABT #2160): the tank can only step down from its
    // unity peak, so the output reaches its target at Vin_min only if n is sized there; every higher input is
    // regulated down by moving off resonance. One transformer (and the tank sized from it) for the whole range.
    // A spec without a range has Vin_min = its operating input, so it is unchanged.
    const double VbridgeSizing = cfg::get(d.config, "bridgeFactor", kBridge) * vinMin;
    const double Ghr = cfg::get(d.config, "gainHeadroom", kGainHeadroom);
    if (cfg::has(d.config, "cdOutputFactor"))
        throw std::invalid_argument("design_src: config.cdOutputFactor is not an SRC parameter: the current doubler's output "
                                    "is solved through the tank circuit (its output inductors included), not scaled by a "
                                    "factor");
    const double Rload = Vo / Iout;
    // Tank resonance and drive frequency (ABT #1539). By default the series tank is designed AND driven at
    // designRequirements.switchingFrequency (series resonance). config.driveAtSwitchingFrequency ("I know the design I
    // want") separates them: the tank resonates at config.resonantFrequency (when stated), the bridge switches at
    // switchingFrequency, and the output voltage is what the tank gain delivers there (below).
    const bool driveAtFsw = cfg::get_bool(d.config, "driveAtSwitchingFrequency", false);
    double fr = d.switchingFrequency;
    if (cfg::has(d.config, "resonantFrequency")) {
        const double frStated = cfg::get(d.config, "resonantFrequency", 0.0);
        if (!(frStated > 0.0))
            throw std::invalid_argument("design_src: config.resonantFrequency must be > 0; got " + std::to_string(frStated));
        if (!driveAtFsw && std::abs(frStated - fr) > 1e-3 * fr)
            throw std::invalid_argument("design_src: resonantFrequency " + std::to_string(frStated) +
                                        " Hz differs from the operating switching frequency " + std::to_string(fr) +
                                        " Hz; Kirchhoff designs the series tank at resonance unless "
                                        "config.driveAtSwitchingFrequency forces the drive frequency");
        if (driveAtFsw) fr = frStated;
    }
    // Two-element series tank (no resonant Lm) for a turns ratio nT: Rac = 8n²/π²·Rload, Zr = Q·Rac, resonating at fr:
    // Lr = Zr/(2π·fr), Cr = 1/(2π·fr·Zr). Lm made large (10·Lr) so it does not load the resonance.
    // Explicit Lr / Cr (MAS seriesInductance / resonantCapacitance, as designRequirements pins): one given → the
    // other follows from fr; both given must resonate at the operating frequency.
    auto sizeTank = [&](double nT) {
        const double Rac = (8.0 * nT * nT) / (M_PI * M_PI) * Rload;
        const double Zr = cfg::get(d.config, "qualityFactor", kQualityFactor) * Rac;
        d.resonantFrequency = fr;
        d.resonantInductance = Zr / (2.0 * M_PI * fr);
        d.resonantCapacitance = 1.0 / (2.0 * M_PI * fr * Zr);
        const auto pinnedLr = req::provided_resonant_inductance(dr);
        const auto pinnedCr = req::provided_resonant_capacitance(dr);
        const double wr = 2.0 * M_PI * fr;
        if (pinnedLr) d.resonantInductance = *pinnedLr;
        if (pinnedCr) d.resonantCapacitance = *pinnedCr;
        if (pinnedLr && !pinnedCr) d.resonantCapacitance = 1.0 / (wr * wr * d.resonantInductance);
        if (pinnedCr && !pinnedLr) d.resonantInductance = 1.0 / (wr * wr * d.resonantCapacitance);
        if (pinnedLr && pinnedCr) {
            const double ftank = 1.0 / (2.0 * M_PI * std::sqrt(d.resonantInductance * d.resonantCapacitance));
            if (std::abs(ftank - fr) > 0.01 * fr)
                throw std::invalid_argument("design_src: the pinned Lr/Cr resonate at " + std::to_string(ftank) +
                                            " Hz, not at the " +
                                            (driveAtFsw ? "stated tank resonance " : "operating switching frequency ") +
                                            std::to_string(fr) + " Hz");
        }
        d.magnetizingInductance = req::provided_inductance(dr).value_or(
            cfg::get(d.config, "inductanceRatio", kLmRatio) * d.resonantInductance);
    };
    // CURRENT_DOUBLER output inductors Lo1/Lo2 (each carries Iout/2, ripple cancels at 2·fr). Unused by
    // the other variants. Lo = Vout/(4·fr·ΔI·Iout).
    d.outputInductance = d.outputVoltage / (4.0 * fr * cfg::ripple_ratio(d.config, 0.30) * Iout);
    double n;
    switch (d.rectifierType) {
        case RectifierType::CenterTapped:   n = etaConv * VbridgeSizing / (Ghr * (Vo + Vd));       break;
        case RectifierType::FullBridge:     n = etaConv * VbridgeSizing / (Ghr * (Vo + 2.0 * Vd)); break;
        case RectifierType::CurrentDoubler: {
            // The doubler has no unity peak to size against: what its tank delivers at resonance depends on its own
            // circuit (the output inductors in series with the leakage, the commutation while both diodes short the
            // winding). The ratio is the one whose tank, sized from it, delivers gainHeadroom·(Vo + Vd) at resonance at
            // Vin_min through that circuit (analytical::src_exact_tank at fs = f0), i.e. n·(Vo + Vd)·Ghr =
            // Mres(n)·η·Vbridge. Mres depends on n only weakly (the referred diode drop and the bridge capacitors'
            // share of Cr), so the fixed point is reached in a few steps from the ideal doubler (Vo + Vd = half the
            // winding's square, Mres = 1/2).
            n = 0.5 * etaConv * VbridgeSizing / (Ghr * (Vo + Vd));
            bool converged = false;
            for (int it = 0; it < 50 && !converged; ++it) {
                sizeTank(n);
                const double R0 = std::sqrt(d.resonantInductance / d.resonantCapacitance);
                const double Mres = analytical::src_exact_tank(1.0, R0 / (n * n * Rload),
                    analytical::src_tank_network(tank_circuit(d, Vd), d.resonantInductance, d.resonantCapacitance,
                                                 etaConv * VbridgeSizing, {n})).gain;
                const double nNext = Mres * etaConv * VbridgeSizing / (Ghr * (Vo + Vd));
                converged = std::abs(nNext - n) <= 1e-12 * n;
                n = nNext;
            }
            if (!converged)
                throw std::runtime_error("design_src: the current doubler's turns ratio (the tank's gain at resonance "
                                         "through its circuit) did not converge");
            break; }
        case RectifierType::VoltageDoubler:
            throw std::runtime_error("Kirchhoff SRC: voltageDoubler rectifier not supported "
                                     "(SRC variants: centerTapped, fullBridge, currentDoubler)");
    }
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(windable_main_ratio(n, n * Ghr));
    sizeTank(n);
    // MAS seriesResonant: Kirchhoff designs and operates the series tank AT resonance, fr = the operating
    // switching frequency, with an isolation transformer and a diode rectifier. Spec fields are checked against
    // that model and refused with the reason when they ask for something else.
    // The switching band bounds the frequency the bridge is driven at (= fr unless driveAtSwitchingFrequency).
    if (cfg::has(d.config, "minSwitchingFrequency") || cfg::has(d.config, "maxSwitchingFrequency")) {
        const double fmin = cfg::get(d.config, "minSwitchingFrequency", 0.0);
        const double fmax = cfg::get(d.config, "maxSwitchingFrequency", std::numeric_limits<double>::infinity());
        const double fsw = d.switchingFrequency;
        if (!(fsw >= fmin && fsw <= fmax))
            throw std::invalid_argument("design_src: the operating switching frequency " + std::to_string(fsw) +
                                        " Hz lies outside the switching-frequency band [" + std::to_string(fmin) +
                                        ", " + std::to_string(fmax) + "] Hz");
    }
    if (!cfg::get_bool(d.config, "isolated", true))
        throw std::invalid_argument("design_src: isolated=false (tank driving the rectifier directly) is not modelled; "
                                    "Kirchhoff's SRC has an isolation transformer");
    if (cfg::get_bool(d.config, "useSynchronousRectifier", false))
        throw std::invalid_argument("design_src: useSynchronousRectifier=true is not modelled; Kirchhoff's SRC "
                                    "rectifier is diode-based");

    d.switchDuty = cfg::get(d.config, "switchDutyFraction", kSwitchDuty);
    d.loadResistance = Rload;

    // ── Per-output legs (multi-output: N isolated secondaries, ABT #86) ──
    // Every rail hangs off the SAME series Lr–Cr tank + transformer primary. The per-rail turns ratio uses
    // the identical rectifier-variant formula as the main rail (with that rail's Vout_i, Vd_i), so
    // n_i·(Vout_i+…Vd_i) = Vbridge/Ghr is EQUAL across rails — i.e. every secondary reflects to the same
    // primary clamp and conducts together (the coupled-winding condition that makes multi-output work).
    // outputs[0] reproduces the scalars above byte-for-byte.
    auto nForRail = [&](double Vo_i, double Vd_i) -> double {
        switch (d.rectifierType) {
            case RectifierType::CenterTapped:   return etaConv * VbridgeSizing / (Ghr * (Vo_i + Vd_i));
            case RectifierType::FullBridge:     return etaConv * VbridgeSizing / (Ghr * (Vo_i + 2.0 * Vd_i));
            case RectifierType::CurrentDoubler:   // the same clamp as the main rail: n_i·(Vo_i + Vd_i) = n·(Vo + Vd)
                return n * (Vo + Vd) / (Vo_i + Vd_i);
            case RectifierType::VoltageDoubler:
                throw std::runtime_error("Kirchhoff SRC: voltageDoubler rectifier not supported");
        }
        throw std::runtime_error("Kirchhoff SRC: unreachable rectifier type");
    };
    const int wpo = rectifier_windings_per_output(d.rectifierType);   // 2 (CT) | 1 (FB/CD)
    const size_t nOut = dr.at("outputs").size();
    for (size_t i = 0; i < nOut; ++i) {
        SrcOutputLeg leg{};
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
            const double ni = windable_ratio(nForRail(leg.voltage, leg.diodeDrop));
            leg.turnsRatio = req::provided_turns_ratio(dr, wpo * i).value_or(ni);
            leg.outputInductance = leg.voltage /
                (4.0 * d.resonantFrequency * cfg::ripple_ratio(d.config, 0.30) * iout_i);
        }
        leg.loadResistance = leg.voltage / iout_i;
        d.outputs.push_back(leg);
    }

    // Shared tank re-sizing for N reflected loads (ABT #86): each rail reflects an AC-equivalent
    // Rac_i = 8·n_i²/π²·Rload_i to the primary; the tank sees them in PARALLEL, so size the characteristic
    // impedance against the parallel combination Rac_total = 1/Σ(1/Rac_i), keeping the design Q relative to
    // the TOTAL load (Zr = Q·Rac_total). fr is unchanged (Lr·Cr fixed), so the main rail still resonates at
    // fsw. Guarded on nOut>1 so the single-output tank (Zr = Q·Rac above) stays byte-identical.
    // A pinned tank (designRequirements desiredResonantInductance / desiredResonantCapacitance, applied above) is
    // the tank: it is never re-sized here (ABT #2160 — a design evaluated at another input voltage keeps it).
    const bool tankPinned = req::provided_resonant_inductance(dr).has_value() ||
                            req::provided_resonant_capacitance(dr).has_value();
    if (nOut > 1 && !tankPinned) {
        double gac = 0.0;   // Σ 1/Rac_i  (parallel reflected conductance)
        for (const auto& leg : d.outputs)
            gac += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * leg.loadResistance);
        const double RacTotal = 1.0 / gac;
        const double ZrTotal = cfg::get(d.config, "qualityFactor", kQualityFactor) * RacTotal;
        d.resonantInductance = ZrTotal / (2.0 * M_PI * fr);
        d.resonantCapacitance = 1.0 / (2.0 * M_PI * fr * ZrTotal);
        d.magnetizingInductance = req::provided_inductance(dr).value_or(
            cfg::get(d.config, "inductanceRatio", kLmRatio) * d.resonantInductance);
    }

    // ── Forced drive frequency (ABT #1539) ──
    // Driven at a forced frequency the output voltage is a RESULT, at resonance too (gain 1 there delivers the
    // design's gain headroom above the target, which the default path leaves to the closed-loop regulator): the
    // series tank's exact steady-state gain M (analytical::src_exact_tank through the converter circuit, the model
    // analytical_src uses: Lm, leakage, split caps, diode drop, ABT #2179) into the design load
    // delivers, per rail,
    // n_i·(Vo_i + k·Vd_i) = M·η·Vbridge (CT, CD: k 1; FB: k 2), the same relation
    // the ratio above is sized from at M = 1/headroom. The load resistance is kept; the power follows V²/R. Below
    // resonance the tank input is capacitive (no ZVS) and outside this model: that throws.
    d.tankGain = 1.0;
    // The reflected AC load the series tank drives (all rails in parallel; the current doubler's own circuit is part of
    // the tank network, so it reflects its load as the others do) and
    // the series tank's exact steady-state gain into it (ABT #2173: the state-plane solution, which replaced the FHA
    // divider Rac/|Rac + jX| — FHA overstates the gain above resonance, so the deck delivered less than designed).
    // The exact model takes the rectifier's DC resistance referred to the primary, Re = π²/8·Rac.
    auto reflectedRac = [&]() {
        double gac = 0.0;
        for (const auto& leg : d.outputs) {
            const double rE = leg.loadResistance;
            gac += (M_PI * M_PI) / (8.0 * leg.turnsRatio * leg.turnsRatio * rE);
        }
        return 1.0 / gac;
    };
    const double tankF0 = 1.0 / (2.0 * M_PI * std::sqrt(d.resonantInductance * d.resonantCapacitance));
    const double tankR0 = std::sqrt(d.resonantInductance / d.resonantCapacitance);
    auto loadConductance = [&]() { return tankR0 / (M_PI * M_PI / 8.0 * reflectedRac()); };   // R0/Re
    // The tank sees the bridge's own voltage. The circuit around it is the deck's (ABT #2179; the current doubler's output inductors included).
    const analytical::SrcTankNetwork tankNetwork = analytical::src_tank_network(
        src_tank_circuit(d), d.resonantInductance, d.resonantCapacitance, Vbridge, leg_turns_ratios(d));
    auto tankGainAt = [&](double f) {
        return analytical::src_exact_tank(f / tankF0, loadConductance(), tankNetwork).gain; };
    if (driveAtFsw) {
        const double fsw = d.switchingFrequency;
        const double ftank = 1.0 / (2.0 * M_PI * std::sqrt(d.resonantInductance * d.resonantCapacitance));
        if (fsw < ftank * (1.0 - 1e-6))   // analytical_src's tolerance: fsw == fr is resonance, not below it
            throw std::invalid_argument("design_src: driven at " + std::to_string(fsw) +
                                        " Hz, below the series-tank resonance " + std::to_string(ftank) +
                                        " Hz, the tank input is capacitive (no ZVS): below-resonance operation is not "
                                        "modelled. Drive at or above the resonance");
        const double M = tankGainAt(fsw);
        d.tankGain = M;
        for (size_t i = 0; i < d.outputs.size(); ++i) {
            auto& leg = d.outputs[i];
            const double k = d.rectifierType == RectifierType::FullBridge ? 2.0 : 1.0;
            const double delivered = M * Vbridge / leg.turnsRatio - k * leg.diodeDrop;
            if (!(delivered > 0.0))
                throw std::invalid_argument("design_src: driven at " + std::to_string(fsw) + " Hz the tank gain is " +
                                            std::to_string(M) + ", which leaves output " + std::to_string(i + 1) +
                                            " no positive voltage above its rectifier drop");
            leg.voltage = delivered;
            leg.power = delivered * delivered / leg.loadResistance;
        }
        d.outputVoltage = d.outputs.at(0).voltage;
        d.outputPower = d.outputs.at(0).power;
    } else {
        // ── Frequency regulation over the input range (ABT #2160) ──
        // The SRC regulates by frequency: the tank gain peaks at resonance (M = 1) and falls monotonically above it
        // (the inductive, ZVS branch). At EVERY operating input, the range minimum included (Alf 2026-10-31, ABT
        // #2171), the bridge runs at the frequency that delivers exactly the target output: the main rail needs
        //   n·(Vo + k·Vd) = M·Vbridge   ⇒   M = n·(Vo + k·Vd)/Vbridge
        // (the relation the ratio above is sized from), and the exact tank (analytical::src_exact_frequency_ratio,
        // ABT #2173) gives the frequency of that gain into the design's reflected load. At Vin_min that gain is the
        // efficiency/gainHeadroom the ratio carries; higher inputs run higher. A
        // gain above 1 (an input below Vin_min, or a pinned ratio too large) is above the resonance peak: no
        // frequency delivers it, so it throws; so does a solved frequency outside a stated switching band.
        const double Vin = d.inputVoltage;
        const double kMain = d.rectifierType == RectifierType::FullBridge ? 2.0 : 1.0;   // rectifier drops in the path
        const double VdMain = d.outputs.at(0).diodeDrop;
        const double nMain = d.outputs.at(0).turnsRatio;
        // The main rail's output at tank gain M.
        auto railAtGain = [&](double M) { return M * Vbridge / nMain - kMain * VdMain; };
        const double Mt = nMain * (Vo + kMain * VdMain) / Vbridge;
        if (!(Mt > 0.0))
            throw std::invalid_argument("design_src: the main rail needs a non-positive tank gain " + num(Mt));
        const double Mres = tankGainAt(tankF0);   // through the circuit the gain at resonance is not exactly 1
        if (Mt > Mres)
            throw std::invalid_argument(
                "design_src: at the input voltage " + num(Vin) + " V the series tank at its resonance (the SRC's "
                "maximum gain above it) delivers only " + num(railAtGain(Mres)) + " V of the " + num(Vo) +
                " V output: the turns ratio " + num(d.turnsRatio) + " is sized for the range minimum " + num(vinMin) +
                " V, and the SRC can only step down from there");
        const double fOp = analytical::src_exact_frequency_ratio(Mt, loadConductance(), tankNetwork) * tankF0;
        if (cfg::has(d.config, "maxSwitchingFrequency")) {
            const double fmax = cfg::get(d.config, "maxSwitchingFrequency", 0.0);
            if (fOp > fmax)
                throw std::invalid_argument(
                    "design_src: at the input voltage " + num(Vin) + " V the output needs the bridge at " +
                    num(fOp) + " Hz, above the switching band maximum " + num(fmax) + " Hz; at " + num(fmax) +
                    " Hz the tank still delivers " + num(railAtGain(tankGainAt(fmax))) +
                    " V of the " + num(Vo) + " V output");
        }
        if (cfg::has(d.config, "minSwitchingFrequency") && fOp < cfg::get(d.config, "minSwitchingFrequency", 0.0))
            throw std::invalid_argument("design_src: the operating frequency " + num(fOp) + " Hz at the input voltage " +
                                        num(Vin) + " V lies below the switching band minimum " +
                                        num(cfg::get(d.config, "minSwitchingFrequency", 0.0)) + " Hz");
        d.switchingFrequency = fOp;
        d.tankGain = Mt;
    }
    // Output capacitors, at the lowest frequency this converter runs at: the tank's resonance, or the one it is driven
    // at below it. A current doubler's come after its inductors, whose ripples cancel only while the two halves are
    // equal: one inductor's ripple. Pinned (config.outputCapacitance, one value per output): as given.
    const double lowestFrequency = std::min(d.switchingFrequency, tankF0);
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "SRC");
    // What a rectified output's capacitor carries, per ampere of load: the tank's current less the magnetizing one,
    // rectified, about its mean. The pulses narrow as the frequency rises, so it is largest at the highest input.
    // From the same tanks, the resonant capacitor's peak voltage at the worst input.
    CapacitorCurrent perAmpere;
    {
        auto rectified = [&](const analytical::SrcExactTank& tank) {
            constexpr int kSamples = 100;   // of the half period
            double mean = 0.0, square = 0.0, peak = 0.0;
            for (int s = 0; s < kSamples; ++s) {
                const auto state = tank.state(tank.halfPeriod * (s + 0.5) / kSamples);
                const double current = std::fabs(state.i - state.im);
                mean += current / kSamples;
                square += current * current / kSamples;
                peak = std::max(peak, current);
            }
            return CapacitorCurrent{std::sqrt(std::max(0.0, square / (mean * mean) - 1.0)), peak / mean};
        };
        auto account = [&](const analytical::SrcExactTank& tank, double bridge) {
            d.resonantCapacitorPeakVoltage = std::max(d.resonantCapacitorPeakVoltage, tank.capacitorPeak * bridge / d.efficiency);
            if (d.rectifierType != RectifierType::CurrentDoubler) perAmpere = worst_of(perAmpere, rectified(tank));
        };
        account(analytical::src_exact_tank(d.switchingFrequency / tankF0, loadConductance(), tankNetwork), Vbridge);
        if (!driveAtFsw)
            for (double vin : {d.inputVoltageMin, d.inputVoltageMax}) {
                const double bridge = Vbridge * vin / d.inputVoltage;
                const auto network = analytical::src_tank_network(src_tank_circuit(d), d.resonantInductance,
                                                                  d.resonantCapacitance, bridge, leg_turns_ratios(d));
                const double gain = d.tankGain * d.inputVoltage / vin;
                if (gain > analytical::src_exact_tank(1.0, loadConductance(), network).gain) continue;   // refused there
                account(analytical::src_exact_tank(analytical::src_exact_frequency_ratio(gain, loadConductance(), network),
                                                   loadConductance(), network), bridge);
            }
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
                : cfg::capacitance_for_resonant_pulses(d.config, leg.voltage / leg.loadResistance, lowestFrequency,
                                                       tankF0, leg.voltage);
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    return d;
}

json build_src_tas(const SrcDesign& d) {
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

    // --- resonant-tank stresses: the exact tank solution (ABT #2173), the same one the transformer windings below
    // are emitted from by analytical_src, so the Lr / switch ratings, the windings and the ngspice deck describe one
    // current. The bridge presents a ±Vdrive square (Vdrive = Vin/2 half-bridge, Vin full-bridge — ABT #91) to the
    // series tank, which drives the reflected load Re = 1/Σ(1/(n_i²·R_i)) (the winding-terminal load of each rail). At
    // resonance the current is a sine; above it, two arcs per half period (analytical::SrcExactTank). Unlike LLC the
    // magnetizing Lm is large (10·Lr); the tank is solved through the deck's circuit (Lm, leakage, split caps, diode drop —
    // ABT #2179), so the current below is the primary winding's, magnetizing current included.
    // Evaluated at the frequency the bridge switches at: the regulated frequency that delivers Vo at every input,
    // Vin_min included (ABT #2160 #2171), the forced switchingFrequency under config.driveAtSwitchingFrequency (ABT #1539).
    namespace AN = Kirchhoff::analytical;
    const double fr   = d.switchingFrequency, Tfr = 1.0 / fr;
    const double Vdrive = d.fullBridge ? d.inputVoltage : d.inputVoltage / 2.0;   // bridge-leg amplitude
    const double Iout = d.outputPower / d.outputVoltage;
    // Each rail's winding-terminal voltage and current: CD/VD reflect the winding through an output doubler, so n was
    // sized against the WINDING terminal (VD: Vo/2 & 2·Iout); FB/CT feed the winding directly, and so does the current
    // doubler here: its output inductors are part of the tank circuit, whose solution gives its winding's waveforms.
    std::vector<double> vEmbeds, iEmbeds, nEmbeds;
    for (const auto& leg : d.outputs) {
        const double iout_i = leg.power / leg.voltage;
        double vE = leg.voltage, iE = iout_i;
        if (d.rectifierType == RectifierType::VoltageDoubler) { vE = leg.voltage / 2.0; iE = 2.0 * iout_i; }
        vEmbeds.push_back(vE); iEmbeds.push_back(iE); nEmbeds.push_back(leg.turnsRatio);
    }
    double reflectedConductance = 0.0;   // 1/Re
    for (size_t i = 0; i < vEmbeds.size(); ++i)
        reflectedConductance += iEmbeds[i] / (vEmbeds[i] * nEmbeds[i] * nEmbeds[i]);
    const double tankR0 = std::sqrt(d.resonantInductance / d.resonantCapacitance);
    const double tankF0 = 1.0 / (2.0 * M_PI * std::sqrt(d.resonantInductance * d.resonantCapacitance));
    // Solved through the deck's circuit (ABT #2179): the tank current includes Lm's magnetizing current.
    const AN::SrcCircuit tankCircuit = src_tank_circuit(d);
    const AN::SrcExactTank tank = AN::src_exact_tank(
        fr / tankF0, tankR0 * reflectedConductance,
        AN::src_tank_network(tankCircuit, d.resonantInductance, d.resonantCapacitance, Vdrive, nEmbeds));
    const double ItankRms  = tank.currentRms() * Vdrive / tankR0 / d.efficiency;   // primary winding current, with its margin
    const double ItankPk   = tank.currentPeak() * Vdrive / tankR0 / d.efficiency;
    const double ItankPkPk = 2.0 * ItankPk;
    const int wpo = rectifier_windings_per_output(d.rectifierType);  // 2 (CT) | 1 (FB/CD)
    // Secondary rectifier current peak: a rectified half-sine of the reflected tank current, pk=(π/2)·Iout
    // (same for every rectifier variant; the diode reverse-block level and winding count differ elsewhere).
    const double IsecPk = (M_PI / 2.0) * Iout;
    // Resonant-inductor winding voltage (sinusoidal at fr): i·Zr, Zr=2π·fr·Lr. The TRANSFORMER winding
    // voltages come from the embedded analytical-SRC excitations below, not an inline reflected-clamp calc.
    const auto transformer = commutation::resonant_transformer(d.config, d.magnetizingInductance, d.resonantInductance,
                                                               kTransformerCoupling, "build_src_tas: ");
    const double Zr     = 2.0 * M_PI * fr * transformer.separateInductance;
    const double vLrPk  = ItankPk * Zr, vLrRms = vLrPk / std::sqrt(2.0), vLrPkPk = 2.0 * vLrPk;

    // --- semiconductor requirements (sourceable) ---
    // Primary half-bridge MOSFETs Q1/Q2 each block the full bus Vin when off and carry the resonant
    // tank current (peak ItankPk, rms ItankRms — the same primary current that drives the magnetic).
    const double ratedVdsQ = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOnQ  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (ItankRms * ItankRms);
    const json reqQ = req::mosfet("mainSwitch", ratedVdsQ, ItankPk, maxRdsOnQ);
    // Center-tapped rectifier diodes D1/D2: each non-conducting half is reverse-biased to ~2·Vout, and
    // conducts a rectified half-sine of the reflected tank current (peak IsecPk, avg current Iout).
    // NOT a body diode — an independent output rectifier.
    const double ratedVrD = 2.0 * d.outputVoltage / cfg::v_derate_diode(d.config);
    const json reqD = req::diode(ratedVrD, IsecPk, req::rectifier_drop(d.config, d.outputPower / d.outputVoltage));

    json cr; cr["capacitor"] = json::object();
    cr["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.resonantCapacitance;
    cr["inputs"]["designRequirements"]["ratedVoltage"] = d.resonantCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config);
    cr["inputs"]["designRequirements"]["minimumRippleCurrent"] = ItankRms;
    // RESONANT cap: it sets the series-tank frequency, so it must be sourced CLOSE to nominal. The default
    // fill treats capacitance as a ripple MINIMUM and oversizes up to 2x (and may pick a lossy electrolytic),
    // which detunes the SRC tank — fr drops below fsw, so the converter is dragged far below resonance with
    // large circulating current (poor efficiency). role=resonant picks the NEAREST film value (abt #54, as
    // the LLC Cr already does). NOTE: unlike LLC/CLLC the SRC magnetizing Lm is deliberately kept LARGE
    // (10·Lr, out of the resonance), so a pinned Lm does NOT detune the Lr–Cr tank — no Lr/Cr re-sizing here.
    cr["inputs"]["designRequirements"]["role"] = "resonant";

    // Resonant inductor Lr: its OWN single-winding magnetic (carries the full sinusoidal tank current).
    json lr; lr["magnetic"] = json::object();
    lr["inputs"] = req::magnetic_inputs(transformer.separateInductance, 0.2, /*single winding*/ {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("sinusoidal", fr, ItankPk, ItankRms, 0.0, ItankPkPk, std::nullopt,
                                    vLrPk, vLrRms, 0.0, vLrPkPk)});

    // Transformer: primary Lpri = Lm; CT has TWO secondary half-windings per output (turnsRatios=[n,n,…]),
    // FB/CD ONE ([n,…]). K=0.999 (MKF). windings = primary + wpo·nOut secondaries. Multi-output (ABT #86):
    // each rail's windings reuse the same isolationSide ordinal (CT halves share a centre tap); rail i gets
    // isolation_side(1+i). Single-output produces exactly [n]/[n,n] + [primary,secondary(,secondary)].
    const size_t nOut = d.outputs.size();
    std::vector<std::string> isoSides{"primary"};
    std::vector<double> turnsRatios;
    for (size_t i = 0; i < nOut; ++i) {
        const std::string side = req::isolation_side(1 + i);
        for (int w = 0; w < wpo; ++w) { isoSides.push_back(side); turnsRatios.push_back(d.outputs[i].turnsRatio); }
    }
    // Transformer (T1) EMBEDDED excitations from the same exact tank solution (analytical_src), fed the winding-terminal
    // V/I per rail computed above. bridgeVoltageFactor = 0.5 half-bridge | 1.0 full-bridge (ABT #91; analytical_src's
    // own default is the full-bridge 1.0); turnsRatios/V/I are PER OUTPUT (CENTER_TAPPED splits each into 2
    // half-windings).
    const AN::SrcRectifier rect = (d.rectifierType == RectifierType::CenterTapped)
                                  ? AN::SrcRectifier::CENTER_TAPPED : AN::SrcRectifier::FULL_BRIDGE;
    const MAS::OperatingPoint aopT1 = AN::analytical_src(d.inputVoltage, vEmbeds, iEmbeds, nEmbeds, fr,
                                                         d.resonantInductance, d.resonantCapacitance,
                                                         d.fullBridge ? 1.0 : 0.5, rect, tankCircuit, d.efficiency);
    const std::vector<json> windings = AN::excitations_processed(aopT1, "T1");
    json t1; t1["magnetic"] = json::object();
    t1["inputs"] = req::magnetic_inputs(d.magnetizingInductance, 0.1, turnsRatios, isoSides,
        std::nullopt, 25.0, windings);
    req::set_insulation_requirement(t1["inputs"], d.isolationVoltage, d.config);
    // One leakage entry PER SECONDARY winding (ABT #172, as the LLC): up to Lr, and the separate inductor is what the
    // transformer's own leakage leaves (ABT #4227).
    req::set_leakage_requirement(t1["inputs"], turnsRatios.size(), transformer.leakage, d.resonantInductance);

    auto busCap = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = bus_split_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = (0.5 * d.inputVoltageMax +
            0.5 * d.resonantCapacitance * d.resonantCapacitorPeakVoltage / bus_split_cap(d.config)) / cfg::v_derate_capacitor(d.config);   // half the bus, moved by half the tank capacitor's charge
        // each takes half of the tank current, one way and the other
        req::state_capacitor_current(c["inputs"]["designRequirements"], {0.5 * ItankRms, ItankPk}, 0.5 * d.inputVoltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
        return c; };

    json cout; cout["capacitor"] = json::object();
    cout["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cout["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cout["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Cap-divider BALANCING resistors — give the bus-split midpoint msplit a DC reference at Vbus/2.
    // Without them msplit (Chi/Clo junction + transformer primary) has no DC path -> singular MNA
    // matrix -> garbage Vout at off-design frequencies and the regulator never converges (abt #54).
    auto balR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = 100000.0;
        dr["powerRating"] = 0.5;
        dr["role"] = "bleed"; return c; };   // RAS has no "balancing" role: a split-cap bleeder (ABT #1674)
    // Half-bridge switching-node numerical dV/dt snubber (Csw -> stripped when the FET carries real Coss).
    // The IDEAL switch slews sw_node infinitely fast; at some operating points ngspice can't resolve the
    // edge and aborts ("Timestep too small ... node sw_node"). A small cap to ground mimics Coss so the
    // ideal deck converges; named Csw* so the assembler drops it once a real FET's Coss does the limiting
    // physically, leaving the DATASHEET/MKF_MODEL deck untouched (abt #54).
    auto swSnub = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = 100e-12;
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltageMax / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c); return c; };   // sw-node dV/dt aid — tagged for the real strip (ABT #96)
    // Full-bridge rectifier: each secondary winding terminal's capacitance to the secondary return (the return
    // diode's junction, cfg::kSrcRectifierNodeCap). Without it the secondary's common mode has no capacitance while
    // the four diodes block, and ngspice aborts at the tank-current zero crossings (ABT #2189). Lossless; tagged for
    // the real strip like Csw (a real diode carries its own junction capacitance).
    auto recNodeCap = [&](double railVoltage) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::src_rectifier_node_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = railVoltage / cfg::v_derate_capacitor(d.config);   // a winding end swings between the rails
        cfg::mark_numerical_aid(c); return c; };
    // Centre-tapped rectifier: each secondary winding end's (sec_top, sec_bot) capacitance to the secondary return,
    // cfg::kSrcSecondaryNodeCap. Without it a rectifier diode's turn-on falling on a gate-edge breakpoint aborted the
    // transient (Timestep too small at the Q2 turn-on of the start-up, decided by the stimulus timing to the ppm).
    // Lossless; tagged for the real strip like Cja/Cjb, and named Csw* like every SRC dV/dt aid.
    auto secNodeCap = [&](double railVoltage) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::src_secondary_node_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = 2.0 * railVoltage / cfg::v_derate_capacitor(d.config);   // a winding end swings to 2 Vout
        cfg::mark_numerical_aid(c); return c; };
    // CURRENT_DOUBLER output inductor (single-winding magnetic; carries Iout/2 DC with 2·fr ripple).
    auto outInductor = [&]() { json m; m["magnetic"] = json::object();
        const double Idc = Iout / 2.0, Irip = cfg::ripple_ratio(d.config, 0.30) * Idc;
        m["inputs"] = req::magnetic_inputs(d.outputInductance, 0.3, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", 2.0 * fr, Idc + Irip / 2.0, Idc, Idc, Irip, std::nullopt,
                                    d.outputVoltage, d.outputVoltage / std::sqrt(2.0), 0.0, 2.0 * d.outputVoltage)});
        return m; };
    // CURRENT_DOUBLER loop-breaker R: secondary winding + Lo1 + Lo2 form an all-inductor loop (singular
    // at DC). A tiny series resistance (~mΩ) in one output-inductor leg breaks it without dissipating.
    auto loopBreakR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::loop_breaker_res(d.config, d.loadResistance);
        dr["powerRating"] = 0.25; return c; };   // no RAS role fits a loop breaker; role is optional (ABT #1674)

    json cell; cell["name"] = "src-cell";
    // Cell ports: vin/gnd/vout/g1/g2 for the main rail; extra isolated rails append a vout<i> port below.
    // sgnd is the isolated secondary return (ABT #778)
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1"), port("g2")};

    // Primary side: series resonant tank + either a split-cap half-bridge or a 4-MOSFET full bridge
    // (config.bridgeType, ABT #91), identical secondary rectifier for both. The half-bridge branch + the CT
    // rectifier reproduce the original validated card ORDER exactly (this split-cap resonant deck is
    // order-sensitive in ngspice, abt #54): Csw1 after Cout; gate nets last. The rectifier carries no RC snubbers
    // (ABT #2179: as numerical aids they loaded the tank by 4-7 % above resonance; ngspice converges without them).
    std::vector<json> comps;
    std::vector<json> conns;
    std::vector<json> gndPrimary;
    if (!d.fullBridge) {
        // Half-bridge: Q1 (vbus->sw), Q2 (sw->gnd); Dq1/Dq2 body diodes; split caps Chi/Clo set the midpoint
        // msplit (= Vbus/2): sw_node -> Cr -> Lr -> Lpri(=Lm) -> msplit. Csw1 declared with the rectifier below.
        comps = {
            comp("Q1", mosfetReq(reqQ)), comp("Q2", mosfetReq(reqQ)),
            comp("Dq1", diode()), comp("Dq2", diode()),   // Dq1/Dq2 = Q1/Q2 body diodes -> bare seed (deferred)
            comp("Chi", busCap()), comp("Clo", busCap()),
            comp("Rbal_hi", balR()), comp("Rbal_lo", balR()),   // define bus-split midpoint at DC (abt #54)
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
        // Full bridge (ABT #91): 4 MOSFETs Q1..Q4 + ZVS body diodes drive the tank at ±Vin between the leg
        // midpoints node_a/node_b — no split cap. Diagonal pairs (Q1,Q4) and (Q2,Q3) switch together -> ±Vin (bridge
        // factor 1.0). Tank: node_a -> Cr -> Lr -> Lpri(=Lm) -> node_b. Csw1 on node_a (declared with the
        // rectifier below to keep the shared card order), Csw2 on node_b (declared here).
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

    // Shared ground-return endpoints: the primary side first, then each rail appends its own returns. Pushed
    // as ONE gnd_net after the extra-rail loop (prt("gnd") last). Single-output reproduces the original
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
            "Kirchhoff SRC: a negative output rail is only supported for the centerTapped and fullBridge "
            "rectifiers. The current/voltage-doubler variants add output inductors / a capacitor "
            "stack, whose mirror is not the same transformation and has not been verified — refusing "
            "rather than emitting a deck that would silently regulate to the wrong polarity.");
    }
    switch (d.rectifierType) {
    case RectifierType::CenterTapped: {
        comps.insert(comps.end(), {comp("D1", diodeReq(reqD)), comp("D2", diodeReq(reqD)), comp("Cout", cout),
            comp("Csw1", swSnub()), comp("Cswst", secNodeCap(d.outputVoltage)), comp("Cswsb", secNodeCap(d.outputVoltage))});
        conns.push_back(conn("sec_top", {pin("T1", "secondary1_start"), pin("D1", rA), pin("Cswst", "1")}));
        conns.push_back(conn("sec_bot", {pin("T1", "secondary2_end"), pin("D2", rA), pin("Cswsb", "1")}));
        railEps = {pin("D1", rK), pin("D2", rK), pin("Cout", "1")};
        secGndEps = {pin("T1", "secondary1_end"), pin("T1", "secondary2_start"), pin("Cout", "2"),
                     pin("Cswst", "2"), pin("Cswsb", "2")};
        break; }
    case RectifierType::FullBridge: {
        comps.insert(comps.end(), {comp("DH1", diodeReq(reqD)), comp("DH2", diodeReq(reqD)),
            comp("DL1", diodeReq(reqD)), comp("DL2", diodeReq(reqD)), comp("Cout", cout),
            comp("Csw1", swSnub()), comp("Cja", recNodeCap(d.outputVoltage)), comp("Cjb", recNodeCap(d.outputVoltage))});
        // The LOW-side pair is the mirror of the high-side pair, so it uses the
        // aliases the other way round: a bridge's return diode conducts GROUND ->
        // winding, which puts its winding-facing end at rK and its ground-facing
        // end at rA. Written with rA on the winding (copied from the DH lines just
        // above) both DL diodes point winding -> ground instead, and every positive
        // half-cycle is shorted to ground through one of them: the output never
        // charges. That is what it did — Vout settled at -0.07 V, one diode drop
        // below ground, at an efficiency of 8e-05.
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_start"), pin("DH1", rA),
                                       pin("DL1", rK), pin("Cja", "1")}));
        conns.push_back(conn("sec_b", {pin("T1", "secondary1_end"), pin("DH2", rA),
                                       pin("DL2", rK), pin("Cjb", "1")}));
        railEps = {pin("DH1", rK), pin("DH2", rK), pin("Cout", "1")};
        secGndEps = {pin("DL1", rA), pin("DL2", rA), pin("Cout", "2"), pin("Cja", "2"), pin("Cjb", "2")};
        break; }
    case RectifierType::CurrentDoubler: {
        comps.insert(comps.end(), {comp("D1", diodeReq(reqD)), comp("D2", diodeReq(reqD)),
            comp("Lo1", outInductor()), comp("Lo2", outInductor()), comp("Rlb", loopBreakR()),
            comp("Cout", cout), comp("Csw1", swSnub())});
        conns.push_back(conn("node_a", {pin("T1", "secondary1_start"), pin("D1", rK),
                                        pin("Lo1", "primary_start")}));
        conns.push_back(conn("node_b", {pin("T1", "secondary1_end"), pin("D2", rK),
                                        pin("Lo2", "primary_start")}));
        conns.push_back(conn("lo2_out", {pin("Lo2", "primary_end"), pin("Rlb", "1")}));
        railEps = {pin("Lo1", "primary_end"), pin("Rlb", "2"), pin("Cout", "1")};
        secGndEps = {pin("D1", rA), pin("D2", rA), pin("Cout", "2")};
        break; }
    case RectifierType::VoltageDoubler:
        throw std::runtime_error("Kirchhoff SRC: voltageDoubler rectifier not supported");
    }

    // Rail polarity (ABT #904): a NEGATIVE rail is the same rectifier with its two output terminals
    // relabelled — nothing is reversed, so every variant mirrors without variant-specific code.
    railEps.push_back(prt("vout"));
    conns.push_back(conn("vout_net", railEps));
    sgndEps.insert(sgndEps.end(), secGndEps.begin(), secGndEps.end());

    // ── Extra isolated rails (outputs[1..], ABT #86) ──
    // Each hangs its own diode rectifier + output cap on its dedicated transformer secondary winding(s) and
    // exposes an external vout<i> port (the assembler synthesizes that rail's load). Rail i's secondary
    // windings are secondary(base)/secondary(base+1) (1-based over ALL secondaries) with base = wpo·i+1.
    // Only the pure-diode rectifiers (CT/FB) are generalized to N rails; the currentDoubler adds per-rail
    // output inductors + loop-breakers (not yet ported), so a multi-output CD spec throws loudly.
    for (size_t i = 1; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const double iout_i = leg.power / leg.voltage;
        const std::string sfx = std::to_string(i + 1);                 // "2", "3", …
        const size_t base = wpo * i + 1;                               // 1-based first secondary winding
        const std::string voutP = "vout" + sfx;
        // Per-rail rectifier diode rating: reverse-blocks ~2·Vout_i (CT) and carries the reflected half-sine.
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
            const std::string D1 = "D1_" + sfx, D2 = "D2_" + sfx, Co = "Cout_" + sfx, Cst = "Cswst_" + sfx,
                Csb = "Cswsb_" + sfx;
            comps.insert(comps.end(), {comp(D1.c_str(), diodeReq(reqDi)), comp(D2.c_str(), diodeReq(reqDi)),
                comp(Co.c_str(), couti), comp(Cst.c_str(), secNodeCap(leg.voltage)),
                comp(Csb.c_str(), secNodeCap(leg.voltage))});
            conns.push_back(conn(("sec_top" + sfx).c_str(), {pin("T1", wA.c_str()), pin(D1.c_str(), "anode"),
                                                             pin(Cst.c_str(), "1")}));
            conns.push_back(conn(("sec_bot" + sfx).c_str(), {pin("T1", wBe.c_str()), pin(D2.c_str(), "anode"),
                                                             pin(Csb.c_str(), "1")}));
            legRail = {pin(D1.c_str(), "cathode"), pin(D2.c_str(), "cathode"), pin(Co.c_str(), "1")};
            legGnd  = {pin("T1", wAe.c_str()), pin("T1", wB.c_str()), pin(Co.c_str(), "2"),
                       pin(Cst.c_str(), "2"), pin(Csb.c_str(), "2")};
            break; }
        case RectifierType::FullBridge: {
            const std::string DH1 = "DH1_" + sfx, DH2 = "DH2_" + sfx, DL1 = "DL1_" + sfx, DL2 = "DL2_" + sfx,
                Co = "Cout_" + sfx, Cja = "Cja_" + sfx, Cjb = "Cjb_" + sfx;
            comps.insert(comps.end(), {comp(DH1.c_str(), diodeReq(reqDi)), comp(DH2.c_str(), diodeReq(reqDi)),
                comp(DL1.c_str(), diodeReq(reqDi)), comp(DL2.c_str(), diodeReq(reqDi)), comp(Co.c_str(), couti),
                comp(Cja.c_str(), recNodeCap(leg.voltage)), comp(Cjb.c_str(), recNodeCap(leg.voltage))});
            conns.push_back(conn(("sec_a" + sfx).c_str(), {pin("T1", wA.c_str()), pin(DH1.c_str(), "anode"),
                                                           pin(DL1.c_str(), "cathode"), pin(Cja.c_str(), "1")}));
            conns.push_back(conn(("sec_b" + sfx).c_str(), {pin("T1", wAe.c_str()), pin(DH2.c_str(), "anode"),
                                                           pin(DL2.c_str(), "cathode"), pin(Cjb.c_str(), "1")}));
            legRail = {pin(DH1.c_str(), "cathode"), pin(DH2.c_str(), "cathode"), pin(Co.c_str(), "1")};
            legGnd  = {pin(DL1.c_str(), "anode"), pin(DL2.c_str(), "anode"), pin(Co.c_str(), "2"),
                       pin(Cja.c_str(), "2"), pin(Cjb.c_str(), "2")};
            break; }
        default:
            throw std::invalid_argument("Kirchhoff SRC multi-output: rectifierType '" +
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
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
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
        pstage("srcCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "sgnd", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("srcCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("srcCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("srcCell", "sgnd")}),
        isc("Vout", "externalPort", "output", {sp("srcCell", "vout")})};
    for (size_t i = 1; i < nOut; ++i) {
        const std::string g = "Vout" + std::to_string(i + 1), pt = "vout" + std::to_string(i + 1);
        iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("srcCell", pt.c_str())}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    auto stim = [&](const char* sw, double phaseDeg) {
        json st; st["stage"] = "srcCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        // Each switch conducts switchDuty from its phase; the rest of its half period is the dead time before the
        // other switch turns on, stated as the drive's deadTime (DriveTiming.hpp).
        drive_timing::set_pwm_timing(st["waveform"], d.switchDuty, phaseDeg, 0.5 - d.switchDuty, d.switchingFrequency);
        return st; };
    // Full bridge: Q4 repeats Q1's timing and Q3 repeats Q2's, each on its own gate net, referenced to its own source.
    tas["simulation"]["stimulus"] = d.fullBridge
        ? json::array({stim("Q1", 0.0), stim("Q2", 180.0), stim("Q4", 0.0), stim("Q3", 180.0)})
        : json::array({stim("Q1", 0.0), stim("Q2", 180.0)});
    req::finalize_control_seeds(tas, Topology::SERIES_RESONANT_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
