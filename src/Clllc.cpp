#include "Clllc.hpp"
#include "DriveTiming.hpp"
#include "Cllc.hpp"   // two_sided_resonant_operating_point (shared CLLC/CLLLC operating-frequency solve)
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include <cmath>
#include <complex>
#include <limits>
#include <algorithm>
#include <vector>
#include <sstream>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kQualityFactor   = 0.4;   // MKF Clllc default
constexpr double kInductanceRatio = 6.0;   // k = Lm/Lr1 (MKF Clllc inductanceRatioK)
constexpr double kSwitchDuty      = 0.47;  // primary bridge ~50% minus dead time
constexpr double kSenseResistance = 0.01;  // in-line current-sense resistor in the secondary tank [Ω]
// The SR controller's law is modelled on TI UCC24612 (datasheet SLUSCM5A, Rev. A, Feb 2018, p. 6, 6.5 Electrical
// Characteristics, MOSFET VOLTAGE SENSING): the SR turns off when its drain-source voltage rises through
// VTHVGOFF = -9 mV (typ, VD rising, TJ = 25 C), i.e. BEFORE its current reverses. A conducting SR has
// VDS = -i * R_DS(on), so on the in-line sense signal (i * Rsense) that level is |VTHVGOFF| * Rsense / R_DS(on).
// The turn-on side does not map: the part turns on when the BODY DIODE pulls VDS below VTHVGON = -240 mV, a
// near-zero current, and its minimum on-time (tON(min) 375 ns typ, p. 7) holds it on until the current exceeds the
// turn-off level. The CTAS synchronousRectifier law (one threshold and a hysteresis per comparator) has no
// minimum on-time, so each diagonal commutates at the turn-off level: on above it, off below it, both diagonals off
// (body diodes) in between. The comparator carries cfg::kSrTurnOffHysteresis (1 mV of VDS; not a UCC24612 value, see
// there): without it the SR's own switching could move the sensed level across the threshold with no consistent
// state (deck_019, 2026-12-06). Before 2026-12-04 the law was threshold 0, hysteresis 5 mV: a
// diagonal turned off only after its current had reversed, the other turned on at the same instant, and around
// every current zero the bridge chattered 3-9 times at a different phase each period.
constexpr double kSrTurnOffDrainSourceVoltage = -9e-3;  // UCC24612 VTHVGOFF typ [V]

// The forward state the design predicts with the SR conducting, at t = 0 (the leading diagonal Q1/Q4's turn-on edge):
// the output rail and every state of the resonant tank. FHA, the same tank model as the operating-frequency solve
// (formulas at the precharge in build_clllc_tas).
struct SrConductingState {
    double outputVoltage;            // Vout
    double primaryCurrent;           // Lr1 = T1 winding 0, positive c1_mid -> pri_top -> node_b
    double secondaryCurrent;         // Lr2, positive sec_p -> l2_mid -> Cr2 -> senseP -> Rsense -> senseM
    double primaryCapacitorVoltage;  // Cr1: v(node_a) - v(c1_mid)
    double secondaryCapacitorVoltage;// Cr2: v(l2_mid) - v(senseP)
};
SrConductingState sr_conducting_state(const ClllcDesign& d, double onResistance, double senseResistance) {
    const double N = d.turnsRatio, R = d.loadResistance, f = d.operatingFrequency, D = d.switchDuty;
    if (!(N > 0) || !(R > 0) || !(f > 0) || !(onResistance > 0) || !(senseResistance > 0))
        throw std::invalid_argument("build_clllc_tas: the SR-conducting output needs N, R, f, R_DS(on) and Rsense > 0");
    if (!(D > 0) || !(D <= 0.5))
        throw std::invalid_argument("build_clllc_tas: the SR-conducting tank state needs a switch duty in (0, 0.5], got "
                                    + std::to_string(D));
    const double rLoadAc = 8.0 * R / (M_PI * M_PI), rPath = 2.0 * onResistance + senseResistance;
    const auto tank = analytical::cllc_fha_tank(f, d.magnetizingInductance, d.primaryResonantInductance,
                                                d.primaryResonantCapacitance, d.secondaryResonantInductance * N * N,
                                                d.secondaryResonantCapacitance / (N * N), N * N * (rLoadAc + rPath));
    const double M = tank.gain();
    // The bridge square is commutated by the tank current only on the inductive branch (the one the frequency solve
    // picks): there the current at each turn-OFF edge drives the body diodes across, so the square's half-waves end at
    // the turn-off edges, not at the delayed turn-on edges.
    if (!(tank.zinIm > 0))
        throw std::invalid_argument("build_clllc_tas: the tank input is not inductive at " + std::to_string(f)
                                    + " Hz; the bridge square (and the SR-conducting tank state) is not defined by the drive");
    using C = std::complex<double>;
    const double w = 2.0 * M_PI * f;
    // x(t) = Im{X e^{jwt}}. Q1/Q4 turn on at t = 0 and off at D/f, so the positive half-wave of v(node_a, node_b) is
    // [(D - 1/2)/f, D/f]: its fundamental is (4 Vin / pi) sin(w t + pi (1 - 2D)).
    const C V = std::polar(4.0 * d.inputVoltage / M_PI, M_PI * (1.0 - 2.0 * D));
    const C zin(tank.zinRe, tank.zinIm), zp(tank.zpRe, tank.zpIm), zsec(tank.zsecRe, tank.zsecIm);
    const C i1 = V / zin;                // primary (Lr1, T1 winding 0)
    const C i2 = N * (i1 * zp / zsec);   // secondary: the referred branch current x N
    const C j(0.0, 1.0);
    SrConductingState st{};
    st.outputVoltage = (M * d.inputVoltage / N) * rLoadAc / (rLoadAc + rPath);
    st.primaryCurrent = i1.imag();
    st.secondaryCurrent = i2.imag();
    st.primaryCapacitorVoltage = (i1 / (j * w * d.primaryResonantCapacitance)).imag();
    st.secondaryCapacitorVoltage = (i2 / (j * w * d.secondaryResonantCapacitance)).imag();
    return st;
}
} // namespace

ClllcDesign design_clllc(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "CLLLC");
    ClllcDesign d{};
    d.config = cfg::object_of(tasInputs);
    // Rail polarity (ABT #904): reject a negative setpoint loudly. Without this it would flow
    // straight into the design math (negative load resistance and friends) and emit nonsense.
    for (const auto& o : dr.at("outputs"))
        if (nominal(o.at("voltage")) < 0)
            throw std::invalid_argument(
                "Kirchhoff CLLLC: a negative output rail is not supported by this topology. Its secondary is an ACTIVE BRIDGE, whose output polarity is set by the gate PATTERN rather than by device orientation, so the mirror used for the diode-rectified topologies (flyback, forward family, push-pull, acf, llc, src) does not apply here. Send |Vout| — refusing rather than silently designing a POSITIVE rail (ABT #904).");
    d.outputVoltage = nominal(dr.at("outputs").at(0).at("voltage"));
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
    d.inputVoltageMin = vinMin; d.inputVoltageMax = vinMax;

    const double Vin = d.inputVoltage, Vo = d.outputVoltage;
    const double eta = req::conversion_efficiency(dr);   // stated efficiency compensated
    const double fr = d.switchingFrequency;
    d.resonantFrequency = fr;
    const double Rload = Vo * Vo / d.outputPower;
    const double wr = 2.0 * M_PI * fr;
    // MAS clllcResonant: the operating model is the symmetric full-bridge/full-bridge tank designed to resonate at
    // fr = designRequirements.switchingFrequency and driven by frequency (FHA, no inter-bridge phase shift) at the
    // operating frequency solved below. Fields that ask for anything else are checked here and refused with the
    // reason, never silently re-interpreted.
    if (std::abs(cfg::get(d.config, "tankSymmetryRatio", 1.0) - 1.0) > 1e-9)
        throw std::invalid_argument("design_clllc: tankSymmetryRatio " +
                                    std::to_string(cfg::get(d.config, "tankSymmetryRatio", 1.0)) +
                                    " is not modelled; Kirchhoff's CLLLC tank is symmetric (ratio 1)");
    for (const char* key : {"bridgeTypePrimary", "bridgeTypeSecondary"})
        if (cfg::get_str(d.config, key, "fullBridge") != "fullBridge")
            throw std::invalid_argument(std::string("design_clllc: ") + key + " '" + cfg::get_str(d.config, key, "") +
                                        "' is not modelled; Kirchhoff's CLLLC is full-bridge on both sides");
    {
        const std::string strategy = cfg::get_str(d.config, "controlStrategy", "hybridPfmPsm");
        if (strategy != "pfm" && strategy != "hybridPfmPsm")
            throw std::invalid_argument("design_clllc: controlStrategy '" + strategy + "' regulates by inter-bridge "
                                        "phase shift, which the FHA model does not represent (pfm / hybridPfmPsm "
                                        "at resonance only)");
        if (std::abs(cfg::get(d.config, "phaseShiftDegrees", 0.0)) > 0.0)
            throw std::invalid_argument("design_clllc: an inter-bridge phaseShiftDegrees of " +
                                        std::to_string(cfg::get(d.config, "phaseShiftDegrees", 0.0)) +
                                        " deg is not modelled (the FHA operating point has no phase shift)");
    }
    // Power-flow direction (ABT #85). "reverse" makes the Vout side the source and delivers to the Vin side;
    // the symmetric tank sizing is unchanged, only the deck wiring flips (and the turns ratio is sized for the
    // direction the design runs in, below).
    const std::string dir = cfg::get_str(d.config, "powerFlowDirection", "forward");
    if (dir != "forward" && dir != "reverse")
        throw std::invalid_argument("design_clllc: config.powerFlowDirection must be 'forward' or 'reverse', got '" + dir + "'");
    d.reverse = (dir == "reverse");

    // MAS clllcResonant.primarySeriesInductance / primaryResonantCapacitance: explicit Lr1 / Cr1 override the
    // Q/K derivation. One given: the other follows so the tank resonates at fr. Both given: they are taken verbatim
    // and the tank resonates where they do; the operating frequency is solved from that tank below, or the design
    // throws (ABT #1538 — before the solve existed both had to resonate at fr within 1%, so the web's 50 uH / 33 nF
    // I-know seed, 123.9 kHz against 120 kHz, could not be honoured).
    const bool hasL = d.config.contains("primarySeriesInductance");
    const bool hasC = d.config.contains("primaryResonantCapacitance");
    const double pinnedLr1 = hasL ? cfg::get(d.config, "primarySeriesInductance", 0.0) : 0.0;
    const double pinnedCr1 = hasC ? cfg::get(d.config, "primaryResonantCapacitance", 0.0) : 0.0;
    if ((hasL && !(pinnedLr1 > 0)) || (hasC && !(pinnedCr1 > 0)))
        throw std::invalid_argument("design_clllc: primarySeriesInductance / primaryResonantCapacitance must be > 0");
    const auto pinnedLm = req::provided_inductance(dr);
    const double inductanceRatio = cfg::get(d.config, "inductanceRatio", kInductanceRatio);
    // The tank built around the transformer ratio N. Everything is referred through the transformer the stage is
    // built around: the pinned ratio when the magnetic is chosen (I-know-the-design / della-Pollock pass 2), else
    // the ratio sized below.
    auto size_tank = [&](ClllcDesign& t, double N) {
        const double Ro = (8.0 * N * N / (M_PI * M_PI)) * Rload;
        t.resonantFrequency = fr;
        t.primaryResonantCapacitance = 1.0 / (2.0 * M_PI * cfg::get(d.config, "qualityFactor", kQualityFactor) * fr * Ro);
        t.primaryResonantInductance = 1.0 / (wr * wr * t.primaryResonantCapacitance);
        if (hasL) t.primaryResonantInductance = pinnedLr1;
        if (hasC) t.primaryResonantCapacitance = pinnedCr1;
        if (hasL && !hasC) t.primaryResonantCapacitance = 1.0 / (wr * wr * t.primaryResonantInductance);
        if (hasC && !hasL) t.primaryResonantInductance = 1.0 / (wr * wr * t.primaryResonantCapacitance);
        if (hasL && hasC)
            t.resonantFrequency =
                1.0 / (2.0 * M_PI * std::sqrt(t.primaryResonantInductance * t.primaryResonantCapacitance));
        t.magnetizingInductance = pinnedLm.value_or(inductanceRatio * t.primaryResonantInductance);
        // della-Pollock resonant tank CO-DESIGN: the closed-loop realize pins Lm to the REALIZED magnetizing
        // inductance of the chosen transformer core (sized for a saturation margin, so typically larger than
        // k·Lr1). Once Lm is fixed it no longer equals k·Lr1, so the tank is DETUNED (k=Lm/Lr1 drifts, the gain
        // curve shifts, the converter is pushed off resonance and can't reach target Vout). Re-size the PRIMARY
        // tank around the pinned Lm to PRESERVE the design ratio k AND keep Lr1–Cr1 resonant at fr:
        //   Lr1 = Lm/k,  Cr1 = 1/((2π·fr)²·Lr1).  The secondary tank (Lr2/Cr2 below) follows, staying symmetric
        // (Lr2·Cr2 = Lr1·Cr1 → same fr). Lr1/Lr2 are their own freshly-designed magnetics and Cr1/Cr2
        // near-nominal (role="resonant") sourced caps, so all track the new values; only the pinned transformer
        // is fixed. (No pin → original Q·Ro sizing stands; the mkf_equivalence ideal deck never pins Lm.)
        if (pinnedLm && !hasL && !hasC) {
            t.primaryResonantInductance = *pinnedLm / inductanceRatio;
            t.primaryResonantCapacitance = 1.0 / (wr * wr * t.primaryResonantInductance);
        }
        // The symmetric tank is Lr2 = Lr1/N^2, Cr2 = N^2*Cr1 with the transformer's REALISED ratio N. Referring it
        // with the unpinned design value instead (n, efficiency-compensated since 7150de3: 7.92 against a pinned 8
        // on the web's CLLLC) mismatched the two tanks, and the deck failed at t = 0 ("Timestep too small").
        t.secondaryResonantInductance = t.primaryResonantInductance / (N * N);
        t.secondaryResonantCapacitance = N * N * t.primaryResonantCapacitance;
    };
    // Whether the tank built around N regulates the output at input voltage v (the operating-frequency solve below
    // succeeds exactly then), and the gains involved.
    auto regulation_at = [&](double N, double v) {
        ClllcDesign t = d;
        size_tank(t, N);
        return two_sided_regulation_check("design_clllc", d.config, d.reverse, N, eta, v, Vo, d.outputPower,
                                          t.magnetizingInductance, t.primaryResonantInductance,
                                          t.primaryResonantCapacitance, t.secondaryResonantInductance,
                                          t.secondaryResonantCapacitance);
    };

    // ── Turns ratio over the input range (ABT #2160) ──
    // The web designs the converter once and evaluates THAT converter (ratio and tank pinned) at every input voltage
    // of designRequirements.inputVoltage, so the ratio must let the tank regulate the output at all of them inside
    // the switching band. Sized at the operating point alone (n = η·Vin/Vout), the web's 380-420 V -> 48 V design
    // took 7.91667 at 400 V, which then could not deliver 48 V from 380 V. The ratio that gives unity gain at the
    // nominal input (the driving bus at resonance) is kept when it regulates the whole range with a gain margin;
    // otherwise the ratio moves to the end of the window of working ratios nearest it, stepped inside that end by
    // the margin (cfg::kClllcRatioGainMargin). A range no ratio covers is refused, naming the input.
    // A spec without a range keeps the ratio of its own input voltage.
    const auto pinnedN = req::provided_turns_ratio(dr, 0);
    double N = 0.0;
    if (pinnedN) {
        N = *pinnedN;
    } else if (!(vinMin < vinMax)) {
        N = eta * Vin / Vo;
    } else {
        const double vinNom = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::NOMINAL);
        std::vector<double> corners{vinMin};
        if (vinNom > vinMin && vinNom < vinMax) corners.push_back(vinNom);
        corners.push_back(vinMax);
        // Unity gain at resonance at the nominal input, for the direction the design runs in.
        const double preferred = d.reverse ? vinNom / (eta * Vo) : eta * vinNom / Vo;
        auto regulates_range = [&](double n) {
            return std::all_of(corners.begin(), corners.end(), [&](double v) { return regulation_at(n, v).regulates(); });
        };
        // The ratios for which every input of the range regulates, with the tank's gain curve held at the shape it has
        // around `n` (the required gain scales as N forward, 1/N reverse). Re-evaluated at the new ratio until it holds
        // there (one step when the tank is sized from N, whose normalised gain curve does not depend on N).
        auto ratio_window = [&](double n) -> std::optional<std::pair<double, double>> {
            double lo = 0.0, hi = std::numeric_limits<double>::infinity();
            for (const double v : corners) {
                const auto chk = regulation_at(n, v);
                if (!chk.reachable) return std::nullopt;
                const double g = chk.requiredGain, gMin = chk.reachable->minimum, gMax = chk.reachable->maximum;
                if (!d.reverse) {
                    lo = std::max(lo, n * gMin / g);
                    hi = std::min(hi, n * gMax / g);
                } else {
                    lo = std::max(lo, n * g / gMax);
                    if (gMin > 0.0) hi = std::min(hi, n * g / gMin);
                }
            }
            if (!(lo < hi)) return std::nullopt;
            return std::make_pair(lo, hi);
        };
        // The ratio nearest the unity ratio that keeps cfg::kClllcRatioGainMargin of gain in hand at every corner:
        // the window of working ratios is shrunk by that margin at each stated end and the unity ratio is clamped
        // into it (kept when it lies at least the margin inside). A window narrower than the margin at both ends is
        // refused.
        constexpr double m = cfg::kClllcRatioGainMargin;
        N = preferred;
        bool converged = false;
        for (int it = 0; it < 20; ++it) {
            const auto w = ratio_window(N);
            if (!w) break;
            const auto [lo, hi] = *w;
            const double loM = lo * (1.0 + m);
            const double hiM = std::isfinite(hi) ? hi / (1.0 + m) : hi;
            if (!(loM <= hiM)) {
                std::ostringstream e;
                e << "design_clllc: the turns ratios that let the tank deliver " << Vo << " V over the whole input "
                  << "range [" << vinMin << ", " << vinMax << "] V inside the switching band"
                  << (d.reverse ? " (reverse power flow)" : "") << " lie in [" << lo << ", " << hi
                  << "], too narrow to keep a " << 100.0 * m << " % gain margin at both ends of the range. Widen the "
                  << "switching band, narrow the input range, or change the quality factor / inductance ratio";
                throw std::invalid_argument(e.str());
            }
            const double next = std::clamp(preferred, loM, hiM);
            if (std::abs(next - N) <= 1e-12 * N) {
                converged = true;
                break;
            }
            N = next;
        }
        const bool covered = converged && regulates_range(N);
        if (!covered) {
            // Refused, naming the first input of the range the unity-at-nominal ratio cannot regulate, with the gains.
            for (const double v : corners) {
                const auto chk = regulation_at(preferred, v);
                if (chk.regulates()) continue;
                std::ostringstream m;
                m << "design_clllc: no turns ratio lets the tank deliver " << Vo << " V over the whole input range ["
                  << vinMin << ", " << vinMax << "] V inside the switching band" << (d.reverse ? " (reverse power flow)" : "")
                  << ": with the ratio " << preferred << " (unity gain at the nominal " << vinNom
                  << " V) the design cannot be evaluated at the input voltage " << v << " V: it needs a tank gain of "
                  << chk.requiredGain;
                if (chk.reachable)
                    m << ", but the regulation branch only reaches [" << chk.reachable->minimum << ", "
                      << chk.reachable->maximum << "]";
                else
                    m << ", but the tank input is capacitive at the top of the band (no regulation branch)";
                m << ". Widen the switching band, narrow the input range, or change the quality factor / inductance ratio";
                throw std::invalid_argument(m.str());
            }
            throw std::logic_error("design_clllc: the input range is not covered, yet every input regulates");
        }
    }
    d.turnsRatio = N;
    size_tank(d, N);
    // MAS clllcResonant.primaryResonantFrequency states the tank resonance: it must agree with the tank.
    if (d.config.contains("primaryResonantFrequency") &&
        std::abs(cfg::get(d.config, "primaryResonantFrequency", d.resonantFrequency) - d.resonantFrequency) >
            1e-3 * d.resonantFrequency)
        throw std::invalid_argument("design_clllc: primaryResonantFrequency " +
                                    std::to_string(cfg::get(d.config, "primaryResonantFrequency", d.resonantFrequency)) +
                                    " Hz differs from the tank resonance " + std::to_string(d.resonantFrequency) +
                                    " Hz (designRequirements.switchingFrequency, or the resonance of the pinned "
                                    "primarySeriesInductance and primaryResonantCapacitance)");
    d.switchDuty = cfg::get(d.config, "switchDutyFraction", kSwitchDuty);
    d.loadResistance = Rload;

    // ── Operating frequency (ABT #1503) ──
    // The CLLLC regulates by frequency. An engine-sized ratio (N = η·Vin/Vout) is the unity-gain ratio, so it runs
    // at fr. A pinned ratio generally is not: driving it at fr anyway clamped the transformer to ±N·Vout while the
    // tank current came from a drive that delivers a different voltage. Solve the frequency in the band where the
    // FHA gain delivers the output, or refuse (same tank model and solve as the CLLC).
    const auto op = two_sided_resonant_operating_point(
        "design_clllc",
        req::provided_turns_ratio(dr, 0).has_value() ? "pinned turns ratio" : "turns ratio",
        d.config, d.reverse, N, eta, Vin, Vo, d.outputPower, d.resonantFrequency,
        d.magnetizingInductance, d.primaryResonantInductance, d.primaryResonantCapacitance,
        d.secondaryResonantInductance, d.secondaryResonantCapacitance);
    d.operatingFrequency = op.operatingFrequency;
    d.requiredGain = op.requiredGain;
    // Output capacitor for the lowest frequency the converter runs at, from the tank's parts themselves, so that a tank
    // pinned to them gives the same capacitor. Pinned (config.outputCapacitance): as given.
    const double tankResonance = 1.0 / (2.0 * M_PI * std::sqrt(d.primaryResonantInductance * d.primaryResonantCapacitance));
    const double lowestFrequency = two_sided_lowest_frequency(
            "design_clllc", d.config, d.reverse, d.turnsRatio, eta, vinMin, vinMax, Vo, d.outputPower,
            d.operatingFrequency, tankResonance, d.magnetizingInductance, d.primaryResonantInductance,
            d.primaryResonantCapacitance, d.secondaryResonantInductance, d.secondaryResonantCapacitance);
    d.outputCapacitorCurrent = resonant_fed(Vo / Rload, lowestFrequency, tankResonance);
    d.outputCapacitance = cfg::pinned_part(d.config, "outputCapacitance", "CLLLC").value_or(
        cfg::capacitance_for_resonant_pulses(d.config, Vo / Rload, lowestFrequency, tankResonance, Vo));
    return d;
}

json build_clllc_tas(const ClllcDesign& d) {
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
    // fill DEFERS a requirement-less diode as a FET body diode. REAL switches take a `req`.
    auto diode  = [&](json reqs = json()) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs.is_null()
            ? req::body_diode(d.inputVoltage, d.outputPower / d.inputVoltage) : reqs; return j; };
    auto mosfetReq = [](const json& r) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = r; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    // RESONANT caps set the tank frequency, so they must be sourced CLOSE to nominal — the default fill
    // treats capacitance as a ripple MINIMUM and oversizes up to 2x (and may pick a lossy electrolytic),
    // which detunes the tank and drops fr below the regulator's bracket (the converter can then never reach
    // target). role=resonant tells the HS fill to pick the NEAREST value with a proper (film) dielectric,
    // not oversize (abt #54, as the LLC Cr already does).
    auto resCap = [&](double c, double vr, double currentRms) { json j = capBrick(c, vr);
        j["inputs"]["designRequirements"]["minimumRippleCurrent"] = currentRms;
        j["inputs"]["designRequirements"]["role"] = "resonant"; return j; };
    json cout = capBrick(d.outputCapacitance, d.outputVoltage * 2);
    req::state_capacitor_current(cout["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.outputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    auto resBrick = [&](double r) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = r;
        // Conservative requirement floor: a resistor dissipates I^2*R (series) or V^2/R (shunt);
        // the physical value is the smaller. Exact for load resistors (=Pout), safe for sense/divider.
        const double Iout_ = d.outputPower / d.outputVoltage, Vb_ = d.outputVoltage;
        const double i2r_ = Iout_*Iout_*r, v2r_ = Vb_*Vb_/r;
        dr["powerRating"] = (i2r_ < v2r_ ? i2r_ : v2r_);
        return j; };

    const double n = d.turnsRatio;

    // --- resonant-tank stresses (FHA, evaluated at the nominal point, operated AT resonance fr) ---
    // CLLLC is a FULL bridge both sides, so the primary tank sees a ±Vin square (fund. rms 2√2·Vin/π).
    // Tank is SINUSOIDAL → every magnetic excitation is a sine ("sinusoidal", vRms=vPk/√2, vPkPk=2·vPk,
    // offset 0). Primary tank current = real load current (Pin/Vtank1_rms) + reactive magnetizing
    // (Lm sees ±Vin, triangle peak Vin·(T/4)/Lm). Secondary tank/winding carries reflected load ×n
    // (n=Vin/Vo>1). The third "L" (Lr2 secondary resonant inductor) is its own single-winding magnetic.
    // Evaluated at the OPERATING frequency design_clllc settled (ABT #1503); the tank resonates at d.resonantFrequency.
    const double fr   = d.operatingFrequency, Tfr = 1.0 / fr;
    // The DRIVING bus sets the tank fundamental: forward drives Vin, reverse drives Vout (ABT #85). Symmetric
    // tank => identical sizing; only WHICH winding is the driver (real load + magnetizing current) vs the
    // receiver (reflected real load current) flips. ItankX = Vin-side winding + Lr1; IsecX = Vout-side + Lr2.
    const double Vdrive        = d.reverse ? d.outputVoltage : d.inputVoltage;
    // The receiving bridge rectifies the tank's sine into the current its bus takes, whatever the tank's gain; the driving
    // winding carries it through the ratio, with the losses. (Power over the driving voltage is that only at unity gain.)
    const double Vreceive      = d.reverse ? d.inputVoltage : d.outputVoltage;
    const double IrecvRms      = M_PI / (2.0 * std::sqrt(2.0)) * d.outputPower / Vreceive;
    const double IloadRms      = IrecvRms * (d.reverse ? n : 1.0 / n) / d.efficiency;   // real current in the driving winding
    const double LmDrive       = d.reverse ? d.magnetizingInductance / (n * n) : d.magnetizingInductance;  // Lm ref. to driver
    const double ImagPk        = Vdrive * (Tfr / 4.0) / LmDrive;            // Lm triangle pk (driver side)
    const double ImagRms       = ImagPk / std::sqrt(3.0);
    const double IdriveRms     = std::sqrt(IloadRms * IloadRms + ImagRms * ImagRms);  // driving winding total
    const double ItankRms  = d.reverse ? IrecvRms : IdriveRms;             // Vin-side winding (Lr1 + Q1..Q4)
    const double ItankPk   = std::sqrt(2.0) * ItankRms, ItankPkPk = 2.0 * ItankPk;
    const double IsecRms   = d.reverse ? IdriveRms : IrecvRms;             // Vout-side winding (Lr2 + QE..QH)
    const double IsecPk    = std::sqrt(2.0) * IsecRms, IsecPkPk = 2.0 * IsecPk;
    const double Zr1    = 2.0 * M_PI * fr * d.primaryResonantInductance;
    const double Zr2    = 2.0 * M_PI * fr * d.secondaryResonantInductance;
    const double vLr1Pk = ItankPk * Zr1, vLr1Rms = vLr1Pk / std::sqrt(2.0), vLr1PkPk = 2.0 * vLr1Pk;
    const double vLr2Pk = IsecPk * Zr2,  vLr2Rms = vLr2Pk / std::sqrt(2.0), vLr2PkPk = 2.0 * vLr2Pk;
    // Transformer winding voltages come from the embedded analytical excitations below (no inline calc).

    // --- semiconductor requirements (sourceable). All rectification is ACTIVE (synchronous-rectifier
    // MOSFETs both sides); the only diodes (DS1..DS4, DSE..DSH) are FET body diodes -> left bare/deferred.
    // Primary full-bridge Q1..Q4: each blocks the full bus Vin when off, carries the primary tank current
    // (peak ItankPk, rms ItankRms — the same primary current that drives the magnetic).
    const double ratedVdsPri = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOnPri  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (ItankRms * ItankRms);
    const json reqPri = req::mosfet("mainSwitch", ratedVdsPri, ItankPk, maxRdsOnPri);
    // Secondary SR full-bridge QE..QH: each blocks the output rail Vout when off, carries the secondary
    // (reflected) tank current (peak IsecPk, rms IsecRms).
    const double ratedVdsSec = d.outputVoltage / cfg::v_derate_mosfet(d.config);
    const double maxRdsOnSec  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IsecRms * IsecRms);
    const json reqSec = req::mosfet("mainSwitch", ratedVdsSec, IsecPk, maxRdsOnSec);

    // Primary/secondary resonant inductors: each its OWN single-winding magnetic.
    json lr1; lr1["magnetic"] = json::object();
    lr1["inputs"] = req::magnetic_inputs(d.primaryResonantInductance, 0.2, {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("sinusoidal", fr, ItankPk, ItankRms, 0.0, ItankPkPk, std::nullopt,
                                    vLr1Pk, vLr1Rms, 0.0, vLr1PkPk)});
    json lr2; lr2["magnetic"] = json::object();
    lr2["inputs"] = req::magnetic_inputs(d.secondaryResonantInductance, 0.2, {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("sinusoidal", fr, IsecPk, IsecRms, 0.0, IsecPkPk, std::nullopt,
                                    vLr2Pk, vLr2Rms, 0.0, vLr2PkPk)});

    // Transformer: primary Lpri = Lm, single secondary, turnsRatios=[n].
    // 2 physical windings = turnsRatios.size()+1: primary (tank current) + secondary (reflected ×n).
    // Transformer (T1) EMBEDDED excitations from the SINGLE FHA source (the SPICE-validated analytical CLLLC
    // solver): full-bridge drive (bridgeVoltageFactor=1.0) -> primary + single secondary (2 windings),
    // matching. Lr1/Lr2 (primary/secondary resonant inductors) and the switch/diode ratings keep the inline
    // tank FHA (they are not transformer windings). (CLLLC FHA is exact at unity gain — 0.024 NRMSE.)
    namespace AN = Kirchhoff::analytical;
    std::vector<std::string> isoSides{"primary", "secondary"};
    MAS::OperatingPoint aopT1;
    if (!d.reverse) {
        const double IoutT = d.outputPower / d.outputVoltage;
        aopT1 = AN::analytical_clllc(d.inputVoltage, {d.outputVoltage}, {IoutT}, {n}, fr,
            d.magnetizingInductance, d.primaryResonantInductance, d.primaryResonantCapacitance,
            d.secondaryResonantInductance, d.secondaryResonantCapacitance, 1.0, AN::SrcRectifier::FULL_BRIDGE);
    } else {
        // Reverse (ABT #85): the Vout (LV) side drives, power flows to Vin (HV). Reflect the FHA about the
        // symmetric tank — driving tank = Vout-side tank (Lr2/Cr2), Lm referred to the Vout winding (Lm/n²),
        // turns ratio Vout->Vin = 1/n. analytical_clllc returns [Primary(driver=Vout), Secondary(receiver=
        // Vin)]; reorder to T1's physical winding order [primary(Vin), secondary(Vout)] before capture.
        const double IinT = d.outputPower / d.inputVoltage;
        MAS::OperatingPoint raw = AN::analytical_clllc(d.outputVoltage, {d.inputVoltage}, {IinT}, {1.0 / n}, fr,
            d.magnetizingInductance / (n * n), d.secondaryResonantInductance, d.secondaryResonantCapacitance,
            d.primaryResonantInductance, d.primaryResonantCapacitance, 1.0, AN::SrcRectifier::FULL_BRIDGE);
        auto& ex = raw.get_mutable_excitations_per_winding();
        if (ex.size() >= 2) {
            MAS::OperatingPointExcitation vinW = ex[1];   vinW.set_name(std::string("Primary"));       // Vin = receiver
            MAS::OperatingPointExcitation voutW = ex[0];  voutW.set_name(std::string("Secondary 0"));  // Vout = driver
            // MAS convention: the primary-side (Vin) winding is PASSIVE and the secondary (Vout) winding SOURCE.
            // The raw solve modelled the Vout winding as the driven primary (passive) and the Vin winding as
            // its load (source), so both currents flip sign when the windings return to their physical
            // sides. Voltages are already in the common dot reference and stay as they are.
            vinW = Kirchhoff::analytical::with_negated_current(vinW);
            voutW = Kirchhoff::analytical::with_negated_current(voutW);
            aopT1.get_mutable_excitations_per_winding().push_back(vinW);
            aopT1.get_mutable_excitations_per_winding().push_back(voutW);
        } else {
            aopT1 = raw;
        }
        // The reordered operating point is a new one: carry the driving bridge's model duty (registered by the
        // reflected solve) over to it, so diagnostics.dutyCycle reports it (ABT #2134).
        const std::optional<AN::ModelDuty> rawDuty = AN::model_duty_of(raw);
        if (!rawDuty)
            throw std::runtime_error("build_clllc_tas: the reverse-flow solve registered no switch duty");
        aopT1 = AN::with_model_duty(std::move(aopT1), *rawDuty);
    }
    json t1; t1["magnetic"] = json::object();
    t1["inputs"] = req::magnetic_inputs(d.magnetizingInductance, 0.1, {n}, isoSides,
        std::nullopt, 25.0, AN::excitations_processed(aopT1, "T1"));
    // MAS clllcResonant.integratedResonantInductors (default true): Lr1 and Lr2 realised as the transformer's
    // leakage on each side; the transformer must REALISE Lr1 + n²·Lr2 (primary-referred); the discrete
    // equivalents are folded out of the cell below.
    if (cfg::get_bool(d.config, "integratedResonantInductors", false))
        req::set_leakage_requirement(t1["inputs"], {d.primaryResonantInductance + n * n * d.secondaryResonantInductance},
                                     "nominal");

    // ───────────────────────── POWER stage ─────────────────────────
    // A small in-line sense resistor in the secondary tank exposes the tank-current sign (senseP/senseM)
    // so the control stage can drive the SR diagonals current-aware.
    // Secondary-bridge RC snubber (numerical aid, ABT #96 tagged). The secondary bridge commutates from
    // t = 0, and with ideal switches and diodes the secondary bridge input
    // (node_c/node_d) has no finite dV/dt: the web CLLLC "I know the design" deck died at t = 40 ps with
    // "Timestep too small ... vvin#branch". A series RC across that pair (the house rectifier-snubber values,
    // 100 pF + 100 ohm, as LLC/SRC use) gives it one; the output is unchanged (49.79 V either way). At real
    // fidelity the assembler strips it -- the devices' own capacitance does the job there.
    auto secSnubC = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::rectifier_snubber_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage * 3;
        cfg::mark_numerical_aid(c); return c; };
    auto secSnubR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::snubber_res(d.config);
        const double vSwing = d.outputVoltage * 2.0;   // the bridge input swings +-Vout
        dr["powerRating"] = cfg::rectifier_snubber_cap(d.config) * vSwing * vSwing * d.operatingFrequency;
        dr["role"] = "snubber"; cfg::mark_numerical_aid(c); return c; };
    // Secondary-bridge leg capacitances (numerical aid, Alf 2026-12-05): one from each leg node (node_c, node_d) to
    // the secondary return, cfg::kClllcRectifierLegCap. The snubber above is leg to leg, so it fixes the bridge's
    // differential dV/dt but leaves each leg's own voltage without capacitance; while the rectifier sits at its
    // conduction edge (light load below resonance) the trap transient then aborted at the 0.85 / 0.95 / 1.0 x fr
    // grid points (see the constant). Lossless; stripped at real fidelity like the snubber (the SR switches' own
    // Coss and body-diode junctions do the job there).
    auto legCap = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::clllc_rectifier_leg_cap(d.config);
        c["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage * 2;   // a leg swings 0..Vout
        cfg::mark_numerical_aid(c); return c; };

    json pcell; pcell["name"] = "clllc-power";
    pcell["ports"] = json::array({port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1"), port("g2"),
                                  port("g3"), port("g4"),
                                  port("senseP"), port("senseM")});
    pcell["components"] = json::array({
        // primary full bridge + body diodes (DS1..DS4 = Q1..Q4 body diodes -> bare seed, deferred)
        comp("Q1", mosfetReq(reqPri)), comp("Q2", mosfetReq(reqPri)),
        comp("Q3", mosfetReq(reqPri)), comp("Q4", mosfetReq(reqPri)),
        comp("DS1", diode()), comp("DS2", diode()), comp("DS3", diode()), comp("DS4", diode()),
        comp("Cr1", resCap(d.primaryResonantCapacitance, d.inputVoltage * 2, ItankRms)),
        comp("Lr1", lr1), comp("T1", t1),
        comp("Lr2", lr2),
        comp("Cr2", resCap(d.secondaryResonantCapacitance, d.outputVoltage * 2, IsecRms)),
        comp("Rsense", resBrick(cfg::get(d.config, "senseResistance", kSenseResistance))),
        // secondary SR full bridge + body diodes (DSE..DSH = QE..QH body diodes) — rated to their host
        // SECONDARY FETs (block Vout, carry IsecPk), NOT the primary rating a bare diode() would default to
        comp("QE", mosfetReq(reqSec)), comp("QF", mosfetReq(reqSec)),
        comp("QG", mosfetReq(reqSec)), comp("QH", mosfetReq(reqSec)),
        comp("DSE", diode(req::body_diode(ratedVdsSec, IsecPk))), comp("DSF", diode(req::body_diode(ratedVdsSec, IsecPk))),
        comp("DSG", diode(req::body_diode(ratedVdsSec, IsecPk))), comp("DSH", diode(req::body_diode(ratedVdsSec, IsecPk))),
        comp("Cout", cout),
        comp("Rsns", secSnubR()), comp("Csns", secSnubC()),
        comp("Clegc", legCap()), comp("Clegd", legCap())});
    pcell["connections"] = json::array({
        // Primary full bridge. (Q1,Q4) and (Q2,Q3) switch together -> ±Vin.
        conn("vin_net",  {pin("Q1","drain"), pin("Q3","drain"), pin("DS1","cathode"), pin("DS3","cathode"), prt("vin")}),
        conn("node_a",   {pin("Q1","source"), pin("Q2","drain"), pin("DS1","anode"), pin("DS2","cathode"), pin("Cr1","1")}),
        conn("node_b",   {pin("Q3","source"), pin("Q4","drain"), pin("DS3","anode"), pin("DS4","cathode"), pin("T1","primary_end")}),
        conn("c1_mid",   {pin("Cr1","2"), pin("Lr1","primary_start")}),
        conn("pri_top",  {pin("Lr1","primary_end"), pin("T1","primary_start")}),
        // Secondary tank: sec_p -> Lr2 -> Cr2 -> senseP -> Rsense -> node_c ; sec_n -> node_d.
        conn("sec_p",    {pin("T1","secondary1_start"), pin("Lr2","primary_start")}),
        conn("l2_mid",   {pin("Lr2","primary_end"), pin("Cr2","1")}),
        conn("senseP",   {pin("Cr2","2"), pin("Rsense","1"), prt("senseP")}),
        conn("node_c",   {pin("Rsense","2"), pin("QE","source"), pin("QF","drain"),
                          pin("DSE","anode"), pin("DSF","cathode"), pin("Rsns","1"), pin("Clegc","1"),
                          prt("senseM")}),
        conn("node_d",   {pin("T1","secondary1_end"), pin("QG","source"), pin("QH","drain"),
                          pin("DSG","anode"), pin("DSH","cathode"), pin("Csns","2"), pin("Clegd","1")}),
        conn("rc_sec_mid", {pin("Rsns","2"), pin("Csns","1")}),
        // SR full bridge (diode-emulating SR via the control stage). Body diodes carry the dead time around each
        // current zero, inside the comparators' hysteresis.
        conn("vout_net", {pin("QE","drain"), pin("QG","drain"), pin("DSE","cathode"), pin("DSG","cathode"),
                          pin("Cout","1"), prt("vout")}),
        // Primary and secondary returns are DIFFERENT nodes (ABT #778): one gnd_net put both bridges'
        // low-side returns on a single net, so every winding of T1 sat on one galvanic island.
        conn("gnd_net",  {pin("Q2","source"), pin("Q4","source"), pin("DS2","anode"), pin("DS4","anode"),
                          prt("gnd")}),
        conn("sgnd_net", {pin("QF","source"), pin("QH","source"), pin("DSF","anode"), pin("DSH","anode"),
                          pin("Cout","2"), pin("Clegc","2"), pin("Clegd","2"), prt("sgnd")}),
        // Gates: each bridge has its OWN gate nets (ABT #1525). Primary diagonals (Q1,Q4) / (Q2,Q3), secondary
        // diagonals (QE,QH) / (QF,QG). The SOURCE-side bridge is driven by the stimulus; forward, the secondary is
        // the current-sensed SR (srControl below drives g3/g4); reverse, the primary's gates are held off and
        // DS1..DS4 rectify — see the stimulus below.
        conn("g1_net", {pin("Q1","gate"), prt("g1")}),
        conn("g2_net", {pin("Q2","gate"), prt("g2")})});
    // A switch is controlled by its gate-to-source voltage, and a diagonal pair has two different sources (Q1 on
    // node_a, Q4 on gnd; QE on node_c, QH on sgnd), so one drive cannot serve both: every stimulus-driven switch
    // has its OWN gate net and port (gate_<switch>), driven by its own pwm stimulus (below). Forward, the
    // secondary diagonals stay on g3/g4, the nets srControl drives; reverse, the secondary bridge is the driven
    // one and is split the same way.
    auto ownGate = [&](const char* sw) {
        const std::string gp = std::string("gate_") + sw;
        pcell["ports"].push_back(port(gp.c_str()));
        pcell["connections"].push_back(conn((gp + "_net").c_str(), {pin(sw, "gate"), prt(gp.c_str())})); };
    ownGate("Q4"); ownGate("Q3");
    if (d.reverse) {
        pcell["connections"].push_back(conn("g3_net", {pin("QE","gate"), prt("g3")}));
        pcell["connections"].push_back(conn("g4_net", {pin("QF","gate"), prt("g4")}));
        ownGate("QH"); ownGate("QG");
    } else {
        pcell["connections"].push_back(conn("g3_net", {pin("QE","gate"), pin("QH","gate"), prt("g3")}));
        pcell["connections"].push_back(conn("g4_net", {pin("QF","gate"), pin("QG","gate"), prt("g4")}));
        // srControl's gate signals are measured from ground (the secondary return sgnd); QE and QG have floating
        // sources (node_c, node_d), so each takes its signal through an ideal isolated gate driver (Alf 2026-12-03).
        insert_ideal_isolated_gate_driver(pcell, "QE", "sgnd_net");
        insert_ideal_isolated_gate_driver(pcell, "QG", "sgnd_net");
    }
    // MAS clllcResonant.integratedResonantInductors: Lr1/Lr2 realised as T1's leakage (requirement set on T1
    // above) — fold the discrete equivalents out of the cell.
    if (cfg::get_bool(d.config, "integratedResonantInductors", false)) {
        req::fold_series_inductor(pcell, "Lr1");
        req::fold_series_inductor(pcell, "Lr2");
    }

    // ──────────────────── CONTROL stage (swappable) ────────────────────
    // ONE CTAS `controller` component — a current-sensed full-bridge synchronous-rectifier controller —
    // placed as a single part. Its ctas_to_cias lowering expands it to two comparators that read the
    // tank-current sign (across the sense resistor) and gate the two rectifying diagonals. Logical 4-pin
    // interface: senseP/senseM (across Rsense) and gA/gB (the two diagonal gate signals). Swap this whole
    // stage for a different controller without touching the power topology.
    // The CTAS controller's agnostic ideal control law (CTAS controller.behavioral): the lib lowers it.
    // Commutation level on the sense signal: UCC24612's turn-off VDS through the SR switches' own R_DS(on) (QE..QH
    // are simulated with reqSec's onResistance) onto the sense resistor; the hysteresis (cfg::kSrTurnOffHysteresis, VDS) is scaled the same way.
    const double srSenseScale = cfg::get(d.config, "senseResistance", kSenseResistance)
                              / reqSec.at("onResistance").get<double>();
    const double srThreshold = -kSrTurnOffDrainSourceVoltage * srSenseScale;
    const double srHysteresis = cfg::kSrTurnOffHysteresis * srSenseScale;
    auto syncRect = [&]() { json j; json& b = j["controller"]["behavioral"];
        b["controlScheme"] = "synchronousRectifier"; b["topology"] = "fullBridge"; b["sensing"] = "current";
        b["hysteresis"] = srHysteresis; b["driveHigh"] = 5.0; b["driveLow"] = 0.0; b["threshold"] = srThreshold;
        j["inputs"]["designRequirements"]["category"] = "syncRectifierController";   // the CTAS seed peas.json requires
        return j; };
    json ccell; ccell["name"] = "clllc-sr-control";
    ccell["ports"] = json::array({port("senseP"), port("senseM"), port("gA"), port("gB")});
    ccell["components"] = json::array({comp("SR", syncRect())});
    ccell["connections"] = json::array({
        conn("senseP", {pin("SR","senseP"), prt("senseP")}),
        conn("senseM", {pin("SR","senseM"), prt("senseM")}),
        conn("gA", {pin("SR","gA"), prt("gA")}), conn("gB", {pin("SR","gB"), prt("gB")})});

    // Source/delivered rails (ABT #85). Forward: source Vin, deliver Vout. Reverse: source Vout (LV),
    // deliver Vin (HV). The assembler drives the DC source on the "input" external port at inputVoltage and
    // sizes the load on the "output" port from outputs[0]; flipping these + the isc directions below gives
    // reverse power flow.
    const double srcV    = d.reverse ? d.outputVoltage : d.inputVoltage;
    const double srcVmin = d.reverse ? d.outputVoltage : d.inputVoltageMin;
    const double srcVmax = d.reverse ? d.outputVoltage : d.inputVoltageMax;
    const double deliverV = d.reverse ? d.inputVoltage : d.outputVoltage;
    // The stage's own terminals for them: {port, return}. They agree with the external connections' directions below.
    const std::pair<const char*, const char*> hvRail{"vin", "gnd"}, lvRail{"vout", "sgnd"};
    const auto& sourceRail = d.reverse ? lvRail : hvRail;
    const auto& deliverRail = d.reverse ? hvRail : lvRail;
    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", srcVmin}, {"nominal", srcV}, {"maximum", srcVmax}};
    // The frequency the converter actually switches at (ABT #1503), not the requested tank resonance.
    dreq["switchingFrequency"]["nominal"] = d.operatingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = deliverV; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = srcV; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("llcController"),
        pstage("clllcPower", "switchingCell", pcell, bindr(sourceRail.first, sourceRail.second, "dcBus"),
               bindr(deliverRail.first, deliverRail.second, "dcOutput")),
        req::law_control_stage("srControl", ccell, {bind("senseP", "control"), bind("senseM", "control"),
                                                    bind("gA", "control"), bind("gB", "control")})});
    // Node names stay tied to the physical rails (Vin = HV port, Vout = LV port); only the source/load
    // DIRECTION flips for reverse power flow (ABT #85). The sense wires (power->control) are unaffected.
    json powerRails = d.reverse
        ? json::array({
            isc("Vout", "externalPort", "input",  {sp("clllcPower", "vout")}),   // LV rail sources
            isc("GND",  "externalPort", "input",  {sp("clllcPower", "gnd")}),
            isc("SGND", "externalPort", "input",  {sp("clllcPower", "sgnd")}),
            isc("Vin",  "externalPort", "output", {sp("clllcPower", "vin")})})    // HV rail delivered
        : json::array({
            isc("Vin",  "externalPort", "input",  {sp("clllcPower", "vin")}),
            isc("GND",  "externalPort", "input",  {sp("clllcPower", "gnd")}),
            isc("SGND", "externalPort", "input",  {sp("clllcPower", "sgnd")}),
            isc("Vout", "externalPort", "output", {sp("clllcPower", "vout")})});
    // tank-current sense: power -> control. The SR controller reads the sense resistor and, forward, drives the
    // secondary diagonals: gA -> g3 (QE,QH) conducts for a positive senseP->senseM current, gB -> g4 (QF,QG) for a
    // negative one (ABT #1525). The assembler lowers its behavioural law (controller.behavioral) into two
    // comparators, so the SR follows the tank current at any operating frequency. Reverse, the secondary bridge
    // is the DRIVEN one (stimulus on g3/g4) and gA/gB stay unwired.
    powerRails.push_back(isc("senseP", "wire", "", {sp("clllcPower", "senseP"), sp("srControl", "senseP")}));
    powerRails.push_back(isc("senseM", "wire", "", {sp("clllcPower", "senseM"), sp("srControl", "senseM")}));
    if (!d.reverse) {
        powerRails.push_back(isc("srGateA", "wire", "", {sp("srControl", "gA"), sp("clllcPower", "g3")}));
        powerRails.push_back(isc("srGateB", "wire", "", {sp("srControl", "gB"), sp("clllcPower", "g4")}));
    }
    tas["topology"]["interStageConnections"] = std::move(powerRails);

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Only the SOURCE-side bridge is open-loop driven (ABT #1525). Forward: g1 (Q1,Q4) phase 0 / g2 (Q2,Q3) phase 180;
    // the secondary bridge is the synchronous rectifier, gated by srControl on the sign of its tank current. It used
    // to be gated in lock-step with the primary, which is only right AT the tank resonance: since ABT #1503 the
    // converter runs at the FHA-solved frequency, often off resonance, where the lock-step FETs conduct against the
    // current (a 3.3 kW 400 V -> 400 V design with a pinned N = 0.9, solved to 139 kHz, delivered 377 V, not ~400 V).
    // Reverse: the secondary bridge is driven, g3 (QE,QH) phase 0 / g4 (QF,QG) phase 180, and the primary (HV) bridge
    // rectifies through its body diodes (its gates held off: dutyCycle 0 is a DC 0 V gate). The deck has no
    // primary-side current sense for an SR there; one diode drop on the HV rail is a small fraction of it.
    // ONE stimulus per switch: the second switch of each diagonal (Q4 with Q1, Q3 with Q2; reverse, QH with QE,
    // QG with QF) repeats its partner's timing on its own gate net, referenced to its own source.
    auto stim = [&](const char* sw, double phaseDeg, double duty) {
        json st; st["stage"] = "clllcPower"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.operatingFrequency;
        if (duty == 0.0) {   // a gate held off: no edge, no dead time
            st["waveform"]["dutyCycle"] = duty; st["waveform"]["phase"] = phaseDeg;
        } else {             // conducts duty from phaseDeg; the rest of its half period is the dead time before the
                             // other switch of its leg turns on, stated as the drive's deadTime (DriveTiming.hpp)
            drive_timing::set_pwm_timing(st["waveform"], duty, phaseDeg, 0.5 - duty, d.operatingFrequency);
        }
        return st; };
    tas["simulation"]["stimulus"] = d.reverse
        ? json::array({stim("QE", 0.0, d.switchDuty), stim("QF", 180.0, d.switchDuty),
                       stim("QH", 0.0, d.switchDuty), stim("QG", 180.0, d.switchDuty),
                       stim("Q1", 0.0, 0.0), stim("Q2", 0.0, 0.0), stim("Q4", 0.0, 0.0), stim("Q3", 0.0, 0.0)})
        : json::array({stim("Q1", 0.0, d.switchDuty), stim("Q2", 180.0, d.switchDuty),
                       stim("Q4", 0.0, d.switchDuty), stim("Q3", 180.0, d.switchDuty)});
    // Precharge the DELIVERED bus so the SR has a rail to rectify into from the first cycle; forward precharges Vout, reverse Vin (ABT #85).
    // Forward, the deck starts in the state the design predicts WITH THE SR CONDUCTING (Alf 2026-12-05, fix A, "tank
    // ICs too"), not at the target with an empty tank: started at the 48 V target the light-load tank overshoots into
    // the state where the SR stays off for tens of periods (Session 12, a second attractor), and from the predicted
    // Vout alone the web wizard's deck still fell into it (Session 15). FHA, at the operating point the deck runs
    // (d.operatingFrequency into d.loadResistance R), the same tank model as the frequency solve:
    //   r    = 2 * R_DS(on) + Rsense        the SR path in series with the secondary tank current (two SRs per diagonal)
    //   Rac' = N^2 * (8 R / pi^2 + r)       rectifier + load + SR path, referred to the primary
    //   M    = cllc_fha_tank(f, Lm, Lr1, Cr1, N^2 Lr2, Cr2 / N^2, Rac').gain()
    //   Vout = (M * Vin / N) * (8 R / pi^2) / (8 R / pi^2 + r)
    //   bridge fundamental V = (4 Vin / pi) at phase pi (1 - 2D) (the square commutated at the turn-off edges)
    //   I1 = V / Zin, I2 = N * I1 * Zp / Zsec, V_Cr1 = I1 / (j w Cr1), V_Cr2 = I2 / (j w Cr2); each at t = 0.
    // Every state the deck integrates starts there: Vout (Cout); Cr1 and Cr2 (their node pairs); Lr1 and Lr2 (when they
    // are discrete) and both T1 windings (winding 0 carries I1, winding 1 carries -I2 into its dot, so the magnetizing
    // current is I1 - I2/N); the rectifier's leg capacitances and snubber at the conducting diagonal's levels (the
    // diagonal of the sign of I2(0) rectifies onto Vout). Reverse, the receiving bridge is the primary's body diodes
    // (no SR): the delivered rail keeps its target and the tank starts empty.
    if (d.reverse) {
        json ic; ic["node"] = "Vin"; ic["voltage"] = deliverV;
        tas["simulation"]["initialConditions"] = json::array({ic});
    } else {
        const double rSense = cfg::get(d.config, "senseResistance", kSenseResistance);
        const SrConductingState st = sr_conducting_state(d, reqSec.at("onResistance").get<double>(), rSense);
        // The IC node of a cell net: the inter-stage connection of its port, or "clllcPower.<net>" for an internal net.
        auto net_of = [&](const char* component, const char* pinName) -> std::string {
            for (const auto& c : pcell.at("connections"))
                for (const auto& ep : c.at("endpoints"))
                    if (ep.value("component", std::string()) == component && ep.value("pin", std::string()) == pinName)
                        return c.at("name").get<std::string>();
            throw std::logic_error(std::string("build_clllc_tas: no net on ") + component + "." + pinName);
        };
        auto ic_node = [&](const std::string& net) -> std::string {
            for (const auto& c : pcell.at("connections")) {
                if (c.at("name").get<std::string>() != net) continue;
                for (const auto& ep : c.at("endpoints")) {
                    if (!ep.contains("port")) continue;
                    for (const auto& w : tas.at("topology").at("interStageConnections"))
                        for (const auto& e : w.at("endpoints"))
                            if (e.value("stage", std::string()) == "clllcPower" && e.value("port", std::string()) == ep.at("port"))
                                return w.at("name").get<std::string>();
                    throw std::logic_error("build_clllc_tas: port of net " + net + " is on no inter-stage connection");
                }
                return "clllcPower." + net;
            }
            throw std::logic_error("build_clllc_tas: no net " + net);
        };
        json ics = json::array();
        auto v = [&](const std::string& net, double volts) { ics.push_back({{"node", ic_node(net)}, {"voltage", volts}}); };
        auto i = [&](const char* component, int winding, double amps) {
            ics.push_back({{"stage", "clllcPower"}, {"component", component}, {"winding", winding}, {"current", amps}}); };
        auto has = [&](const char* component) {
            for (const auto& c : pcell.at("components")) if (c.at("name") == component) return true;
            return false; };
        const bool positive = st.secondaryCurrent >= 0.0;   // QE/QH rectify (senseM at Vout) or QF/QG (node_d at Vout)
        const double vSenseM = positive ? st.outputVoltage : 0.0, vNodeD = positive ? 0.0 : st.outputVoltage;
        const double vSenseP = vSenseM + st.secondaryCurrent * rSense;
        v(net_of("Cout", "1"), st.outputVoltage);
        v(net_of("Cr1", "1"), d.inputVoltage);                                   // node_a: Q1 conducting
        v(net_of("Cr1", "2"), d.inputVoltage - st.primaryCapacitorVoltage);
        v(net_of("T1", "primary_end"), 0.0);                                     // node_b: Q4 conducting
        v(net_of("Cr2", "2"), vSenseP);
        v(net_of("Cr2", "1"), vSenseP + st.secondaryCapacitorVoltage);
        v(net_of("Clegc", "1"), vSenseM);
        v(net_of("Clegd", "1"), vNodeD);
        v(net_of("Csns", "1"), vSenseM);                                         // the snubber across the bridge input
        i("T1", 0, st.primaryCurrent);
        i("T1", 1, -st.secondaryCurrent);
        if (has("Lr1")) i("Lr1", 0, st.primaryCurrent);
        if (has("Lr2")) i("Lr2", 0, st.secondaryCurrent);
        tas["simulation"]["initialConditions"] = ics;
    }
    req::finalize_control_seeds(tas, Topology::CLLLC_RESONANT_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
