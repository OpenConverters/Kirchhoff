#include "Cuk.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_cuk + excitations_processed/winding_current
#include <cmath>
#include <algorithm>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kRippleRatioL1 = 0.4;   // ΔIL1 / IL1,avg
constexpr double kL2RipplePct = 0.30;    // ΔIL2 / IL2,avg
constexpr double kC1RipplePct = 0.05;    // ΔVC1 / VC1
constexpr double kCoRipplePct = 0.01;    // ΔVo  / |Vo|
// Cuk CCM ideal-ish duty (n=1): D = (|Vo|+Vd) / (Vin + |Vo| + Vd). The stated efficiency does not raise it.
double duty(double vin, double voMag, double vd) { return (voMag + vd) / (vin * kRunningEfficiency + voMag + vd); }
} // namespace

CukDesign design_cuk(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    CukDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    // Output voltage is stored as a magnitude (MKF treats Cuk Vout as |Vo|); take abs to be robust to
    // a negative setpoint in the TAS.
    // ONE output, and say so. This cell has a single output rail; asking for more used to design
    // outputs[0] and DISCARD the rest without a word — the caller got a one-output converter back
    // and the schematic drew it as the answer (ABT #752). flyback and llc already refuse; so does this.
    if (dr.at("outputs").size() > 1)
        throw std::invalid_argument("cuk design: this topology has a single output rail, but "
                                    + std::to_string(dr.at("outputs").size())
                                    + " outputs were requested");
    d.outputVoltageMag = std::fabs(nominal(dr.at("outputs").at(0).at("voltage")));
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

    const double iout = d.outputPower / d.outputVoltageMag, fsw = d.switchingFrequency;
    // MKF Cuk variant: synchronous rectifier (MOSFET replacing the catch diode D1), complementary to Q1.
    d.synchronousRectifier = cfg::synchronous_rectifier(d.config);
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", 0.01);
    // Coupled-inductor variant (ABT #89): L1 + L2 on one core (1:1) with mutual coupling k.
    d.coupledInductor = cfg::get_bool(d.config, "coupledInductor", false);
    d.couplingCoefficient = cfg::get(d.config, "couplingCoefficient", 0.999);
    if (d.coupledInductor && !(d.couplingCoefficient > 0.0 && d.couplingCoefficient < 1.0))
        throw std::invalid_argument("design_cuk: couplingCoefficient must be in (0,1), got "
                                    + std::to_string(d.couplingCoefficient));
    // Isolated Ćuk (V3, ABT #90): a transformer across the coupling cap. turnsRatio is the KH-convention
    // n = Np/Ns (primary:secondary, as everywhere else), so the secondary is the primary /n and the D/(1-D)
    // transfer sizes against the PRIMARY-referred output |Vo|·n. Bidirectional (V5): reverse power flow.
    // Isolation and the 1:1 coupled-inductor variant are mutually exclusive (the isolated cell already splits
    // the two inductors onto opposite sides of the transformer).
    d.isolated = cfg::get_bool(d.config, "isolated", false);
    // MAS cuk.couplingCapacitanceSecondary is "used only when isolated=true" (like turnsRatio): a non-isolated
    // Ćuk has no secondary coupling capacitor, so the field does not apply there.
    // Bidirectional Ćuk (V5, ABT #90): reverse power flow via config.powerFlowDirection (same key as the CLLC
    // bidirectional). Reverse makes the Vout side the source and delivers to Vin; it needs the sync rectifier
    // so the rectifier branch can carry reverse current (a diode blocks it).
    const std::string dir = cfg::get_str(d.config, "powerFlowDirection", "forward");
    if (dir != "forward" && dir != "reverse")
        throw std::invalid_argument("design_cuk: config.powerFlowDirection must be 'forward' or 'reverse', got '" + dir + "'");
    d.reverse = (dir == "reverse");
    // MAS cuk.bidirectional: both switches active so power can flow either way; it implies (and requires) the
    // synchronous rectifier, and a reverse operating point requires it. Absent = not stated (reverse still
    // only needs the synchronous rectifier, as before).
    if (cfg::has(d.config, "bidirectional")) {
        const bool bidirectional = cfg::get_bool(d.config, "bidirectional", false);
        if (bidirectional && !d.synchronousRectifier)
            throw std::invalid_argument("design_cuk: bidirectional=true requires the synchronous rectifier "
                                        "(synchronous=true / config.rectifier='synchronous')");
        if (!bidirectional && d.reverse)
            throw std::invalid_argument("design_cuk: a reverse power-flow operating point needs bidirectional=true");
    }
    if (d.reverse && !d.synchronousRectifier)
        throw std::invalid_argument("design_cuk: reverse power flow requires a synchronous rectifier "
                                    "(config.rectifier='synchronous') so current can flow both ways");
    if (d.isolated && d.coupledInductor)
        throw std::invalid_argument("design_cuk: 'isolated' and 'coupledInductor' are mutually exclusive");
    if (d.isolated && d.reverse)
        throw std::invalid_argument("design_cuk: isolated + reverse (bidirectional isolated Ćuk) is not "
                                    "supported yet; use one at a time (ABT #90)");
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(cfg::get(d.config, "turnsRatio", 1.0));
    if (d.isolated && !(d.turnsRatio > 0.0))
        throw std::invalid_argument("design_cuk: isolated turnsRatio must be > 0");
    const double n = d.isolated ? d.turnsRatio : 1.0;
    // Sync MOSFET has no forward drop → size duty with Vd=0 so the open-loop deck lands on target.
    d.diodeDrop = req::fixed_diode_drop(d.config) ? *req::fixed_diode_drop(d.config)
                                         : (d.synchronousRectifier ? 0.0 : req::rectifier_drop(d.config, iout));
    // The cell seen from its source, at one voltage of the Vin rail. Forward: Vin drives and the primary-referred output
    // |Vo|·n is delivered (the transformer, if isolated, restores |Vo|). Reverse (V5): the |Vo| rail drives and Vin is
    // delivered, so every part is sized for the side it is on then (ABT #4240): L2 is the source's inductor, L1 the
    // delivered side's.
    struct Cell { double source, delivered, duty, sourceCurrent, deliveredCurrent; };
    const double dutyDrop = d.diodeDrop * n;   // the rectifier is on the secondary: its drop is reflected like |Vo|
    auto cellAt = [&](double vin) {
        Cell c{};
        c.source = d.reverse ? d.outputVoltageMag : vin;
        c.delivered = d.reverse ? vin : d.outputVoltageMag * n;
        c.deliveredCurrent = d.reverse ? d.outputPower / vin : iout / n;
        c.duty = duty(c.source, c.delivered, dutyDrop);
        c.sourceCurrent = c.deliveredCurrent * c.duty / ((1.0 - c.duty) * d.efficiency);   // C1's charge balance, and the margin
        return c; };
    auto worst = [&](auto&& f) { return std::max(f(vinMin), f(vinMax)); };
    d.dutyCycle = cellAt(d.inputVoltage).duty;

    const double ripple1 = cfg::get(d.config, "l1RippleRatio", kRippleRatioL1);   // of each inductor's own mean current
    const double ripple2 = cfg::get(d.config, "l2RippleRatio", kL2RipplePct);
    // One design over the whole input range (ABT #2160): each part takes the larger of its two range corners; a spec
    // without a range (both corners = the operating Vin) is unchanged. Forward, L1's worst corner is Vin_max (MKF).
    auto l1At = [&](double vin) {
        const Cell c = cellAt(vin);
        return d.reverse ? c.delivered * (1.0 - c.duty) / (ripple1 * c.deliveredCurrent * fsw)
                         : c.source * c.duty / (ripple1 * c.sourceCurrent * fsw); };
    auto l2At = [&](double vin) {
        const Cell c = cellAt(vin);
        return d.reverse ? c.source * c.duty / (ripple2 * c.sourceCurrent * fsw)
                         : d.outputVoltageMag * (1.0 - c.duty) / (ripple2 * iout * fsw); };
    // A pinned magnetizing inductance (the chosen L1 — design around the magnetic) overrides the sizing.
    d.inductanceL1 = req::provided_inductance(dr).value_or(d.reverse ? worst(l1At) : l1At(vinMax));
    d.inductanceL2 = worst(l2At);
    // C1 holds Vin + |Vo|. Isolated, no winding carries a mean voltage, so C1 holds Vin alone (C1b holds |Vo|). Its
    // charge is what the delivered current takes from it while the switch is on, Iout/n seen from the primary (ABT #3979).
    auto vc1At = [&](double vin) { const Cell c = cellAt(vin); return d.isolated ? vin : c.source / (1.0 - c.duty); };
    auto c1At = [&](double vin) {
        const Cell c = cellAt(vin);
        const double dVC1 = cfg::get(d.config, "couplingCapRipple", kC1RipplePct) * vc1At(vin);
        return c.deliveredCurrent * c.duty / (dVC1 * fsw); };
    d.couplingCapacitance = worst(c1At);
    // Pins: the design call's L2 and C1 (config.inductanceL2 / config.couplingCapacitance), so an evaluation at
    // another input voltage keeps them.
    if (const auto pinned = cfg::pinned_part(d.config, "inductanceL2", "Cuk")) d.inductanceL2 = *pinned;
    if (const auto pinned = cfg::pinned_part(d.config, "couplingCapacitance", "Cuk")) d.couplingCapacitance = *pinned;
    // The delivered side's inductor ripple, in its own winding: L2 forward (the output's), L1 reverse.
    auto deliveredRipple = [&](double vin) {
        const Cell c = cellAt(vin);
        return d.reverse ? c.delivered * (1.0 - c.duty) / (d.inductanceL1 * fsw)
                         : d.outputVoltageMag * (1.0 - c.duty) / (d.inductanceL2 * fsw); };
    // The output capacitor is on the delivered rail: |Vo| forward, Vin reverse.
    const double outputRipple = cfg::get(d.config, "outputCapRipple", kCoRipplePct);
    d.outputCapacitance = d.reverse
        ? worst([&](double vin) { return deliveredRipple(vin) / (8.0 * fsw * outputRipple * vin); })
        : ripple2 * iout / (8.0 * fsw * outputRipple * d.outputVoltageMag);
    // What the capacitors carry, with the inductors as they are: C1 carries the delivered side's current while the main
    // switch is on and the source's while it is off (through the transformer, if isolated, C1b carries the same n times larger).
    for (double vin : {vinMin, vinMax}) {
        const Cell c = cellAt(vin);
        const double sourceRipple = c.source * c.duty / ((d.reverse ? d.inductanceL2 : d.inductanceL1) * fsw);
        const CapacitorCurrent coupling = between_inductors(c.duty, c.deliveredCurrent, deliveredRipple(vin) / n,
                                                            c.sourceCurrent, sourceRipple);
        d.outputCapacitorCurrent = worst_of(d.outputCapacitorCurrent, inductor_fed(deliveredRipple(vin)));
        d.couplingCapacitorCurrent = worst_of(d.couplingCapacitorCurrent, coupling);
        if (d.isolated) d.secondaryCouplingCapacitorCurrent = worst_of(d.secondaryCouplingCapacitorCurrent,
                                                                       {n * coupling.rms, n * coupling.peakToPeak});
    }
    // The charge per cycle over the capacitance is its ripple: the rating's half of it, at the voltage it is rated at.
    const Cell highest = cellAt(vinMax);
    d.couplingCapacitorPeakVoltage = (d.isolated ? vinMax : vinMax + d.outputVoltageMag * n)
        + 0.5 * highest.deliveredCurrent * highest.duty / (d.couplingCapacitance * fsw);
    const double deliveredVoltage = d.reverse ? d.inputVoltage : d.outputVoltageMag;
    d.loadResistance = deliveredVoltage * deliveredVoltage / d.outputPower;
    if (d.isolated) {
        // Secondary coupling cap C1b: holds |Vo| and gives Iout while the switch is on; same ripple fraction as C1.
        auto c1bAt = [&](double vin) {
            const double dVC1b = cfg::get(d.config, "couplingCapRipple", kC1RipplePct) * d.outputVoltageMag;
            return iout * cellAt(vin).duty / (dVC1b * fsw); };
        d.secondaryCouplingCapacitance = worst(c1bAt);
        // An explicit secondary coupling capacitance (MAS cuk.couplingCapacitanceSecondary) is used as given.
        if (cfg::has(d.config, "couplingCapacitanceSecondary")) {
            const double cb = cfg::get(d.config, "couplingCapacitanceSecondary", 0.0);
            if (!(cb > 0))
                throw std::invalid_argument("design_cuk: couplingCapacitanceSecondary must be > 0 F");
            d.secondaryCouplingCapacitance = cb;
        }
        d.secondaryCouplingCapacitorPeakVoltage = d.outputVoltageMag
            + 0.5 * iout * cellAt(vinMin).duty / (d.secondaryCouplingCapacitance * fsw);
        // Transformer magnetizing inductance: large enough that the magnetizing current is a small fraction
        // of the reflected load current (the transformer stores no net power — the Ćuk moves energy through
        // the coupling caps). C1 puts Vin across it while the switch is on: ΔIm = Vin·D·T/Lm ≤ ImagFrac·(iout/n).
        const double ImagFrac = cfg::get(d.config, "magnetizingCurrentFraction", 0.10);
        const double IrefLoad = iout / n;
        d.magnetizingInductance = worst([&](double vin) {
            return vc1At(vin) * cellAt(vin).duty / (std::max(ImagFrac * IrefLoad, 1e-3) * fsw); });
    }
    return d;
}

json build_cuk_tas(const CukDesign& d) {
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
    auto mosfet = []() { json j; j["semiconductor"]["mosfet"] = json::object(); return j; };
    auto diode  = [&]() { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = req::body_diode(d.inputVoltage, d.outputPower / d.inputVoltage); return j; };

    // --- L1 (the MAIN coupled inductor) sourced from the SINGLE FHA solver (SPICE-validated analytical) ---
    // Worst-case corner (Vin_min) drives the switch rating; the declared nominal OP is what the TAS embeds
    // for L1. analytical_cuk returns ONE winding ("Primary" = L1); L2 (the secondary coupled inductor, whose
    // excitation is NOT one of the solver's windings) keeps its inline computation.
    namespace AN = Kirchhoff::analytical;
    const double fsw = d.switchingFrequency, iout = d.outputPower / d.outputVoltageMag;
    const double dIL2 = cfg::get(d.config, "l2RippleRatio", kL2RipplePct) * iout;
    // Seen from the primary, the isolated cell is a Cuk that delivers n*|Vo| at Iout/n; seen from the secondary its
    // source is Vin/n. L1, Q1 and C1 live on the primary; L2 and the rectifier (with its snubber) on the secondary.
    const double N = d.isolated ? d.turnsRatio : 1.0;
    const double voReflected = d.outputVoltageMag * N, ioReflected = iout / N, vdReflected = d.diodeDrop * N;
    const double vSwing = d.inputVoltage / N + d.outputVoltageMag;   // nominal operating swing (L2 excitation embed)
    // worst-case corner for VOLTAGE ratings
    const double vSwitchRating = d.inputVoltageMax + voReflected;
    const double vRectifierRating = d.inputVoltageMax / N + d.outputVoltageMag;
    // maximumDutyCycle gate (ABT #95): default 0.95 matches the analytical solver's historical cap.
    const double maxDuty = cfg::get(d.config, "maximumDutyCycle", 0.95);
    // Reverse, |Vo| is the source and L2 its inductor; L1 is the delivered side's (ABT #4240). The solver gives both.
    auto deliveredCurrentAt = [&](double vin) { return d.reverse ? d.outputPower / vin : ioReflected; };
    auto sourceInductorAt = [&](double vin) {
        return d.reverse ? AN::analytical_cuk(d.outputVoltageMag, vin, deliveredCurrentAt(vin), fsw, d.inductanceL2,
                                              vdReflected, d.efficiency, maxDuty)
                         : AN::analytical_cuk(vin, voReflected, ioReflected, fsw, d.inductanceL1, vdReflected,
                                              d.efficiency, maxDuty); };
    auto reverseL1At = [&](double vin) {
        return AN::analytical_cuk_delivered_inductor(d.outputVoltageMag, vin, deliveredCurrentAt(vin), fsw, d.inductanceL1,
                                                     vdReflected, d.efficiency, maxDuty); };
    // The lowest Vin is the worst corner for the currents either way: the source's forward, the delivered one reverse.
    const MAS::OperatingPoint aopWorst = sourceInductorAt(d.inputVoltageMin), aopNom = sourceInductorAt(d.inputVoltage);
    const MAS::OperatingPoint aopL1 = d.reverse ? reverseL1At(d.inputVoltage) : aopNom;
    const double sourceAvg = AN::winding_current(aopWorst, 0, "offset");
    const double deliveredAvg = deliveredCurrentAt(d.inputVoltageMin);
    const double deliveredPeak = d.reverse ? AN::winding_current(reverseL1At(d.inputVoltageMin), 0, "peak")
                                           : (iout + dIL2 / 2.0) / N;
    // The main switch carries both inductor currents while on, the rectifier while it is off.
    cfg::check_maximum_switch_current(d.config, AN::winding_current(aopWorst, 0, "peak") + deliveredPeak, "build_cuk_tas");

    // L2 (secondary coupled inductor) — inline single-winding excitation (not one of the solver's windings).
    auto inductor = [&](double L, double iAvg, double iPkPk) {
        json m; m["magnetic"] = json::object();
        const double iPk = iAvg + iPkPk / 2.0, iRms = std::sqrt(iAvg * iAvg + iPkPk * iPkPk / 12.0);
        m["inputs"] = req::magnetic_inputs(L, 0.2, {}, {"primary"}, std::nullopt, 25.0,
            {req::winding_excitation("triangular", fsw, iPk, iRms, iAvg, iPkPk, d.dutyCycle,
                                     vSwing, vSwing / std::sqrt(3.0), 0.0, vSwing)});
        return m;
    };
    json L1; L1["magnetic"] = json::object();
    L1["inputs"] = req::magnetic_inputs(d.inductanceL1, 0.2, {}, {"primary"}, std::nullopt, 25.0,
        AN::excitations_processed(aopL1, "L1"));
    json L2;
    if (d.reverse) {
        L2["magnetic"] = json::object();
        L2["inputs"] = req::magnetic_inputs(d.inductanceL2, 0.2, {}, {"primary"}, std::nullopt, 25.0,
            AN::excitations_processed(aopNom));
    } else L2 = inductor(d.inductanceL2, iout, dIL2);

    // Coupled-inductor variant (ABT #89): L1 and L2 share ONE core as a single 2-winding magnetic (1:1)
    // with mutual coupling k. Winding 0 (primary) = L1 (solver excitation); winding 1 (secondary1) = L2
    // (inline). leakageInductance = Lp·(1-k²) sets the coupling K from the coefficient in both decks.
    json L12;
    if (d.coupledInductor) {
        std::vector<json> w12 = AN::excitations_processed(aopL1);   // winding 0 = L1 (non-capturing)
        const double iL2Pk = iout + dIL2 / 2.0, iL2Rms = std::sqrt(iout * iout + dIL2 * dIL2 / 12.0);
        if (d.reverse) w12.push_back(AN::excitations_processed(aopNom).at(0));   // winding 1 = L2, the source's
        else w12.push_back(req::winding_excitation("triangular", fsw, iL2Pk, iL2Rms, iout, dIL2, d.dutyCycle,
                                              vSwing, vSwing / std::sqrt(3.0), 0.0, vSwing));   // winding 1 = L2
        AN::declare_model_duty("L12", AN::ModelDuty{d.dutyCycle, std::nullopt});   // written inline: no captured point
        L12["magnetic"] = json::object();
        L12["inputs"] = req::magnetic_inputs(d.inductanceL1, 0.2, /*1:1*/ {1.0}, {"primary", "secondary"},
            std::nullopt, 25.0, w12);
        L12["inputs"]["designRequirements"]["leakageInductance"] = json::array({
            json{{"nominal", d.inductanceL1 * (1.0 - d.couplingCoefficient * d.couplingCoefficient)}} });
    }
    // Winding pins. For the coupled magnetic the two windings share a core with a POSITIVE mutual coupling
    // K (dot at each winding's *_start). The Ćuk is INVERTING, so its L2 must be wound with the opposite
    // dot orientation vs L1 for the flux to steer ripple without altering the DC operating point — the
    // secondary winding is entered from its *_end (nodeB) so the dot lands on the vout side. (SEPIC/Zeta are
    // non-inverting and use the natural start=first-node orientation.) Getting this wrong drives a
    // transformer action that shifts Vout far off target.
    auto l1s = [&]() { return d.coupledInductor ? pin("L12", "primary_start") : pin("L1", "primary_start"); };
    auto l1e = [&]() { return d.coupledInductor ? pin("L12", "primary_end")   : pin("L1", "primary_end");   };
    auto l2s = [&]() { return d.coupledInductor ? pin("L12", "secondary1_end")   : pin("L2", "primary_start"); };
    auto l2e = [&]() { return d.coupledInductor ? pin("L12", "secondary1_start") : pin("L2", "primary_end");   };
    auto magComps = [&](std::vector<json> rest) {   // magnetics + the rest (order is irrelevant to ngspice)
        std::vector<json> v = d.coupledInductor ? std::vector<json>{comp("L12", L12)}
                                                : std::vector<json>{comp("L1", L1), comp("L2", L2)};
        for (auto& r : rest) v.push_back(std::move(r));
        return json(v);
    };
    json c1; c1["capacitor"] = json::object();
    c1["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.couplingCapacitance;
    c1["inputs"]["designRequirements"]["ratedVoltage"] = d.couplingCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(c1["inputs"]["designRequirements"], d.couplingCapacitorCurrent, (d.isolated ? d.inputVoltageMin : d.inputVoltageMin + d.outputVoltageMag),
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = (d.reverse ? d.inputVoltageMax : d.outputVoltageMag) / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.reverse ? d.inputVoltageMin : d.outputVoltageMag,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    // On-resistance from the rms current: maxRdsOn = loss_fraction·Pout / rms² (OHMS). Both switches carry the sum of the
    // inductor currents, the main one for D, the rectifier for the rest (forward it is still given the main one's
    // share, as in the sibling converters: ABT #4257). Reverse, Q1 is the rectifier and Q2 the main switch.
    const double sumAvg = sourceAvg + deliveredAvg;
    const double mainRms = std::sqrt(d.dutyCycle) * sumAvg;
    const double rectifierRms = d.reverse ? std::sqrt(1.0 - d.dutyCycle) * sumAvg : mainRms;
    const double q1Rms = d.reverse ? rectifierRms : mainRms, q2Rms = d.reverse ? mainRms : rectifierRms;
    json mq = mosfet();
    mq["inputs"]["designRequirements"] = req::mosfet(d.reverse ? "synchronousRectifier" : "mainSwitch",
                                                     vSwitchRating / cfg::v_derate_mosfet(d.config), sumAvg,
                                                     cfg::rds_on_loss_fraction(d.config) * d.outputPower / (q1Rms * q1Rms));
    json md = diode();
    md["inputs"]["designRequirements"] = req::diode(vRectifierRating / cfg::v_derate_diode(d.config), iout / cfg::i_derate_diode(d.config),
                                                    req::rectifier_drop(d.config, iout));

    // RC snubber across the freewheel diode / sync-FET node — a REAL, sourced + rendered component. The Cuk
    // is HARD-switched, so this series R–C is a genuine board damper (it also lets the resonant coupling loop
    // converge in ngspice — otherwise "timestep too small" at startup). 100 Ω and at most 1 nF, less where 1 nF would
    // not be small against the power: at 70 V and 285 kHz it burned 1.4 W of a 1.2 W converter (ABT #4312). REAL
    // refdes Crc_sw/Rrc_sw (role "snubber") — deliberately NOT the
    // Csn*/Rsn*/Csw* numerical-aid prefixes, so the fidelity snubber-strip keeps it in the REAL deck too
    // (the earlier "Csnub"/"Rsnub" names collided with that prefix and were wrongly stripped).
    const double csnubValue = cfg::has(d.config, "diodeSnubberCap") ? cfg::diode_snubber_cap(d.config)
        : std::min(cfg::kDiodeSnubberCap, cfg::snubber_cap(d.config, d.outputPower, vSwing, d.switchingFrequency));
    json rsnub; rsnub["resistor"] = json::object();
    rsnub["inputs"]["designRequirements"]["deviceType"] = "resistor";
    rsnub["inputs"]["designRequirements"]["resistance"]["nominal"] = cfg::snubber_res(d.config);
    // RC-snubber R: P = C*V^2*f (cap energy dumped through R each cycle; V = switch-node swing).
    rsnub["inputs"]["designRequirements"]["powerRating"] =
        csnubValue * vSwing * vSwing * d.switchingFrequency;
    rsnub["inputs"]["designRequirements"]["role"] = "snubber";
    json csnub; csnub["capacitor"] = json::object();
    csnub["inputs"]["designRequirements"]["capacitance"]["nominal"] = csnubValue;
    csnub["inputs"]["designRequirements"]["ratedVoltage"] = vSwing / cfg::v_derate_capacitor(d.config);

    // Q2, the output side's MOSFET (channel nodeB->gnd) + body diode D2: the rectifier forward, the main switch reverse.
    json syncFet = mosfet();
    syncFet["inputs"]["designRequirements"] = req::mosfet(d.reverse ? "mainSwitch" : "synchronousRectifier",
        vRectifierRating / cfg::v_derate_mosfet(d.config), sumAvg * N,
        cfg::rds_on_loss_fraction(d.config) * d.outputPower / (q2Rms * q2Rms * N * N));
    json bodyD = diode();
    bodyD["inputs"]["designRequirements"] = req::body_diode(vRectifierRating / cfg::v_derate_diode(d.config), iout / cfg::i_derate_diode(d.config));
    // Reverse, Q1 is the rectifier: its body diode carries the inductors' current through the dead time.
    json rectifierBody = diode();
    rectifierBody["inputs"]["designRequirements"] = req::body_diode(vSwitchRating / cfg::v_derate_diode(d.config),
                                                                    deliveredAvg / cfg::i_derate_diode(d.config));

    // Isolated Ćuk (V3, ABT #90): a 2-winding transformer bridges the two coupling caps. C1 (primary) sits
    // between nodeA and the transformer primary; C1b (secondary) between the transformer secondary and nodeB;
    // the secondary rectifier + L2 deliver the output referred through n = Np/Ns. The two windings share the
    // system reference for the ideal-deck DC operating point (the transformer still provides the n transfer;
    // real galvanic isolation is a board property). Magnetizing Lm is sized large so it stores no net power.
    json t1, c1b;
    if (d.isolated) {
        // Both windings are fed through a capacitor, so neither carries a mean current. Q1 on: C1 puts -Vin across the
        // primary and the secondary current is iL2; Q1 off: the secondary is held at |Vo|+Vd by the rectifier and
        // the primary current is iL1. The magnetizing current (falling while on) flows in the primary only.
        const double D = d.dutyCycle, T = 1.0 / fsw;
        const double vOff = d.inputVoltage * D / (1.0 - D);       // volt-second balance; = n*(|Vo|+Vd) at unity efficiency
        const double iOff = ioReflected * D / (1.0 - D);          // charge balance of C1; = the mean of iL1
        const double dIm = d.inputVoltage * D / (d.magnetizingInductance * fsw);   // magnetizing pk-pk
        // The square wave {on, off} with the magnetizing ramp +-ripple/2 on top.
        auto two_level = [&](double on, double off, double ripple) {
            json w;
            w["data"] = {on + ripple / 2.0, on - ripple / 2.0, off - ripple / 2.0, off + ripple / 2.0};
            w["time"] = {0.0, D * T, D * T, T};
            return w; };
        auto rms_of = [&](double on, double off, double ripple) {
            return std::sqrt(D * on * on + (1.0 - D) * off * off + ripple * ripple / 12.0); };
        auto winding = [&](double ratio, double ripple) {          // ratio = Np / turns of this winding
            const double iOnW = -ioReflected * ratio, iOffW = iOff * ratio;
            const double vOnW = -d.inputVoltage / ratio, vOffW = vOff / ratio;
            json e = req::winding_excitation("custom", fsw,
                std::max(std::fabs(iOnW), std::fabs(iOffW)) + ripple / 2.0, rms_of(iOnW, iOffW, ripple), 0.0,
                iOffW - iOnW + ripple, D,
                std::max(std::fabs(vOnW), std::fabs(vOffW)), rms_of(vOnW, vOffW, 0.0), 0.0, vOffW - vOnW);
            e["current"]["waveform"] = two_level(iOnW, iOffW, ripple);
            e["voltage"]["waveform"] = two_level(vOnW, vOffW, 0.0);
            return e; };
        std::vector<json> tw = {winding(1.0, dIm), winding(N, 0.0)};
        t1["magnetic"] = json::object();
        t1["inputs"] = req::magnetic_inputs(d.magnetizingInductance, 0.2, {N}, {"primary", "secondary"},
            std::nullopt, 25.0, tw);
        req::set_insulation_requirement(t1["inputs"], d.isolationVoltage, d.config);
        c1b["capacitor"] = json::object();
        c1b["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.secondaryCouplingCapacitance;
        c1b["inputs"]["designRequirements"]["ratedVoltage"] =
            d.secondaryCouplingCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config);
        req::state_capacitor_current(c1b["inputs"]["designRequirements"], d.secondaryCouplingCapacitorCurrent, d.outputVoltageMag,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    }

    // Cuk cell — inverting. Dot/orientation mirror MKF: D1 anode at nodeB, cathode at gnd; L2 nodeB->vout(neg).
    json cell; cell["name"] = "cuk-cell";
    if (d.isolated) {
        const bool sync = d.synchronousRectifier;
        std::vector<json> comps = {comp("L1", L1), comp("Q1", mq), comp("C1", c1), comp("T1", t1),
                                   comp("C1b", c1b), comp("L2", L2), comp("Rrc_sw", rsnub), comp("Crc_sw", csnub)};
        std::vector<json> gnd = {pin("Q1", "source"), pin("T1", "primary_end"), pin("T1", "secondary1_end"),
                                 pin("Crc_sw", "2"), prt("gnd")};
        std::vector<json> nodeB = {pin("C1b", "2"), l2s(), pin("Rrc_sw", "1")};
        std::vector<json> ports = {port("vin"), port("gnd"), port("vout"), port("gate")};
        if (sync) {
            comps.push_back(comp("Q2", syncFet)); comps.push_back(comp("D2", bodyD));
            nodeB.push_back(pin("Q2", "drain")); nodeB.push_back(pin("D2", "anode"));
            gnd.push_back(pin("Q2", "source")); gnd.push_back(pin("D2", "cathode"));
            ports.push_back(port("gate2"));
        } else {
            comps.push_back(comp("D1", md));
            nodeB.push_back(pin("D1", "anode")); gnd.push_back(pin("D1", "cathode"));
        }
        cell["ports"] = ports;
        cell["components"] = comps;
        std::vector<json> conns = {
            conn("vin_net", {l1s(), prt("vin")}),
            conn("nodeA",   {l1e(), pin("Q1", "drain"), pin("C1", "1")}),
            conn("nodeP",   {pin("C1", "2"), pin("T1", "primary_start")}),          // primary coupling -> xfmr pri
            conn("nodeS",   {pin("T1", "secondary1_start"), pin("C1b", "1")}),       // xfmr sec -> secondary coupling
            conn("nodeB",   nodeB),
            conn("snub",    {pin("Rrc_sw", "2"), pin("Crc_sw", "1")}),
            conn("gnd_net", gnd),
            conn("vout_net",{l2e(), prt("vout")}),
            conn("gate_net",{pin("Q1", "gate"), prt("gate")})};
        if (sync) conns.push_back(conn("gate2_net", {pin("Q2", "gate"), prt("gate2")}));
        cell["connections"] = conns;
    } else if (d.synchronousRectifier) {
        std::vector<json> parts = {comp("Q1", mq), comp("C1", c1), comp("Q2", syncFet), comp("D2", bodyD),
                                   comp("Rrc_sw", rsnub), comp("Crc_sw", csnub)};
        std::vector<json> nodeA = {l1e(), pin("Q1", "drain"), pin("C1", "1")};
        std::vector<json> gnd = {pin("Q1", "source"), pin("Q2", "source"), pin("D2", "cathode"), pin("Crc_sw", "2"), prt("gnd")};
        if (d.reverse) {
            parts.push_back(comp("DQ1", rectifierBody));
            nodeA.push_back(pin("DQ1", "cathode"));
            gnd.push_back(pin("DQ1", "anode"));
        }
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate"), port("gate2")});
        cell["components"] = magComps(parts);
        cell["connections"] = json::array({
            conn("vin_net", {l1s(), prt("vin")}),
            conn("nodeA",   nodeA),
            // node B: coupling cap -> sync MOSFET drain (+ body-diode anode) + output inductor + RC snubber
            conn("nodeB",   {pin("C1", "2"), pin("Q2", "drain"), pin("D2", "anode"), l2s(), pin("Rrc_sw", "1")}),
            conn("snub",    {pin("Rrc_sw", "2"), pin("Crc_sw", "1")}),
            conn("gnd_net", gnd),
            conn("vout_net",{l2e(), prt("vout")}),
            conn("gate_net",{pin("Q1", "gate"), prt("gate")}),
            conn("gate2_net",{pin("Q2", "gate"), prt("gate2")})});
    } else {
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate")});
        cell["components"] = magComps({comp("Q1", mq), comp("C1", c1), comp("D1", md),
                                       comp("Rrc_sw", rsnub), comp("Crc_sw", csnub)});
        cell["connections"] = json::array({
            conn("vin_net", {l1s(), prt("vin")}),
            conn("nodeA",   {l1e(), pin("Q1", "drain"), pin("C1", "1")}),
            // node B: coupling cap -> freewheel diode (anode) + output inductor + diode RC snubber
            conn("nodeB",   {pin("C1", "2"), pin("D1", "anode"), l2s(), pin("Rrc_sw", "1")}),
            conn("snub",    {pin("Rrc_sw", "2"), pin("Crc_sw", "1")}),
            conn("gnd_net", {pin("Q1", "source"), pin("D1", "cathode"), pin("Crc_sw", "2"), prt("gnd")}),
            conn("vout_net",{l2e(), prt("vout")}),     // negative output
            conn("gate_net",{pin("Q1", "gate"), prt("gate")})});
    }

    json filt; filt["name"] = "output-filter";
    filt["ports"] = json::array({port("in"), port("rtn")});
    filt["components"] = json::array({comp("Cout", capd)});
    filt["connections"] = json::array({
        conn("out", {pin("Cout", "1"), prt("in")}),
        conn("ret", {pin("Cout", "2"), prt("rtn")})});

    // Source / delivered rails (ABT #90 V5). Forward: source Vin, deliver Vout (the inverting −|Vo| rail).
    // Reverse: the −|Vo| rail sources and the Vin rail receives — the assembler drives a DC source on the
    // "input" external port and sizes the load on the "output" port, so flipping the external-port directions
    // (and the source/delivered voltages) realises reverse power flow (same mechanism as CLLC). The output
    // filter cap (Cout) sits on the delivered rail.
    const double voNom = -d.outputVoltageMag;                 // the inverting output rail
    const double srcV     = d.reverse ? voNom : d.inputVoltage;
    const double srcVmin  = d.reverse ? voNom : d.inputVoltageMin;
    const double srcVmax  = d.reverse ? voNom : d.inputVoltageMax;
    const double deliverV = d.reverse ? d.inputVoltage : voNom;
    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", srcVmin}, {"nominal", srcV}, {"maximum", srcVmax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    // Output voltage: forward = the NEGATIVE (inverting) rail; reverse = the delivered Vin rail.
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = deliverV; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = srcV; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("cukCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    // Node names stay tied to the physical rails (Vin, Vout); only the source/load DIRECTION flips (ABT #90).
    tas["topology"]["interStageConnections"] = d.reverse
        ? json::array({
            isc("Vout", "externalPort", "input",  {sp("cukCell", "vout")}),   // −|Vo| sources
            isc("GND",  "externalPort", "input",  {sp("cukCell", "gnd"), sp("filter", "rtn")}),
            isc("Vin",  "externalPort", "output", {sp("cukCell", "vin"), sp("filter", "in")})})   // Vin delivered
        : json::array({
            isc("Vin",  "externalPort", "input",  {sp("cukCell", "vin")}),
            isc("GND",  "externalPort", "input",  {sp("cukCell", "gnd"), sp("filter", "rtn")}),
            isc("Vout", "externalPort", "output", {sp("cukCell", "vout"), sp("filter", "in")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Gate drive. Forward: Q1 (input-side switch) is the MAIN switch at duty D; the sync rectifier Q2
    // (output side) runs complementary. Reverse (V5): the roles SWAP — Q2 (now the driving side) becomes the
    // main switch at D and Q1 becomes the complementary rectifier — because in reverse the |Vo| bus drives
    // through the output-side switch. d.dutyCycle is already sized for the active direction.
    const char* mainSw = d.reverse ? "Q2" : "Q1";
    const char* compSw = d.reverse ? "Q1" : "Q2";
    const double dt = d.deadFraction;
    json st; st["stage"] = "cukCell"; st["component"] = mainSw; st["signal"] = "gate";
    st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
    st["waveform"]["dutyCycle"] = d.dutyCycle;
    tas["simulation"]["stimulus"] = json::array({st});
    if (d.synchronousRectifier) {
        json st2; st2["stage"] = "cukCell"; st2["component"] = compSw; st2["signal"] = "gate";
        st2["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st2["waveform"]); st2["waveform"]["frequency"] = d.switchingFrequency;
        // Both switches state the dead time before their turn-on (DriveTiming.hpp). A duty that leaves the rectifier
        // no on-time is refused (KirchhoffErrorCode::DEAD_TIME_INFEASIBLE), as in the buck and the boost.
        drive_timing::set_pwm_timing(tas["simulation"]["stimulus"][0]["waveform"], d.dutyCycle, 0.0, dt,
                                     d.switchingFrequency);
        drive_timing::set_pwm_timing(st2["waveform"], (1.0 - d.dutyCycle) - 2.0 * dt, (d.dutyCycle + dt) * 360.0, dt,
                                     d.switchingFrequency);
        tas["simulation"]["stimulus"].push_back(st2);
    }
    // Start from the state the converter repeats just before the main switch turns on, the rectifier still conducting
    // (as the SEPIC, ABT #3988): from rest this lossless circuit rings for thousands of periods. Every inductor is at
    // the low end of its ripple. The output is the voltage the duty gives, the nominal one unless the duty is pinned.
    // The output's current runs from Vout through L2 into node B, against L2's own direction.
    { const double vd = d.diodeDrop, n = d.isolated ? d.turnsRatio : 1.0;
      const double source = d.reverse ? d.outputVoltageMag : d.inputVoltage;
      const double delivered = source / n * d.dutyCycle / (1.0 - d.dutyCycle) - vd;
      const double vo = d.reverse ? d.outputVoltageMag : delivered, vin = d.reverse ? delivered : d.inputVoltage;
      const double coupling = d.coupledInductor ? 1.0 + d.couplingCoefficient : 1.0;   // both windings see one voltage
      const double onTime = d.dutyCycle / d.switchingFrequency;
      const double v1 = d.reverse ? vo : vin, v2 = d.reverse ? vo : vin / n;   // on, across L1, L2
      const double nominal = d.reverse ? d.inputVoltage : d.outputVoltageMag, gain = d.dutyCycle / (1.0 - d.dutyCycle);
      const double load = d.outputPower / nominal * delivered / nominal;   // into the load's resistance
      const double iOut = d.reverse ? load * gain : load, iIn = d.reverse ? load : load / n * gain;
      const double valley1 = iIn - 0.5 * v1 * onTime / (d.inductanceL1 * coupling);
      const double valley2 = iOut - 0.5 * v2 * onTime / ((d.coupledInductor ? d.inductanceL1 : d.inductanceL2) * coupling);
      auto winding = [&](const char* component, int index, double current) {
          json ic; ic["stage"] = "cukCell"; ic["component"] = component; ic["winding"] = index; ic["current"] = current; return ic; };
      auto node = [](const char* name, double voltage) { json ic; ic["node"] = name; ic["voltage"] = voltage; return ic; };
      const double flow = d.reverse ? -1.0 : 1.0;
      json ics = json::array({winding(d.coupledInductor ? "L12" : "L1", 0, flow * valley1),
                              d.coupledInductor ? winding("L12", 1, flow * valley2) : winding("L2", 0, -flow * valley2)});
      ics.push_back(d.reverse ? node("Vin", vin) : node("Vout", -vo));   // the other one is the source
      if (d.isolated) {
          // C1 holds Vin, C1b |Vo|; the secondary sits a drop above |Vo|. L1's current flows through C1 into the primary.
          const double magnetizing = 0.5 * vin * onTime / d.magnetizingInductance;
          ics.push_back(node("cukCell.nodeA", vin + n * (vo + vd)));
          ics.push_back(node("cukCell.nodeP", n * (vo + vd)));
          ics.push_back(node("cukCell.nodeS", vo + vd));
          ics.push_back(node("cukCell.nodeB", vd));
          ics.push_back(winding("T1", 0, valley1));
          ics.push_back(winding("T1", 1, n * (magnetizing - valley1)));
      } else {
          // C1 holds Vin + |Vo|. Reverse, node A is the one its rectifier clamps, a drop below ground.
          ics.push_back(node("cukCell.nodeA", d.reverse ? -vd : vin + vo + vd));
          ics.push_back(node("cukCell.nodeB", d.reverse ? -(vin + vo + vd) : vd));
      }
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::CUK_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
