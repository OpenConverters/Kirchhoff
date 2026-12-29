#include "Sepic.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_sepic + excitations_processed/winding_current
#include "KirchhoffConfig.hpp"
#include <cmath>
#include <algorithm>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
// MKF Sepic.h ripple targets.
constexpr double kRippleRatioL1 = 0.4;   // ΔIL1 / IL1,avg (current_ripple_ratio)
constexpr double kL2RipplePct = 0.30;    // ΔIL2 / IL2,avg
constexpr double kCsRipplePct = 0.05;    // ΔVCs / VCs
constexpr double kCoRipplePct = 0.01;    // ΔVo  / Vo
// SEPIC CCM ideal-ish duty: D = (Vo+Vd) / (Vin*eff + Vo + Vd).
double duty(double vin, double vo, double vd, double eff) { return (vo + vd) / (vin * eff + vo + vd); }
} // namespace

SepicDesign design_sepic(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    SepicDesign d{};
    d.config = cfg::object_of(tasInputs);
    // ONE output, and say so. This cell has a single output rail; asking for more used to design
    // outputs[0] and DISCARD the rest without a word — the caller got a one-output converter back
    // and the schematic drew it as the answer (ABT #752). flyback and llc already refuse; so does this.
    if (dr.at("outputs").size() > 1)
        throw std::invalid_argument("sepic design: this topology has a single output rail, but "
                                    + std::to_string(dr.at("outputs").size())
                                    + " outputs were requested");
    d.outputVoltage = nominal(dr.at("outputs").at(0).at("voltage"));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = dr.value("efficiency", 0.9);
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

    const double iout = d.outputPower / d.outputVoltage, fsw = d.switchingFrequency;
    // MKF Sepic variant: synchronous rectifier (low-side MOSFET replacing D1), driven complementary to Q1.
    d.synchronousRectifier = cfg::synchronous_rectifier(d.config);
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", 0.01);
    // Coupled-inductor variant (ABT #89): L1 + L2 on one core (1:1) with mutual coupling k.
    d.coupledInductor = cfg::get_bool(d.config, "coupledInductor", false);
    d.couplingCoefficient = cfg::get(d.config, "couplingCoefficient", 0.999);
    if (d.coupledInductor && !(d.couplingCoefficient > 0.0 && d.couplingCoefficient < 1.0))
        throw std::invalid_argument("design_sepic: couplingCoefficient must be in (0,1), got "
                                    + std::to_string(d.couplingCoefficient));
    // A synchronous MOSFET rectifier has no forward drop, so the duty (and hence Vout) must be sized with
    // Vd=0 — otherwise the open-loop deck over-delivers by ~Vd/Vout (Buck does the same).
    d.diodeDrop = req::fixed_diode_drop(d.config) ? *req::fixed_diode_drop(d.config)
                                         : (d.synchronousRectifier ? 0.0 : req::rectifier_drop(d.config, d.outputPower / d.outputVoltage));
    // Operating duty (deck/stimulus) at the nominal input.
    d.dutyCycle = duty(d.inputVoltage, d.outputVoltage, d.diodeDrop, d.efficiency);

    // L1 sized at the worst corner (max Vin) for its current-ripple target (MKF process_design_requirements).
    const double dMax = duty(vinMax, d.outputVoltage, d.diodeDrop, d.efficiency);
    const double iL1avg = iout * dMax / (1.0 - dMax);
    const double dIL1 = cfg::get(d.config, "l1RippleRatio", kRippleRatioL1) * iL1avg;
    // A pinned magnetizing inductance (the chosen L1 — design around the magnetic) overrides the sizing.
    d.inductanceL1 = req::provided_inductance(dr).value_or(vinMax * dMax / (dIL1 * fsw));
    // L2, Cs, Cout from their ripple targets (MKF generate_ngspice_circuit). One design over the whole input range
    // (ABT #2160): each part takes the larger of its two range corners (L2's ripple peaks at Vin_max, Cs's at
    // Vin_min); a spec without a range (both corners = the operating Vin) is unchanged.
    const double dIL2 = cfg::get(d.config, "l2RippleRatio", kL2RipplePct) * iout;
    auto l2At = [&](double vin) {
        return vin * duty(vin, d.outputVoltage, d.diodeDrop, d.efficiency) / (dIL2 * fsw); };
    auto csAt = [&](double vin) {
        const double dVcs = cfg::get(d.config, "couplingCapRipple", kCsRipplePct) * vin;        // VCs = Vin
        return iout * duty(vin, d.outputVoltage, d.diodeDrop, d.efficiency) / (dVcs * fsw); };
    d.inductanceL2 = std::max(l2At(vinMin), l2At(vinMax));
    d.couplingCapacitance = std::max(csAt(vinMin), csAt(vinMax));
    // Pins: the design call's L2 and Cs (config.inductanceL2 / config.couplingCapacitance), so an evaluation at
    // another input voltage keeps them.
    if (const auto pinned = cfg::pinned_part(d.config, "inductanceL2", "SEPIC")) d.inductanceL2 = *pinned;
    if (const auto pinned = cfg::pinned_part(d.config, "couplingCapacitance", "SEPIC")) d.couplingCapacitance = *pinned;
    const double dVo = cfg::get(d.config, "outputCapRipple", kCoRipplePct) * d.outputVoltage;
    // The output is fed by the rectifier, which conducts only while Q1 is off: during the on-time Cout alone carries
    // the load, so it gives up Iout*D/fsw every cycle, most at Vin_min.
    d.outputCapacitance = cfg::pinned_part(d.config, "outputCapacitance", "SEPIC").value_or(
        iout * duty(vinMin, d.outputVoltage, d.diodeDrop, d.efficiency) / (fsw * dVo));
    // What the capacitors carry, with the inductors as they are: Cs carries L2's current while Q1 is on and L1's while it
    // is off, and the rectifier takes both inductors' current to the output while Q1 is off.
    for (double vin : {vinMin, vinMax}) {
        const double D = duty(vin, d.outputVoltage, d.diodeDrop, d.efficiency);
        const double ripple1 = vin * D / (d.inductanceL1 * fsw), ripple2 = vin * D / (d.inductanceL2 * fsw);
        const double both = iout / (1.0 - D), bothRipple = ripple1 + ripple2;
        d.outputCapacitorCurrent = worst_of(d.outputCapacitorCurrent, pulse_fed(
            std::sqrt((1.0 - D) * (both * both + bothRipple * bothRipple / 12.0)), both + 0.5 * bothRipple, iout));
        d.couplingCapacitorCurrent = worst_of(d.couplingCapacitorCurrent,
                                              between_inductors(D, iout, ripple2, iout * D / (1.0 - D), ripple1));
    }
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;
    return d;
}

json build_sepic_tas(const SepicDesign& d) {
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
    // for L1. analytical_sepic returns ONE winding ("Primary" = L1); L2 (the secondary coupled inductor,
    // whose excitation is NOT one of the solver's windings) keeps its inline computation.
    namespace AN = Kirchhoff::analytical;
    const double fsw = d.switchingFrequency, iout = d.outputPower / d.outputVoltage;
    const double dIL2 = cfg::get(d.config, "l2RippleRatio", kL2RipplePct) * iout;
    const double vSwing = d.inputVoltage + d.outputVoltage;   // nominal operating swing (L2 excitation embed)
    const double vSwingRating = d.inputVoltageMax + d.outputVoltage;   // worst-case corner for VOLTAGE ratings
    // maximumDutyCycle gate (ABT #95): default 0.95 matches the analytical solver's historical cap.
    const double maxDuty = cfg::get(d.config, "maximumDutyCycle", 0.95);
    const MAS::OperatingPoint aopWorst = AN::analytical_sepic(d.inputVoltageMin, d.outputVoltage, iout, fsw,
                                                             d.inductanceL1, d.diodeDrop, d.efficiency, maxDuty);
    const MAS::OperatingPoint aopNom   = AN::analytical_sepic(d.inputVoltage,    d.outputVoltage, iout, fsw,
                                                             d.inductanceL1, d.diodeDrop, d.efficiency, maxDuty);
    const double IL1avg = AN::winding_current(aopWorst, 0, "offset");   // L1 average (input current) at the worst corner
    // The switch carries i_L1 + i_L2 while on: its peak is L1's worst-corner peak plus L2's (Iout + ΔI_L2/2).
    cfg::check_maximum_switch_current(d.config, AN::winding_current(aopWorst, 0, "peak") + iout + dIL2 / 2.0, "build_sepic_tas");

    // L2 (secondary coupled inductor) — inline single-winding excitation (not one of the solver's windings).
    auto inductor = [&](double L, double iAvg, double iPkPk) {
        json m; m["magnetic"] = json::object();
        const double iPk = iAvg + iPkPk / 2.0, iRms = std::sqrt(iAvg * iAvg + iPkPk * iPkPk / 12.0);
        m["inputs"] = req::magnetic_inputs(L, 0.2, /*single winding*/ {}, {"primary"}, std::nullopt, 25.0,
            {req::winding_excitation("triangular", fsw, iPk, iRms, iAvg, iPkPk, d.dutyCycle,
                                     vSwing, vSwing / std::sqrt(3.0), 0.0, vSwing)});
        return m;
    };
    json L1; L1["magnetic"] = json::object();
    L1["inputs"] = req::magnetic_inputs(d.inductanceL1, 0.2, /*single winding*/ {}, {"primary"},
        std::nullopt, 25.0, AN::excitations_processed(aopNom, "L1"));
    json L2 = inductor(d.inductanceL2, iout, dIL2);

    // Coupled-inductor variant (ABT #89): L1 and L2 share ONE core as a single 2-winding magnetic (1:1)
    // with mutual coupling k — the classic zero-input-ripple SEPIC (TI SLYT411). Winding 0 (primary) = the
    // input inductor L1 (solver excitation); winding 1 (secondary1) = L2 (inline triangular excitation). The
    // TAS->ngspice path emits the pairwise coupling K for any multi-winding magnetic, so this is exactly how
    // transformers are rendered. leakageInductance = Lp·(1-k²) sets the real-deck coupling from the
    // coefficient; the ideal deck couples at its 0.9999 default (K present either way). Non-coupled default
    // is unchanged (two independent single-winding magnetics).
    json L12;
    if (d.coupledInductor) {
        std::vector<json> w12 = AN::excitations_processed(aopNom);   // winding 0 = L1 (solver, non-capturing)
        const double iL2Pk = iout + dIL2 / 2.0, iL2Rms = std::sqrt(iout * iout + dIL2 * dIL2 / 12.0);
        w12.push_back(req::winding_excitation("triangular", fsw, iL2Pk, iL2Rms, iout, dIL2, d.dutyCycle,
                                              vSwing, vSwing / std::sqrt(3.0), 0.0, vSwing));   // winding 1 = L2
        AN::declare_model_duty("L12", AN::ModelDuty{d.dutyCycle, std::nullopt});   // written inline: no captured point
        L12["magnetic"] = json::object();
        L12["inputs"] = req::magnetic_inputs(d.inductanceL1, 0.2, /*1:1*/ {1.0}, {"primary", "secondary"},
            std::nullopt, 25.0, w12);
        L12["inputs"]["designRequirements"]["leakageInductance"] = json::array({
            json{{"nominal", d.inductanceL1 * (1.0 - d.couplingCoefficient * d.couplingCoefficient)}} });
    }
    // Winding pins: coupled -> the two windings of L12; independent -> the two separate magnetics L1/L2.
    auto l1s = [&]() { return d.coupledInductor ? pin("L12", "primary_start") : pin("L1", "primary_start"); };
    auto l1e = [&]() { return d.coupledInductor ? pin("L12", "primary_end")   : pin("L1", "primary_end");   };
    auto l2s = [&]() { return d.coupledInductor ? pin("L12", "secondary1_start") : pin("L2", "primary_start"); };
    auto l2e = [&]() { return d.coupledInductor ? pin("L12", "secondary1_end")   : pin("L2", "primary_end");   };
    auto magComps = [&](std::vector<json> rest) {
        std::vector<json> v = d.coupledInductor ? std::vector<json>{comp("L12", L12)}
                                                : std::vector<json>{comp("L1", L1), comp("L2", L2)};
        for (auto& r : rest) v.push_back(std::move(r));
        return json(v);
    };
    json cs; cs["capacitor"] = json::object();
    cs["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.couplingCapacitance;
    // Cs holds the input voltage, moved by half its ripple.
    const double csRipple = iout * duty(d.inputVoltageMax, d.outputVoltage, d.diodeDrop, d.efficiency) / (d.couplingCapacitance * fsw);
    cs["inputs"]["designRequirements"]["ratedVoltage"] = (d.inputVoltageMax + 0.5 * csRipple) / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cs["inputs"]["designRequirements"], d.couplingCapacitorCurrent, d.inputVoltageMin,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.outputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    // Switch RMS: during the on-time (duty D) the main switch carries IL1 + IL2 (≈ IL1avg + iout);
    // maxRdsOn = loss_fraction·Pout / Isw_rms² (OHMS — sibling topologies all divide by Isw_rms²).
    const double IswRms = std::sqrt(d.dutyCycle) * (IL1avg + iout);
    json mq = mosfet();
    mq["inputs"]["designRequirements"] = req::mosfet("mainSwitch", vSwingRating / cfg::v_derate_mosfet(d.config),
                                                     iout + IL1avg,
                                                     cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IswRms * IswRms));
    json md = diode();
    md["inputs"]["designRequirements"] = req::diode(vSwingRating / cfg::v_derate_diode(d.config), iout / cfg::i_derate_diode(d.config),
                                                    req::rectifier_drop(d.config, iout));
    // Synchronous rectifier: a MOSFET Q2 (channel nodeB->vout) + its body diode D2, driven complementary
    // to Q1. Carries the rectifier current through I^2*Rds instead of a diode's I*Vf (MKF Sepic V4).
    json syncFet = mosfet();
    syncFet["inputs"]["designRequirements"] = req::mosfet("synchronousRectifier",
        vSwingRating / cfg::v_derate_mosfet(d.config), iout + IL1avg,
        cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IswRms * IswRms));
    json bodyD = diode();
    bodyD["inputs"]["designRequirements"] = req::body_diode(vSwingRating / cfg::v_derate_diode(d.config), iout / cfg::i_derate_diode(d.config));

    json cell; cell["name"] = "sepic-cell";
    if (d.synchronousRectifier) {
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate"), port("gate2")});
        cell["components"] = magComps({comp("Q1", mq), comp("Cs", cs), comp("Q2", syncFet), comp("D2", bodyD)});
        cell["connections"] = json::array({
            conn("vin_net", {l1s(), prt("vin")}),
            conn("nodeA",   {l1e(), pin("Q1", "drain"), pin("Cs", "1")}),
            // node B: coupling cap -> L2 + sync rectifier source (+ body-diode anode)
            conn("nodeB",   {pin("Cs", "2"), l2e(), pin("Q2", "source"), pin("D2", "anode")}),
            conn("gnd_net", {pin("Q1", "source"), l2s(), prt("gnd")}),
            conn("vout_net",{pin("Q2", "drain"), pin("D2", "cathode"), prt("vout")}),
            conn("gate_net",{pin("Q1", "gate"), prt("gate")}),
            conn("gate2_net",{pin("Q2", "gate"), prt("gate2")})});
    } else {
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate")});
        cell["components"] = magComps({comp("Q1", mq), comp("Cs", cs), comp("D1", md)});
        cell["connections"] = json::array({
            conn("vin_net", {l1s(), prt("vin")}),
            // node A: L1 -> switch + coupling cap
            conn("nodeA",   {l1e(), pin("Q1", "drain"), pin("Cs", "1")}),
            // node B: coupling cap -> L2 + rectifier
            conn("nodeB",   {pin("Cs", "2"), l2e(), pin("D1", "anode")}),
            conn("gnd_net", {pin("Q1", "source"), l2s(), prt("gnd")}),
            conn("vout_net",{pin("D1", "cathode"), prt("vout")}),
            conn("gate_net",{pin("Q1", "gate"), prt("gate")})});
    }

    json filt; filt["name"] = "output-filter";
    filt["ports"] = json::array({port("in"), port("rtn")});
    filt["components"] = json::array({comp("Cout", capd)});
    filt["connections"] = json::array({
        conn("out", {pin("Cout", "1"), prt("in")}),
        conn("ret", {pin("Cout", "2"), prt("rtn")})});

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltage; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("sepicCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("sepicCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("sepicCell", "gnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("sepicCell", "vout"), sp("filter", "in")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    json st; st["stage"] = "sepicCell"; st["component"] = "Q1"; st["signal"] = "gate";
    st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
    st["waveform"]["dutyCycle"] = d.dutyCycle;
    tas["simulation"]["stimulus"] = json::array({st});
    if (d.synchronousRectifier) {
        // Q2 (sync rectifier) drives complementary to Q1 with a dead band on each edge; body diode D2 carries
        // the current across the dead time. duty = (1-D) - 2*dt, phased to start after Q1 turns off.
        const double dt = d.deadFraction;
        json st2; st2["stage"] = "sepicCell"; st2["component"] = "Q2"; st2["signal"] = "gate";
        st2["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st2["waveform"]); st2["waveform"]["frequency"] = d.switchingFrequency;
        // Both switches state the dead time before their turn-on (DriveTiming.hpp). A duty that leaves the rectifier
        // no on-time is refused (KirchhoffErrorCode::DEAD_TIME_INFEASIBLE), as in the buck and the boost.
        drive_timing::set_pwm_timing(tas["simulation"]["stimulus"][0]["waveform"], d.dutyCycle, 0.0, dt,
                                     d.switchingFrequency);
        drive_timing::set_pwm_timing(st2["waveform"], (1.0 - d.dutyCycle) - 2.0 * dt, (d.dutyCycle + dt) * 360.0, dt,
                                     d.switchingFrequency);
        tas["simulation"]["stimulus"].push_back(st2);
    }
    // Start from the state the converter repeats just before Q1 turns on, the rectifier still conducting: the output
    // charged, node B a drop above it, node A higher by the coupling capacitor's Vin, both inductors at the valley of
    // their ripple. From rest this lossless circuit rings for thousands of periods; stated in full, this state is what
    // the extractor solves the steady state from (it samples at the same instant). The duty makes up for the losses the
    // efficiency states, which this circuit does not have: its output settles above the nominal one, where the duty puts it.
    { const double coupling = d.coupledInductor ? 1.0 + d.couplingCoefficient : 1.0;   // both windings see one voltage
      const double onVoltSeconds = d.inputVoltage * d.dutyCycle / fsw / coupling;   // across L1, and through Cs across L2
      const double settled = d.inputVoltage * d.dutyCycle / (1.0 - d.dutyCycle) - d.diodeDrop;
      const double load = iout * settled / d.outputVoltage;   // into the load's resistance
      const double valley1 = load * d.dutyCycle / (1.0 - d.dutyCycle) - 0.5 * onVoltSeconds / d.inductanceL1;
      const double valley2 = load - 0.5 * onVoltSeconds / (d.coupledInductor ? d.inductanceL1 : d.inductanceL2);
      auto winding = [&](const char* component, int index, double current) {
          json ic; ic["stage"] = "sepicCell"; ic["component"] = component; ic["winding"] = index; ic["current"] = current; return ic; };
      json vo; vo["node"] = "Vout"; vo["voltage"] = settled;
      json vb; vb["node"] = "sepicCell.nodeB"; vb["voltage"] = settled + d.diodeDrop;
      json va; va["node"] = "sepicCell.nodeA"; va["voltage"] = d.inputVoltage + settled + d.diodeDrop;
      tas["simulation"]["initialConditions"] = json::array({vo, va, vb, winding(d.coupledInductor ? "L12" : "L1", 0, valley1),
          d.coupledInductor ? winding("L12", 1, valley2) : winding("L2", 0, valley2)}); }
    req::finalize_control_seeds(tas, Topology::SEPIC_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
