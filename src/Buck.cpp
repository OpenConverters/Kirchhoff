#include "Buck.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_buck + excitations_processed/winding_current
#include "KirchhoffConfig.hpp"
#include "Interleave.hpp"
#include "Fcml.hpp"
#include "DriveTiming.hpp"
#include <cmath>
#include <string>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }

// The output capacitor's charge ripple for an interleaved buck at one input voltage: N staggered copies of
// the per-phase inductor current (from the analytical solver, CCM or DCM as the inductance dictates).
InterleavedRipple buck_interleaved_cap_ripple(const BuckDesign& d, double vin) {
    const double T = 1.0 / d.switchingFrequency;
    const double iPhase = d.outputPower / d.outputVoltage / d.phaseCount;
    const MAS::OperatingPoint op = analytical::analytical_buck(vin, d.outputVoltage, iPhase, d.switchingFrequency,
                                                               d.inductance, duty_rectifier_drop(d), d.efficiency);
    const auto [t, i] = analytical::winding_current_samples(op, 0, T);
    return interleaved_capacitor_ripple(t, i, T, d.phaseCount);
}
} // namespace

BuckDesign design_buck(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    BuckDesign d{};
    d.config = cfg::object_of(tasInputs);
    // ONE output, and say so. This cell has a single output rail; asking for more used to design
    // outputs[0] and DISCARD the rest without a word — the caller got a one-output converter back
    // and the schematic drew it as the answer (ABT #752). flyback and llc already refuse; so does this.
    if (dr.at("outputs").size() > 1)
        throw std::invalid_argument("buck design: this topology has a single output rail, but "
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

    // Freewheel rectifier variant (config-gated, no schema change; default = diode for back-compat).
    // "synchronous" replaces the freewheeling diode with a low-side MOSFET (abt #67) — lower conduction
    // loss (I^2*Rds vs I*Vf) -> higher efficiency.
    d.synchronousRectifier = (cfg::get_str(d.config, "rectifier", "diode") == std::string("synchronous"));
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", 0.01);   // 1% of the period per dead band
    // Interleaving (ABT #1437): N cells share the rails, each carrying Iout/N. Everything a CELL is sized
    // for below uses the per-phase current; N = 1 is the ordinary single-phase buck, unchanged.
    d.phaseCount = phase_count(d.config, "design_buck");
    const double N = static_cast<double>(d.phaseCount);
    // Flying-capacitor multilevel (ABT #1439): complementary pairs by construction, so always synchronous.
    d.levels = fcml_levels(d.config, "design_buck");
    if (d.levels > 2) {
        if (d.phaseCount > 1)
            throw std::invalid_argument("design_buck: an interleaved FCML (phaseCount > 1 with levels > 2) is not modelled");
        if (d.config.contains("rectifier") && cfg::get_str(d.config, "rectifier", "") != std::string("synchronous"))
            throw std::invalid_argument("design_buck: an FCML is synchronous by construction (complementary pairs); "
                                        "rectifier '" + cfg::get_str(d.config, "rectifier", "") + "' contradicts levels > 2");
        d.synchronousRectifier = true;
    }

    // Buck duty (MKF): D = (Vout+Vd) / ((Vin+Vd)*eff). Ideal -> Vout/Vin.
    d.diodeDrop = req::rectifier_drop(d.config, d.outputPower / d.outputVoltage / N);  // bound rectifier diode Vf at the operating current (ABT #3480)
    const double Vo = d.outputVoltage + d.diodeDrop;
    // With a synchronous rectifier the freewheel path is a near-ideal MOSFET (no Vf), so NO diode-drop
    // compensation: D = Vout/(Vin*eff). With a diode, compensate for its forward drop as MKF does.
    d.dutyCycle = d.synchronousRectifier
        ? d.outputVoltage / (d.inputVoltage * d.efficiency)
        : Vo / ((d.inputVoltage + d.diodeDrop) * d.efficiency);

    // Inductance (MKF Buck::process_design_requirements):
    //   maximumCurrentRiple = currentRippleRatio * Iout
    //   L = Vout*(Vin_max - Vout) / (maximumCurrentRiple * fsw * Vin_max)
    const double rippleRatio = cfg::ripple_ratio(d.config, 0.4);
    const double iout = d.outputPower / d.outputVoltage / N;   // per phase
    // Ripple-ratio rule by default; config "maximumSwitchCurrent" instead sizes L so the peak inductor/
    // switch current (Iout + ΔIL/2) lands exactly on the cap (ABT #95). The buck inductor average is Iout.
    const double maxCurrentRipple = cfg::max_current_ripple(d.config, rippleRatio, iout, iout, "design_buck", d.config.contains("rippleRatio"));
    d.inductance = req::provided_inductance(dr).value_or(
        d.outputVoltage * (vinMax - d.outputVoltage) / (maxCurrentRipple * d.switchingFrequency * vinMax));
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;
    if (d.levels > 2) {
        // FCML: the inductor sees a Vin/(N−1) step at (N−1)·fs; its worst ripple over the input range is where the
        // duty within a sub-period is nearest ½. Size L for it, Cout for that ripple at (N−1)·fs, and each flying
        // capacitor for its charge at the smallest step (Vin_min).
        // The cell runs the efficiency-compensated duty, i.e. the lossless cell's output at Vo/η (buck D·Vin, boost
        // Vin/(1−D) — both Vo/η): size from that waveform, the one the deck switches.
        const int M = d.levels - 1;
        const double voCell = d.outputVoltage / d.efficiency;
        double vsMax = 0, qMax = 0;
        for (int i = 0; i <= 40; ++i) {
            const double vin = d.inputVoltageMin + (d.inputVoltageMax - d.inputVoltageMin) * i / 40.0;
            vsMax = std::max(vsMax, analytical::fcml_ripple_volt_seconds(false, d.levels, vin, voCell, d.switchingFrequency));
            qMax = std::max(qMax, analytical::fcml_flying_charge_per_amp(false, d.levels, vin, voCell, d.switchingFrequency));
        }
        if (!req::provided_inductance(dr) && !(vsMax > 0))
            throw std::invalid_argument("design_buck: the FCML inductor ripple vanishes over the whole input range (D·(N−1) is "
                                        "a whole number there), so there is no ripple to size L from; pin the inductance "
                                        "or widen the input range");
        d.inductance = req::provided_inductance(dr).value_or(vsMax / maxCurrentRipple);
        const double dILmax = vsMax / d.inductance;
        d.outputCapacitance = dILmax / (8.0 * M * d.switchingFrequency * cfg::output_ripple_fraction(d.config) * d.outputVoltage);
        const double cfRipple = cfg::get(d.config, "flyingCapacitorRipple", 0.05);
        if (!(cfRipple > 0)) throw std::invalid_argument("design_buck: flyingCapacitorRipple must be > 0");
        d.flyingCapacitance = qMax * iout / (cfRipple * d.inputVoltageMin / M);
    } else if (d.phaseCount == 1) {
        // Buck output ripple ΔV = ΔIL / (8*fsw*Cout); size Cout for the configured ripple fraction (~1% default).
        d.outputCapacitance = maxCurrentRipple / (8.0 * d.switchingFrequency * cfg::output_ripple_fraction(d.config) * d.outputVoltage);
    } else {
        // Interleaved: Cout absorbs the SUM of N staggered inductor currents, whose ripple partly cancels
        // (fully at D = k/N). Sized from that sum at every input corner, not from one phase's triangle.
        d.outputCapacitance = 0;
        for (double vin : {d.inputVoltageMin, d.inputVoltage, d.inputVoltageMax}) {
            const auto r = buck_interleaved_cap_ripple(d, vin);
            d.outputCapacitance = std::max(d.outputCapacitance,
                r.chargePeakToPeak / (cfg::output_ripple_fraction(d.config) * d.outputVoltage));
        }
    }
    return d;
}

namespace {
// The Cout requirements of the whole converter replace the per-phase ones the single-phase builder wrote:
// the capacitance was sized for the interleaved sum, and so must its ripple-current rating be.
void restamp_output_capacitor(json& tas, const json& capRequirements) {
    for (auto& st : tas.at("topology").at("stages"))
        if (st.at("name") == "filter")
            for (auto& c : st.at("circuit").at("components"))
                if (c.at("name") == "Cout") { c["data"]["inputs"]["designRequirements"] = capRequirements; return; }
    throw std::logic_error("restamp_output_capacitor: the TAS has no filter-stage Cout");
}
} // namespace

json build_buck_tas(const BuckDesign& d);

// N-phase interleaved buck (ABT #1437): ONE phase is designed at Pout/N and assembled by the ordinary
// single-phase builder, then replicated N times by interleave_stage (shared Vin/GND/Vout rails, gates
// staggered 360/N). Only what belongs to the whole converter is re-stamped afterwards: the operating
// point's output power and the output capacitor, which sees the summed (partly cancelled) ripple.
static json build_buck_interleaved_tas(const BuckDesign& d) {
    BuckDesign one = d;
    one.phaseCount = 1;
    one.outputPower = d.outputPower / d.phaseCount;
    json tas = interleave_stage(build_buck_tas(one), "switchingCell", d.phaseCount, {"vin", "gnd", "vout"});
    tas["inputs"]["operatingPoints"][0]["outputs"][0]["power"] = d.outputPower;

    double rippleRms = 0, ipkPhase = 0;
    for (double vin : {d.inputVoltageMin, d.inputVoltage, d.inputVoltageMax}) {
        rippleRms = std::max(rippleRms, buck_interleaved_cap_ripple(d, vin).acCurrentRms);
        const MAS::OperatingPoint op = analytical::analytical_buck(vin, d.outputVoltage, d.outputPower / d.outputVoltage / d.phaseCount,
                                                                   d.switchingFrequency, d.inductance, duty_rectifier_drop(d), d.efficiency);
        ipkPhase = std::max(ipkPhase, analytical::winding_current(op, 0, "peak"));
    }
    restamp_output_capacitor(tas, req::capacitor(
        d.outputCapacitance, d.outputVoltage / cfg::v_derate_capacitor(d.config), rippleRms,
        cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION) * d.outputVoltage / (d.phaseCount * ipkPhase),
        "outputFilter"));
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

json build_buck_tas(const BuckDesign& d) {
    if (d.phaseCount > 1) return build_buck_interleaved_tas(d);
    if (d.levels > 2) {
        FcmlCell c;
        c.boost = false; c.levels = d.levels;
        c.inputVoltage = d.inputVoltage; c.inputVoltageMin = d.inputVoltageMin; c.inputVoltageMax = d.inputVoltageMax;
        c.outputVoltage = d.outputVoltage; c.outputPower = d.outputPower; c.switchingFrequency = d.switchingFrequency;
        c.efficiency = d.efficiency; c.dutyCycle = d.dutyCycle; c.deadFraction = d.deadFraction;
        c.inductance = d.inductance; c.flyingCapacitance = d.flyingCapacitance; c.outputCapacitance = d.outputCapacitance;
        c.config = d.config;
        return build_fcml_tas(c);
    }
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

    // --- per-component stresses from the SINGLE FHA source (the SPICE-validated analytical solver) ---
    // Two operating points: the WORST-CASE corner (Vin_min) drives the component RATINGS; the DECLARED
    // nominal operating point is what the TAS embeds for the magnetic. No inline FHA — the inductor
    // current/voltage waveforms come from ConverterAnalytical, so the physics lives in exactly one place.
    namespace AN = Kirchhoff::analytical;
    const double fsw = d.switchingFrequency, T = 1.0 / fsw, L = d.inductance;
    const double iout = d.outputPower / d.outputVoltage;
    // maximumDutyCycle gate (ABT #95): default 1.0 preserves the historical singularity-only behavior;
    // a user tightens it via config to get a loud throw before the worst-case (Vin_min) duty runs away.
    const double maxDuty = cfg::get(d.config, "maximumDutyCycle", 1.0);
    const MAS::OperatingPoint aopWorst = AN::analytical_buck(d.inputVoltageMin, d.outputVoltage, iout, fsw, L,
                                                             duty_rectifier_drop(d), d.efficiency, maxDuty);
    const MAS::OperatingPoint aopNom   = AN::analytical_buck(d.inputVoltage,    d.outputVoltage, iout, fsw, L,
                                                             duty_rectifier_drop(d), d.efficiency, maxDuty);
    const double Dmax   = AN::winding_current(aopWorst, 0, "dutyCycle");
    const double dIL    = AN::winding_current(aopWorst, 0, "peakToPeak");
    const double IpkL   = AN::winding_current(aopWorst, 0, "peak");
    const double IrmsL  = AN::winding_current(aopWorst, 0, "rms");
    const double IswRms = std::sqrt(Dmax) * IrmsL;
    const double IdiodeAvg = iout * (1.0 - Dmax);
    const double IcoutRms  = dIL / (2.0 * std::sqrt(3.0));              // triangular ripple into Cout
    const double ratedVds  = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);   // switch + diode both block Vin
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IswRms * IswRms);
    const double maxVf     = (ratedVds < 100.0) ? 0.6 : 1.2;

    // --- component PEAS docs (seed + detailed requirements) ---
    json ind; ind["magnetic"] = json::object();
    ind["inputs"] = req::magnetic_inputs(L, 0.2, /*single winding*/ {}, {"primary"}, std::nullopt, 25.0,
                                         AN::excitations_processed(aopNom, "L1"));
    json mosfet; mosfet["semiconductor"]["mosfet"] = json::object();
    mosfet["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpkL, maxRdsOn, 125.0);
    json diode; diode["semiconductor"]["diode"] = json::object();
    diode["inputs"]["designRequirements"] = req::diode(ratedVds, IdiodeAvg / 0.7, maxVf, 0.05 * T);
    // Synchronous freewheel rectifier (abt #67): a low-side MOSFET Q2 (drain=sw_node, source=gnd) carries
    // the freewheel current through its channel (I^2*Rds, much less than a diode's I*Vf) plus its own body
    // diode D2 across the dead time. Sized like the main switch (blocks Vin, carries the inductor current).
    json syncFet; syncFet["semiconductor"]["mosfet"] = json::object();
    syncFet["inputs"]["designRequirements"] = req::mosfet("synchronousRectifier", ratedVds, IpkL, maxRdsOn, 125.0);
    json bodyD; bodyD["semiconductor"]["diode"] = json::object();
    bodyD["inputs"]["designRequirements"] = req::body_diode(ratedVds, IdiodeAvg / 0.7);
    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"] = req::capacitor(
        d.outputCapacitance, d.outputVoltage / cfg::v_derate_capacitor(d.config), IcoutRms,
        cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION) * d.outputVoltage / IpkL,
        "outputFilter");

    // --- switching cell brick (Q high-side + L + freewheel rectifier) ---
    // DEFAULT: freewheeling diode D1 (sw_node->gnd). SYNCHRONOUS: low-side MOSFET Q2 + its body diode D2.
    json cell; cell["name"] = "buck-switching-cell";
    if (d.synchronousRectifier) {
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate"), port("gate2")});
        cell["components"] = json::array({comp("Q1", mosfet), comp("L1", ind),
                                          comp("Q2", syncFet), comp("D2", bodyD)});
        cell["connections"] = json::array({
            conn("vin_net",  {pin("Q1", "drain"), prt("vin")}),
            conn("sw_node",  {pin("Q1", "source"), pin("L1", "primary_start"),
                              pin("Q2", "drain"), pin("D2", "cathode")}),
            conn("gnd_net",  {pin("Q2", "source"), pin("D2", "anode"), prt("gnd")}),
            conn("vout_net", {pin("L1", "primary_end"), prt("vout")}),
            conn("gate_net", {pin("Q1", "gate"), prt("gate")}),
            conn("gate2_net",{pin("Q2", "gate"), prt("gate2")})});
    } else {
        cell["ports"] = json::array({port("vin"), port("gnd"), port("vout"), port("gate")});
        cell["components"] = json::array({comp("Q1", mosfet), comp("L1", ind), comp("D1", diode)});
        cell["connections"] = json::array({
            conn("vin_net",  {pin("Q1", "drain"), prt("vin")}),
            conn("sw_node",  {pin("Q1", "source"), pin("L1", "primary_start"), pin("D1", "cathode")}),
            conn("gnd_net",  {pin("D1", "anode"), prt("gnd")}),
            conn("vout_net", {pin("L1", "primary_end"), prt("vout")}),
            conn("gate_net", {pin("Q1", "gate"), prt("gate")})});
    }

    // Output filter = Cout only; the LOAD is synthesized from the outputs requirement by the assembler.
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
        pstage("switchingCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("switchingCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("switchingCell", "gnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("switchingCell", "vout"), sp("filter", "in")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    json st; st["stage"] = "switchingCell"; st["component"] = "Q1"; st["signal"] = "gate";
    st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
    st["waveform"]["dutyCycle"] = d.dutyCycle;
    tas["simulation"]["stimulus"] = json::array({st});
    if (d.synchronousRectifier) {
        // Q2 drives complementary to Q1 with a dead band on each edge; the body diode D2 carries the
        // inductor current across the dead time (prevents shoot-through). duty = (1-D) - 2*dt, phased to
        // start after Q1 turns off. Mirrors the FSBB low-side complementary drive.
        const double dt = d.deadFraction;
        json st2; st2["stage"] = "switchingCell"; st2["component"] = "Q2"; st2["signal"] = "gate";
        st2["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st2["waveform"]); st2["waveform"]["frequency"] = d.switchingFrequency;
        // Both switches state the dead time before their turn-on (TAS deadTime, DriveTiming.hpp): Q1 conducts
        // [0, D) after the dead band that ends Q2, Q2 conducts (1-D) - 2*dt from D + dt. A duty that leaves Q2 no
        // on-time is refused (KirchhoffErrorCode::DEAD_TIME_INFEASIBLE); it used to be clamped to 0.
        drive_timing::set_pwm_timing(tas["simulation"]["stimulus"][0]["waveform"], d.dutyCycle, 0.0, dt,
                                     d.switchingFrequency);
        drive_timing::set_pwm_timing(st2["waveform"], (1.0 - d.dutyCycle) - 2.0 * dt, (d.dutyCycle + dt) * 360.0, dt,
                                     d.switchingFrequency);
        tas["simulation"]["stimulus"].push_back(st2);
    }
    req::finalize_control_seeds(tas, Topology::BUCK_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
