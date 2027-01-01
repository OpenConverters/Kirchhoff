#include "IsolatedBuckBoost.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_isolated_buck_boost + excitations_processed/winding_current
#include "KirchhoffConfig.hpp"
#include "DutyPin.hpp"
#include <cmath>
#include <algorithm>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kRippleRatio = 0.4;   // primary-inductor current ripple (MKF IsolatedBuckBoost default)
} // namespace

IsolatedBuckBoostDesign design_isolated_buck_boost(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    if (dr.at("outputs").size() < 2)
        throw std::runtime_error("isolated_buck_boost design: needs 2 outputs (primary + isolated secondary)");
    IsolatedBuckBoostDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    // The primary rail INVERTS, so the requirement may declare it with either sign; the design math
    // works on the magnitude (same treatment as the secondary below). build_*_tas emits it back SIGNED.
    d.primaryVoltage   = std::abs(nominal(dr.at("outputs").at(0).at("voltage")));
    d.secondaryVoltage = std::abs(nominal(dr.at("outputs").at(1).at("voltage")));  // magnitude (rail may be inverting)
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = req::conversion_efficiency(dr);
    {
        const json& op = tasInputs.at("operatingPoints").at(0);
        d.inputVoltage   = op.at("inputVoltage").get<double>();
        d.primaryPower   = op.at("outputs").at(0).at("power").get<double>();
        d.secondaryPower = op.at("outputs").at(1).at("power").get<double>();
    }
    const json& iv = dr.at("inputVoltage");
    const double vinMax = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    const double vinMin = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    d.inputVoltageMin = vinMin;
    d.inputVoltageMax = vinMax;

    const double Vin = d.inputVoltage, Vpri = d.primaryVoltage, Vsec = d.secondaryVoltage, Fs = d.switchingFrequency;
    const double Ipri = d.primaryPower / Vpri, Isec = d.secondaryPower / Vsec;
    const json& opOut = tasInputs.at("operatingPoints").at(0).at("outputs");
    const size_t nOut = dr.at("outputs").size();

    // Flyback duty D = V_pri / (Vin + V_pri) (the stated efficiency does not raise it: kRunningEfficiency).  N = (V_pri + Vd)/(V_sec + Vd).
    const double Vd = req::rectifier_drop(d.config, Ipri);  // bound rectifier diode Vf at the primary rectifier current (ABT #3480)
    d.dutyCycle  = (Vpri + Vd) / (Vin * kRunningEfficiency + Vpri + Vd);
    // Both windings conduct through their rectifier in the off-time; without the drops a 15 V rail sat at 17.6 V (ABT #4312).
    const double N = (Vpri + Vd) / (Vsec + req::rectifier_drop(d.config, Isec));
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(std::round(N * 100.0) / 100.0);

    // Per-isolated-rail turns ratios (outputs[1..], ABT #86). secondaries[0] (output[1]) reproduces the
    // scalar d.turnsRatio; each extra rail k gets its own N_k = (V_pri+Vd)/(V_sec_k+Vd_k) (it has a real
    // flyback rectifier). The magnetizing current reflects EVERY rail: ΔI = ripple·(I_pri + Σ I_sec_k/N_k).
    std::vector<double> secTurns;
    double sumReflected = 0.0;
    for (size_t k = 1; k < nOut; ++k) {
        const double Vsec_k = std::abs(nominal(dr.at("outputs").at(k).at("voltage")));
        const double Isec_k = opOut.at(k).at("power").get<double>() / Vsec_k;
        double Nk;
        if (k == 1) {
            Nk = d.turnsRatio;
        } else {
            const double Vd_k = req::rectifier_drop(d.config, Isec_k);
            Nk = req::provided_turns_ratio(dr, k - 1).value_or(
                std::round((Vpri + Vd) / (Vsec_k + Vd_k) * 100.0) / 100.0);
        }
        secTurns.push_back(Nk);
        sumReflected += Isec_k / Nk;
    }
    // Lmag = V_pri·Vin_max / ((V_pri + Vin_max)·2·Fs·ΔI),  ΔI = ripple·(I_pri + ΣI_sec/N) (reflected).
    const double Imax = Ipri + sumReflected;   // single-secondary: I_pri + I_sec/N (byte-identical)
    const double dI = cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * Imax;
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        Vpri * vinMax / ((Vpri + vinMax) * 2.0 * Fs * dI));

    d.loadResistance          = Vpri * Vpri / d.primaryPower;     // primary (synthesized at output port)
    d.secondaryLoadResistance = Vsec * Vsec / d.secondaryPower;   // secondary (explicit internal)
    // Output capacitors: every rail's rectifier conducts while the switch is off, so during the on-time, longest at
    // Vin_min, each capacitor feeds its load alone. Pinned (config.outputCapacitance, one value per output): as given.
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", nOut, "Isolated buck-boost");
    const double longestOnTime = (Vpri + Vd) / (vinMin * kRunningEfficiency + Vpri + Vd) / Fs;
    auto capacitance = [&](size_t output, double current, double voltage) {
        return pinnedCout ? (*pinnedCout)[output] : cfg::capacitance_for_unfed_time(d.config, current, longestOnTime, voltage); };
    d.outputCapacitance  = capacitance(0, Ipri, Vpri);
    d.secondaryCapacitance = capacitance(1, Isec, Vsec);

    // Isolated-secondary legs. secondaries[0] duplicates the secondary* scalars byte-for-byte; extra rails
    // carry their own turns ratio / load / cap and are exposed on external vout<i> ports by the builder.
    for (size_t k = 1; k < nOut; ++k) {
        IsolatedBuckBoostSecondaryLeg leg{};
        leg.voltage    = std::abs(nominal(dr.at("outputs").at(k).at("voltage")));
        leg.power      = opOut.at(k).at("power").get<double>();
        leg.turnsRatio = secTurns.at(k - 1);
        if (k == 1) {
            leg.loadResistance = d.secondaryLoadResistance;
            leg.capacitance    = d.secondaryCapacitance;
        } else {
            leg.loadResistance = leg.voltage * leg.voltage / leg.power;
            leg.capacitance    = capacitance(k, leg.power / leg.voltage, leg.voltage);
        }
        d.secondaries.push_back(leg);
    }

    // "I know the design I want" (ABT #2134): config.forcedDutyCycle drives the switch at exactly that duty, and
    // the rails it delivers into the requested loads (held) become the result. The primary rail follows the
    // solver's own duty relation D = (Vpri+Vd)/(Vin+Vpri+Vd) (isolated_buck_boost_duty_cycle), i.e.
    // Vpri = D·Vin/(1−D) − Vd; each isolated rail clamps to its winding's flyback voltage (Vpri+Vd)/N_k − Vd, the
    // voltage analytical_isolated_buck_boost puts across it. The stage above stays sized from the requested rails.
    if (const auto forcedDuty = cfg::forced_duty_cycle(d.config)) {
        const double Dp = *forcedDuty;
        // The drop is the one at the current the rail delivers, which follows its voltage: solved together.
        const auto dropAt = [&](double v) { return req::rectifier_drop(d.config, v / d.loadResistance); };
        const double vPri = Kirchhoff::analytical::solve_output_voltage_for_duty(
            [&](double v) { return Kirchhoff::analytical::isolated_buck_boost_duty_cycle(Vin, v, dropAt(v), kRunningEfficiency); },
            Dp, 2.0 * Dp * Vin / (1.0 - Dp), "Isolated buck-boost");
        const double vdRect = dropAt(vPri);
        d.dutyPinned = true;
        d.requestedVoltages = {d.primaryVoltage};
        d.requestedPowers = {d.primaryPower};
        for (const auto& leg : d.secondaries) {
            d.requestedVoltages.push_back(leg.voltage);
            d.requestedPowers.push_back(leg.power);
        }
        d.primaryVoltage = vPri;
        d.primaryPower = vPri * vPri / d.loadResistance;
        for (size_t k = 0; k < d.secondaries.size(); ++k) {
            auto& leg = d.secondaries[k];
            const double vSec = (vPri + vdRect) / leg.turnsRatio - vdRect;
            if (!(vSec > 0.0))
                throw std::invalid_argument("Isolated buck-boost: at a Duty Cycle of " + duty_pin::num(Dp) +
                                            " isolated output " + std::to_string(k + 1) + " (turns ratio " +
                                            duty_pin::num(leg.turnsRatio) + ") gets no voltage above its "
                                            "rectifier drop. Raise the Duty Cycle.");
            leg.voltage = vSec;
            leg.power = vSec * vSec / leg.loadResistance;
        }
        d.secondaryVoltage = d.secondaries.at(0).voltage;
        d.secondaryPower = d.secondaries.at(0).power;
        d.dutyCycle = Dp;
    }
    return d;
}

// The primary capacitor's current: the primary winding feeds it while the switch is off (it carries the input current
// while it is on).
static CapacitorCurrent primary_capacitor_current(const MAS::OperatingPoint& op, const IsolatedBuckBoostDesign& d,
                                                  double vin, double vPri, double load) {
    const double period = 1.0 / d.switchingFrequency;
    const double Vd = req::rectifier_drop(d.config, d.primaryPower / d.primaryVoltage);
    const double onTime = (vPri + Vd) / (vin * kRunningEfficiency + vPri + Vd) * period;
    const auto [time, current] = Kirchhoff::analytical::winding_current_samples(op, 0, period);
    double square = 0.0, peak = 0.0;
    for (size_t i = 1; i < time.size(); ++i) {
        if (0.5 * (time[i] + time[i - 1]) < onTime) continue;
        const double a = current[i - 1], b = current[i];
        square += (a * a + a * b + b * b) / 3.0 * (time[i] - time[i - 1]) / period;
        peak = std::max({peak, a, b});
    }
    return pulse_fed(std::sqrt(square), peak, load);
}

static json build_isolated_buck_boost_tas_multi(const IsolatedBuckBoostDesign& d);

json build_isolated_buck_boost_tas(const IsolatedBuckBoostDesign& d) {
    // Multi-output (>1 isolated secondary, ABT #86) takes the generalized deck; the single-secondary
    // (2-output) default stays byte-identical below.
    if (d.secondaries.size() > 1) return build_isolated_buck_boost_tas_multi(d);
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
    auto mosfet = [](json reqs = json()) { json j; j["semiconductor"]["mosfet"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };
    auto diode  = [](json reqs = json()) { json j; j["semiconductor"]["diode"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };

    const double N = d.turnsRatio, Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency, T = 1.0 / fsw;

    // --- coupled-inductor (2-winding flyback) stresses from the SINGLE FHA source (the SPICE-validated
    // analytical solver). analytical_isolated_buck_boost returns the transformer's Primary + Secondary 0
    // excitations. The WORST-CASE corner (Vin_min → higher duty D=Vpri/(Vin+Vpri)·η → higher primary
    // current) drives the component RATINGS; the DECLARED nominal operating point is what the TAS embeds.
    namespace AN = Kirchhoff::analytical;
    const double IpriLoad = d.primaryPower / d.primaryVoltage;
    const double IsecLoad = d.secondaryPower / d.secondaryVoltage;
    // A pinned duty (ABT #2134) runs the nominal point open loop on the delivered rails; the Vin_min corner is
    // still rated on the REQUESTED rails (what the regulated converter carries there), and each rating takes
    // the larger of the two corners.
    const double worstVpri = d.dutyPinned ? d.requestedVoltages.at(0) : d.primaryVoltage;
    const double worstIpri = d.dutyPinned ? d.requestedPowers.at(0) / d.requestedVoltages.at(0) : IpriLoad;
    const double worstVsec = d.dutyPinned ? d.requestedVoltages.at(1) : d.secondaryVoltage;
    const double worstIsec = d.dutyPinned ? d.requestedPowers.at(1) / d.requestedVoltages.at(1) : IsecLoad;
    const MAS::OperatingPoint aopWorst = AN::analytical_isolated_buck_boost(d.inputVoltageMin, worstVpri,
                                            worstIpri, worstVsec, worstIsec, fsw, Lm, N, req::rectifier_drop(d.config, d.primaryPower / d.primaryVoltage), d.efficiency);
    const MAS::OperatingPoint aopNom   = AN::analytical_isolated_buck_boost(d.inputVoltage,    d.primaryVoltage,
                                            IpriLoad, d.secondaryVoltage, IsecLoad, fsw, Lm, N, req::rectifier_drop(d.config, d.primaryPower / d.primaryVoltage), d.efficiency);
    auto rating = [&](size_t winding, const char* what) {
        const double worst = AN::winding_current(aopWorst, winding, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, winding, what)) : worst;
    };
    // Primary winding stresses from the worst-case corner (winding 0).
    const double IpkPri  = rating(0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_isolated_buck_boost_tas");
    const double IrmsPri = rating(0, "rms");

    // --- semiconductor stresses (flyback-class, max-stress corner Vin_max) ---
    // QS1 blocks Vin_max + the reflected primary-rail voltage during OFF (clamp-limited).
    const double VdsStress = d.inputVoltageMax + d.primaryVoltage;
    const double ratedVds  = VdsStress / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.primaryPower / (IrmsPri * IrmsPri);
    // Dpri (primary inverting-rail rectifier): its cathode sits at Vin and its anode at -Vpri during ON, so it
    // blocks Vin + Vpri; carries the primary load current.
    const double VrPri    = (d.inputVoltageMax + d.primaryVoltage) / cfg::v_derate_diode(d.config);
    // Dsec (isolated secondary flyback rectifier): blocks Vsec + reflected Vin/N; carries Isec.
    const double VrSec    = (d.secondaryVoltage + d.inputVoltageMax / N) / cfg::v_derate_diode(d.config);

    // Coupled inductor (2-winding flyback magnetic): primary winding = flyback primary (Lmag, tied to
    // gnd), secondary winding gives the isolated rail. turnsRatios = [N]. Flyback dot polarity: primary
    // dot at pri_in, secondary dot at gnd (opposite ends) so the secondary blocks during ON / conducts
    // during OFF — encoded by primary_start=pri_in, secondary1_start=gnd (the dotted "start" terminals).
    std::vector<std::string> isoSides{"primary", "secondary"};
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, {N}, isoSides, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"));
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);

    // Every corner with its own loads: a pinned duty rates Vin_min on the requested rails and the nominal on the delivered.
    auto capacitorCurrent = [&](size_t winding) {
        auto at = [&](const MAS::OperatingPoint& op, double vin, double vPri, double iPri, double iSec) {
            return winding == 0 ? primary_capacitor_current(op, d, vin, vPri, iPri)
                                : pulse_fed(AN::winding_current(op, winding, "rms"), AN::winding_current(op, winding, "peak"), iSec); };
        const auto worst = at(aopWorst, d.inputVoltageMin, worstVpri, worstIpri, worstIsec);
        return d.dutyPinned ? worst_of(worst, at(aopNom, d.inputVoltage, d.primaryVoltage, IpriLoad, IsecLoad)) : worst;
    };
    json cpri; cpri["capacitor"] = json::object();
    cpri["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cpri["inputs"]["designRequirements"]["ratedVoltage"] = d.primaryVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cpri["inputs"]["designRequirements"], capacitorCurrent(0), d.primaryVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    json csec; csec["capacitor"] = json::object();
    csec["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.secondaryCapacitance;
    csec["inputs"]["designRequirements"]["ratedVoltage"] = d.secondaryVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(csec["inputs"]["designRequirements"], capacitorCurrent(1), d.secondaryVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    json rsec; rsec["resistor"] = json::object();
    rsec["inputs"]["designRequirements"]["deviceType"] = "resistor";
    rsec["inputs"]["designRequirements"]["resistance"]["nominal"] = d.secondaryLoadResistance;
    rsec["inputs"]["designRequirements"]["powerRating"] =
        d.secondaryVoltage * d.secondaryVoltage / d.secondaryLoadResistance;  // load: P = V^2/R
    rsec["inputs"]["designRequirements"]["role"] = "bleed";

    json cell; cell["name"] = "flybuckboost-cell";
    cell["ports"] = json::array({port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1")});
    cell["components"] = json::array({
        comp("QS1", mosfet(req::input_switch(ratedVds, IpkPri, maxRdsOn, d.efficiency))), comp("T1", xfmr),
        comp("Dpri", diode(req::diode(VrPri, IpriLoad / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, IpriLoad)))), comp("Cpri", cpri),
        comp("Dsec", diode(req::diode(VrSec, IsecLoad / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, IsecLoad)))), comp("Csec", csec), comp("Rsec", rsec)});
    cell["connections"] = json::array({
        conn("vin_net",  {pin("QS1", "drain"), prt("vin")}),
        // pri_in: switch source + coupled-inductor primary (to gnd) + primary diode cathode. During ON
        // S1 ramps i(Lpri) from Vin; during OFF the inductor pulls pri_in negative and Dpri (anode at
        // the negative rail vpri_out, cathode pri_in) conducts, discharging the inductor into Cpri and
        // driving vpri_out MORE negative -> inverting buck-boost rail.
        conn("pri_in",   {pin("QS1", "source"), pin("T1", "primary_start"), pin("Dpri", "cathode")}),
        // Inverting primary rail = COMPARED output (negative). Harness synthesizes the primary load here
        // and compares on magnitude (like Ćuk).
        conn("vpri_out", {pin("Dpri", "anode"), pin("Cpri", "1"), prt("vout")}),
        // Secondary winding -> flyback rectifier -> isolated rail (internal). Dot at gnd
        // (T1.secondary1_start) gives flyback polarity: Dsec conducts during QS1 OFF.
        conn("sec_in",   {pin("T1", "secondary1_end"), pin("Dsec", "anode")}),
        conn("vout_sec", {pin("Dsec", "cathode"), pin("Csec", "1"), pin("Rsec", "1")}),
        // Primary return and secondary return are DIFFERENT nodes (ABT #778) — one net here put both
        // sides of T1 together and made the drawn barrier a fiction.
        conn("gnd_net",  {pin("T1", "primary_end"), pin("Cpri", "2"), prt("gnd")}),
        conn("sgnd_net", {pin("T1", "secondary1_start"), pin("Csec", "2"), pin("Rsec", "2"), prt("sgnd")}),
        conn("g1_net", {pin("QS1", "gate"), prt("g1")})});

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    // The primary is the INVERTING rail (node "vout"/"Vout" swings negative — see the cell comment
    // below), so the requirement it emits must carry that sign, exactly as Cuk emits -outputVoltageMag.
    // Emitting the bare magnitude declared a polarity opposite to the circuit this very function builds.
    { json o; o["name"] = "vpri"; o["voltage"]["nominal"] = -d.primaryVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltage; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "vpri"; o["power"] = d.primaryPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("flybuckboostCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "gnd", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("flybuckboostCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("flybuckboostCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("flybuckboostCell", "sgnd")}),
        isc("Vout", "externalPort", "output", {sp("flybuckboostCell", "vout")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Single flyback switch QS1 at duty D (sets |V_pri| = Vin·D/(1−D)).
    { json st; st["stage"] = "flybuckboostCell"; st["component"] = "QS1"; st["signal"] = "gate";
      st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
      st["waveform"]["dutyCycle"] = d.dutyCycle; st["waveform"]["phase"] = 0.0;
      tas["simulation"]["stimulus"] = json::array({st}); }
    req::finalize_control_seeds(tas, Topology::ISOLATED_BUCK_BOOST_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

// Multi-output isolated buck-boost (ABT #86): the inverting non-isolated primary rail (output[0], node
// "vout"/"Vout", negative) plus N isolated flyback secondaries (outputs[1..]). Each isolated rail gets its
// own secondary winding, flyback rectifier, and output cap, and is exposed on an EXTERNAL vout<i> port
// (the assembler synthesizes its load) so every rail is independently observable/regulated. The primary
// side (QS1, T1 primary, Dpri, Cpri) is identical to the single-output deck; only the secondary side loops.
static json build_isolated_buck_boost_tas_multi(const IsolatedBuckBoostDesign& d) {
    auto port = [](const std::string& n) { json p; p["name"] = n; return p; };
    auto pin  = [](const std::string& c, const std::string& p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const std::string& p) { json e; e["port"] = p; return e; };
    auto conn = [](const std::string& name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const std::string& name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const char* p, const char* type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const char* p, const char* r, const char* type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const std::string& po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const std::string& name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](json reqs = json()) { json j; j["semiconductor"]["mosfet"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };
    auto diode  = [](json reqs = json()) { json j; j["semiconductor"]["diode"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };

    const double Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency, T = 1.0 / fsw;
    const size_t nSec = d.secondaries.size();

    // Per-rail vectors for the single FHA source. The primary reflects EVERY rail's referred current.
    namespace AN = Kirchhoff::analytical;
    const double IpriLoad = d.primaryPower / d.primaryVoltage;
    std::vector<double> Vsecs, Isecs, Ns;
    for (const auto& leg : d.secondaries) {
        Vsecs.push_back(leg.voltage);
        Isecs.push_back(leg.power / leg.voltage);
        Ns.push_back(leg.turnsRatio);
    }
    // Pinned duty (ABT #2134): Vin_min corner on the REQUESTED rails, ratings the larger of the two corners.
    double worstVpri = d.primaryVoltage, worstIpri = IpriLoad;
    std::vector<double> worstVsecs = Vsecs, worstIsecs = Isecs;
    if (d.dutyPinned) {
        worstVpri = d.requestedVoltages.at(0);
        worstIpri = d.requestedPowers.at(0) / worstVpri;
        for (size_t k = 0; k < nSec; ++k) {
            worstVsecs[k] = d.requestedVoltages.at(1 + k);
            worstIsecs[k] = d.requestedPowers.at(1 + k) / worstVsecs[k];
        }
    }
    const MAS::OperatingPoint aopWorst = AN::analytical_isolated_buck_boost(d.inputVoltageMin, worstVpri,
                                            worstIpri, worstVsecs, worstIsecs, fsw, Lm, Ns, req::rectifier_drop(d.config, d.primaryPower / d.primaryVoltage), d.efficiency);
    const MAS::OperatingPoint aopNom   = AN::analytical_isolated_buck_boost(d.inputVoltage,    d.primaryVoltage,
                                            IpriLoad, Vsecs, Isecs, fsw, Lm, Ns, req::rectifier_drop(d.config, d.primaryPower / d.primaryVoltage), d.efficiency);
    auto rating = [&](size_t winding, const char* what) {
        const double worst = AN::winding_current(aopWorst, winding, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, winding, what)) : worst;
    };
    const double IpkPri  = rating(0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_isolated_buck_boost_tas");
    const double IrmsPri = rating(0, "rms");

    // --- semiconductor stresses (flyback-class, max-stress corner Vin_max) ---
    const double VdsStress = d.inputVoltageMax + d.primaryVoltage;
    const double ratedVds  = VdsStress / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.primaryPower / (IrmsPri * IrmsPri);
    const double VrPri    = (d.inputVoltageMax + d.primaryVoltage) / cfg::v_derate_diode(d.config);

    // Coupled inductor: primary winding (Lmag, tied to gnd) + one secondary winding per isolated rail.
    // turnsRatios = [N_0, N_1, …]; isolationSides = [primary, secondary, tertiary, …] (each rail its own
    // galvanic side). Flyback dot polarity encoded by primary_start=pri_in, secondary<k>_start=gnd.
    std::vector<std::string> isoSides{"primary"};
    for (size_t i = 0; i < nSec; ++i) isoSides.push_back(req::isolation_side(1 + i));
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, Ns, isoSides, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"));
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);

    // Every corner with its own loads: a pinned duty rates Vin_min on the requested rails and the nominal on the delivered.
    auto capacitorCurrent = [&](size_t winding) {
        auto at = [&](const MAS::OperatingPoint& op, double vin, double vPri, double iPri, double iSec) {
            return winding == 0 ? primary_capacitor_current(op, d, vin, vPri, iPri)
                                : pulse_fed(AN::winding_current(op, winding, "rms"), AN::winding_current(op, winding, "peak"), iSec); };
        const auto worst = at(aopWorst, d.inputVoltageMin, worstVpri, worstIpri, winding == 0 ? 0.0 : worstIsecs[winding - 1]);
        return d.dutyPinned ? worst_of(worst, at(aopNom, d.inputVoltage, d.primaryVoltage, IpriLoad, winding == 0 ? 0.0 : Isecs[winding - 1])) : worst;
    };
    json cpri; cpri["capacitor"] = json::object();
    cpri["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cpri["inputs"]["designRequirements"]["ratedVoltage"] = d.primaryVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cpri["inputs"]["designRequirements"], capacitorCurrent(0), d.primaryVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Base primary-side components (shared): switch + coupled inductor + primary rectifier + primary cap.
    std::vector<json> comps{
        comp("QS1", mosfet(req::input_switch(ratedVds, IpkPri, maxRdsOn, d.efficiency))), comp("T1", xfmr),
        comp("Dpri", diode(req::diode(VrPri, IpriLoad / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, IpriLoad)))), comp("Cpri", cpri)};
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout")};
    std::vector<json> conns{
        conn("vin_net",  {pin("QS1", "drain"), prt("vin")}),
        conn("pri_in",   {pin("QS1", "source"), pin("T1", "primary_start"), pin("Dpri", "cathode")}),
        conn("vpri_out", {pin("Dpri", "anode"), pin("Cpri", "1"), prt("vout")})};
    std::vector<json> gndEps{pin("T1", "primary_end"), pin("Cpri", "2")};
    // The secondary return is its OWN node (ABT #778): joining it to gnd_net put both sides of T1 on
    // one net, so the drawing asserted an isolation the netlist did not have.
    std::vector<json> sgndEps;

    // One isolated flyback rail per secondary: winding secondary<i+1> -> Dsec<i+1> -> Csec<i+1> -> external
    // vout<i+2> port (the assembler synthesizes each rail's load). Dot at gnd gives flyback polarity.
    for (size_t i = 0; i < nSec; ++i) {
        const auto& leg = d.secondaries[i];
        const double IsecLoad = leg.power / leg.voltage, N_i = leg.turnsRatio;
        const std::string wnd  = "secondary" + std::to_string(i + 1);
        const std::string dsec = "Dsec" + std::to_string(i + 1);
        const std::string csec = "Csec" + std::to_string(i + 1);
        const std::string voutP = "vout" + std::to_string(i + 2);   // vout2, vout3, …
        // Dsec_i blocks Vsec_i + reflected Vin/N_i during ON; carries Isec_i.
        const double VrSec    = (leg.voltage + d.inputVoltageMax / N_i) / cfg::v_derate_diode(d.config);
        json csecJ; csecJ["capacitor"] = json::object();
        csecJ["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.capacitance;
        csecJ["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage / cfg::v_derate_capacitor(d.config);
        req::state_capacitor_current(csecJ["inputs"]["designRequirements"], capacitorCurrent(i + 1), leg.voltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

        comps.push_back(comp(dsec, diode(req::diode(VrSec, IsecLoad / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, IsecLoad)))));
        comps.push_back(comp(csec, csecJ));
        cports.push_back(port(voutP));
        conns.push_back(conn("sec_in" + std::to_string(i + 1),   {pin("T1", wnd + "_end"), pin(dsec, "anode")}));
        conns.push_back(conn(voutP + "_net",                     {pin(dsec, "cathode"), pin(csec, "1"), prt(voutP)}));
        sgndEps.push_back(pin("T1", wnd + "_start"));
        sgndEps.push_back(pin(csec, "2"));
    }
    gndEps.push_back(prt("gnd"));
    conns.push_back(conn("gnd_net", gndEps));
    sgndEps.push_back(prt("sgnd"));
    conns.push_back(conn("sgnd_net", sgndEps));
    cports.push_back(port("g1"));
    conns.push_back(conn("g1_net", {pin("QS1", "gate"), prt("g1")}));

    json cell; cell["name"] = "flybuckboost-cell";
    cell["ports"] = cports;
    cell["components"] = comps;
    cell["connections"] = conns;

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    json opDoc; opDoc["name"] = "full_load"; opDoc["inputVoltage"] = d.inputVoltage; opDoc["ambientTemperature"] = 25.0;
    // Signed: the primary is the inverting rail (see the single-output builder above).
    { json o; o["name"] = "vpri"; o["voltage"]["nominal"] = -d.primaryVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o});
      json oo; oo["name"] = "vpri"; oo["power"] = d.primaryPower; opDoc["outputs"] = json::array({oo}); }
    for (size_t i = 0; i < nSec; ++i) {
        const std::string oname = "vsec" + std::to_string(i + 1);
        json o; o["name"] = oname; o["voltage"]["nominal"] = d.secondaries[i].voltage; o["regulation"] = "voltage";
        dreq["outputs"].push_back(o);
        json oo; oo["name"] = oname; oo["power"] = d.secondaries[i].power; opDoc["outputs"].push_back(oo);
    }
    tas["inputs"]["operatingPoints"] = json::array({opDoc});

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("flybuckboostCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "gnd", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("flybuckboostCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("flybuckboostCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("flybuckboostCell", "sgnd")}),
        isc("Vout", "externalPort", "output", {sp("flybuckboostCell", "vout")})};
    for (size_t i = 0; i < nSec; ++i) {
        const std::string g = "Vout" + std::to_string(i + 2), pt = "vout" + std::to_string(i + 2);
        iscs.push_back(isc(g, "externalPort", "output", {sp("flybuckboostCell", pt)}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    { json st; st["stage"] = "flybuckboostCell"; st["component"] = "QS1"; st["signal"] = "gate";
      st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
      st["waveform"]["dutyCycle"] = d.dutyCycle; st["waveform"]["phase"] = 0.0;
      tas["simulation"]["stimulus"] = json::array({st}); }
    req::finalize_control_seeds(tas, Topology::ISOLATED_BUCK_BOOST_CONVERTER);
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
