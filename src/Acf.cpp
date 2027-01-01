#include "Acf.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "DriveTiming.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_active_clamp_forward + excitations_processed/winding_current
#include "CommutationLeakage.hpp"
#include "KirchhoffConfig.hpp"
#include "DutyPin.hpp"
#include <cmath>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kDuty       = 0.45;   // main-switch operating duty (MKF ACF maximumDutyCycle)
constexpr double kDeadFrac   = 0.01;   // 100ns dead time between main & clamp switches at 100kHz
constexpr double kRippleRatio = 0.4;   // output-inductor current ripple

// The drop [V] of a synchronous rectifier carrying the output current: that current times the resistance the switch is
// simulated with, from the resistance build_acf_tas asks of the part (its loss budget at the output current).
double synchronous_drop(const json& config, double voltage, double current) {
    return current * req::simulated_on_resistance(cfg::rds_on_loss_fraction(config) * voltage / current);
}
} // namespace

namespace {
// Csn on the switching node and Csn2 on the clamp node, which follows it through Cc.
double acf_node_capacitance(const AcfDesign& d) {
    const double snubber = cfg::node_snubber_cap(d.config);
    return snubber + snubber * d.clampCapacitance / (snubber + d.clampCapacitance);
}
}  // namespace

AcfDesign design_acf(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    AcfDesign d{};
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
    // Stated efficiency: the transformer must deliver (Vo+Vd)/η, so the conversion ratio is compensated.
    const double etaConv = req::conversion_efficiency(dr);

    d.inputVoltageMax = vinMax;

    const double Vo = d.outputVoltage, Fs = d.switchingFrequency, Io = d.outputPower / Vo;
    // Output rectifier is a SYNCHRONOUS rectifier (gated MOSFETs SRfwd/SRfw), so its forward drop is the
    // small ohmic Iout*Rds of the conducting SR — NOT a ~0.9 V diode Vf. Sizing n/duty against a diode Vf
    // would over-deliver Vout by ~Vf (fatal on a low-Vout rail: a 3.3 V/30 A design overshot to 3.9 V).
    // SR conduction drop = rectifier forward drop used for n/duty/Lo sizing. ALWAYS the SR's: a stated
    // config.diodeVoltageDrop describes a diode rectifier, which this converter does not have (the web sends 0.7 V
    // for every wizard). Sized around 0.7 V, the deck delivered 12.77 V at 36 V for a 12 V design (6.4 % high).
    d.diodeDrop = synchronous_drop(d.config, Vo, Io);
    const double Dmax = cfg::get(d.config, "operatingDutyCycle", kDuty);   // MAX forward duty, occurs at Vin_min
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", kDeadFrac);
    d.deadTimeStated = cfg::has(d.config, "deadTimeFraction");

    // Turns ratio at the MIN-Vin corner with the max duty: n = Vin_min·Dmax/(Vo+Vd) (MKF sizing). The forward
    // interval the solver derives is t1 = (Vo+Vd)·n·period/Vin, so the maximum duty Dmax lands at Vin_min.
    // Dmax (0.45 by default) is a design choice, not a limit: the active clamp resets the core over the whole
    // off-time, so a pinned turns ratio may put the Vin_min corner above 0.5 — only D >= 1 is impossible.
    // The switch is driven longer than the outputs' duty by what the transformer's leakage costs (CommutationLeakage.hpp).
    std::vector<commutation::ForwardRail> rails;
    for (size_t i = 0; i < dr.at("outputs").size(); ++i) {
        const double v = std::fabs(nominal(dr.at("outputs").at(i).at("voltage")));
        const bool stated = tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty();
        const double current = (stated ? tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>()
                                       : nominal(dr.at("outputs").at(i).at("power"))) / v;
        rails.push_back({v + synchronous_drop(d.config, v, current), current, req::provided_turns_ratio(dr, i)});
    }
    auto magnetizing_at = [&](double ratio) { return req::provided_inductance(dr).value_or(vinMin * ratio / (Fs * Io)); };
    // The main output inductor a ratio leads to (sized below), or the pinned one.
    const auto pinnedFilter = cfg::pinned_parts_per_output(d.config, "outputInductance", rails.size(), "Active clamp forward");
    auto filter_at = [&](double ratio) {
        return pinnedFilter ? pinnedFilter->at(0) : d.outputVoltage * (1.0 - ratio * rails[0].voltage / vinMax) /
            (d.switchingFrequency * cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * rails[0].current); };
    const double nMax = commutation::forward_ratio(d.config, rails, vinMin, etaConv * Dmax, Fs, magnetizing_at, filter_at, "design_acf: ");
    double n = nMax;
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(std::round(n * 100.0) / 100.0);
    n = d.turnsRatio;

    // Open-loop deck drive: the duty that regulates at the NOMINAL operating point (the PtP deck simulates at
    // nominal Vin), D_op = (Vo+Vd)·n/Vin_nom ≤ Dmax. So the open-loop deck lands on spec at the OP while the
    // physical stage below is sized at the worst (Vin_min / Dmax) corner.
    const double D = (Vo + d.diodeDrop) * n / d.inputVoltage;
    d.dutyCycle = D;

    // Magnetizing inductance: Lm = Vin_min * n / (Fs * Io)  (reflected secondary current Io/n).
    d.magnetizingInductance = magnetizing_at(n);
    // Output inductor (ABT #2160): Lo = Vo*(1-D)/(Fs * rippleRatio * Io), the ripple ratio relative to the output
    // current. The peak-to-peak ripple grows with Vin, so D is the duty at the worst ripple corner, Vin_max:
    // D(Vin_max) = (Vo+Vd)*n/Vin_max (the solver's forward interval). One inductor for the whole input range.
    const double ripple = cfg::get(d.config, "inductorRippleRatio", kRippleRatio);
    const double dutyAtVinMax = (Vo + d.diodeDrop) * n / vinMax;
    d.outputInductance = Vo * (1.0 - dutyAtVinMax) / (Fs * ripple * Io);

    // Clamp capacitor: over the off-time the magnetizing current swings from +Im/2 to -Im/2 through it, a charge
    // Im*t_off/8, and each edge moves the clamp node by Vc, its own capacitance charged through the capacitor. With
    // k = Vin*D (the same at every input), Im = k*T/Lm, t_off = (1 - k/Vin)*T and Vc = Vin/(1 - D), the ripple over Vc is
    // (k*(Vin - k)^2/(8*Lm*Fs^2*Vin^3) + Cnode)/Cc, largest at Vin = 3k (D = 1/3) or the end of the input range nearest to
    // it. 5 % of Vc by default.
    {
        const double k = (Vo + d.diodeDrop) * n, v = std::clamp(3.0 * k, vinMin, vinMax), vc = v / (1.0 - k / v);
        const double charge = k * (1.0 - k / v) / (8.0 * d.magnetizingInductance * Fs * Fs) + cfg::node_snubber_cap(d.config) * vc;
        d.clampCapacitance = cfg::pinned_part(d.config, "clampCapacitance", "design_acf").value_or(
            cfg::capacitance_for_charge(d.config, "clampCapacitorRipple", 0.05, charge, vc, "design_acf"));
    }
    d.loadResistance = Vo * Vo / d.outputPower;

    // Per-output legs (multi-output: N isolated secondaries, ABT #86). Each secondary shares the primary
    // volt-seconds, so n_i = Vin_min·Dmax/(Vout_i+Vd_i). outputs[0] reproduces the scalars byte-for-byte.
    const size_t nOut = dr.at("outputs").size();
    for (size_t i = 0; i < nOut; ++i) {
        AcfOutputLeg leg{};
        const double vSigned = nominal(dr.at("outputs").at(i).at("voltage"));
        leg.voltage  = std::fabs(vSigned);
        leg.polarity = (vSigned < 0) ? -1 : 1;
        if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty())
            leg.power = tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>();
        else
            leg.power = nominal(dr.at("outputs").at(i).at("power"));
        const double iout_i = leg.power / leg.voltage;
        if (i == 0) {
            leg.turnsRatio = d.turnsRatio;
            leg.diodeDrop = d.diodeDrop;
            leg.outputInductance = d.outputInductance;
        } else {
            leg.diodeDrop = synchronous_drop(d.config, leg.voltage, iout_i);   // the SR's conduction drop, as the main rail (never a diode Vf)
            double ni = nMax * rails[0].voltage / rails[i].voltage;
            ni = std::round(ni * 100.0) / 100.0;
            leg.turnsRatio = req::provided_turns_ratio(dr, i).value_or(ni);
            // Every rail shares the one switch, so its inductor sees the same worst-corner duty.
            leg.outputInductance = leg.voltage * (1.0 - dutyAtVinMax) / (Fs * ripple * iout_i);
        }
        leg.loadResistance = leg.voltage * leg.voltage / leg.power;
        d.outputs.push_back(leg);
    }
    // Pinned output inductors (config.outputInductance, one value per output): the design call's values, so an
    // evaluation at another input voltage keeps them (ABT #2160).
    if (const auto pinned = cfg::pinned_parts_per_output(d.config, "outputInductance", d.outputs.size(), "Active clamp forward")) {
        for (size_t i = 0; i < d.outputs.size(); ++i) d.outputs[i].outputInductance = (*pinned)[i];
        d.outputInductance = d.outputs[0].outputInductance;
    }
    // Output capacitors: each takes its inductor's ripple, largest at Vin_max. Pinned (config.outputCapacitance): as given.
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "Active clamp forward");
    for (size_t i = 0; i < d.outputs.size(); ++i) {
        auto& leg = d.outputs[i];
        const double dILout = (leg.voltage + leg.diodeDrop) * (1.0 - dutyAtVinMax) / (Fs * leg.outputInductance);
        leg.outputCapacitorCurrent = inductor_fed(dILout);
        leg.outputCapacitance = pinnedCout ? (*pinnedCout)[i]
                                           : cfg::capacitance_for_ripple_current(d.config, dILout, Fs, leg.voltage);
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    // Q1 off: the winding keeps the input voltage while the node capacitance charges through it, as the solver counts it.
    const auto gained = [](const AcfDesign& at) {
        const auto& main = at.outputs.at(0);
        const double ripple = analytical::forward_output_ripple_ratio(at.inputVoltage, main.turnsRatio, main.voltage, main.diodeDrop,
            at.switchingFrequency, main.outputInductance, main.power / main.voltage);
        const double peak = commutation::reflected_current(at) * (1.0 + 0.5 * ripple) +
                            0.5 * at.inputVoltage * at.dutyCycle / (at.magnetizingInductance * at.switchingFrequency);
        return 0.5 * acf_node_capacitance(at) * at.inputVoltage / peak * at.switchingFrequency; };
    commutation::finish_forward(d, "design_acf: ", 1, gained);

    // "I know the design I want" (ABT #2134). config.forcedDeadTime (s) sets the main↔clamp dead time;
    // config.forcedDutyCycle drives the main switch at exactly that duty, and the rails it delivers into the
    // requested loads become the result (DutyPin.hpp). The stage above stays sized from the requested rails.
    if (const auto deadTime = cfg::forced_dead_time(d.config)) {
        if (cfg::has(d.config, "deadTimeFraction"))
            throw std::invalid_argument("Dead Time: the design states both a dead time and a dead-time fraction; "
                                        "give only one.");
        d.deadFraction = *deadTime * Fs;
        d.deadTimeStated = true;
    }
    if (const auto forcedDuty = cfg::forced_duty_cycle(d.config)) {
        const double Dp = *forcedDuty;
        if (!((1.0 - Dp) - 2.0 * d.deadFraction > 0.0))
            throw std::invalid_argument("Duty Cycle: at " + duty_pin::num(Dp) + " with two dead times of " +
                                        duty_pin::num(d.deadFraction / Fs) + " s the clamp switch gets no on-time "
                                        "in the period. Lower the Duty Cycle or the Dead Time.");
        commutation::pin_forward_drive(d, Dp, [&](AcfDesign& at, double duty) {
            duty_pin::pin_forward_family(at, duty, ripple, 1.0, "the main switch cannot conduct for the whole period",
                                         "Active clamp forward");
        }, "Active clamp forward: ", 1, gained);
    }
    return d;
}

json build_acf_tas(const AcfDesign& d) {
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

    namespace AN = Kirchhoff::analytical;
    const double Lm = d.magnetizingInductance, fsw = d.switchingFrequency;
    const double T = 1.0 / fsw, Dn = d.dutyCycle, Vin = d.inputVoltage;
    const size_t nOut = d.outputs.size();

    // Per-output vectors for the multi-secondary FHA solver (ABT #86). No demag winding (active clamp resets):
    // turnsRatios = [n0,n1,…].
    std::vector<double> Vouts, iouts, turnsRatios;
    std::vector<std::string> xfmrIso{"primary"};
    std::vector<bool> ceil;
    double totalOutputPower = 0.0;
    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        Vouts.push_back(leg.voltage);
        iouts.push_back(leg.power / leg.voltage);
        turnsRatios.push_back(leg.turnsRatio);
        xfmrIso.push_back(req::isolation_side(1 + i));
        ceil.push_back(true);
        totalOutputPower += leg.power;
    }

    // --- MAIN magnetic (the transformer T1) sourced from the SINGLE FHA solver ---
    // analytical_active_clamp_forward returns "Primary" + Secondary 0..N-1 — matching T1's
    // turnsRatios = [n0,n1,…]. The output-filter inductors Lout_i are SEPARATE magnetics (inline excitation);
    // the magnetizing reset current (clamp-switch rating) also stays inline. Worst-case corner (Vin_min)
    // drives the main-switch rating; the declared nominal OP is what the TAS embeds.
    // A pinned duty (ABT #2134) runs the nominal point open loop on the delivered rails; the Vin_min corner is
    // still rated on the REQUESTED rails (what the regulated converter carries there), and each rating takes
    // the larger of the two corners.
    std::vector<double> worstVouts = Vouts, worstIouts = iouts;
    if (d.dutyPinned)
        for (size_t i = 0; i < nOut; ++i) {
            worstVouts[i] = d.requestedVoltages[i];
            worstIouts[i] = d.requestedPowers[i] / d.requestedVoltages[i];
        }
    // Each solver call gets the main output inductor's ACTUAL ripple ratio at its own input,
    // (Vo+Vd)(1-D)/(fsw·Lout·Io): Lout is sized at Vin_max with the configured ratio, so that ratio overstated the
    // transformer's ripple at every lower input (the inline Lout excitation below already used the actual one).
    const double rippleWorst = AN::forward_output_ripple_ratio(d.inputVoltageMin, turnsRatios.at(0), worstVouts.at(0),
                                   d.outputs[0].diodeDrop, fsw, d.outputs[0].outputInductance, worstIouts.at(0));
    const double rippleNom   = AN::forward_output_ripple_ratio(Vin, turnsRatios.at(0), Vouts.at(0),
                                   d.outputs[0].diodeDrop, fsw, d.outputs[0].outputInductance, iouts.at(0));
    // The switching node: Csn on it, Csn2 on the clamp node seen through Cc in series (the clamp node follows the
    // switching node across Cc). Without a stated dead time both edges are derived from its swing; Vr, Vc, the
    // stimulus timing and the initial conditions all come from AN::acf_switching_transitions via the solver.
    const AN::AcfSwitchNode node{acf_node_capacitance(d),
                                 d.deadTimeStated ? std::optional<double>(d.deadFraction * T) : std::nullopt,
                                 d.deadFraction * T};
    const AN::AcfSolution solWorst = AN::solve_active_clamp_forward(d.inputVoltageMin, worstVouts, worstIouts,
                                            turnsRatios, fsw, Lm, d.outputs[0].outputInductance, rippleWorst,
                                            d.outputs[0].diodeDrop, node, d.leakageInductance);
    const AN::AcfSolution solNom   = AN::solve_active_clamp_forward(Vin, Vouts, iouts,
                                            turnsRatios, fsw, Lm, d.outputs[0].outputInductance, rippleNom,
                                            d.outputs[0].diodeDrop, node, d.leakageInductance);
    const MAS::OperatingPoint& aopWorst = solWorst.operatingPoint;
    const MAS::OperatingPoint& aopNom = solNom.operatingPoint;
    auto rating = [&](const char* what) {
        const double worst = AN::winding_current(aopWorst, 0, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, 0, what)) : worst;
    };
    const double IpkPri  = rating("peak");   // primary peak (main-switch rating)
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_acf_tas");
    const double IrmsPri = rating("rms");    // primary rms (main-switch RdsOn conduction)
    // --- active-clamp stresses, at the worst of the input corners ---
    // Each corner (Vin_min, Vin_max and the operating point) runs at the duty the solver derives there,
    // D(v) = n0(Vo0+Vd0)/v in CCM (the requested rails at the corners when the duty is pinned).
    // Cc carries no DC, so it charges to Vc = Vin + Vr, the reset voltage Vr balancing the magnetizing volt-seconds
    // Vin*D*T and the switching edges' own over the clamp interval the edges leave (acf_switching_transitions),
    // and the magnetizing current swings symmetrically, -Im/2 .. +Im/2 with Im = Vin*D*T/Lm. Q1 and Sc each block Vc;
    // the switching node spans -(Vc - Vin) .. Vin and the clamp node Vin .. Vin + Vc. Vc rises towards both ends of
    // the input range (Vin/(1-D(v)) = v^2/(v - k) is convex, minimum at D = 0.5), so the extremes are corners.
    struct Corner { double vin; const AN::AcfSolution& at; };
    const double rippleMax = AN::forward_output_ripple_ratio(d.inputVoltageMax, turnsRatios.at(0), worstVouts.at(0),
                                   d.outputs[0].diodeDrop, fsw, d.outputs[0].outputInductance, worstIouts.at(0));
    const AN::AcfSolution solMax = AN::solve_active_clamp_forward(d.inputVoltageMax, worstVouts, worstIouts,
                                            turnsRatios, fsw, Lm, d.outputs[0].outputInductance, rippleMax,
                                            d.outputs[0].diodeDrop, node, d.leakageInductance);
    const std::vector<Corner> corners{{d.inputVoltageMin, solWorst}, {d.inputVoltageMax, solMax}, {Vin, solNom}};
    double VdsStress = 0.0, IclampPk = 0.0, IclampRms = 0.0, IclampPkPk = 0.0, VsnStress = 0.0, Vsn2Stress = 0.0;
    for (const Corner& c : corners) {
        // clamp-capacitor voltage at the top of its ripple = Q1 / Sc blocking voltage
        const double vc = c.at.transitions.clampVoltage + c.at.clamp.chargeAboveMean / d.clampCapacitance;
        VdsStress  = std::max(VdsStress, vc);
        // Sc and Cc carry the magnetizing ramp and the load current the transformer's leakage still holds at turn-off.
        IclampPk   = std::max(IclampPk, c.at.clamp.peak);
        IclampRms  = std::max(IclampRms, c.at.clamp.rms);
        IclampPkPk = std::max(IclampPkPk, c.at.clamp.peakToPeak);
        VsnStress  = std::max(VsnStress, std::max(c.vin, vc - c.vin));   // Csn: switching node to ground
        Vsn2Stress = std::max(Vsn2Stress, c.vin + vc);                    // Csn2: clamp node to ground
    }

    // RdsOn budgets use the TOTAL output power.
    const double ratedVds  = VdsStress / cfg::v_derate_mosfet(d.config);
    const double maxRdsOnMain  = cfg::rds_on_loss_fraction(d.config) * totalOutputPower / (IrmsPri * IrmsPri);
    const double maxRdsOnClamp = cfg::rds_on_loss_fraction(d.config) * totalOutputPower / (IclampRms * IclampRms);
    json mainSw = mosfet();
    mainSw["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOnMain);
    json clampSw = mosfet();
    clampSw["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IclampPk, maxRdsOnClamp);
    // FET body diode (anti-parallel to the SR): a DEFERRED bodyDiode seed — the fill emits the FET's own
    // intrinsic diode, so the ngspice deck is unchanged, but the seed carries a SAS-valid designRequirements
    // (role bodyDiode) so the TAS validates. Ratings mirror the SR it shadows (blocks Vsec, carries ILout).
    auto bodyDio = [&](double ratedVr, double ratedIf) {
        json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = req::body_diode(ratedVr, ratedIf); return j; };

    // Transformer (primary + N secondaries, no demag): turnsRatios = [n0,n1,…] -> (1+N) excitations (from the solver).
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, turnsRatios, xfmrIso, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"), ceil,   // each duty-derived ratio {maximum} (abt #49)
        // lmIsMinimum: an energy-TRANSFER transformer (separate output inductor), so Lm only sets the
        // magnetizing current -- higher is always better and nothing bounds it from above. A nominal+/-10%
        // window makes the magnetic adviser GAP the core down onto it; minimum-only leaves it ungapped,
        // as PSFB/AHB-forward (abt #56/#58). The derived Lm stays the floor and drives the excitations. (ABT #1484)
        // Here Lm is sized for ZVS, Lm = Vin_min*n/(Fs*Io) (design_acf): the floor keeps that magnetizing
        // current available; a larger Lm trades ZVS margin for lower magnetizing current, and Alf chose
        // minimum-only (no upper bound) for the ACF too.
        /*lmIsMinimum=*/true);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    req::set_leakage_requirement(xfmr["inputs"], std::vector<double>(turnsRatios.size(), d.leakageInductance), "maximum");

    json cc; cc["capacitor"] = json::object();   // active-clamp capacitor
    cc["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.clampCapacitance;
    cc["inputs"]["designRequirements"]["ratedVoltage"] = VdsStress / cfg::v_derate_capacitor(d.config);   // Vc max
    req::state_capacitor_current(cc["inputs"]["designRequirements"],
                                 {IclampRms, IclampPkPk}, VdsStress,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Numerical node snubber on the switching + clamp nodes (Csn / Csn2). The ACF is the one switching
    // topology that shipped WITHOUT one, so at high Vin / light load the active-clamp node produces an
    // unresolvably fast dV/dt -> ngspice "timestep too small". A small node-to-gnd cap tames it. Both strip
    // together for a real-fidelity deck (replaced by the switch's Coss).
    // Each is rated for its own node's swing (Csn: max(Vin, Vc - Vin); Csn2: Vin + Vc).
    auto nodeSnubber = [&](double stress) {
        json snb; snb["capacitor"] = json::object();
        snb["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::node_snubber_cap(d.config);
        snb["inputs"]["designRequirements"]["ratedVoltage"] = stress / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(snb);   // dV/dt convergence aid — explicitly tagged for the real-fidelity strip (ABT #96)
        return snb; };

    // Active-clamp forward cell: main switch Q1 (vin->sw), transformer (sw->gnd primary), the clamp leg
    // (Sc: vin->clamp_node, Cc: clamp_node->sw), and per-output synchronous forward output (SRfwd_i + SRfw_i
    // + Lout_i). Main rail keeps its Cout in the output-filter stage; extra rails carry Cout_i in the cell.
    // The clamp switch Sc sits between Vin and the clamp node, which rides Vc = Vin/(1-D) ABOVE the switching
    // node: during the on-time (sw_node = Vin) it must block V(clamp_node) - Vin = +Vc, so its DRAIN is on the
    // clamp node and its source on Vin (drain on Vin forward-biased its body diode for the whole on-time).
    // Both primary FETs carry their body diodes (DQ1: sw_node -> vin, DSc: vin -> clamp_node), as the SRs do:
    // in the dead times the primary current commutates into them instead of only slewing the node snubbers.
    std::vector<json> comps{comp("Q1", mainSw), comp("Sc", clampSw), comp("Cc", cc), comp("T1", xfmr),
                            comp("DQ1", bodyDio(VdsStress, IpkPri)), comp("DSc", bodyDio(VdsStress, IclampPk))};
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("gate_main"), port("gate_clamp")};
    std::vector<json> conns;
    conns.push_back(conn("vin_net",  {pin("Q1", "drain"), pin("DQ1", "cathode"), pin("Sc", "source"), pin("DSc", "anode"),
                                      prt("vin")}));
    conns.push_back(conn("sw_node",  {pin("Q1", "source"), pin("DQ1", "anode"), pin("T1", "primary_start"), pin("Cc", "2"),
                                      pin("Csn", "1")}));
    conns.push_back(conn("clamp_node", {pin("Sc", "drain"), pin("DSc", "cathode"), pin("Cc", "1"), pin("Csn2", "1")}));
    std::vector<json> gndEps{pin("T1", "primary_end")};
    // The secondary return is its OWN node (ABT #778): one gnd_net put both sides of T1 together, so
    // the drawn isolation barrier was a fiction. The clamp snubbers stay primary-side.
    std::vector<json> sgndEps;
    std::vector<json> gateMainEps{pin("Q1", "gate")}, gateClampEps{pin("Sc", "gate")};

    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const std::string sfx  = (i == 0) ? std::string() : std::to_string(i + 1);
        const std::string swS  = "secondary" + std::to_string(1 + i) + "_start";
        const std::string swE  = "secondary" + std::to_string(1 + i) + "_end";
        const std::string srfwdN = "SRfwd" + sfx, dsfwdN = "DSfwd" + sfx, srfwN = "SRfw" + sfx, dsfwN = "DSfw" + sfx;
        const std::string loutN = "Lout" + sfx, coutN = "Cout" + sfx;
        const double iout_i = leg.power / leg.voltage;

        // Output filter inductor Lout_i — inline excitation.
        const double dILout  = (Vin / leg.turnsRatio - leg.diodeDrop - leg.voltage) * (Dn * T) / leg.outputInductance;
        const double IpkLout = iout_i + dILout / 2.0;
        const double IrmsLout = std::sqrt(iout_i * iout_i + dILout * dILout / 12.0);
        const double vLonF = Vin / leg.turnsRatio - leg.diodeDrop - leg.voltage, vLoff = leg.voltage;
        const double vLoutPk = std::max(std::abs(vLonF), vLoff), vLoutPkPk = std::abs(vLonF) + vLoff;
        const double vLoutRms = std::sqrt(Dn * vLonF * vLonF + (1.0 - Dn) * vLoff * vLoff);
        json lout; lout["magnetic"] = json::object();
        lout["inputs"] = req::magnetic_inputs(leg.outputInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, IpkLout, IrmsLout, iout_i, dILout, Dn,
                                    vLoutPk, vLoutRms, 0.0, vLoutPkPk)});
        // Output SYNCHRONOUS rectifiers (SRfwd_i + SRfw_i): gated MOSFETs; each blocks Vin_max/n_i, carries ILout_i.
        const double ratedVdsSR  = (d.inputVoltageMax / leg.turnsRatio) / cfg::v_derate_mosfet(d.config);
        const double maxRdsOnSR  = (IrmsLout > 0.0)
            ? cfg::rds_on_loss_fraction(d.config) * leg.power / (IrmsLout * IrmsLout) : maxRdsOnMain;
        const json reqSR = req::mosfet("mainSwitch", ratedVdsSR, IpkLout, maxRdsOnSR);
        json srfwd = mosfet(); srfwd["inputs"]["designRequirements"] = reqSR;
        json srfw  = mosfet(); srfw["inputs"]["designRequirements"]  = reqSR;

        comps.push_back(comp(srfwdN.c_str(), srfwd));
        comps.push_back(comp(dsfwdN.c_str(), bodyDio(d.inputVoltageMax / leg.turnsRatio, IpkLout)));
        comps.push_back(comp(srfwN.c_str(), srfw));
        comps.push_back(comp(dsfwN.c_str(), bodyDio(d.inputVoltageMax / leg.turnsRatio, IpkLout)));
        comps.push_back(comp(loutN.c_str(), lout));

        conns.push_back(conn(("sec_in" + sfx).c_str(),   {pin("T1", swS.c_str()), pin(srfwdN.c_str(), "source"), pin(dsfwdN.c_str(), "anode")}));
        conns.push_back(conn(("sec_rect" + sfx).c_str(), {pin(srfwdN.c_str(), "drain"), pin(dsfwdN.c_str(), "cathode"),
                                                          pin(srfwN.c_str(), "drain"), pin(dsfwN.c_str(), "cathode"),
                                                          pin(loutN.c_str(), "primary_start")}));
        // Rail polarity (ABT #904). A NEGATIVE rail is the SAME rectifier with its two output
        // terminals relabelled: the inductor's output end becomes secondary ground and the winding
        // return (plus the freewheel devices' low side) becomes the rail. Nothing is reversed. The
        // synchronous FETs are safe under this: the emitted `S` elements are ideal switches whose
        // control pair is (gate, 0), independent of their power terminals' potential, so moving the
        // source node does not disturb the gate drive.
        const bool negativeRail = (leg.polarity < 0);
        std::vector<json> railEps, secGndEps;
        std::vector<json> lowSide{pin("T1", swE.c_str()), pin(srfwN.c_str(), "source"),
                                  pin(dsfwN.c_str(), "anode")};
        if (negativeRail) {
            railEps = lowSide;
            secGndEps.push_back(pin(loutN.c_str(), "primary_end"));
        } else {
            railEps.push_back(pin(loutN.c_str(), "primary_end"));
            secGndEps = lowSide;
        }

        if (i == 0) {
            railEps.push_back(prt("vout"));
            conns.push_back(conn("vout_net", railEps));
        } else {
            json capi; capi["capacitor"] = json::object();
            capi["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.outputCapacitance;
            capi["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage / cfg::v_derate_capacitor(d.config);
            req::state_capacitor_current(capi["inputs"]["designRequirements"], leg.outputCapacitorCurrent, leg.voltage,
                                         cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
            comps.push_back(comp(coutN.c_str(), capi));
            const std::string voutP = "vout" + sfx;
            cports.push_back(port(voutP.c_str()));
            railEps.push_back(pin(coutN.c_str(), negativeRail ? "2" : "1"));
            secGndEps.push_back(pin(coutN.c_str(), negativeRail ? "1" : "2"));
            railEps.push_back(prt(voutP.c_str()));
            conns.push_back(conn((voutP + "_net").c_str(), railEps));
        }
        for (const auto& ep : secGndEps) sgndEps.push_back(ep);
        // Each synchronous rectifier has its OWN gate net and port, driven by its own pwm stimulus (below):
        // a switch is controlled by its gate-to-source voltage, and the SRs' sources (sec_in_i, the
        // secondary return) are not Q1's or Sc's, so one drive cannot serve them all.
        for (const std::string& sr : {srfwdN, srfwN}) {
            const std::string gp = "gate_" + sr;
            cports.push_back(port(gp.c_str()));
            conns.push_back(conn((gp + "_net").c_str(), {pin(sr.c_str(), "gate"), prt(gp.c_str())}));
        }
    }
    comps.push_back(comp("Csn", nodeSnubber(VsnStress)));
    comps.push_back(comp("Csn2", nodeSnubber(Vsn2Stress)));
    gndEps.push_back(pin("Csn", "2"));
    gndEps.push_back(pin("Csn2", "2"));
    gndEps.push_back(prt("gnd"));
    gateMainEps.push_back(prt("gate_main"));
    gateClampEps.push_back(prt("gate_clamp"));
    conns.push_back(conn("gnd_net", gndEps));
    sgndEps.push_back(prt("sgnd"));
    conns.push_back(conn("sgnd_net", sgndEps));
    conns.push_back(conn("gate_main_net", gateMainEps));
    conns.push_back(conn("gate_clamp_net", gateClampEps));

    json cell; cell["name"] = "acf-cell";
    cell["ports"] = cports;
    cell["components"] = comps;
    cell["connections"] = conns;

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
    dreq["outputs"] = json::array();
    json opDoc; opDoc["name"] = "full_load"; opDoc["inputVoltage"] = d.inputVoltage; opDoc["ambientTemperature"] = 25.0;
    opDoc["outputs"] = json::array();
    for (size_t i = 0; i < nOut; ++i) {
        const std::string oname = (i == 0) ? "out" : "out" + std::to_string(i + 1);
        // Signed: the TAS states where the rail actually sits, so the synthesized load and
        // the deck's .meas see -|Vout| (same convention as flyback / forward / cuk).
        json o; o["name"] = oname;
        o["voltage"]["nominal"] = d.outputs[i].polarity * d.outputs[i].voltage;
        o["regulation"] = "voltage";
        dreq["outputs"].push_back(o);
        json oo; oo["name"] = oname; oo["power"] = d.outputs[i].power; opDoc["outputs"].push_back(oo);
    }
    tas["inputs"]["operatingPoints"] = json::array({opDoc});

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("acfCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("acfCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("acfCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("acfCell", "sgnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("acfCell", "vout"), sp("filter", "in")})};
    for (size_t i = 1; i < nOut; ++i) {
        const std::string g = "Vout" + std::to_string(i + 1), pt = "vout" + std::to_string(i + 1);
        iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("acfCell", pt.c_str())}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Main switch Q1 (duty D, phase 0); clamp switch Sc complementary (on during the clamp interval), after the
    // Q1-off -> Sc-on transition and ending the Sc-off -> Q1-on transition before Q1 turns on again
    // (AN::acf_switching_transitions at the operating point: derived from the node swing, or the stated dead time).
    // With the design dead time (50 ns at 200 kHz) on both edges, Sc turned on hard at sw ~ +33 V (72 V in), 50 ns
    // after Q1 turned off, and Q1 turned on hard at Vds ~ Vc.
    const double D = d.drivenDutyCycle;
    const AN::AcfTransitions& tr = solNom.transitions;
    // duty / phaseDeg: what the switch conducts; deadFrac: the transition before its turn-on, stated as the drive's
    // deadTime (DriveTiming.hpp). Q1 turns on clampOffToMainOn after Sc turns off, Sc mainOffToClampOn after Q1.
    auto stim = [&](const char* sw, const char* sig, double duty, double phaseDeg, double deadFrac) {
        json st; st["stage"] = "acfCell"; st["component"] = sw; st["signal"] = sig;
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = fsw;
        drive_timing::set_pwm_timing(st["waveform"], duty, phaseDeg, deadFrac, fsw);
        return st; };
    // One stimulus per switch: each synchronous rectifier repeats the timing of the primary switch it used to
    // share a gate net with (SRfwd_i with Q1, SRfw_i with Sc), same levels, referenced to its own source.
    const double clampDuty = tr.clampGateInterval * fsw, clampPhase = (D + tr.mainOffToClampOn * fsw) * 360.0;
    const double mainDead = tr.clampOffToMainOn * fsw, clampDead = tr.mainOffToClampOn * fsw;
    json stims = json::array({stim("Q1", "gate", D, 0.0, mainDead), stim("Sc", "gate", clampDuty, clampPhase, clampDead)});
    for (size_t i = 0; i < nOut; ++i) {
        const std::string sfx = (i == 0) ? std::string() : std::to_string(i + 1);
        stims.push_back(stim(("SRfwd" + sfx).c_str(), "gate", D, 0.0, mainDead));
        stims.push_back(stim(("SRfw" + sfx).c_str(), "gate", clampDuty, clampPhase, clampDead));
    }
    tas["simulation"]["stimulus"] = stims;
    // Start AT the operating point (the converter view reads one deck run, with no settle loop). Q1 turns on at
    // t = 0, so the switching node sits at Vin and the clamp node a clamp-capacitor voltage Vc = Vin + Vr above
    // it; the magnetizing current is at its negative extreme -Im/2 (Im = Vin·D·T/Lm, zero mean: the clamp
    // capacitor carries no DC), the secondaries carry nothing yet (the output current freewheels), each output
    // inductor carries its rail's current and each rail sits at its voltage. From 0 V the run excited the
    // undamped Cc–Lm mode (~3.6 kHz here), still ringing 2-6 V on Vc at the end of the 4 ms run.
    { json ics = json::array();
      const double vClamp = tr.clampVoltage - solNom.clamp.chargeBelowMean / d.clampCapacitance;   // Q1 turns on at its bottom
      json sw; sw["node"] = "acfCell.sw_node"; sw["voltage"] = Vin; ics.push_back(sw);
      json cl; cl["node"] = "acfCell.clamp_node"; cl["voltage"] = Vin + vClamp; ics.push_back(cl);
      for (size_t i = 0; i < nOut; ++i) {
          const auto& leg = d.outputs[i];
          const std::string sfx = (i == 0) ? std::string() : std::to_string(i + 1);
          json vo; vo["node"] = "Vout" + sfx; vo["voltage"] = leg.polarity * leg.voltage; ics.push_back(vo);
          json lo; lo["stage"] = "acfCell"; lo["component"] = "Lout" + sfx; lo["winding"] = 0;
          lo["current"] = leg.power / leg.voltage; ics.push_back(lo);
      }
      for (size_t w = 0; w <= nOut; ++w) {
          json it; it["stage"] = "acfCell"; it["component"] = "T1"; it["winding"] = static_cast<int>(w);
          it["current"] = (w == 0) ? solNom.clamp.magnetizingValley : 0.0;
          ics.push_back(it);
      }
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::ACTIVE_CLAMP_FORWARD_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
