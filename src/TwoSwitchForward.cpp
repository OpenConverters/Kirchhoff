#include "TwoSwitchForward.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_two_switch_forward + excitations_processed/winding_current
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
constexpr double kMaxDuty = 0.5;
constexpr double kRippleRatio = 0.4;
} // namespace

TwoSwitchForwardDesign design_two_switch_forward(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    TwoSwitchForwardDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    // Rail polarity (ABT #904): the design math is all on |Vout|; the sign only mirrors the
    // output side. Keep the magnitude here so every derived quantity is unchanged.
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

    const double iout = d.outputPower / d.outputVoltage;
    d.diodeDrop = req::rectifier_drop(d.config, d.outputPower / d.outputVoltage);  // bound rectifier diode Vf at the operating current (ABT #3480)
    const double maxDuty = cfg::get(d.config, "maxDutyCycle", kMaxDuty);
    // The switch is driven longer than the outputs' duty by what the transformer's leakage costs (CommutationLeakage.hpp).
    std::vector<commutation::ForwardRail> rails;
    for (size_t i = 0; i < dr.at("outputs").size(); ++i) {
        const double v = std::fabs(nominal(dr.at("outputs").at(i).at("voltage")));
        const bool stated = tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty();
        const double current = (stated ? tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>()
                                       : nominal(dr.at("outputs").at(i).at("power"))) / v;
        rails.push_back({v + req::rectifier_drop(d.config, current), current, req::provided_turns_ratio(dr, i)});
    }
    auto magnetizing_at = [&](double ratio) { return req::provided_inductance(dr).value_or(vinMin * ratio / (d.switchingFrequency * iout)); };
    // The main output inductor a ratio leads to (sized below), or the pinned one.
    const auto pinnedFilter = cfg::pinned_parts_per_output(d.config, "outputInductance", rails.size(), "Two-switch forward");
    auto filter_at = [&](double ratio) {
        return pinnedFilter ? pinnedFilter->at(0) : d.outputVoltage * (1.0 - ratio * rails[0].voltage / vinMax) /
            (d.switchingFrequency * cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * rails[0].current); };
    const double nMax = commutation::forward_ratio(d.config, rails, vinMin, etaConv * maxDuty, d.switchingFrequency, magnetizing_at, filter_at, "design_two_switch_forward: ");
    // Rounded DOWN to 2 dp, so that the rounding never pushes the duty at Vin_min past the maximum (ABT #2160).
    const double n = std::floor(nMax * 100.0) / 100.0;
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(n);
    // From here on the stage is sized around d.turnsRatio — the pinned ratio when the spec states one (the
    // duty-derived n above is only its default). The analytical solver derives the duty from d.turnsRatio, so
    // the deck duty and Lm must too: a pinned n = 1 at 36 V ran the deck at D = 0.459 (the sized n = 1.30) while
    // the model solved D = 0.353, and the deck delivered 15.6 V for a 12 V design.
    d.magnetizingInductance = magnetizing_at(d.turnsRatio);
    // Output inductor (ABT #2160): Lout = Vout*(1-D)/(fsw * rippleRatio * Iout), the ripple ratio relative to the
    // output current. The peak-to-peak ripple grows with Vin, so D is the switch duty at the worst ripple corner,
    // Vin_max: D(Vin_max) = n*(Vout+Vd)/Vin_max (the deck's duty law). One inductor for the whole input range.
    const double ripple = cfg::get(d.config, "inductorRippleRatio", kRippleRatio);
    const double dutyAtVinMax = d.turnsRatio * (d.outputVoltage + d.diodeDrop) / vinMax;
    d.outputInductance = d.outputVoltage * (1.0 - dutyAtVinMax) / (d.switchingFrequency * ripple * iout);
    d.dutyCycle = d.turnsRatio * (d.outputVoltage + d.diodeDrop) / d.inputVoltage;
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;

    // Per-output legs (multi-output: N isolated secondaries, ABT #86). Each secondary sees the same primary
    // volt-seconds, so its turns ratio scales with (Vout_i+Vd_i): n_i = Vin_min·D_max/(Vout_i+Vd_i). outputs[0]
    // reproduces the scalars above byte-for-byte.
    const size_t nOut = dr.at("outputs").size();
    for (size_t i = 0; i < nOut; ++i) {
        TwoSwitchForwardOutputLeg leg{};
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
            leg.diodeDrop = req::rectifier_drop(d.config, iout_i);
            double ni = nMax * rails[0].voltage / rails[i].voltage;
            ni = std::round(ni * 100.0) / 100.0;
            leg.turnsRatio = req::provided_turns_ratio(dr, i).value_or(ni);
            // Every rail shares the one switch, so its inductor sees the same worst-corner duty.
            leg.outputInductance = leg.voltage * (1.0 - dutyAtVinMax) / (d.switchingFrequency * ripple * iout_i);
        }
        leg.loadResistance = leg.voltage * leg.voltage / leg.power;
        d.outputs.push_back(leg);
    }
    // Pinned output inductors (config.outputInductance, one value per output): the design call's values, so an
    // evaluation at another input voltage keeps them (ABT #2160).
    if (const auto pinned = cfg::pinned_parts_per_output(d.config, "outputInductance", d.outputs.size(), "Two-switch forward")) {
        for (size_t i = 0; i < d.outputs.size(); ++i) d.outputs[i].outputInductance = (*pinned)[i];
        d.outputInductance = d.outputs[0].outputInductance;
    }
    // Output capacitors: each takes its inductor's ripple, largest at Vin_max. Pinned (config.outputCapacitance): as given.
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "Two-switch forward");
    for (size_t i = 0; i < d.outputs.size(); ++i) {
        auto& leg = d.outputs[i];
        const double dILout = (leg.voltage + leg.diodeDrop) * (1.0 - dutyAtVinMax) / (d.switchingFrequency * leg.outputInductance);
        leg.outputCapacitorCurrent = inductor_fed(dILout);
        leg.outputCapacitance = pinnedCout ? (*pinnedCout)[i]
                                           : cfg::capacitance_for_ripple_current(d.config, dILout, d.switchingFrequency, leg.voltage);
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    commutation::finish_forward(d, "design_two_switch_forward: ");
    // "I know the design I want" (ABT #2134): config.forcedDutyCycle drives the switch at exactly that duty;
    // the rails it delivers into the requested loads become the result (DutyPin.hpp).
    if (const auto forcedDuty = cfg::forced_duty_cycle(d.config))
        commutation::pin_forward_drive(d, *forcedDuty, [&](TwoSwitchForwardDesign& at, double duty) {
            duty_pin::pin_forward_family(at, duty, ripple, 0.5, "the clamp diodes need the rest of the period to reset the core", "Two-switch forward");
        }, "Two-switch forward: ");
    return d;
}

json build_two_switch_forward_tas(const TwoSwitchForwardDesign& d) {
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
    auto dpdoc  = []() { json j; j["semiconductor"]["diode"] = json::object(); return j; };

    namespace AN = Kirchhoff::analytical;
    const double Lm = d.magnetizingInductance, fsw = d.switchingFrequency;
    const double T = 1.0 / fsw, Dn = d.dutyCycle, Vin = d.inputVoltage;
    const size_t nOut = d.outputs.size();

    // Per-output vectors for the multi-secondary FHA solver (ABT #86). No demag winding: turnsRatios = [n0,n1,…].
    std::vector<double> Vouts, iouts, turnsRatios;
    std::vector<std::string> xfmrIso{"primary"};
    std::vector<bool> ceil;
    double totalOutputPower = 0.0;
    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        Vouts.push_back(leg.voltage);
        iouts.push_back(leg.power / leg.voltage);
        turnsRatios.push_back(leg.turnsRatio);
        xfmrIso.push_back(req::isolation_side(1 + i));   // sec0->secondary, sec1->tertiary, …
        ceil.push_back(true);                            // each duty-derived secondary ratio is a {maximum} ceiling
        totalOutputPower += leg.power;
    }

    // --- MAIN magnetic (the transformer T1) sourced from the SINGLE FHA solver ---
    // analytical_two_switch_forward returns "Primary" + Secondary 0..N-1 — matching T1's
    // turnsRatios = [n0,n1,…]. The output-filter inductors Lout_i are SEPARATE magnetics (inline excitation).
    // The magnetizing reset peak (clamp-diode rating) stays inline — a clean Vin*D*T/Lm.
    //
    // CORNER: n is sized for D_max = 0.5 at Vin_min (the transformer-reset limit), so evaluating the solver
    // at Vin_min sits exactly on its t1 <= T/2 guard. The declared NOMINAL operating point (D_nom < 0.5) is
    // used — also the corner the existing current ratings used.
    // The solver's ripple ratio is the main output inductor's ACTUAL ripple at this input, (Vo+Vd)(1-D)/(fsw·Lout·Io)
    // — the same ripple the inline Lout excitation below carries. Lout is sized at Vin_max with the configured
    // ratio, so passing that ratio here overstated the transformer's secondary/primary ripple at lower inputs.
    const double rippleOp = AN::forward_output_ripple_ratio(Vin, turnsRatios.at(0), Vouts.at(0), d.outputs[0].diodeDrop,
                                                            fsw, d.outputs[0].outputInductance, iouts.at(0));
    const MAS::OperatingPoint aopNom = AN::analytical_two_switch_forward(Vin, Vouts, iouts, turnsRatios, fsw, Lm,
                                                             d.outputs[0].outputInductance, rippleOp, d.outputs[0].diodeDrop, d.leakageInductance);
    const double IpkPri  = AN::winding_current(aopNom, 0, "peak");   // primary peak (switch rating)
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_two_switch_forward_tas");
    const double IrmsPri = AN::winding_current(aopNom, 0, "rms");    // primary rms (switch RdsOn conduction)
    const double ImagPk  = Vin * Dn * T / Lm;                        // magnetizing reset peak (clamp-diode rating)

    // --- semiconductor stresses (two-switch forward) ---
    // Each primary switch blocks Vin_max (the clamp diodes hold the switch nodes to the rails during reset).
    // ratedVds = Vin_max / V_DERATE; RdsOn budget uses the TOTAL output power (all rails via the one primary).
    const double ratedVds = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn = cfg::rds_on_loss_fraction(d.config) * totalOutputPower / (IrmsPri * IrmsPri);
    // Clamp/reset diodes D1,D2 are REAL rectifiers: they reverse-block Vin_max and carry the reset current ImagPk.
    const double ratedVrClamp = d.inputVoltageMax / cfg::v_derate_diode(d.config);
    const auto mreq = req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn);
    auto mosfetReq = [&]() { json j = mosfet(); j["inputs"]["designRequirements"] = mreq; return j; };
    auto clampDiode = [&]() { json j = dpdoc();
        j["inputs"]["designRequirements"] = req::diode(ratedVrClamp, ImagPk / cfg::i_derate_diode(d.config), SAS::ideal_diode_drop(ImagPk)); return j; };

    // Transformer (primary + N secondaries, no demag): turnsRatios = [n0,n1,…] -> (1+N) excitations (from the solver).
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, turnsRatios, xfmrIso, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"), ceil,   // each duty-derived ratio {maximum} (abt #49)
        // lmIsMinimum: an energy-TRANSFER transformer (separate output inductor), so Lm only sets the
        // magnetizing current -- higher is always better and nothing bounds it from above. A nominal+/-10%
        // window makes the magnetic adviser GAP the core down onto it; minimum-only leaves it ungapped,
        // as PSFB/AHB-forward (abt #56/#58). The derived Lm stays the floor and drives the excitations. (ABT #1484)
        /*lmIsMinimum=*/true);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    req::set_leakage_requirement(xfmr["inputs"], std::vector<double>(turnsRatios.size(), d.leakageInductance), "maximum");
    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // forward cell: 2 switches (driven together) + 2 clamp diodes + transformer + per-output output stage.
    // Main rail (output 0) keeps its Cout in the output-filter stage; extra rails carry Cout_i in the cell.
    std::vector<json> comps{comp("Q1", mosfetReq()), comp("Q2", mosfetReq()),
                            comp("D1", clampDiode()), comp("D2", clampDiode()), comp("T1", xfmr)};
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("gate")};
    std::vector<json> conns;
    std::vector<json> gndEps{pin("Q2", "source"), pin("D1", "anode")};
    // The secondary return is its OWN node (ABT #778): one gnd_net put both sides of T1 together, so
    // the drawn isolation barrier was a fiction.
    std::vector<json> sgndEps;
    std::vector<json> priGndEps{pin("T1", "primary_end"), pin("Q2", "drain"), pin("D2", "anode")};
    // Numerical node snubber on the clamp node (pri_gnd) — REQUIRED only for the multi-output deck: the extra
    // secondaries add coupled-winding LC rings that make the ideal clamp diode D2 recovery hit "timestep too
    // small". A small node-to-gnd cap tames the dV/dt, exactly like the ACF switching-node snubber. Tagged so
    // the real-fidelity strip replaces it with the switch Coss. Single-output stays byte-identical (no snubber).
    if (nOut > 1) {
        json snb; snb["capacitor"] = json::object();
        snb["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::node_snubber_cap(d.config);
        snb["inputs"]["designRequirements"]["ratedVoltage"] = d.inputVoltageMax / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(snb);   // dV/dt convergence aid — explicitly tagged for the real-fidelity strip (ABT #96)
        comps.push_back(comp("Csn", snb));
        priGndEps.push_back(pin("Csn", "1"));
        gndEps.push_back(pin("Csn", "2"));
    }
    conns.push_back(conn("vin_net", {pin("Q1", "drain"), pin("D2", "cathode"), prt("vin")}));
    conns.push_back(conn("sw1_out", {pin("Q1", "source"), pin("D1", "cathode"), pin("T1", "primary_start")}));
    conns.push_back(conn("pri_gnd", priGndEps));

    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const std::string sfx  = (i == 0) ? std::string() : std::to_string(i + 1);
        const std::string swS  = "secondary" + std::to_string(1 + i) + "_start";
        const std::string swE  = "secondary" + std::to_string(1 + i) + "_end";
        const std::string dfwdN = "Dfwd" + sfx, dfwN = "Dfw" + sfx, loutN = "Lout" + sfx, coutN = "Cout" + sfx;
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
        // Output forward/freewheel rectifiers reverse-block Vin_max/n_i, carry ~Iout_i.
        const double ratedVrSec = (d.inputVoltageMax / leg.turnsRatio) / cfg::v_derate_diode(d.config);
        json dfwd = dpdoc(); dfwd["inputs"]["designRequirements"] = req::diode(ratedVrSec, iout_i / cfg::i_derate_diode(d.config), leg.diodeDrop);
        json dfw  = dpdoc(); dfw["inputs"]["designRequirements"]  = req::diode(ratedVrSec, iout_i / cfg::i_derate_diode(d.config), leg.diodeDrop);

        comps.push_back(comp(dfwdN.c_str(), dfwd));
        comps.push_back(comp(dfwN.c_str(), dfw));
        comps.push_back(comp(loutN.c_str(), lout));

        conns.push_back(conn(("sec_in" + sfx).c_str(),   {pin("T1", swS.c_str()), pin(dfwdN.c_str(), "anode")}));
        conns.push_back(conn(("sec_rect" + sfx).c_str(), {pin(dfwdN.c_str(), "cathode"), pin(dfwN.c_str(), "cathode"),
                                                          pin(loutN.c_str(), "primary_start")}));

        // Rail polarity (ABT #904). A NEGATIVE rail is the SAME rectifier with its two output
        // terminals relabelled: the end that would have been the rail becomes secondary ground, and
        // the winding return becomes the rail. Nothing is reversed — no diode, no winding — so the
        // sub-circuit is bit-for-bit the one that was designed and simulates exactly as well; it just
        // sits below ground instead of above it.
        const bool negativeRail = (leg.polarity < 0);
        std::vector<json> railEps, secGndEps;
        if (negativeRail) {
            railEps.push_back(pin("T1", swE.c_str()));
            railEps.push_back(pin(dfwN.c_str(), "anode"));
            secGndEps.push_back(pin(loutN.c_str(), "primary_end"));
        } else {
            railEps.push_back(pin(loutN.c_str(), "primary_end"));
            secGndEps.push_back(pin("T1", swE.c_str()));
            secGndEps.push_back(pin(dfwN.c_str(), "anode"));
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
    }
    gndEps.push_back(prt("gnd"));
    conns.push_back(conn("gnd_net", gndEps));
    sgndEps.push_back(prt("sgnd"));
    conns.push_back(conn("sgnd_net", sgndEps));
    // Q1 and Q2 switch together but have different sources (Q1 on sw1_out, Q2 on gnd); a switch is controlled by
    // its gate-to-source voltage, so each has its OWN gate net and port, driven by its own pwm stimulus (below).
    conns.push_back(conn("gate_net", {pin("Q1", "gate"), prt("gate")}));
    cports.push_back(port("gate_Q2"));
    conns.push_back(conn("gate_Q2_net", {pin("Q2", "gate"), prt("gate_Q2")}));

    json cell; cell["name"] = "two-switch-forward-cell";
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
        // Signed: the TAS states where the rail actually sits, so the assembler's synthesized
        // load and the deck's .meas see -|Vout| (same convention as flyback / cuk).
        json o; o["name"] = oname;
        o["voltage"]["nominal"] = d.outputs[i].polarity * d.outputs[i].voltage;
        o["regulation"] = "voltage";
        dreq["outputs"].push_back(o);
        json oo; oo["name"] = oname; oo["power"] = d.outputs[i].power; opDoc["outputs"].push_back(oo);
    }
    tas["inputs"]["operatingPoints"] = json::array({opDoc});

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("forwardCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("forwardCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("forwardCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("forwardCell", "sgnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("forwardCell", "vout"), sp("filter", "in")})};
    for (size_t i = 1; i < nOut; ++i) {
        const std::string g = "Vout" + std::to_string(i + 1), pt = "vout" + std::to_string(i + 1);
        iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("forwardCell", pt.c_str())}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // One stimulus per switch: Q2 repeats Q1's timing, same levels, referenced to its own source.
    auto stim = [&](const char* sw) {
        json st; st["stage"] = "forwardCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        st["waveform"]["dutyCycle"] = d.drivenDutyCycle;
        return st; };
    tas["simulation"]["stimulus"] = json::array({stim("Q1"), stim("Q2")});
    // Precharge the output rail(s) to their design voltage. From 0 V the deck spent its whole simulated
    // window in start-up (output capacitors charging through the inductors), and the extracted operating
    // point carried several times the design currents; the extractor now also verifies steady state.
    { json ics = json::array();
      for (size_t i = 0; i < nOut; ++i) {
          json ic; ic["node"] = (i == 0) ? std::string("Vout") : "Vout" + std::to_string(i + 1);
          ic["voltage"] = d.outputs[i].polarity * d.outputs[i].voltage;
          ics.push_back(ic); }
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::TWO_SWITCH_FORWARD_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
