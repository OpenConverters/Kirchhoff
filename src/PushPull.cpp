#include "PushPull.hpp"
#include "DimensionJson.hpp"
#include "CommutationLeakage.hpp"
#include "DiodeClamp.hpp"
#include "KirchhoffConfig.hpp"
#include "DutyPin.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_push_pull + excitations_processed/winding_current
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kMaxDuty = 0.48;     // MKF PushPull default (D < 0.5 strictly)
constexpr double kRippleRatio = 0.4;  // output-inductor current ripple
// Relative tolerance between a pinned maxDutyCycle and the duty a pinned turns ratio implies (absorbs the
// 2-dp rounding of a derived N and the diode-drop estimate; anything wider is a genuine contradiction).
constexpr double kDutyAgreement = 0.02;

// The centre-tapped push-pull delivers Vo + Vd = 2·D·Vin/N with a per-switch duty D, and each switch is driven longer
// than that by what the transformer's leakage costs (D/coupling + lostDuty), 0.5 at most. The lowest input is the worst.
// Throws when a turns ratio needs more, and when a pinned one and an explicitly pinned config.maxDutyCycle contradict
// each other.
void check_push_pull_duty(double N, double voPlusVd, double vinMin, double coupling, double lostDuty, bool nPinned,
                          const json& config, const std::string& which) {
    const double neededDuty = commutation::driven_duty(N * voPlusVd / (2.0 * vinMin), coupling, lostDuty);
    const auto ratio_at = [&](double duty) { return (duty - lostDuty) * coupling * 2.0 * vinMin / voPlusVd; };
    if (neededDuty > 0.5)
        throw std::invalid_argument("design_push_pull: " + which + ": turns ratio N = " + std::to_string(N) +
                                    (nPinned ? " (pinned)" : "") + " needs a per-switch duty of " +
                                    std::to_string(neededDuty) + " > 0.5 at Vin_min = " + std::to_string(vinMin) +
                                    " V, the leakage's ramp included; the maximum turns ratio is " +
                                    std::to_string(ratio_at(0.5)));
    if (nPinned && cfg::has(config, "maxDutyCycle")) {
        const double pinnedDuty = cfg::get(config, "maxDutyCycle", 0.0);
        if (std::fabs(neededDuty - pinnedDuty) > kDutyAgreement * pinnedDuty)
            throw std::invalid_argument("design_push_pull: " + which + ": pinned maxDutyCycle = " +
                                        std::to_string(pinnedDuty) + " and pinned turns ratio N = " +
                                        std::to_string(N) + " disagree: N needs a per-switch duty of " +
                                        std::to_string(neededDuty) + " at Vin_min = " + std::to_string(vinMin) +
                                        " V (the duty implies N = " + std::to_string(ratio_at(pinnedDuty)) + ")");
    }
}
} // namespace

PushPullDesign design_push_pull(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    PushPullDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    // Rail polarity (ABT #904): the design math is all on |Vout|; the sign only mirrors the
    // output side. Keep the magnitude here so every derived quantity is unchanged.
    d.outputVoltage = std::fabs(nominal(dr.at("outputs").at(0).at("voltage")));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = req::conversion_efficiency(dr);
    d.maxDutyCycle = cfg::get(d.config, "maxDutyCycle", kMaxDuty);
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

    const double iout = d.outputPower / d.outputVoltage, fsw = d.switchingFrequency, T = 1.0 / fsw;
    // Turns ratio (MKF): N = D_max * 2 * Vin_min / (Vout + Vd). Rounded to 2 dp.
    d.diodeDrop = req::rectifier_drop(d.config, d.outputPower / d.outputVoltage);  // bound rectifier diode Vf at the operating current (ABT #3480)
    // The switches are driven longer than the outputs' duty by what the transformer's leakage costs (CommutationLeakage.hpp).
    std::vector<commutation::ForwardRail> rails;
    for (size_t i = 0; i < dr.at("outputs").size(); ++i) {
        const double v = std::fabs(nominal(dr.at("outputs").at(i).at("voltage")));
        const bool stated = tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty();
        const double current = (stated ? tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>()
                                       : nominal(dr.at("outputs").at(i).at("power"))) / v;
        rails.push_back({v + req::rectifier_drop(d.config, current), current, req::provided_turns_ratio(dr, 1 + i)});
    }
    // Magnetizing inductance per half (MKF): Lm = Vin_min * tOn / Iprimary, tOn = D_max*T,
    // Iprimary = Pout / Vin_min / eff.
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        vinMin * d.maxDutyCycle * T / (d.outputPower / vinMin / d.efficiency));
    // The main output inductor a ratio leads to (sized below).
    auto filter_at = [&](double ratio) {
        return (vinMax / ratio - d.outputVoltage) * 0.5 * T * rails[0].voltage * ratio /
            vinMax / (cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * rails[0].current); };
    const double nMax = commutation::forward_ratio(d.config, rails, vinMin, d.maxDutyCycle, fsw,
        [&](double) { return d.magnetizingInductance; }, filter_at, "design_push_pull: ", 2);
    double N = std::floor(nMax * 100.0) / 100.0;   // DOWN, so that the rounding never pushes the duty past the maximum
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value, so the rest of the stage is sized around the fixed transformer. The
    // primary:secondary step-down ratio is turnsRatios[1] — index 0 is the centre-tapped primary-half
    // ratio (1.0), so read index 1 (matches the order build_push_pull_tas emits to magnetic_inputs).
    const std::optional<double> pinnedN = req::provided_turns_ratio(dr, 1);
    N = pinnedN.value_or(N);
    d.turnsRatio = N;
    // Feasibility at the worst corner (Vin_min), with the leakage this ratio's design accepts.
    const double reflected = commutation::forward_reflected_current(rails, N);
    const double leakageAtN = commutation::largest_leakage(d.config, vinMin, reflected, 2, fsw, "design_push_pull: ");
    const double coupling = commutation::coupling(leakageAtN, d.magnetizingInductance, "design_push_pull: ");
    const double lostDuty = commutation::lost_duty(leakageAtN, vinMin,
        commutation::forward_swing(rails[0].current, reflected, rails[0].voltage, N, vinMin, filter_at(N),
                                   d.magnetizingInductance, fsw, 2).toPeak, fsw);
    check_push_pull_duty(N, d.outputVoltage + d.diodeDrop, vinMin, coupling, lostDuty, pinnedN.has_value(), d.config, "output 0");
    // Output inductor (MKF, worst case = max Vin): tOn_sec = (T/2)*(Vout+Vd)*N/Vin; ΔI = ripple*Iout;
    // Lout = (Vin/N - Vout) * tOn_sec / ΔI.
    const double tOnSec = (T / 2.0) * (d.outputVoltage + d.diodeDrop) * N / vinMax;
    const double dILout = cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * iout;
    d.outputInductance = (vinMax / N - d.outputVoltage) * tOnSec / dILout;
    // Operating per-switch duty at nominal Vin: Vout = 2*D*Vin/N  ->  D = N*Vout/(2*Vin).
    d.dutyCycle = N * (d.outputVoltage + d.diodeDrop) / (2.0 * d.inputVoltage);
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;

    // Per-output legs (multi-output: N isolated center-tapped secondaries, ABT #86). Every rail sees the
    // SAME primary volt-seconds, so each turns ratio scales with its own (Vout_i+Vd_i):
    // N_i = D_max·2·Vin_min/(Vout_i+Vd_i) — each rail regulates to its own Vout at the shared max duty.
    // Rectifier/output-filter sizing repeats the main-output formulas per rail. outputs[0] reproduces the
    // scalars above byte-for-byte (a pinned turnsRatios[1+i] still overrides per rail).
    const double ripple = cfg::get(d.config, "inductorRippleRatio", kRippleRatio);
    const size_t nOut = dr.at("outputs").size();
    for (size_t i = 0; i < nOut; ++i) {
        PushPullOutputLeg leg{};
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
            leg.turnsRatio = d.turnsRatio;
            leg.diodeDrop = d.diodeDrop;      // preserve the main rail's exact scalar value
            leg.outputInductance = d.outputInductance;
        } else {
            double ni = nMax * rails[0].voltage / rails[i].voltage;
            ni = std::round(ni * 100.0) / 100.0;
            const std::optional<double> pinnedNi = req::provided_turns_ratio(dr, 1 + i);
            leg.turnsRatio = pinnedNi.value_or(ni);
            check_push_pull_duty(leg.turnsRatio, leg.voltage + leg.diodeDrop, vinMin, coupling, lostDuty, pinnedNi.has_value(), d.config,
                                 "output " + std::to_string(i));
            const double tOnSec_i = (T / 2.0) * (leg.voltage + leg.diodeDrop) * leg.turnsRatio / vinMax;
            leg.outputInductance = (vinMax / leg.turnsRatio - leg.voltage) * tOnSec_i / (ripple * iout_i);
        }
        leg.loadResistance = leg.voltage * leg.voltage / leg.power;
        d.outputs.push_back(leg);
    }
    // Output capacitors: each takes its inductor's ripple, two pulses per period, largest at Vin_max. Pinned
    // (config.outputCapacitance, one value per output): as given.
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "Push-pull");
    for (size_t i = 0; i < d.outputs.size(); ++i) {
        auto& leg = d.outputs[i];
        const double onTime = (T / 2.0) * (leg.voltage + leg.diodeDrop) * leg.turnsRatio / vinMax;
        const double dI = (vinMax / leg.turnsRatio - leg.voltage) * onTime / leg.outputInductance;
        leg.outputCapacitorCurrent = inductor_fed(dI);
        leg.outputCapacitance = pinnedCout ? (*pinnedCout)[i]
                                           : cfg::capacitance_for_ripple_current(d.config, dI, 2.0 / T, leg.voltage);
    }
    d.outputCapacitance = d.outputs[0].outputCapacitance;
    commutation::finish_forward(d, "design_push_pull: ", 2);
    // "I know the design I want" (ABT #2134): config.forcedDutyCycle drives each switch at exactly that duty;
    // the rails it delivers into the requested loads become the result (DutyPin.hpp).
    if (const auto forcedDuty = cfg::forced_duty_cycle(d.config))
        commutation::pin_forward_drive(d, *forcedDuty, [&](PushPullDesign& at, double duty) {
            duty_pin::pin_push_pull(at, duty, ripple, "Push-pull"); }, "Push-pull: ", 2);
    return d;
}

json build_push_pull_tas(const PushPullDesign& d) {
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

    const double Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency;
    const double Vin = d.inputVoltage, Dn = d.dutyCycle;

    // --- per-winding stresses from the SINGLE FHA source (the SPICE-validated analytical solver) ---
    // Two operating points: the WORST-CASE corner (Vin_min → higher per-switch duty → higher primary
    // conduction) drives the transformer/switch RATINGS; the DECLARED nominal operating point is what the
    // TAS embeds for the transformer. The output inductors Lout_i are SEPARATE magnetics (not
    // analytical_push_pull's transformer windings), so they keep their inline buck-derived stresses.
    //
    // Multi-output (ABT #86): every declared output is its OWN center-tapped secondary pair. The solver
    // takes the full {Vout_i}/{Iout_i}/{N_i} vectors (primary halves carry the summed reflected current);
    // the deck loops a rectifier + output filter per rail. Single-output reproduces the canonical deck.
    namespace AN = Kirchhoff::analytical;
    const size_t nOut = d.outputs.size();
    std::vector<double> Vouts, iouts, turnsN;
    double totalOutputPower = 0.0;
    for (const auto& leg : d.outputs) {
        Vouts.push_back(leg.voltage);
        iouts.push_back(leg.power / leg.voltage);
        turnsN.push_back(leg.turnsRatio);
        totalOutputPower += leg.power;
    }
    // The main output inductor's own ripple at an input voltage, over its mean current (as the forwards').
    const auto ripple_at = [&](double vin, double vout, double load) {
        const double volts = vout + d.diodeDrop, duty = turnsN.at(0) * volts / (2.0 * vin);
        return volts * (0.5 - duty) / (fsw * d.outputInductance * load); };
    // A pinned duty (ABT #2134) runs the nominal point open loop on the delivered rails; the Vin_min corner is
    // still rated on the REQUESTED rails (what the regulated converter carries there), and each rating takes
    // the larger of the two corners.
    std::vector<double> worstVouts = Vouts, worstIouts = iouts;
    if (d.dutyPinned)
        for (size_t i = 0; i < nOut; ++i) {
            worstVouts[i] = d.requestedVoltages[i];
            worstIouts[i] = d.requestedPowers[i] / d.requestedVoltages[i];
        }
    const MAS::OperatingPoint aopWorst = AN::analytical_push_pull(d.inputVoltageMin, worstVouts, worstIouts, turnsN, fsw,
                                            Lm, d.outputInductance, ripple_at(d.inputVoltageMin, worstVouts.at(0), worstIouts.at(0)),
                                            d.diodeDrop, d.leakageInductance);
    const MAS::OperatingPoint aopNom   = AN::analytical_push_pull(d.inputVoltage,    Vouts, iouts, turnsN, fsw,
                                            Lm, d.outputInductance, ripple_at(d.inputVoltage, Vouts.at(0), iouts.at(0)),
                                            d.diodeDrop, d.leakageInductance);
    auto rating = [&](const char* what) {
        const double worst = AN::winding_current(aopWorst, 0, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, 0, what)) : worst;
    };
    // Primary-half switch conduction (winding 0 = "Primary Half 1") from the worst-case corner.
    const double IpkPri  = rating("peak");
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_push_pull_tas");
    const double IrmsPri = rating("rms");
    // Per-switch operating duty is shared across rails (common primary); the output-inductor volt-seconds
    // (below, per rail) use it directly.
    const double D2 = std::min(1.0, 2.0 * Dn);

    // --- semiconductor stresses (push-pull, center-tapped) ---
    // Each primary switch blocks 2*Vin while the other half conducts (the rail plus the reflected opposite half), and
    // Vin plus its diode clamp's voltage at turn-off, until the other half has taken its current through the leakage
    // between the two (DiodeClamp.hpp, one clamp per switch).
    // Worst case at the max input corner: ratedVds = (Vin_max + Vclamp) / V_DERATE. RdsOn budget spans the TOTAL
    // rail power (all outputs flow through the one primary pair).
    const DiodeClamp clamp = design_diode_clamp(d.config, d.inputVoltageMax, IpkPri, totalOutputPower, fsw, 2, "build_push_pull_tas: ");
    const DiodeClampParts clampParts = diode_clamp_parts(d.config, clamp, d.inputVoltageMax + clamp.voltage, IpkPri);
    const double VdsStress = d.inputVoltageMax + clamp.voltage;
    cfg::check_maximum_drain_source_voltage(d.config, VdsStress, "build_push_pull_tas");
    const double ratedVds  = VdsStress / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = (IrmsPri > 0.0)
        ? cfg::rds_on_loss_fraction(d.config) * totalOutputPower / (IrmsPri * IrmsPri)
        : cfg::rds_on_loss_fraction(d.config) * totalOutputPower;
    const double Tsw      = 1.0 / fsw;
    auto mosfetReq = [&]() { json j = mosfet();
        j["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn); return j; };
    // Center-tapped full-wave output rectifiers Dtop_i/Dbot_i are REAL rectifiers (not FET body diodes):
    // each reverse-blocks the FULL secondary swing 2*Vin/N_i (the non-conducting diode sees both half
    // windings in series, each at Vin/N_i) and carries the inductor current during its half-cycle (~Iout_i).
    auto rectDiode = [&](double N_i, double iout_i) { json j = diode();
        const double ratedVr_i = (2.0 * d.inputVoltageMax / N_i) / cfg::v_derate_diode(d.config);
        j["inputs"]["designRequirements"] = req::diode(ratedVr_i, iout_i / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, iout_i)); return j; };

    // (2 + 2·N)-winding transformer: turnsRatios = [1 (2nd primary half), (N_i, N_i) per output].
    // Dot/terminal order mirrors MKF: Lpri_top pri_top->center_tap; Lpri_bot center_tap->pri_bot;
    // each Lsec_top_i sec_top_i->gnd; Lsec_bot_i gnd->sec_bot_i. isolationSides: both primary halves
    // "primary"; each output's pair shares its own isolation side (secondary, tertiary, …).
    // Sourced from analytical_push_pull at the nominal operating point — the FHA physics lives in ONE place.
    std::vector<double> xfmrRatios{1.0};                       // secondary1 = 2nd primary half (1:1)
    std::vector<std::string> xfmrIso{"primary", "primary"};    // PriHalf1 (implicit) + PriHalf2
    std::vector<bool> ceil{false};                             // 2nd primary half is structural 1:1 {nominal}
    for (size_t i = 0; i < nOut; ++i) {
        const std::string side = req::isolation_side(1 + i);   // out0->secondary, out1->tertiary, …
        xfmrRatios.push_back(d.outputs[i].turnsRatio);  xfmrRatios.push_back(d.outputs[i].turnsRatio);
        xfmrIso.push_back(side);                        xfmrIso.push_back(side);
        ceil.push_back(true);                           ceil.push_back(true);   // duty-derived {maximum}
    }
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, xfmrRatios, xfmrIso, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"), ceil,
        // lmIsMinimum: an energy-TRANSFER transformer (separate output inductor), so Lm only sets the
        // magnetizing current -- higher is always better and nothing bounds it from above. A nominal+/-10%
        // window makes the magnetic adviser GAP the core down onto it; minimum-only leaves it ungapped,
        // as PSFB/AHB-forward (abt #56/#58). The derived Lm stays the floor and drives the excitations. (ABT #1484)
        /*lmIsMinimum=*/true);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    { std::vector<double> leakage(xfmrRatios.size(), d.leakageInductance); leakage.at(0) = clamp.leakage;
      req::set_leakage_requirement(xfmr["inputs"], leakage, "maximum"); }
    json capd; capd["capacitor"] = json::object();      // main-rail output cap (output-filter stage)
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputs[0].outputCapacitorCurrent, d.outputs[0].voltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    // Snubber caps at the switching nodes. A push-pull's center-tapped transformer leaves the primary
    // magnetizing current without a path during the dead time between the two 180-deg phases; with an
    // IDEAL transformer (no parasitic C) the node voltage runs away and ngspice fails (timestep too
    // small). A small node-to-gnd snubber cap gives that current a finite-dV/dt path — physically real
    // in any push-pull. It is sized from the ENERGY BUDGET (snubber_cap = eps·P/(Vblock²·fsw), the
    // off-switch blocks ~2·Vin) rather than a fixed 2.2 nF: the fixed value over-sizes 7–39× at these
    // operating points and, ringing against the ideal lossless transformer, injects a load-independent
    // reactive charge that lifts Vout a few % (worst at the lowest current). The energy-budget cap is
    // still large enough to give the dead-time magnetizing current a finite-dV/dt path (decks converge),
    // while keeping the open-loop Vout on the analytical target. Overridable via config "snubberCap".
    // A secondary's capacitor counts at the primary by its turns squared: in a step-up design it is scaled to the primary's
    // own size there (ABT #4311: 108 nF on a 340 V winding was 43 uF at the 22 V primary).
    auto snub = [&](double peakVoltage, double turnsRatio = 1.0) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] =
            // Energy budget at the input range's highest blocking voltage (the smallest cap, so the budget holds at
            // every input voltage, ABT #2160); a spec without a range (Vin_max = the operating Vin) is unchanged.
            cfg::snubber_cap(d.config, totalOutputPower, 2.0 * d.inputVoltageMax, d.switchingFrequency) *
            std::min(1.0, turnsRatio * turnsRatio);
        c["inputs"]["designRequirements"]["ratedVoltage"] = peakVoltage / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c);   // dV/dt convergence aid — tagged for the real-fidelity strip (ABT #96)
        return c; };

    // Series-RC across the primary (drain-to-drain): the transformer's leakage rings against the node capacitors at every
    // turn-off and nothing in the ideal circuit damps it (ABT #79). Critical damping of the leakage between the halves,
    // with a capacitor from the same energy budget as theirs: it swings twice the input voltage, and a fixed 1 nF held
    // the winding at the input voltage long enough after each turn-off to lift the output by up to 7 % (ABT #4241). A
    // simulation aid (ABT #3975): not bought, and gone from the deck with real parts, like Csn*/Csw*.
    const double dampCapacitance = cfg::get(d.config, "leakDampC",
        cfg::snubber_cap(d.config, totalOutputPower, 2.0 * d.inputVoltageMax, d.switchingFrequency));
    auto dampR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::get(d.config, "leakDampR", 2.0 * std::sqrt(clamp.leakage / dampCapacitance));
        dr["powerRating"] = 1.0; dr["role"] = "damping"; cfg::mark_numerical_aid(c); return c; };
    auto dampC = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = dampCapacitance;
        c["inputs"]["designRequirements"]["ratedVoltage"] = VdsStress / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c); return c; };

    // Per-output filter inductor Lout_i (SEPARATE magnetic): DC-biased triangle, avg=Iout_i; sees
    // +(Vin/N_i - Vout_i) when either of the rail's diodes conducts (combined duty 2·Dn), -Vout_i otherwise.
    auto loutMag = [&](double N_i, double Vout_i, double iout_i, double Lo_i) {
        const double dILout = cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * iout_i;
        const double IpkLout = iout_i + dILout / 2.0;
        const double IrmsLout = std::sqrt(iout_i * iout_i + dILout * dILout / 12.0);
        const double vLoutOn = Vin / N_i - Vout_i;
        const double vLoutPk = std::max(std::fabs(vLoutOn), Vout_i), vLoutPkPk = Vin / N_i;
        const double vLoutRms = std::sqrt(D2 * vLoutOn * vLoutOn + (1.0 - D2) * Vout_i * Vout_i);
        json l; l["magnetic"] = json::object();
        l["inputs"] = req::magnetic_inputs(Lo_i, 0.2, /*single winding*/ {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, IpkLout, IrmsLout, iout_i, dILout, D2,
                                    vLoutPk, vLoutRms, 0.0, vLoutPkPk)});
        return l; };

    // Base components (primary side, shared): transformer + two low-side switches; per-rail rectifier +
    // output inductor (+ per-rail snubbers) are appended in the loop; primary snubbers + leakage damper last.
    std::vector<json> comps{comp("T1", xfmr), comp("Q1", mosfetReq()), comp("Q2", mosfetReq())};
    for (const char* k : {"1", "2"}) {
        const std::string sfx(k);
        comps.push_back(comp(("Dclmp" + sfx).c_str(), clampParts.diode));
        comps.push_back(comp(("Cclmp" + sfx).c_str(), clampParts.capacitor));
        comps.push_back(comp(("Rclmp" + sfx).c_str(), clampParts.resistor));
    }
    std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("gate1"), port("gate2")};
    std::vector<json> conns;
    conns.push_back(conn("vin_net", {pin("T1", "primary_end"), pin("T1", "secondary1_start"), prt("vin"),
                                    pin("Cclmp1", "2"), pin("Rclmp1", "2"), pin("Cclmp2", "2"), pin("Rclmp2", "2")}));
    conns.push_back(conn("clmp1", {pin("Dclmp1", "cathode"), pin("Cclmp1", "1"), pin("Rclmp1", "1")}));
    conns.push_back(conn("clmp2", {pin("Dclmp2", "cathode"), pin("Cclmp2", "1"), pin("Rclmp2", "1")}));
    conns.push_back(conn("pri_top", {pin("T1", "primary_start"), pin("Q1", "drain"), pin("Csn1", "1"), pin("Rdmp", "1"), pin("Dclmp1", "anode")}));
    conns.push_back(conn("pri_bot", {pin("T1", "secondary1_end"), pin("Q2", "drain"), pin("Csn2", "1"), pin("Cdmp", "2"), pin("Dclmp2", "anode")}));
    conns.push_back(conn("dmp_mid", {pin("Rdmp", "2"), pin("Cdmp", "1")}));
    std::vector<json> gndEps{pin("Q1", "source"), pin("Q2", "source")};
    // The secondary centre tap is its OWN node (ABT #778). It used to join gnd_net with the primary
    // switch sources, putting both sides of T1 on one net and making the drawn barrier a fiction.
    std::vector<json> sgndEps;

    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const double iout_i = leg.power / leg.voltage;
        const std::string sfx = (i == 0) ? std::string() : std::to_string(i + 1);   // "", "2", "3", …
        const std::string dtop = "Dtop" + sfx, dbot = "Dbot" + sfx, loutN = "Lout" + sfx;
        const std::string csnT = "Csn" + std::to_string(3 + 2 * i), csnB = "Csn" + std::to_string(4 + 2 * i);
        const std::string half1 = "secondary" + std::to_string(2 + 2 * i);  // Sec i Half 1 winding
        const std::string half2 = "secondary" + std::to_string(3 + 2 * i);  // Sec i Half 2 winding

        comps.push_back(comp(dtop.c_str(), rectDiode(leg.turnsRatio, iout_i)));
        comps.push_back(comp(dbot.c_str(), rectDiode(leg.turnsRatio, iout_i)));
        comps.push_back(comp(loutN.c_str(), loutMag(leg.turnsRatio, leg.voltage, iout_i, leg.outputInductance)));

        // secondary halves -> full-wave rectifier diodes (rail center tap = gnd) (+ snubber cap to gnd)
        conns.push_back(conn(("sec_top" + sfx).c_str(),  {pin("T1", (half1 + "_start").c_str()), pin(dtop.c_str(), "anode"), pin(csnT.c_str(), "1")}));
        conns.push_back(conn(("sec_bot" + sfx).c_str(),  {pin("T1", (half2 + "_end").c_str()),   pin(dbot.c_str(), "anode"), pin(csnB.c_str(), "1")}));
        conns.push_back(conn(("sec_rect" + sfx).c_str(), {pin(dtop.c_str(), "cathode"), pin(dbot.c_str(), "cathode"), pin(loutN.c_str(), "primary_start")}));

        comps.push_back(comp(csnT.c_str(), snub(VdsStress / leg.turnsRatio, leg.turnsRatio)));
        comps.push_back(comp(csnB.c_str(), snub(VdsStress / leg.turnsRatio, leg.turnsRatio)));

        // Rail polarity (ABT #904). A NEGATIVE rail is the SAME centre-tapped rectifier with its two
        // output terminals relabelled: the centre tap becomes the rail and the inductor's output end
        // becomes secondary ground. Nothing is reversed — no diode, no winding — so the sub-circuit is
        // bit-for-bit the one that was designed and simulates exactly as well; it just sits below
        // ground. The snubber returns stay tied to the centre tap, so they follow it either way.
        const bool negativeRail = (leg.polarity < 0);
        std::vector<json> centreTapEps{pin("T1", (half1 + "_end").c_str()),
                                       pin("T1", (half2 + "_start").c_str()),
                                       pin(csnT.c_str(), "2"), pin(csnB.c_str(), "2")};
        std::vector<json> railEps, secGndEps;
        if (negativeRail) {
            railEps = centreTapEps;
            secGndEps.push_back(pin(loutN.c_str(), "primary_end"));
        } else {
            railEps.push_back(pin(loutN.c_str(), "primary_end"));
            secGndEps = centreTapEps;
        }

        if (i == 0) {
            // The main rail's Cout lives in the output-filter stage, across (vout, sgnd).
            railEps.push_back(prt("vout"));
            conns.push_back(conn("vout_net", railEps));
        } else {
            json capi; capi["capacitor"] = json::object();
            capi["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.outputCapacitance;
            capi["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage / cfg::v_derate_capacitor(d.config);
            req::state_capacitor_current(capi["inputs"]["designRequirements"], leg.outputCapacitorCurrent, leg.voltage,
                                         cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
            const std::string coutN = "Cout" + sfx, voutP = "vout" + sfx;
            comps.push_back(comp(coutN.c_str(), capi));
            cports.push_back(port(voutP.c_str()));
            railEps.push_back(pin(coutN.c_str(), negativeRail ? "2" : "1"));
            secGndEps.push_back(pin(coutN.c_str(), negativeRail ? "1" : "2"));
            railEps.push_back(prt(voutP.c_str()));
            conns.push_back(conn((voutP + "_net").c_str(), railEps));
        }
        for (const auto& ep : secGndEps) sgndEps.push_back(ep);
    }
    // primary snubbers + drain-to-drain leakage damper (appended after the per-rail block)
    comps.push_back(comp("Csn1", snub(VdsStress)));  comps.push_back(comp("Csn2", snub(VdsStress)));
    comps.push_back(comp("Rdmp", dampR())); comps.push_back(comp("Cdmp", dampC()));
    gndEps.push_back(pin("Csn1", "2"));  gndEps.push_back(pin("Csn2", "2"));  gndEps.push_back(prt("gnd"));
    conns.push_back(conn("gnd_net", gndEps));
    sgndEps.push_back(prt("sgnd"));
    conns.push_back(conn("sgnd_net", sgndEps));
    conns.push_back(conn("gate1_net", {pin("Q1", "gate"), prt("gate1")}));
    conns.push_back(conn("gate2_net", {pin("Q2", "gate"), prt("gate2")}));

    json cell; cell["name"] = "push-pull-cell";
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
        pstage("pushPullCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("pushPullCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("pushPullCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("pushPullCell", "sgnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("pushPullCell", "vout"), sp("filter", "in")})};
    for (size_t i = 1; i < nOut; ++i) {
        const std::string g = "Vout" + std::to_string(i + 1), pt = "vout" + std::to_string(i + 1);
        iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("pushPullCell", pt.c_str())}));
    }
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Two PWM drives 180 deg apart (the interleaved push-pull switching). The stimulus targets each
    // switch's "gate" pin (exposed on ports gate1/gate2); Q2 is phase-shifted half a period.
    auto stim = [&](const char* sw, double phaseDeg) {
        json st; st["stage"] = "pushPullCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        st["waveform"]["dutyCycle"] = d.drivenDutyCycle; st["waveform"]["phase"] = phaseDeg;
        return st; };
    tas["simulation"]["stimulus"] = json::array({stim("Q1", 0.0), stim("Q2", 180.0)});
    req::finalize_control_seeds(tas, Topology::PUSH_PULL_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
