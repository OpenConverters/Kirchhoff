#include "Flyback.hpp"
#include "DimensionJson.hpp"
#include "RasConverter.hpp"
#include "CasConverter.hpp"
#include "SasConverter.hpp"
#include "MasConverter.hpp"
#include "CiasConverter.hpp"
#include "CiasCircuitConverter.hpp"
#include "LoweringRequests.hpp"
#include "ComponentRequirements.hpp"
#include "CommutationLeakage.hpp"
#include "DiodeClamp.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_flyback + excitations_processed/winding_current
#include "KirchhoffConfig.hpp"
#include "DutyPin.hpp"
#include "NgspiceRunner.hpp"   // kNgspiceMatrixSolverOption

#include <sstream>
#include <vector>
#include <stdexcept>
#include <cmath>
#include <limits>
#include <optional>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {

using nlohmann::json;

namespace {
// The tolerance the transformer's magnetizing inductance is ordered with (its designRequirements), and so the one the
// discontinuous mode must survive.
constexpr double kMagnetizingInductanceTolerance = 0.1;

double nominal(const json& j, const std::string& what) {
    try { return PEAS::resolve_dimensional_values(j); }
    catch (const std::exception&) { throw std::runtime_error("flyback design: no nominal/min/max for " + what); }
}
} // namespace

FlybackDesign design_flyback(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    FlybackDesign d{};
    d.config = cfg::object_of(tasInputs);
    // Rail polarity (ABT #904): the design math is all on |Vout|; the sign only decides how the
    // output side is wired (see FlybackOutputLeg). Read it here so a negative setpoint survives.
    const double v0Signed = nominal(dr.at("outputs").at(0).at("voltage"), "outputVoltage");
    d.outputVoltage = std::fabs(v0Signed);
    d.switchingFrequency = nominal(dr.at("switchingFrequency"), "switchingFrequency");
    d.efficiency = req::conversion_efficiency(dr);

    // operating point (Vin, Pout): prefer operatingPoints[0], else designRequirements.
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty()) {
        const json& op = tasInputs.at("operatingPoints").at(0);
        d.inputVoltage = op.at("inputVoltage").get<double>();
        d.outputPower = op.at("outputs").at(0).at("power").get<double>();
    } else {
        d.inputVoltage = nominal(dr.at("inputVoltage"), "inputVoltage");
        d.outputPower = nominal(dr.at("outputs").at(0).at("power"), "outputPower");
    }

    // Minimum input voltage drives the turns ratio + inductance sizing (MKF semantics).
    const json& iv = dr.at("inputVoltage");
    const double vinMin = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    const double vinMax = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    d.inputVoltageMin = vinMin;
    d.inputVoltageMax = vinMax;
    d.isolationVoltage = req::isolation_voltage(dr).value_or(0.0);   // 0: none stated

    // Total delivered power across all output rails (multi-output, ABT #86): the magnetizing inductance
    // and the primary current must store/carry the SUM of the rails, not just output 0. Single output ->
    // totalOutputPower == d.outputPower, so every value below stays byte-identical.
    auto output_power_i = [&](size_t i) -> double {
        if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty())
            return tasInputs.at("operatingPoints").at(0).at("outputs").at(i).at("power").get<double>();
        return nominal(dr.at("outputs").at(i).at("power"), "outputPower");
    };
    const size_t nOut = dr.at("outputs").size();
    double totalOutputPower = 0.0;
    for (size_t i = 0; i < nOut; ++i) totalOutputPower += output_power_i(i);

    // --- CCM design — faithful port of MKF Flyback::process_design_requirements()
    // (maximumDutyCycle branch, single output, no drain-source-voltage limit; Vd=0). ---
    // Design knobs, overridable from config like the forward family's (defaults = MKF Flyback's
    // currentRippleRatio 0.4 / maximumDutyCycle 0.5, so an absent key is byte-identical).
    const double rippleRatio  = cfg::get(d.config, "inductorRippleRatio", 0.4);
    const double maxDutyCycle = cfg::get(d.config, "maxDutyCycle", 0.5);
    if (!(rippleRatio > 0))
        throw std::invalid_argument("design_flyback: config.inductorRippleRatio must be > 0");
    if (!(maxDutyCycle > 0 && maxDutyCycle < 1))
        throw std::invalid_argument("design_flyback: config.maxDutyCycle must be in (0, 1)");

    const double Pin = d.outputPower / d.efficiency;
    const double maxEffectiveLoadCurrent = d.outputPower / d.outputVoltage;        // (η=1 numerator)
    const double averageInputCurrent = Pin / vinMin;
    const double maxEffectiveLoadCurrentReflected =
        averageInputCurrent * (1.0 - maxDutyCycle) / maxDutyCycle;
    double n = maxEffectiveLoadCurrent / maxEffectiveLoadCurrentReflected;
    n = std::round(n * 100.0) / 100.0;   // MKF roundFloat(turnsRatio, 2)
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    // Everything below uses n: the duty, the reflected voltage and the inductance belong to the ratio that is wound.
    const auto pinnedRatio = req::provided_turns_ratio(dr, 0);
    if (pinnedRatio) n = *pinnedRatio;
    d.turnsRatio = n;
    // Steady-state CCM duty at the nominal operating Vin (the open-loop PWM duty). The secondary must
    // produce Vout+Vd so the output AFTER the rectifier drop is the spec'd Vout:
    //   Vout+Vd = Vin·D / (n·(1-D))  ->  D = n·(Vout+Vd) / (Vin + n·(Vout+Vd)).
    d.diodeDrop = req::rectifier_drop(d.config, d.outputPower / d.outputVoltage);  // bound rectifier diode Vf at the operating current (ABT #3480)
    const double Vor = n * (d.outputVoltage + d.diodeDrop);
    d.dutyCycle = Vor / (d.inputVoltage + Vor);

    // Magnetizing inductance sized at the maximum duty / minimum Vin corner (MKF). The secondary ramp
    // (and hence Lm) is sized from the TOTAL rail power so the primary stores enough energy for every
    // output (single output -> totalOutputPower == d.outputPower, so this is byte-identical).
    // A derived ratio puts maxDutyCycle at Vin_min; a pinned one puts its own duty there.
    const double dutyAtMinimumInput = pinnedRatio ? Vor / (vinMin + Vor) : maxDutyCycle;
    const double centerSecondaryRamp = (totalOutputPower / d.outputVoltage) / (1.0 - dutyAtMinimumInput);
    const double centerPrimaryRamp   = centerSecondaryRamp / n;
    const double tOn = dutyAtMinimumInput / d.switchingFrequency;
    const double voltsSeconds = vinMin * tOn;
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        voltsSeconds / rippleRatio / centerPrimaryRamp);

    // Conduction mode (ABT #80), config.mode. CCM (default) keeps the ripple-sized inductance above. The other three
    // hold over the WHOLE input range (ABT #3881), at full load, with the power of every rail:
    //   dcm - fixed frequency. The boundary inductance is smallest at Vin_min, so L is sized there: the largest one
    //         for which a transformer at the top of its inductance tolerance still reaches zero current each cycle.
    //   bcm - the switch turns on when the magnetizing current reaches zero, so L is fixed and the FREQUENCY follows
    //         the input voltage: the declared one at the operating point, lower at Vin_min, higher at Vin_max.
    //   qrm - bcm plus a first-valley idle t_v = pi*sqrt(Lm*Cr) (Lm rings on the drain-node capacitance Cr).
    // config.minimumSwitchingFrequency (bcm, qrm; ABT #3882): the frequency never falls below it; if it would at
    // Vin_min, L is reduced until it does not, and the frequency at the operating point ends above the declared one.
    // A pinned inductance wins over the sizing; bcm and qrm then run at the frequency IT gives, not the declared one.
    const std::string mode = cfg::get_str(d.config, "mode", "ccm");
    if (mode != "ccm" && mode != "dcm" && mode != "bcm" && mode != "qrm")
        throw std::runtime_error("design_flyback: unknown conduction mode '" + mode +
                                 "' (flyback modes: ccm, dcm, bcm, qrm)");
    d.mode = mode;
    d.resonantCapacitance = 0.0;
    d.valleyDeadTime = 0.0;
    const bool variableFrequency = (mode == "bcm" || mode == "qrm");
    const auto pinnedInductance = req::provided_inductance(dr);
    const double totalPin = totalOutputPower / d.efficiency;
    // CCM-DCM boundary (critical) inductance (Basso 2nd ed. p.747), the formula analytical_flyback uses.
    const double auxV = d.turnsRatio * (d.outputVoltage + d.diodeDrop);   // the ratio in use, pinned or derived
    auto criticalInductance = [&](double vin, double fsw) {
        return d.efficiency * vin * vin * auxV * auxV
               / (2.0 * totalOutputPower * fsw * (vin + auxV) * (auxV + d.efficiency * vin));
    };
    if (mode != "ccm" && !(totalOutputPower > 0.0))
        throw std::invalid_argument("design_flyback: mode '" + mode + "' is sized at full load; the output power must be > 0");
    // Quasi-resonant (first valley) cycle at an input voltage and a frequency:
    //     T = t_on + t_reset + t_v,   t_reset = Vin*t_on/Vor      (volt-second balance)
    // with full energy transfer per cycle:
    //     Pin = 1/2*Lm*Ipk^2*fsw,  Ipk = Vin*t_on/Lm   =>   Lm = Vin^2*t_on^2/(2*Pin*T).
    // Substituting Lm into t_v makes t_v proportional to t_on, so t_on solves in closed form:
    //     t_on = T / (1 + Vin/Vor + pi*Vin*sqrt(Cr/(2*Pin*T))).
    const double Cr = (mode == "qrm") ? cfg::qr_resonant_cap(d.config) : 0.0;
    auto valleyInductance = [&](double vin, double fsw) {
        const double T = 1.0 / fsw;
        const double tOn = T / (1.0 + vin / auxV + M_PI * vin * std::sqrt(Cr / (2.0 * totalPin * T)));
        return vin * vin * tOn * tOn / (2.0 * totalPin * T);
    };
    auto boundaryInductance = [&](double vin, double fsw) {
        return (mode == "qrm") ? valleyInductance(vin, fsw) : criticalInductance(vin, fsw);
    };
    // The inverse: the frequency a bcm / qrm flyback with inductance L runs at.
    auto boundaryFrequency = [&](double vin, double L) {
        // The boundary inductance is proportional to 1/fsw. (A hair below it, so analytical_flyback's L < critical
        // test puts every input voltage on the same side whatever the rounding.)
        if (mode == "bcm") return criticalInductance(vin, 1.0) / L * (1.0 - 1e-9);
        // b*t_on^2 = T = a*t_on + t_v
        const double a = 1.0 + vin / auxV, b = vin * vin / (2.0 * totalPin * L), tv = M_PI * std::sqrt(L * Cr);
        const double tOn = (a + std::sqrt(a * a + 4.0 * b * tv)) / (2.0 * b);
        return 1.0 / (b * tOn * tOn);
    };

    std::optional<double> minimumFrequency;
    if (cfg::has(d.config, "minimumSwitchingFrequency")) {
        if (!cfg::at(d.config, "minimumSwitchingFrequency").is_number())
            throw std::invalid_argument("design_flyback: config.minimumSwitchingFrequency must be a number (Hz)");
        minimumFrequency = cfg::at(d.config, "minimumSwitchingFrequency").get<double>();
        if (!(*minimumFrequency > 0.0))
            throw std::invalid_argument("design_flyback: config.minimumSwitchingFrequency must be > 0");
        if (!variableFrequency)
            throw std::invalid_argument("Minimum Switching Frequency: a '" + mode + "' flyback runs at one fixed "
                                        "frequency. Use it with the boundary or the quasi-resonant mode.");
        if (!pinnedInductance && !(*minimumFrequency <= d.switchingFrequency))
            throw std::invalid_argument("Minimum Switching Frequency: " + std::to_string(*minimumFrequency) +
                                        " Hz is above the Switching Frequency, " +
                                        std::to_string(d.switchingFrequency) + " Hz.");
    }

    if (mode == "dcm") {
        if (!pinnedInductance)
            d.magnetizingInductance = criticalInductance(vinMin, d.switchingFrequency) / (1.0 + kMagnetizingInductanceTolerance);
    } else if (variableFrequency) {
        bool declaredFrequencyHolds = false;
        if (!pinnedInductance) {
            d.magnetizingInductance = boundaryInductance(d.inputVoltage, d.switchingFrequency);
            declaredFrequencyHolds = true;
            if (minimumFrequency) {
                const double limit = boundaryInductance(vinMin, *minimumFrequency);
                if (limit < d.magnetizingInductance) {
                    d.magnetizingInductance = limit;
                    declaredFrequencyHolds = false;
                }
            }
        }
        if (!declaredFrequencyHolds) d.switchingFrequency = boundaryFrequency(d.inputVoltage, d.magnetizingInductance);
        if (mode == "qrm") {
            d.resonantCapacitance = Cr;
            d.valleyDeadTime      = M_PI * std::sqrt(d.magnetizingInductance * Cr);
        }
    }
    d.switchingFrequencyAtMinimumInput = variableFrequency ? boundaryFrequency(vinMin, d.magnetizingInductance) : d.switchingFrequency;
    d.switchingFrequencyAtMaximumInput = variableFrequency ? boundaryFrequency(vinMax, d.magnetizingInductance) : d.switchingFrequency;
    if (minimumFrequency && pinnedInductance && d.switchingFrequencyAtMinimumInput < *minimumFrequency * (1.0 - 1e-6))
        throw std::invalid_argument("Minimum Switching Frequency: with the given inductance the frequency falls to " +
                                    std::to_string(d.switchingFrequencyAtMinimumInput) + " Hz at the minimum input "
                                    "voltage. Lower the inductance or the Minimum Switching Frequency.");

    // Duty: DCM/BCM/QRM follow the energy balance D = sqrt(2*Pin*L*fsw)/Vin; CCM keeps the voltage-ratio duty above.
    // (For QRM this lands exactly on t_on/T of the cycle above, by construction.)
    auto energyDuty = [&](double vin, double fsw) {
        return std::sqrt(2.0 * totalPin * d.magnetizingInductance * fsw) / vin;
    };
    const auto forcedDuty = cfg::forced_duty_cycle(d.config);
    if (mode != "ccm") {
        // A pinned inductance above the boundary runs in continuous conduction, where the energy-balance duty does
        // not hold. (With a pinned duty the regime is checked at that duty, below.)
        if (mode == "dcm" && !forcedDuty) {
            const double limit = criticalInductance(vinMin, d.switchingFrequency);
            if (!(d.magnetizingInductance <= limit * (1.0 + 1e-9)))
                throw std::invalid_argument("Magnetizing Inductance: " + std::to_string(d.magnetizingInductance * 1e6) +
                                            " uH leaves discontinuous conduction at the minimum input voltage, where "
                                            "it must stay below " + std::to_string(limit * 1e6) + " uH. Lower the "
                                            "inductance or choose the continuous mode.");
        }
        const double dEnergy = energyDuty(d.inputVoltage, d.switchingFrequency);
        if (!(dEnergy > 0.0 && dEnergy < 0.99))
            throw std::runtime_error("design_flyback: " + mode + " duty out of range (" +
                                     std::to_string(dEnergy) + ") at this operating point");
        d.dutyCycle = dEnergy;
    }

    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;
    const double iout = d.outputPower / d.outputVoltage;
    // One design over the whole input range (ABT #2160): the output capacitors hold the 1 % ripple at the
    // range's worst corner, the largest duty, i.e. Vin_min — the same duty law as the operating point above,
    // evaluated at Vin_min. A spec without a range (Vin_min = the operating Vin) gives the operating duty.
    // CCM: the capacitor carries the load while the switch conducts. DCM/BCM/QRM: the rectifier current is a triangle
    // from Ips to zero in t_reset, and the capacitor stores the part above the load current, (Ips - Io)^2*t_reset/(2*Ips),
    // Ips = 2*Io*T/t_reset  ->  Io*T*(1 - t_reset/(2*T))^2; largest at Vin_min, where the period is longest.
    const double fswWorst = d.switchingFrequencyAtMinimumInput;
    const double worstDuty = (mode == "ccm") ? Vor / (vinMin + Vor) : energyDuty(vinMin, fswWorst);
    const double chargeFraction = (mode == "ccm") ? worstDuty : std::pow(1.0 - 0.5 * worstDuty * vinMin / auxV, 2);
    d.outputCapacitance = iout * chargeFraction / (fswWorst * cfg::output_ripple_fraction(d.config) * d.outputVoltage);

    // Per-output legs (multi-output: N isolated secondaries, ABT #86). All secondaries see the same
    // magnetizing flux at the shared duty, so each rail's ratio n_i = Np/Ns_i is scaled so that the
    // reflected voltage n_i·(Vout_i+Vd_i) equals the main rail's Vor = n_0·(Vout_0+Vd_0). Higher-voltage
    // rails therefore get a SMALLER n_i. outputs[0] reproduces the scalars above byte-for-byte.
    const double Vor0 = d.turnsRatio * (d.outputVoltage + d.diodeDrop);
    for (size_t i = 0; i < nOut; ++i) {
        FlybackOutputLeg leg{};
        const double vSigned = nominal(dr.at("outputs").at(i).at("voltage"), "outputVoltage");
        leg.voltage  = std::fabs(vSigned);
        leg.polarity = (vSigned < 0) ? -1 : 1;
        leg.power   = output_power_i(i);
        const double iout_i = leg.power / leg.voltage;
        leg.diodeDrop = req::rectifier_drop(d.config, iout_i);
        if (i == 0) {
            leg.turnsRatio = d.turnsRatio;
            leg.diodeDrop  = d.diodeDrop;            // preserve the main rail's exact scalar value
            leg.outputCapacitance = d.outputCapacitance;
        } else {
            double ni = Vor0 / (leg.voltage + leg.diodeDrop);
            ni = std::round(ni * 100.0) / 100.0;
            leg.turnsRatio = req::provided_turns_ratio(dr, i).value_or(ni);
            leg.outputCapacitance = iout_i * chargeFraction / (fswWorst * cfg::output_ripple_fraction(d.config) * leg.voltage);
        }
        leg.loadResistance = leg.voltage * leg.voltage / leg.power;
        d.outputs.push_back(leg);
    }
    // Pinned output capacitors (config.outputCapacitance, one value per output): the design call's values, so an
    // evaluation at another input voltage keeps them (ABT #2160).
    if (const auto pinned = cfg::pinned_parts_per_output(d.config, "outputCapacitance", d.outputs.size(), "Flyback")) {
        for (size_t i = 0; i < d.outputs.size(); ++i) d.outputs[i].outputCapacitance = (*pinned)[i];
        d.outputCapacitance = d.outputs[0].outputCapacitance;
    }
    // Input capacitor: it gives what the switch draws above the converter's mean input current, most at Vin_min. The
    // switch current ramps by dI around Iin/D: while it stays above Iin the charge is Iin*(1 - D)*T, otherwise the part of
    // the ramp above it, (Ipeak - Iin)^2*t_on/(2*dI). 5 % of Vin_min by default (TI SLUA535 eq. 62).
    {
        double totalPower = 0.0;
        for (const auto& leg : d.outputs) totalPower += leg.power;
        const double iin = totalPower / (d.efficiency * vinMin), onTime = worstDuty / fswWorst;
        const double ramp = vinMin * onTime / d.magnetizingInductance;
        const double peak = iin / worstDuty + 0.5 * ramp;
        const double charge = (peak - ramp >= iin) ? iin * (1.0 - worstDuty) / fswWorst
                                                   : (peak - iin) * (peak - iin) * onTime / (2.0 * ramp);
        d.inputCapacitance = cfg::pinned_part(d.config, "inputCapacitance", "design_flyback")
            .value_or(cfg::capacitance_for_charge(d.config, "inputRippleFraction", 0.05, charge, vinMin, "design_flyback"));
    }
    // "I know the design I want" (ABT #2134): config.forcedDutyCycle drives the switch at exactly that duty;
    // the rails it delivers into the requested loads become the result (DutyPin.hpp). A boundary or quasi-resonant
    // flyback has no free duty: its on-time ends where the zero crossing or the valley puts the next turn-on.
    if (forcedDuty) {
        if (variableFrequency)
            throw std::invalid_argument(std::string("Duty Cycle: a ") + (mode == "qrm" ? "quasi-resonant" : "boundary") +
                                        " flyback sets its own on-time (it turns on at the " +
                                        (mode == "qrm" ? "first valley" : "zero crossing of the magnetizing current") +
                                        "), so its duty cannot be pinned. Choose another mode or leave the Duty Cycle empty.");
        duty_pin::pin_flyback(d, *forcedDuty, "Flyback");
        // On the rails that duty delivers, the magnetizing current must still reset within the off-time.
        const double vorDelivered = d.turnsRatio * (d.outputVoltage + d.diodeDrop);
        if (mode == "dcm" && !(d.dutyCycle * (1.0 + d.inputVoltage / vorDelivered) <= 1.0 + 1e-6))
            throw std::invalid_argument("Duty Cycle: with this inductance a duty of " + std::to_string(*forcedDuty) +
                                        " runs in continuous conduction. Lower the inductance or the Duty Cycle, or "
                                        "choose the continuous mode.");
    }
    return d;
}

namespace {
// Pull the single atom out of a to_cias leaf and rename it.
json atom(const json& leaf, const std::string& name) {
    json a = leaf.at("components").at(0);
    a["name"] = name;
    return a;
}
json pe(const std::string& c, const std::string& p) { json e; e["component"] = c; e["pin"] = p; return e; }
json po(const std::string& p) { json e; e["port"] = p; return e; }
json net(const std::string& name, std::vector<json> eps) {
    json n; n["name"] = name; n["endpoints"] = eps; return n;
}
} // namespace

json build_flyback_brick(const FlybackDesign& d, const PEAS::Fidelity& f) {
    // --- ideal/real atoms via the per-family to_cias generators ---
    // The lowering requests (LoweringRequests.hpp): the design's switching frequency for the capacitors. No analysis
    // junction temperature is stated: the brick's semiconductors are ideal seeds, which SAS lowers without one, and
    // SAS refuses a DATASHEET fidelity here (JunctionTemperatureNotStated).
    LoweringConditions lowering;
    lowering.switchingFrequency = d.switchingFrequency;
    lowering.switchingFrequencySource = "FlybackDesign.switchingFrequency";
    // The bare MOSFET seed states what req::mosfet states for every builder switch (SAS designRequirements): its
    // channel and the design values it is simulated with (SAS refuses a seed stating neither; there is no ideal-switch
    // default). The ratings req::mosfet also writes come from build_flyback_tas's stress analysis, which this brick
    // does not run; SAS does not read them to lower a seed, so none are stated here.
    json mosfetDoc; mosfetDoc["semiconductor"]["mosfet"] = json::object();
    {
        json& dr = mosfetDoc["inputs"]["designRequirements"];
        dr["deviceType"] = "mosfet";
        dr["channel"] = "nChannel";
        dr["role"] = "mainSwitch";
        dr["onResistance"] = req::kIdealSwitchOnResistance;
        dr["gateThresholdVoltage"] = req::kIdealSwitchGateThreshold;
    }
    json Q1 = atom(SAS::sas_to_cias(mosfetDoc, f, sas_request(lowering)), "Q1");

    json diodeDoc; diodeDoc["semiconductor"]["diode"] = json::object();
    json D1 = atom(SAS::sas_to_cias(diodeDoc, f, sas_request(lowering)), "D1");

    json magDoc; magDoc["magnetic"] = json::object();
    magDoc["inputs"]["designRequirements"]["magnetizingInductance"]["nominal"] = d.magnetizingInductance;
    json ratios = json::array(); { json r; r["nominal"] = d.turnsRatio; ratios.push_back(r); }
    magDoc["inputs"]["designRequirements"]["turnsRatios"] = ratios;
    json T1 = atom(MAS::mas_to_cias(magDoc, f), "T1");

    auto capDoc = [](double c, double v) {
        json j; j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = v; return j;
    };
    json Cin  = atom(CAS::cas_to_cias(capDoc(d.inputCapacitance,  d.inputVoltage * 2), f,
                                      cas_request(lowering, "Cin")), "Cin");
    json Cout = atom(CAS::cas_to_cias(capDoc(d.outputCapacitance, d.outputVoltage * 2), f,
                                      cas_request(lowering, "Cout")), "Cout");

    json rDoc;
    rDoc["inputs"]["designRequirements"]["deviceType"] = "resistor";
    rDoc["inputs"]["designRequirements"]["resistance"]["nominal"] = d.loadResistance;
    rDoc["inputs"]["designRequirements"]["powerRating"] = d.outputPower;
    json Rload = atom(RAS::ras_to_cias(rDoc, f), "Rload");

    // --- wire the flyback (secondary return tied to node 0 for the sim; isolation = later phase) ---
    // Dot convention: L*_pri primary_start->primary_end, L*_sec secondary1_start->secondary1_end, K>0.
    // Flyback: diode conducts during OFF, so the anode is the non-dot end (secondary1_end).
    json components = json::array();
    for (auto& c : {Q1, T1, D1, Cin, Cout, Rload}) components.push_back(c);

    json connections = json::array();
    connections.push_back(net("VIN",   { pe("T1", "primary_start"), pe("Cin", "1"), po("VIN") }));
    connections.push_back(net("DRAIN", { pe("T1", "primary_end"),   pe("Q1", "drain") }));
    connections.push_back(net("GATE",  { pe("Q1", "gate"), po("GATE") }));
    connections.push_back(net("0",     { pe("Q1", "source"), pe("Cin", "2"),
                                         pe("T1", "secondary1_start"),
                                         pe("Cout", "2"), pe("Rload", "2") }));
    // QRM: real drain-source resonant capacitor so the deck's drain rings after diode cutoff and
    // turn-on lands in the first valley (see build_flyback_tas for the sizing rationale).
    if (d.resonantCapacitance > 0.0) {
        const double vdsStress = d.inputVoltageMax + d.turnsRatio * d.outputVoltage;
        components.push_back(atom(CAS::cas_to_cias(capDoc(d.resonantCapacitance,
                                                          vdsStress / cfg::v_derate_capacitor(d.config)), f,
                                                  cas_request(lowering, "Cres")),
                                  "Cres"));
        connections.at(1)["endpoints"].push_back(pe("Cres", "1"));   // DRAIN
        connections.at(3)["endpoints"].push_back(pe("Cres", "2"));   // 0
    }
    connections.push_back(net("SEC",   { pe("T1", "secondary1_end"), pe("D1", "anode") }));
    connections.push_back(net("VOUT",  { pe("D1", "cathode"), pe("Cout", "1"),
                                         pe("Rload", "1"), po("VOUT") }));

    json ports = json::array();
    for (auto p : {"VIN", "GATE", "VOUT"}) ports.push_back(json{{"name", p}});

    json brick;
    brick["name"] = "flyback";
    brick["ports"] = ports;
    brick["components"] = components;
    brick["connections"] = connections;
    return brick;
}

std::string emit_flyback_ngspice(const FlybackDesign& d, const PEAS::Fidelity& f) {
    json brick = build_flyback_brick(d, f);
    CIAS::CiasCircuit circ = CIAS::CiasCircuit::from_json(brick);
    std::string cards = CIAS::CiasToNgspiceConverter().to_cards(circ);

    const double period = 1.0 / d.switchingFrequency;
    const double ton = d.dutyCycle * period;
    const double tstep = period / 200.0;
    const double tstop = 600.0 * period;  // settle (RC ~ Rload*Cout)
    const double measFrom = tstop - 50.0 * period;

    std::ostringstream os;
    os.precision(10);
    os << "* Kirchhoff flyback (" << (f.is_ideal() ? "ideal" : "real") << ") "
       << d.inputVoltage << "V -> " << d.outputVoltage << "V / " << d.outputPower << "W\n";
    os << "* designed: n=" << d.turnsRatio << " D=" << d.dutyCycle
       << " Lp=" << d.magnetizingInductance << " Rload=" << d.loadResistance
       << " Cout=" << d.outputCapacitance << "\n";
    os << cards;
    os << "Vin VIN 0 DC " << d.inputVoltage << "\n";
    os << "Vgate GATE 0 PULSE(0 5 0 1n 1n " << ton << " " << period << ")\n";
    os << ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear " << kNgspiceMatrixSolverOption << "\n";
    os << ".tran " << tstep << " " << tstop << " 0 " << tstep << "\n";
    os << ".control\n";
    os << "run\n";
    os << "meas tran vout AVG v(VOUT) from=" << measFrom << " to=" << tstop << "\n";
    os << "meas tran vout_pp PP v(VOUT) from=" << measFrom << " to=" << tstop << "\n";
    os << "meas tran iin AVG i(Vin) from=" << measFrom << " to=" << tstop << "\n";
    os << "print vout vout_pp iin\n";
    os << ".endc\n";
    os << ".end\n";
    return os.str();
}

json build_flyback_tas(const FlybackDesign& d) {
    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) {
        json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };

    // --- per-component stresses from the SINGLE FHA source (the SPICE-validated analytical solver) ---
    // Worst-case corner (Vin_min) drives the ratings; the declared nominal OP is what the TAS embeds
    // (which also fixes a latent inconsistency: the old code mixed worst-case currents with nominal
    // voltages in the embedded excitation). analytical_flyback carries the DCM secondary correction.
    namespace AN = Kirchhoff::analytical;
    const double n = d.turnsRatio, fsw = d.switchingFrequency, T = 1.0 / fsw, Lm = d.magnetizingInductance;
    const size_t nOut = d.outputs.size();

    // Per-output vectors for the multi-secondary FHA solver (ABT #86). Single output -> {Vout}/{Iout}/{n}
    // and isoSides {primary,secondary} exactly as before, so the single-output TAS stays byte-identical.
    std::vector<double> Vouts, iouts, ratios;
    std::vector<std::string> isoSides{"primary"};
    double totalOutputPower = 0.0;
    for (const auto& leg : d.outputs) {
        Vouts.push_back(leg.voltage);
        iouts.push_back(leg.power / leg.voltage);
        ratios.push_back(leg.turnsRatio);
        isoSides.push_back(req::isolation_side(isoSides.size()));   // sec0->secondary, sec1->tertiary, …
        totalOutputPower += leg.power;
    }
    const double Pin = totalOutputPower / d.efficiency;
    const double IinMin = Pin / d.inputVoltageMin;
    // The design's rectifier drop is passed through (NOT 0) so the solver's reflected voltage Vor —
    // and with it the reset/idle split (t_reset = Vin·t_on/Vor) — matches the deck's DIDEAL diode:
    // the QR valley arc then spans exactly the designed half resonant period t_v = π·√(Lm·Cres).
    // (QRM: d.resonantCapacitance > 0 renders the valley arc + magnetizing ring on the idle tail; at the
    // worst corner Vin_min the converter runs deeper into conduction, the idle vanishes and the ring with it.)
    const double rippleNaN = std::numeric_limits<double>::quiet_NaN();
    // A pinned duty (ABT #2134) runs the nominal point open loop on the delivered rails; the Vin_min corner is
    // still rated on the REQUESTED rails (what the regulated converter carries there), and each rating takes
    // the larger of the two corners.
    std::vector<double> worstVouts = Vouts, worstIouts = iouts;
    if (d.dutyPinned)
        for (size_t i = 0; i < nOut; ++i) {
            worstVouts[i] = d.requestedVoltages[i];
            worstIouts[i] = d.requestedPowers[i] / d.requestedVoltages[i];
        }
    const MAS::OperatingPoint aopWorst = AN::analytical_flyback(d.inputVoltageMin, worstVouts, worstIouts,
                                                               ratios, d.switchingFrequencyAtMinimumInput, Lm, d.diodeDrop, d.efficiency,
                                                               rippleNaN, d.resonantCapacitance);
    const MAS::OperatingPoint aopNom   = AN::analytical_flyback(d.inputVoltage,    Vouts, iouts,
                                                               ratios, fsw, Lm, d.diodeDrop, d.efficiency,
                                                               rippleNaN, d.resonantCapacitance);
    auto rating = [&](size_t winding, const char* what) {
        const double worst = AN::winding_current(aopWorst, winding, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, winding, what)) : worst;
    };
    const double IpkPri  = rating(0, "peak");
    const double IrmsPri = rating(0, "rms");

    // Primary-switch stresses (the one switch carries every rail's reflected power). VOLTAGES at Vin_max;
    // the reflected voltage n_i·(Vout_i+Vd_i) is the shared Vor, so the main-rail term sizes the drain.
    // Pinned duty (ABT #2134): the reflected voltage of whichever main rail is higher, requested or delivered.
    const double Vreflected = n * ((d.dutyPinned ? std::max(d.outputVoltage, d.requestedVoltages[0]) : d.outputVoltage) + d.diodeDrop);
    // The diode clamp takes the leakage's energy at every turn-off; the switch blocks the input plus the clamp's voltage.
    // Ipk^2*fs is largest at the lowest input, where the current rating is taken too.
    const DiodeClamp clamp = design_diode_clamp(d.config, Vreflected, IpkPri, totalOutputPower,
                                                d.dutyPinned ? fsw : d.switchingFrequencyAtMinimumInput, 1, "build_flyback_tas: ");
    const DiodeClampParts clampParts = diode_clamp_parts(d.config, clamp, d.inputVoltageMax + clamp.voltage, IpkPri);
    const double VdsStress = d.inputVoltageMax + clamp.voltage;
    cfg::check_maximum_drain_source_voltage(d.config, VdsStress, "build_flyback_tas");
    const double ratedVds  = VdsStress / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * totalOutputPower / (IrmsPri * IrmsPri);   // <=1% of total Pout conduction
    const double IcinRms   = std::sqrt(std::max(0.0, IrmsPri * IrmsPri - IinMin * IinMin));

    // --- component PEAS docs: discriminator + detailed inputs.designRequirements ---
    json mosfet; mosfet["semiconductor"]["mosfet"] = json::object();
    mosfet["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn);

    std::optional<double> isoV = d.isolationVoltage > 0 ? std::optional<double>(d.isolationVoltage) : std::nullopt;

    json mag; mag["magnetic"] = json::object();
    mag["inputs"] = req::magnetic_inputs(Lm, kMagnetizingInductanceTolerance, ratios, isoSides,
                                         isoV, 25.0, AN::excitations_processed(aopNom, "T1"), {}, false, d.config);
    req::set_leakage_requirement(mag["inputs"], std::vector<double>(ratios.size(), clamp.leakage), "maximum");

    json capCin; capCin["capacitor"] = json::object();
    capCin["inputs"]["designRequirements"] = req::capacitor(
        d.inputCapacitance, d.inputVoltageMax / cfg::v_derate_capacitor(d.config), IcinRms,
        cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION) * d.inputVoltage / IpkPri,
        "inputFilter");
    // Numerical node cap (ABT #96): with ideal parts nothing but the clamp loads the drain, and once the leakage has run
    // down it would ring against no capacitance at all. Real parts bring their own, so it is not bought.
    json nodeCap; nodeCap["capacitor"] = json::object();
    nodeCap["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::snubber_cap(d.config, totalOutputPower, VdsStress, fsw);
    nodeCap["inputs"]["designRequirements"]["ratedVoltage"] = VdsStress / cfg::v_derate_capacitor(d.config);
    cfg::mark_numerical_aid(nodeCap);

    // --- stage bricks ---
    json inv; inv["name"] = "primary-switch";
    inv["ports"] = json::array({port("dc+"), port("sw"), port("gate"), port("dc-")});
    inv["components"] = json::array({comp("Q1", mosfet), comp("Cin", capCin),
                                     comp("Dclmp", clampParts.diode), comp("Cclmp", clampParts.capacitor),
                                     comp("Rclmp", clampParts.resistor), comp("Csn1", nodeCap)});
    inv["connections"] = json::array({
        conn("dc_pos", {pin("Cin", "1"), pin("Cclmp", "2"), pin("Rclmp", "2"), prt("dc+")}),
        conn("sw",     {pin("Q1", "drain"), pin("Dclmp", "anode"), pin("Csn1", "1"), prt("sw")}),
        conn("clmp",   {pin("Dclmp", "cathode"), pin("Cclmp", "1"), pin("Rclmp", "1")}),
        conn("gate",   {pin("Q1", "gate"), prt("gate")}),
        conn("dc_neg", {pin("Q1", "source"), pin("Cin", "2"), pin("Csn1", "2"), prt("dc-")})});
    // QRM: REAL drain-source resonant capacitor (CAS role "resonant") — the valley-timing element the
    // design solves around (t_v = π·√(Lm·Cres)): physically the lumped switch Coss + transformer winding
    // capacitance (plus any added ZVS-extension C). Included as a sourced part so the simulated drain
    // actually rings after diode cutoff and turn-on lands in the first valley. NOT a numerical aid — never
    // stripped at real fidelity.
    if (d.resonantCapacitance > 0.0) {
        json capCres; capCres["capacitor"] = json::object();
        capCres["inputs"]["designRequirements"] = req::capacitor(
            d.resonantCapacitance, ratedVds,
            d.resonantCapacitance * VdsStress * fsw,           // ~charge·f_sw it cycles per period
            0.01 * std::sqrt(Lm / d.resonantCapacitance),      // ESR ≪ Z_r keeps the valley tank underdamped
            "resonant");
        inv["components"].push_back(comp("Cres", capCres));
        for (auto& c : inv["connections"]) {
            if (c["name"] == "sw")     c["endpoints"].push_back(pin("Cres", "1"));
            if (c["name"] == "dc_neg") c["endpoints"].push_back(pin("Cres", "2"));
        }
    }

    // typed terminal bindings (portType) + stage/ISC builders — a powerStage has one input + one output;
    // the isolation stage fans out (outputPorts[]). Defined before the per-output loop that uses them.
    auto bind = [](const char* p, const char* type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const char* p, const char* r, const char* type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const std::string& name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto istage = [](const char* name, json brick, json inb, std::vector<json> outbs) {
        json s; s["name"] = name; s["role"] = "isolation"; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPorts"] = outbs; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const std::string& name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir;
        c["endpoints"] = eps; return c; };

    // --- isolation transformer: primary + N secondary windings, one (sec,sec_rtn) port pair per rail ---
    json xfmr; xfmr["name"] = "flyback-transformer";
    std::vector<json> xports{port("pri"), port("pri_rtn")};
    std::vector<json> xconns{
        conn("primary",     {pin("T1", "primary_start"), prt("pri")}),
        conn("primary_rtn", {pin("T1", "primary_end"),   prt("pri_rtn")})};
    std::vector<json> secBinds;

    // --- per-output rectifier + output-filter stages. Every secondary return + filter rtn ties to GND
    // (galvanic isolation between rails is a later phase; the sim references all rails to one ground). ---
    std::vector<json> rectFiltStages;
    std::vector<json> outIscs;                        // (sec wire, Vout external) per rail, in output order
    std::vector<json> gndEps{sp("inverter", "dc-")};  // GND ISC endpoints (primary return only)
    // The secondary returns form their OWN external port. They used to join GND, which put both sides
    // of T1 on one net — the drawing asserted an isolation the netlist did not have (ABT #778).
    std::vector<json> sgndEps;

    for (size_t i = 0; i < nOut; ++i) {
        const auto& leg = d.outputs[i];
        const std::string sfx = (i == 0) ? std::string() : std::to_string(i + 1);   // "", "2", "3", …
        const std::string wStart = "secondary" + std::to_string(i + 1) + "_start";
        const std::string wEnd   = "secondary" + std::to_string(i + 1) + "_end";
        const std::string secP = "sec" + sfx, secRtnP = "sec_rtn" + sfx;
        const std::string rectStage = "rectifier" + sfx, filtStage = "filter" + sfx;
        const std::string dName = (i == 0) ? "D1" : "D" + std::to_string(i + 1);
        const std::string coutName = "Cout" + sfx;
        const std::string voutPort = "Vout" + sfx;

        // rail ratings from its OWN secondary winding (worst corner). Rectifier blocks Vout_i + Vin_max/n_i.
        const double IpkSec  = rating(i + 1, "peak");
        const double IrmsSec = rating(i + 1, "rms");
        const double Iout_i  = leg.power / leg.voltage;
        const double VrStress = leg.voltage + d.inputVoltageMax / leg.turnsRatio;
        const double ratedVr  = VrStress / cfg::v_derate_diode(d.config);
        const double IcoutRms = std::sqrt(std::max(0.0, IrmsSec * IrmsSec - Iout_i * Iout_i));

        json diode; diode["semiconductor"]["diode"] = json::object();
        diode["inputs"]["designRequirements"] = req::diode(ratedVr, Iout_i / cfg::i_derate_diode(d.config), leg.diodeDrop);
        json capCout; capCout["capacitor"] = json::object();
        capCout["inputs"]["designRequirements"] = req::capacitor(
            leg.outputCapacitance, leg.voltage / cfg::v_derate_capacitor(d.config), IcoutRms,
            cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION) * leg.voltage / IpkSec,
            "outputFilter");

        // transformer secondary winding -> its (sec,sec_rtn) port pair (flyback diode conducts during OFF,
        // so the secondary_end/dot-opposite end feeds the rectifier anode; the dot end returns to ground).
        // Rail polarity (ABT #904). A NEGATIVE rail is the SAME rectifier with its two output
        // terminals relabelled (see the ISCs below): the rectifier's dc_out becomes secondary ground
        // and the secondary's return becomes the rail. Nothing is reversed — no diode, no winding —
        // so the leg is bit-for-bit the one that was designed; it just sits below ground.
        const bool negativeRail = (leg.polarity < 0);
        xports.push_back(port(secP.c_str()));
        xports.push_back(port(secRtnP.c_str()));
        xconns.push_back(conn(("secondary" + sfx).c_str(),     {pin("T1", wEnd.c_str()),   prt(secP.c_str())}));
        xconns.push_back(conn(("secondary_rtn" + sfx).c_str(), {pin("T1", wStart.c_str()), prt(secRtnP.c_str())}));
        secBinds.push_back(bind(secP.c_str(), "hfAc"));

        json rect; rect["name"] = "diode-rectifier" + sfx;
        rect["ports"] = json::array({port("ac_in"), port("dc_out")});
        rect["components"] = json::array({comp(dName.c_str(), diode)});
        rect["connections"] = json::array({
            conn("anode",   {pin(dName.c_str(), "anode"),   prt("ac_in")}),
            conn("cathode", {pin(dName.c_str(), "cathode"), prt("dc_out")})});

        // The output filter is part of the converter; the LOAD is not — it is synthesized from the
        // outputs requirement by the assembler (the dual of the input source). So this stage is Cout only.
        json filt; filt["name"] = "output-filter" + sfx;
        filt["ports"] = json::array({port("in"), port("rtn")});
        filt["components"] = json::array({comp(coutName.c_str(), capCout)});
        filt["connections"] = json::array({
            conn("out", {pin(coutName.c_str(), "1"), prt("in")}),
            conn("ret", {pin(coutName.c_str(), "2"), prt("rtn")})});

        rectFiltStages.push_back(pstage(rectStage, "outputRectifier", rect,
                                        bind("ac_in", "hfAc"), bind("dc_out", "pulsatingDc")));
        rectFiltStages.push_back(pstage(filtStage, "outputFilter", filt,
                                        bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput")));

        outIscs.push_back(isc("sec" + sfx, "wire", "",
                              {sp("transformer", secP.c_str()), sp(rectStage.c_str(), "ac_in")}));
        // Which end of the leg is the RAIL and which is secondary ground — the only thing a
        // negative rail changes (ABT #904).
        if (negativeRail) {
            outIscs.push_back(isc(voutPort, "externalPort", "output",
                                  {sp("transformer", secRtnP.c_str()), sp(filtStage.c_str(), "rtn")}));
            sgndEps.push_back(sp(rectStage.c_str(), "dc_out"));
            sgndEps.push_back(sp(filtStage.c_str(), "in"));
        } else {
            outIscs.push_back(isc(voutPort, "externalPort", "output",
                                  {sp(rectStage.c_str(), "dc_out"), sp(filtStage.c_str(), "in")}));
            sgndEps.push_back(sp("transformer", secRtnP.c_str()));
            sgndEps.push_back(sp(filtStage.c_str(), "rtn"));
        }
    }

    xfmr["ports"] = xports;
    xfmr["components"] = json::array({comp("T1", mag)});
    xfmr["connections"] = xconns;

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    if (d.mode == "bcm" || d.mode == "qrm") {   // the range the frequency covers over the input voltage, at full load
        dreq["switchingFrequency"]["minimum"] = d.switchingFrequencyAtMinimumInput;
        dreq["switchingFrequency"]["maximum"] = d.switchingFrequencyAtMaximumInput;
    }
    if (d.isolationVoltage > 0) dreq["isolationVoltage"] = d.isolationVoltage;
    dreq["outputs"] = json::array();
    json opDoc; opDoc["name"] = "full_load"; opDoc["inputVoltage"] = d.inputVoltage; opDoc["ambientTemperature"] = 25.0;
    opDoc["outputs"] = json::array();
    for (size_t i = 0; i < nOut; ++i) {
        const std::string oname = (i == 0) ? "out" : "out" + std::to_string(i + 1);
        // Signed here (Cuk does the same for its inverting rail): the TAS states where the rail
        // actually sits, so the assembler's synthesized load and the deck's .meas see -|Vout|.
        json o; o["name"] = oname;
        o["voltage"]["nominal"] = d.outputs[i].polarity * d.outputs[i].voltage;
        o["regulation"] = "voltage";
        dreq["outputs"].push_back(o);
        json oo; oo["name"] = oname; oo["power"] = d.outputs[i].power; opDoc["outputs"].push_back(oo);
    }
    tas["inputs"]["operatingPoints"] = json::array({opDoc});

    std::vector<json> stages{
        req::control_stage("pwmController"),
        pstage("inverter", "inverter", inv, bindr("dc+", "dc-", "dcBus"), bind("sw", "hfAc")),
        istage("transformer", xfmr, bind("pri", "hfAc"), secBinds)};
    for (auto& s : rectFiltStages) stages.push_back(s);
    tas["topology"]["stages"] = stages;

    std::vector<json> iscs{
        isc("Vin", "externalPort", "input", {sp("inverter", "dc+"), sp("transformer", "pri")}),
        isc("GND", "externalPort", "input", gndEps),
        isc("SGND", "externalPort", "input", sgndEps),
        isc("sw_node", "wire", "", {sp("inverter", "sw"), sp("transformer", "pri_rtn")})};
    for (auto& c : outIscs) iscs.push_back(c);
    tas["topology"]["interStageConnections"] = iscs;

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.006); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    json st; st["stage"] = "inverter"; st["component"] = "Q1"; st["signal"] = "gate";
    st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
    // The secondary sees the coupling's share of the input voltage, so the switch stays on longer for the same output:
    // k*D'/(1-D') = D/(1-D) in continuous conduction. In the other modes the on-time sets the energy, k^2 of it the
    // output's: 1/k longer.
    const double k = commutation::coupling(clamp.leakage, Lm, "build_flyback_tas: ");
    const double driven = d.dutyPinned ? d.dutyCycle
        : d.mode == "ccm" ? d.dutyCycle / (k * (1.0 - d.dutyCycle) + d.dutyCycle) : d.dutyCycle / k;
    st["waveform"]["dutyCycle"] = driven;
    tas["simulation"]["stimulus"] = json::array({st});
    // Start in the steady state: the clamp capacitor and the output capacitors charged, and in continuous conduction the
    // winding at its valley current. From rest the clamp alone needs thousands of periods to charge.
    { json ics = json::array();
      for (size_t i = 0; i < nOut; ++i) {
          json ic; ic["node"] = (i == 0) ? std::string("Vout") : "Vout" + std::to_string(i + 1);
          ic["voltage"] = d.outputs[i].polarity * d.outputs[i].voltage; ics.push_back(ic); }
      json node; node["node"] = "inverter.clmp"; node["voltage"] = d.inputVoltage + clamp.voltage; ics.push_back(node);
      const double charge = d.inputVoltage * d.dutyCycle / fsw;   // V*s the winding takes in the on-time
      const double valley = totalOutputPower / d.inputVoltage / d.dutyCycle - 0.5 * charge / Lm;
      json ic; ic["stage"] = "transformer"; ic["component"] = "T1"; ic["winding"] = 0;
      ic["current"] = std::max(0.0, valley); ics.push_back(ic);
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::FLYBACK_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
