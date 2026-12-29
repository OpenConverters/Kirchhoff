#pragma once

// Diode clamp that takes a transformer's leakage energy at every turn-off and holds the switch voltage (ABT #4227):
// a diode from the switched node into a capacitor that a resistor discharges, across the winding whose reset voltage it
// has to stay above. The clamp sits at clampVoltageRatio (1.5) times that reset voltage. While the leakage current runs
// down, the source or the reset path feeds the clamp too, so it burns
//     P = turnOffs * 1/2 * Lk * Ipk^2 * fs * Vclamp / (Vclamp - Vreset),
// and the largest leakage is the one at which P is clampLossFraction (2 %) of the output power. config.leakageInductance
// states the leakage instead (a chosen transformer's own); the clamp is then sized for that.

#include "ComponentRequirements.hpp"
#include "KirchhoffConfig.hpp"
#include "KirchhoffError.hpp"
#include "SasConverter.hpp"
#include <cmath>
#include <stdexcept>
#include <string>

namespace Kirchhoff {

struct DiodeClamp {
    double voltage;       // across the capacitor, V
    double leakage;       // H, the largest the clamp is sized for
    double loss;          // W, burnt in this clamp's resistor
    double capacitance, resistance;
};

// `clamps`: how many the converter has (one per switch), each taking its share of the loss.
inline DiodeClamp design_diode_clamp(const nlohmann::json& config, double resetVoltage, double peakCurrent, double outputPower,
                                     double switchingFrequency, int clamps, const std::string& who) {
    const double ratio = cfg::get(config, "clampVoltageRatio", 1.5);
    if (!(ratio > 1.0) || !std::isfinite(ratio))
        throw KirchhoffError(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, who + "clampVoltageRatio must be above 1 (the clamp would conduct while the core resets), got " +
                                    std::to_string(ratio), std::string("clampVoltageRatio"));
    if (!(resetVoltage > 0.0) || !(peakCurrent > 0.0) || !(outputPower > 0.0) || !(switchingFrequency > 0.0))
        throw std::invalid_argument(who + "the diode clamp needs a reset voltage, a peak current, a power and a frequency above 0");
    DiodeClamp c{};
    c.voltage = ratio * resetVoltage;
    const double lossPerHenry = 0.5 * peakCurrent * peakCurrent * switchingFrequency * ratio / (ratio - 1.0);
    if (cfg::has(config, "leakageInductance")) {
        c.leakage = cfg::get(config, "leakageInductance", 0.0);
    } else {
        const double fraction = cfg::get(config, "clampLossFraction", 0.02);
        if (!(fraction > 0.0 && fraction < 1.0))
            throw KirchhoffError(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, who + "clampLossFraction must be between 0 and 1, got " +
                                 std::to_string(fraction), std::string("clampLossFraction"));
        c.leakage = fraction * outputPower / (clamps * lossPerHenry);
    }
    if (!(c.leakage > 0.0) || !std::isfinite(c.leakage))
        throw KirchhoffError(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, who + "the transformer's leakage inductance must be above 0 H, got " +
                             std::to_string(c.leakage), std::string("leakageInductance"));
    c.loss = c.leakage * lossPerHenry;
    c.resistance = c.voltage * c.voltage / c.loss;
    // Between two turn-offs the resistor discharges the capacitor by clampCapacitorRipple (5 %) of its voltage.
    c.capacitance = cfg::capacitance_for_charge(config, "clampCapacitorRipple", 0.05,
                                                c.voltage / (c.resistance * switchingFrequency), c.voltage, who);
    return c;
}

struct DiodeClampParts { nlohmann::json diode, capacitor, resistor; };

// `diodeReverseVoltage`: what the diode blocks while the switch conducts (the input or reset voltage plus the clamp's).
inline DiodeClampParts diode_clamp_parts(const nlohmann::json& config, const DiodeClamp& c, double diodeReverseVoltage,
                                         double peakCurrent) {
    DiodeClampParts p;
    p.diode["semiconductor"]["diode"] = nlohmann::json::object();
    p.diode["inputs"]["designRequirements"] = req::diode(diodeReverseVoltage / cfg::v_derate_diode(config),
                                                         peakCurrent / cfg::i_derate_diode(config), SAS::ideal_diode_drop(peakCurrent));
    p.capacitor["capacitor"] = nlohmann::json::object();
    // the current pulse: from the peak down to 0 over the time the leakage takes to run down
    const double pulse = 2.0 * c.loss / (c.voltage * peakCurrent);   // s*Hz: its share of the period
    const double rms = peakCurrent * std::sqrt(pulse / 3.0);
    p.capacitor["inputs"]["designRequirements"] = req::capacitor(
        c.capacitance, c.voltage / cfg::v_derate_capacitor(config), rms,
        cfg::get(config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION) * c.voltage / peakCurrent, "snubber");
    p.resistor["resistor"] = nlohmann::json::object();
    p.resistor["inputs"]["designRequirements"] = req::resistor(c.resistance, 2.0 * c.loss, "snubber");   // twice, as the R-C snubbers
    return p;
}

} // namespace Kirchhoff
