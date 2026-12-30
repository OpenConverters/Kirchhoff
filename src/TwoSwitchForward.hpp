#pragma once

// Kirchhoff::TwoSwitchForward — two-switch forward (isolated). Two switches (high + low side, driven
// together) put Vin across the transformer primary during ON; two clamp diodes reset the core during
// OFF (no separate demag winding). Secondary feeds a buck-like output stage. Port of MKF TwoSwitchForward.

#include <optional>
#include <nlohmann/json.hpp>
#include <vector>
#include "CapacitorCurrent.hpp"
#include "Fidelity.hpp"

namespace Kirchhoff {

// One isolated output rail (multi-output two-switch forward, ABT #86). outputs[0] mirrors the scalars.
// `voltage` is the MAGNITUDE |Vout_i|; `polarity` (+1 / -1) is the sign the caller asked for
// (ABT #904). A negative rail is magnetically identical to its positive twin — same turns ratio, same
// volt-seconds, same winding V and I — so every design computation runs on the magnitude and only the
// output side mirrors about ground: that secondary's ends swap, and every diode in its rectifier
// reverses.
struct TwoSwitchForwardOutputLeg {
    double voltage, power, turnsRatio, diodeDrop, outputInductance, outputCapacitance, loadResistance;
    CapacitorCurrent outputCapacitorCurrent;   // at the worst input voltage
    int polarity;
};

struct TwoSwitchForwardDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double outputVoltage, outputPower, switchingFrequency, efficiency, diodeDrop;
    double turnsRatio;             // n = primary:secondary (main output)
    double dutyCycle;              // the duty the outputs see at nominal Vin
    double drivenDutyCycle;        // the duty the switch is driven at: dutyCycle plus what the leakage costs
    double leakageInductance;      // largest the transformer may have, at the primary (CommutationLeakage.hpp)
    double magnetizingInductance;
    double outputInductance;       // main output filter inductor
    double loadResistance;
    double outputCapacitance;
    std::vector<TwoSwitchForwardOutputLeg> outputs;   // >=1 entry; [0] duplicates the scalars above
    nlohmann::json config;
    std::optional<double> isolationVoltage;   // [V] as the spec states it: the transformer then has an insulation requirement
    // config.forcedDutyCycle (ABT #2134): dutyPinned, and the rails as REQUESTED (outputs[] then carry the
    // rails delivered at the pinned duty; the worst-corner ratings still use the requested ones).
    bool dutyPinned = false;
    std::vector<double> requestedVoltages, requestedPowers;
};

/**
 * @brief Design a two-switch forward converter for the given specification.
 *
 * @param tasInputs The converter spec — designRequirements (efficiency, inputVoltage,
 *        switchingFrequency, outputs[].voltage) + operatingPoints[0] (inputVoltage,
 *        outputs[0].power). See Kirchhoff.hpp for the full input format.
 * @return A design struct with the sized component values (turns ratio / inductances /
 *         capacitances / duty cycle / load resistance / output capacitance).
 */
TwoSwitchForwardDesign design_two_switch_forward(const nlohmann::json& tasInputs);
/**
 * @brief Assemble a two-switch forward converter design into a full TAS topology document.
 * @param d A design returned by the matching design_*() function.
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_two_switch_forward_tas(const TwoSwitchForwardDesign& d);

} // namespace Kirchhoff
