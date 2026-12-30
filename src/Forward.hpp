#pragma once

// Kirchhoff::Forward — single-switch forward (isolated). Vin -> switch -> transformer primary; a 1:1
// demagnetization (reset) winding + demag diode resets the core each cycle; the secondary feeds a
// buck-like output stage (forward diode + freewheel diode + output inductor + cap). Faithful port of
// MKF SingleSwitchForward. The 3-winding transformer is ONE magnetic component (turnsRatios = [1, n]).

#include <optional>
#include <nlohmann/json.hpp>
#include <vector>
#include "CapacitorCurrent.hpp"
#include "Fidelity.hpp"

namespace Kirchhoff {

// One isolated output rail. outputs[0] mirrors the top-level scalar fields (the primary/measured rail);
// outputs[1..] are additional secondaries (multi-output forward). Each carries its own duty-derived turns
// ratio, rectifier diode drop, output-filter inductor/capacitor, and load. (ABT #86)
// `voltage` is the MAGNITUDE |Vout_i|; `polarity` (+1 / -1) is the sign the caller asked for
// (ABT #904). A negative rail is magnetically identical to its positive twin — same turns ratio, same
// volt-seconds, same winding V and I — so every design computation runs on the magnitude and only the
// output side mirrors about ground: that secondary's ends swap, and every diode in its rectifier
// reverses.
struct ForwardOutputLeg {
    double voltage, power, turnsRatio, diodeDrop, outputInductance, outputCapacitance, loadResistance;
    CapacitorCurrent outputCapacitorCurrent;   // at the worst input voltage
    int polarity;
};

struct ForwardDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double outputVoltage, outputPower, switchingFrequency, efficiency, diodeDrop;
    double turnsRatio;             // n = primary:secondary (main output)
    double dutyCycle;              // operating duty at nominal Vin = n*(Vout+Vd)/Vin
    double drivenDutyCycle;        // the duty the switch is driven at: dutyCycle plus what the leakage costs
    double leakageInductance;      // largest each secondary may have, at the primary (CommutationLeakage.hpp)
    double magnetizingInductance;  // Lm (primary; demag is 1:1)
    double outputInductance;       // Lout (the buck-like output filter inductor, main output)
    double loadResistance;
    double outputCapacitance;
    std::vector<ForwardOutputLeg> outputs;   // >=1 entry; [0] duplicates the scalars above
    nlohmann::json config;
    std::optional<double> isolationVoltage;   // [V] as the spec states it: the transformer then has an insulation requirement
    // config.forcedDutyCycle (ABT #2134): dutyPinned, and the rails as REQUESTED (outputs[] then carry the
    // rails delivered at the pinned duty; the worst-corner ratings still use the requested ones).
    bool dutyPinned = false;
    std::vector<double> requestedVoltages, requestedPowers;
};

/**
 * @brief Design a single-switch forward converter for the given specification.
 *
 * @param tasInputs The converter spec — designRequirements (efficiency, inputVoltage,
 *        switchingFrequency, outputs[].voltage) + operatingPoints[0] (inputVoltage,
 *        outputs[0].power). See Kirchhoff.hpp for the full input format.
 * @return A design struct with the sized component values (turns ratio / inductances /
 *         capacitances / duty cycle / load resistance / output capacitance).
 */
ForwardDesign design_forward(const nlohmann::json& tasInputs);
/**
 * @brief Assemble a single-switch forward converter design into a full TAS topology document.
 * @param d A design returned by the matching design_*() function.
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_forward_tas(const ForwardDesign& d);

} // namespace Kirchhoff
