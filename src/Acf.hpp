#pragma once

// Kirchhoff::Acf — Active-Clamp Forward (isolated, 12th topology). A single-switch forward whose
// transformer reset is done by an ACTIVE CLAMP (auxiliary switch + clamp capacitor) instead of a
// third demagnetizing winding. Main switch Q1 (vin->sw) drives a 2-winding transformer; the clamp
// switch Sc (vin->clamp_node) + clamp cap Cc (clamp_node->sw) recycle the magnetizing energy during
// the OFF interval: Cc charges to Vin/(1-D), the voltage Q1 and Sc each block, and the primary is reset at
// D*Vin/(1-D). Secondary is a forward output stage (forward diode +
// freewheel diode + Lout + Cout). Port of MKF ActiveClampForward.
//
// Gain Vo = D*Vin/n (forward), single output diode -> like the forward, no diode compensation needed
// (MKF reference designs with diodeVoltageDrop=0; both decks have the same ideal-ish diode). Clamp
// switch is driven complementary to the main switch (assembler complementary drive).

#include <optional>
#include <nlohmann/json.hpp>
#include <vector>
#include "CapacitorCurrent.hpp"
#include "Fidelity.hpp"

namespace Kirchhoff {

// One isolated output rail (multi-output active-clamp forward, ABT #86). outputs[0] mirrors the scalars.
// `voltage` is the MAGNITUDE |Vout_i|; `polarity` (+1 / -1) is the sign the caller asked for
// (ABT #904). A negative rail is magnetically identical to its positive twin, so every design
// computation runs on the magnitude and only the output-side TERMINAL LABELS swap: the node that
// would have been the rail becomes secondary ground and vice versa. Nothing is reversed.
struct AcfOutputLeg {
    double voltage, power, turnsRatio, diodeDrop, outputInductance, outputCapacitance, loadResistance;
    CapacitorCurrent outputCapacitorCurrent;   // at the worst input voltage
    int polarity;
};

struct AcfDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double outputVoltage, outputPower, switchingFrequency, efficiency, diodeDrop;
    double dutyCycle;              // D: the duty the outputs see at the operating point
    double drivenDutyCycle;        // the duty the switch is driven at: dutyCycle plus what the leakage costs
    double leakageInductance;      // largest the transformer may have, at the primary (CommutationLeakage.hpp)
    double deadFraction;          // dead time fraction between main & clamp switches
    // The design STATES its dead time (config.forcedDeadTime or config.deadTimeFraction): then it applies to both
    // edges as stated. Otherwise the Sc-off -> Q1-on edge gets the dead time its transition needs (build_acf_tas).
    bool deadTimeStated = false;
    double turnsRatio;            // n = Np:Ns (main output)
    double magnetizingInductance; // Lm
    double clampCapacitance;      // Cc
    double outputInductance;      // Lo (main output)
    double loadResistance;
    double outputCapacitance;
    std::vector<AcfOutputLeg> outputs;   // >=1 entry; [0] duplicates the scalars above
    nlohmann::json config;
    std::optional<double> isolationVoltage;   // [V] as the spec states it: the transformer then has an insulation requirement
    // config.forcedDutyCycle (ABT #2134): dutyPinned, and the rails as REQUESTED (outputs[] then carry the
    // rails delivered at the pinned duty; the worst-corner ratings still use the requested ones).
    bool dutyPinned = false;
    std::vector<double> requestedVoltages, requestedPowers;
};

/**
 * @brief Design an active-clamp forward converter for the given specification.
 *
 * @param tasInputs The converter spec — designRequirements (efficiency, inputVoltage,
 *        switchingFrequency, outputs[].voltage) + operatingPoints[0] (inputVoltage,
 *        outputs[0].power). See Kirchhoff.hpp for the full input format.
 * @return A design struct with the sized component values (turns ratio / inductances /
 *         capacitances / duty cycle / load resistance / output capacitance).
 */
AcfDesign design_acf(const nlohmann::json& tasInputs);
/**
 * @brief Assemble an active-clamp forward converter design into a full TAS topology document.
 * @param d A design returned by the matching design_*() function.
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_acf_tas(const AcfDesign& d);

} // namespace Kirchhoff
