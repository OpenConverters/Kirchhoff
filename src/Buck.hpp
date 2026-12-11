#pragma once

// Kirchhoff::Buck — non-isolated step-down: Vin -> high-side switch -> sw node -> L -> Vout, with a
// freewheeling diode (sw->GND) and output filter. Vout = Vin*D. Faithful port of MKF Buck; reuses the
// family to_cias generators + the generic Kirchhoff::tas_to_ngspice assembler.

#include <nlohmann/json.hpp>
#include "Fidelity.hpp"

namespace Kirchhoff {

struct BuckDesign {
    double inputVoltage, outputVoltage, outputPower, switchingFrequency, efficiency, diodeDrop;
    double inputVoltageMin, inputVoltageMax;   // design corners
    double dutyCycle;       // D = (Vout+Vd)/((Vin+Vd)*eff)  (MKF Buck::calculate_duty_cycle);
                            // synchronous rectifier uses D = Vout/(Vin*eff) (no diode-drop compensation)
    double inductance;      // buck inductor (H)
    double loadResistance;  // Vout^2/Pout
    double outputCapacitance;
    double deadFraction;    // sync-rectifier dead-time fraction of the period (synchronous only)
    bool synchronousRectifier;  // freewheel rectifier = low-side MOSFET (config "rectifier"="synchronous")
    int phaseCount = 1;         // config.phaseCount (ABT #1437): N interleaved cells, each carrying Iout/N
    int levels = 2;             // config.levels (ABT #1439): N-level flying-capacitor multilevel cell; 2 = plain
    double flyingCapacitance = 0;   // FCML only: each flying capacitor
    nlohmann::json config;
};

// The rectifier drop design_buck computed the duty with: the diode's Vf (the bound rectifier diode, ABT #3480, at the operating rectifier
// current, or the spec's fixed diodeVoltageDrop) with a diode, 0 V with a synchronous rectifier. The analytical
// solver must be given THIS drop, so its duty and waveforms are those of the designed (and simulated) converter
// (ABT #2721: a synchronous design used to hand the solver the diode Vf its duty does not compensate).
inline double duty_rectifier_drop(const BuckDesign& d) { return d.synchronousRectifier ? 0.0 : d.diodeDrop; }

/**
 * @brief Design a buck converter for the given specification.
 *
 * @param tasInputs The converter spec — designRequirements (efficiency, inputVoltage,
 *        switchingFrequency, outputs[].voltage) + operatingPoints[0] (inputVoltage,
 *        outputs[0].power). See Kirchhoff.hpp for the full input format.
 * @return A design struct with the sized component values (turns ratio / inductances /
 *         capacitances / duty cycle / load resistance / output capacitance).
 */
BuckDesign design_buck(const nlohmann::json& tasInputs);
/**
 * @brief Assemble a buck converter design into a full TAS topology document.
 * @param d A design returned by the matching design_*() function.
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_buck_tas(const BuckDesign& d);

} // namespace Kirchhoff
