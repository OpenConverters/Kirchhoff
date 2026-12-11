#pragma once

// Kirchhoff::Boost — a second topology, to prove the design + generic-assembler path generalizes beyond
// the flyback. Non-isolated boost: Vin -> L -> SW; low-side switch SW->GND; diode SW->Vout; Cout/Rload.
// Vout = Vin/(1-D). Reuses the family to_cias generators + the generic Kirchhoff::tas_to_ngspice assembler.

#include <nlohmann/json.hpp>
#include "Fidelity.hpp"

namespace Kirchhoff {

struct BoostDesign {
    double inputVoltage, outputVoltage, outputPower, switchingFrequency, efficiency, diodeDrop;
    double inputVoltageMin, inputVoltageMax;   // design corners (min V: max current; max V: max stress)
    double dutyCycle;       // D = 1 - Vin*eff/(Vout+Vd) (diode); D = 1 - Vin*eff/Vout (synchronous, no Vf)
    double inductance;      // boost inductor (H)
    double loadResistance;  // Vout^2/Pout
    double outputCapacitance;
    double deadFraction;    // sync-rectifier dead-time fraction of the period (synchronous only)
    bool synchronousRectifier;  // output rectifier = high-side MOSFET (config "rectifier"="synchronous")
    int phaseCount = 1;         // config.phaseCount (ABT #1437): N interleaved cells, each carrying Iout/N
    int levels = 2;             // config.levels (ABT #1439): N-level flying-capacitor multilevel cell; 2 = plain
    double flyingCapacitance = 0;   // FCML only: each flying capacitor
    nlohmann::json config;
};

// The rectifier drop design_boost computed the duty with: the diode's Vf (the bound rectifier diode, ABT #3480, at the operating rectifier
// current, or the spec's fixed diodeVoltageDrop) with a diode, 0 V with a synchronous rectifier. The analytical
// solver must be given THIS drop, so its duty and waveforms are those of the designed (and simulated) converter
// (ABT #2721: it used to get analytical_rectifier_drop = 0 V while the duty compensated Vf).
inline double duty_rectifier_drop(const BoostDesign& d) { return d.synchronousRectifier ? 0.0 : d.diodeDrop; }

/**
 * @brief Design a boost converter for the given specification.
 *
 * @param tasInputs The converter spec — designRequirements (efficiency, inputVoltage,
 *        switchingFrequency, outputs[].voltage) + operatingPoints[0] (inputVoltage,
 *        outputs[0].power). See Kirchhoff.hpp for the full input format.
 * @return A design struct with the sized component values (turns ratio / inductances /
 *         capacitances / duty cycle / load resistance / output capacitance).
 */
BoostDesign design_boost(const nlohmann::json& tasInputs);
/**
 * @brief Assemble a boost converter design into a full TAS topology document.
 * @param d A design returned by the matching design_*() function.
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_boost_tas(const BoostDesign& d);

} // namespace Kirchhoff
