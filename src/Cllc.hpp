#pragma once

// Kirchhoff::Cllc — CLLC bidirectional resonant converter (21st topology). Like the LLC but RESONANT on
// BOTH sides: a primary series tank (Cr1 + Lr1) and a secondary series tank (Lr2 + Cr2) flank the
// transformer magnetizing Lm. Both bridges are ACTIVE — a primary full bridge plus a secondary active
// synchronous rectifier (8 switches total, DAB-like), driven at the same frequency for forward power
// flow. Symmetric design (Lr2 = Lr1/n², Cr2 = n²·Cr1). Port of MKF Cllc (Infineon AN methodology).
//
// New piece vs LLC/SRC: real active switches on BOTH sides (no ideal-source abstraction, no rectifier
// diodes) AND a second resonant tank. Because the secondary uses an active synchronous rectifier, the
// converter CANNOT cold-start into a 0 V output (the gated SR shorts the secondary to the zero rail),
// and the series resonant caps make the DC operating point singular — so the deck needs initial
// conditions: it precharges the output node and runs the transient with use-initial-conditions (UIC).
// This is expressed via the TAS simulation.initialConditions field (the assembler realises it as
// .ic + uic). Since the bridges are real switches with RON pinned to MKF's, the resonant family's
// ideal-source caveat does NOT apply here — CLLC matches within the tighter 2% band.

#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include "CapacitorCurrent.hpp"
#include "ConverterAnalytical.hpp"   // analytical::FhaGainRange
#include "Fidelity.hpp"

#include "RectifiedRipple.hpp"

namespace Kirchhoff {

struct CllcDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double primaryCapacitorPeakVoltage, secondaryCapacitorPeakVoltage;   // the tank capacitors', at the worst input voltage
    double outputVoltage, outputPower, switchingFrequency, efficiency;
    double turnsRatio;                 // n = Vin_nom / Vout
    double primaryResonantInductance;  // Lr1
    double primaryResonantCapacitance; // Cr1
    double magnetizingInductance;      // Lm = k·Lr1
    double secondaryResonantInductance;  // Lr2 = Lr1/n² (symmetric)
    double secondaryResonantCapacitance; // Cr2 = n²·Cr1 (symmetric)
    double resonantFrequency;          // fr = designRequirements.switchingFrequency: the tank resonance (with
                                       // config.driveAtSwitchingFrequency: config.resonantFrequency when stated)
    double operatingFrequency;         // the frequency both bridges are driven at (the operating point's): fr when
                                       // the turns ratio gives the output there, else the frequency in the switching
                                       // band where the FHA tank gain delivers it (ABT #1503); switchingFrequency
                                       // under config.driveAtSwitchingFrequency, when outputVoltage/outputPower carry
                                       // the rail the tank delivers there (ABT #1539)
    double requiredGain;               // tank gain the delivered rail needs (forward n·Vout/Vin; reverse
                                       // Vin/(n·Vout)); an engine-sized ratio has efficiency/gainHeadroom; the realized FHA
                                       // gain under config.driveAtSwitchingFrequency
    double switchDuty;                 // per-switch on-fraction (~0.47, complementary with dead time)
    double loadResistance;
    double outputCapacitance;
    CapacitorCurrent outputCapacitorCurrent;   // at the worst input voltage
    // Reverse power flow (config.powerFlowDirection == "reverse", ABT #85). CLLC is a bidirectional
    // (dual-active-bridge) resonant converter — its whole purpose (V2G / on-board chargers). Forward: the
    // Vin-side full bridge drives, the Vout-side SR rectifies, power flows Vin->Vout. Reverse: the Vout side
    // sources power and the Vin side receives, power flows Vout->Vin. The tank is symmetric and both bridges
    // are already actively gated, so reverse is the SAME cell with the source/load swapped: the deck sources
    // the LV (Vout) bus and delivers to (and precharges) the HV (Vin) bus.
    bool reverse;
    nlohmann::json config;
    std::optional<double> isolationVoltage;   // [V] as the spec states it: the transformer then has an insulation requirement
};

/**
 * @brief The receiving-side current [A] at which the synchronous rectifier's controller turns a switch off, and its hysteresis:
 *        the controller's drain-source levels over the on-resistance the design asks for at its rated load.
 */
struct SynchronousTurnOff { double current, hysteresis; };
SynchronousTurnOff synchronous_turn_off(const nlohmann::json& config, double ratedPower, double receivingVoltage);

/**
 * @brief The driven tank of a two-sided (CLLC / CLLLC) converter through its own circuit, as the deck has it (ABT #4084),
 *        normalised to its driven side for analytical::llc_exact_tank. Forward, the Vin side drives and the receiving
 *        bridge is synchronous: its switches and the sense resistor in series with the tank above the controller's turn-off
 *        level, the body diodes below it. Reverse, the Vout side drives and the primary's body diodes rectify.
 * @param drivingVoltage The driving bus the network is normalised with (the bridge's own bus).
 * @param outputPower The load the tank delivers. @param ratedPower The load the synchronous rectifier's switches are bought for.
 */
struct TwoSidedTank { double impedance, resonantFrequency, loadConductance; analytical::SrcTankNetwork network; };
TwoSidedTank two_sided_tank(
    const nlohmann::json& config, bool reverse, double turnsRatio, double drivingVoltage, double receivingVoltage,
    double outputPower, double magnetizingInductance, double primaryResonantInductance, double primaryResonantCapacitance,
    double secondaryResonantInductance, double secondaryResonantCapacitance, double ratedPower);

// The regulation branches one design has solved: the ratio's choice over the input range, the operating frequency and the
// lowest frequency ask for the same ones, and each takes about 10 ms. Passed along by the design; never outlives it.
struct TwoSidedBranches {
    struct Solved {
        double lowest, highest, loadConductance;
        analytical::SrcTankNetwork network;
        analytical::LlcRegulationBranch branch;
    };
    std::vector<Solved> solved;
};
/**
 * @brief The operating frequency of a two-sided (CLLC / CLLLC) resonant tank: the frequency at which the exact
 *        tank's gain (analytical::LlcRegulationBranch) delivers the output with turns ratio n — ABT #1503. The tank resonance
 *        fr is kept when the gain there already meets the requirement; otherwise the frequency is solved inside the
 *        switching band (config minSwitchingFrequency/maxSwitchingFrequency, or their aliases resonantBandMin/
 *        resonantBandMax; an unstated end is bounded by the tank's own physics).
 *        Reverse power flow drives the Vout-side tank (Lr2/Cr2) with Lm/n² and delivers Vin through 1/n.
 * @param who "design_cllc" / "design_clllc" (message prefix); ratioOrigin describes n ("pinned", ...).
 * @throws std::invalid_argument naming the required gain, the reachable gain range, and the turns ratio that
 *         would deliver the output at resonance, when no frequency in the band delivers it.
 */
struct TwoSidedOperatingPoint { double operatingFrequency, requiredGain; analytical::SrcExactTank tank; };

/**
 * @brief Refuse a stated switching frequency that lies outside the stated switching band: the two contradict each other.
 * @throws KirchhoffError SWITCHING_FREQUENCY_OUTSIDE_BAND naming both.
 */
void check_two_sided_frequency_in_band(const std::string& who, const nlohmann::json& config, double switchingFrequency);

TwoSidedOperatingPoint two_sided_resonant_operating_point(
    const std::string& who, const std::string& ratioOrigin, const nlohmann::json& config, bool reverse,
    double turnsRatio, double efficiency, double inputVoltage, double outputVoltage, double outputPower,
    double resonantFrequency, double magnetizingInductance, double primaryResonantInductance,
    double primaryResonantCapacitance, double secondaryResonantInductance, double secondaryResonantCapacitance,
    TwoSidedBranches* branches = nullptr);

/**
 * @brief Whether a two-sided (CLLC / CLLLC) tank can regulate one operating point: the gain the delivered rail needs
 *        (as two_sided_resonant_operating_point states it) and the gains the tank reaches on its regulation (ZVS)
 *        branch inside the switching band (analytical::LlcRegulationBranch; std::nullopt: no such branch).
 *        The operating-frequency solve succeeds exactly when requiredGain lies inside the reachable range.
 */
struct TwoSidedRegulationCheck {
    double requiredGain;
    std::optional<analytical::FhaGainRange> reachable;
    bool regulates() const { return reachable && requiredGain >= reachable->minimum && requiredGain <= reachable->maximum; }
};
TwoSidedRegulationCheck two_sided_regulation_check(
    const std::string& who, const nlohmann::json& config, bool reverse, double turnsRatio, double efficiency,
    double inputVoltage, double outputVoltage, double outputPower, double magnetizingInductance,
    double primaryResonantInductance, double primaryResonantCapacitance, double secondaryResonantInductance,
    double secondaryResonantCapacitance,
    TwoSidedBranches* branches = nullptr);

/**
 * @brief What the capacitors of a two-sided converter carry: the output one's current per ampere of load, and the tank
 *        ones' peak voltages (the Vin side's and the Vout side's).
 */
struct TwoSidedCapacitorStress { RectifiedRipple outputRipple; double primaryPeakVoltage, secondaryPeakVoltage; };
TwoSidedCapacitorStress two_sided_capacitor_stress(const analytical::SrcExactTank& tank, double resonantFrequency, bool reverse,
                                                   double turnsRatio, double drivingVoltage);

/**
 * @brief The same at the worst of the operating point and the two ends of the input range. An input the tank cannot
 *        deliver the output from sets none. `efficiency`: margin on the driving side's capacitor (its current).
 */
TwoSidedCapacitorStress two_sided_worst_capacitor_stress(
    const std::string& who, const nlohmann::json& config, const TwoSidedOperatingPoint& operating, bool reverse, double turnsRatio,
    double efficiency, double inputVoltage, double minimumInputVoltage, double maximumInputVoltage, double outputVoltage, double outputPower,
    double resonantFrequency, double magnetizingInductance, double primaryResonantInductance,
    double primaryResonantCapacitance, double secondaryResonantInductance, double secondaryResonantCapacitance,
    TwoSidedBranches* branches = nullptr);

/**
 * @brief The transformer's winding excitations of a two-sided converter from its exact tank, [Vin side, Vout side] with MAS's
 *        signs (primary passive, secondary source), and the current each side's tank, bridge and winding carry.
 */
struct TwoSidedWindings {
    MAS::OperatingPoint operatingPoint;
    double inputSideRms, inputSidePeak, outputSideRms, outputSidePeak;
};
TwoSidedWindings two_sided_windings(
    const nlohmann::json& config, bool reverse, double turnsRatio, double inputVoltage, double outputVoltage, double outputPower,
    double efficiency, double operatingFrequency, double magnetizingInductance, double primaryResonantInductance,
    double primaryResonantCapacitance, double secondaryResonantInductance, double secondaryResonantCapacitance);

/**
 * @brief The forward deck's initial conditions: the exact tank's state at t = 0 (the leading diagonal's turn-on edge) with the
 *        synchronous rectifier conducting, for the power cell `cell` of stage `stage`.
 */
nlohmann::json two_sided_conducting_start(
    const std::string& who, const nlohmann::json& tas, const nlohmann::json& cell, const std::string& stage,
    const nlohmann::json& config, double turnsRatio, double inputVoltage, double outputVoltage, double loadResistance,
    double operatingFrequency, double switchDuty, double magnetizingInductance, double primaryResonantInductance,
    double primaryResonantCapacitance, double secondaryResonantInductance, double secondaryResonantCapacitance, double ratedPower);

/**
 * @brief Design a symmetric CLLC bidirectional resonant converter (full bridge both sides).
 * @param tasInputs Single-output spec (designRequirements + operatingPoints[0]). Quality factor 0.3 and
 *        the k = Lm/Lr1 = 4.45 inductance ratio match MKF's Cllc defaults; the tank is designed to resonate at
 *        fr = designRequirements.switchingFrequency and driven at operatingFrequency (above fr for the default
 *        margin for the stated efficiency; see two_sided_resonant_operating_point).
 * @return A design struct (turns ratio, both tanks Lr1/Cr1/Lr2/Cr2, Lm, load, output cap).
 */
CllcDesign design_cllc(const nlohmann::json& tasInputs);
/**
 * @brief Assemble a CLLC design into a full TAS topology document (with simulation.initialConditions).
 * @param d A design returned by design_cllc().
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_cllc_tas(const CllcDesign& d);

} // namespace Kirchhoff
