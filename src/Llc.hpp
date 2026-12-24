#pragma once

// Kirchhoff::Llc — LLC resonant converter (19th topology, first resonant tank). A half-bridge drives a
// series Lr-Cr resonant tank in series with the transformer magnetizing inductance Lm (the "LLC" =
// Lr + Lm + Cr); a center-tapped full-wave rectifier feeds the output. The voltage gain is set by the
// switching frequency relative to the tank resonance fr = 1/(2π√(Lr·Cr)); the converter is operated at
// a fixed fsw (here below fr, gain > 1). Port of MKF Llc (half-bridge, center-tapped rectifier).
//
// New piece vs the PWM bridges: a RESONANT tank (explicit Lr + Cr + Lm) instead of a duty/phase-set
// square wave — the output follows the tank's frequency response, not a duty ratio.
//
// Fidelity note (surfaced): MKF's LLC deck abstracts the half-bridge to an IDEAL ±Vbus/2 bipolar
// voltage source (no switches) and uses a near-ideal rectifier diode (N=0.01, ~0 V drop). Kirchhoff
// builds the REAL converter — a split-cap half-bridge of actual switches (with ZVS body diodes) plus
// standard N=1 rectifier diodes. The two agree to ~2–2.5 % on Vout (the real switches' ZVS transitions
// + the ~0.9 V diode drop vs MKF's ideal source + ~0 V diode). LLC.h itself notes ±10 % vs bench is
// normal, so the resonant family is compared at a documented 3 % tolerance.

#include <nlohmann/json.hpp>
#include <vector>
#include "CapacitorCurrent.hpp"
#include "Fidelity.hpp"
#include "Rectifier.hpp"

namespace Kirchhoff {

// One isolated output rail (multi-output LLC, ABT #86). outputs[0] mirrors the top-level scalar fields
// (the main/measured rail); outputs[1..] are additional isolated secondaries. Each carries its own turns
// ratio n_i (sized so n_i·(Vout_i+…Vd_i) matches the shared bridge drive → every secondary reflects to the
// same primary clamp and conducts together), rectifier diode drop, output cap, load, and (currentDoubler
// only) output inductor. The shared Lr–Cr–Lm tank is sized against the SUM of reflected loads (parallel Rac).
// `voltage` is the MAGNITUDE |Vout_i|; `polarity` (+1 / -1) is the sign the caller asked for
// (ABT #904). A negative rail is magnetically identical to its positive twin, so every design
// computation runs on the magnitude and only the output-side TERMINAL LABELS swap: the node that
// would have been the rail becomes secondary ground and vice versa. Nothing is reversed.
struct LlcOutputLeg {
    double voltage, power, turnsRatio, diodeDrop, loadResistance, outputCapacitance, outputInductance;
    CapacitorCurrent outputCapacitorCurrent;   // at the worst input voltage
    int polarity;
};

struct LlcDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double outputVoltage, outputPower, switchingFrequency, efficiency;
    double turnsRatio;                // n = (k_bridge·Vin_nom) / Vout (per CT half-winding; doubled for VD)
    double resonantInductance;        // Lr
    double resonantCapacitance;       // Cr
    double magnetizingInductance;     // Lm = Ln·Lr
    double resonantFrequency;         // fr = config.resonantFrequency, else √(fmin·fmax)
    double operatingFrequency;        // the frequency the bridge is driven at (the operating point's frequency):
                                      // fr for an engine-sized turns ratio (unity gain there), the FHA-solved
                                      // frequency for a pinned turns ratio, or switchingFrequency when
                                      // config.driveAtSwitchingFrequency asks for an open-loop point (ABT #1503)
    double requiredGain;              // tank gain the main rail needs: n·(Vout+Vd_total)/(η·k_bridge·Vin); under
                                      // driveAtSwitchingFrequency the FHA gain the tank realizes at that frequency,
                                      // and outputVoltage/outputPower/outputs[] then carry the DELIVERED rails (ABT #1539)
    double switchDuty;                // per-switch on-fraction (~0.45, complementary with dead time)
    double loadResistance;
    double outputCapacitance;
    RectifierType rectifierType = RectifierType::CenterTapped;  // CT default (matches MKF Llc + the fixture)
    double outputInductance;          // CURRENT_DOUBLER only: each of the two output inductors Lo1/Lo2
    bool fullBridge = false;          // false = split-cap half-bridge (±Vin/2, MKF default); true = 4-MOSFET
                                      // full-bridge primary (±Vin, bridge factor 1.0) — config.bridgeType (ABT #91)
    std::vector<LlcOutputLeg> outputs;   // >=1 entry; [0] duplicates the scalars above (ABT #86)
    nlohmann::json config;
};

/**
 * @brief Design a half-bridge LLC resonant converter (center-tapped rectifier).
 * @param tasInputs Single-output spec (designRequirements + operatingPoints[0]). The resonant design
 *        knobs (quality factor 0.4, inductance ratio 5, fr from an 80–200 kHz band, half-bridge) match
 *        MKF's Llc defaults; the operating-point switching frequency sets where on the gain curve the
 *        converter runs.
 * @return A design struct (turns ratio, Lr, Cr, Lm, resonant frequency, load, output cap).
 */
LlcDesign design_llc(const nlohmann::json& tasInputs);
/**
 * @brief Find the switching frequency in [fmin, fmax] at which the LLC tank's FHA gain equals requiredGain.
 *        Among several solutions the highest frequency is taken (the inductive, ZVS side of the gain peak).
 * @throws std::invalid_argument naming the required gain and the gain range the band reaches when no
 *         frequency in the band gives it, or when the only solution leaves the tank input capacitive.
 */
double solve_llc_operating_frequency(double requiredGain, double fmin, double fmax, double magnetizingInductance,
                                     double seriesResonantInductance, double resonantCapacitance,
                                     double reflectedLoadResistance);
/**
 * @brief Assemble an LLC design into a full TAS topology document.
 * @param d A design returned by design_llc().
 * @return A TAS document (JSON); pass it to Kirchhoff::tas_to_ngspice() for a runnable deck.
 */
nlohmann::json build_llc_tas(const LlcDesign& d);

} // namespace Kirchhoff
