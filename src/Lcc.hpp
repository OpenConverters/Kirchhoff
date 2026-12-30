#pragma once

// Kirchhoff::Lcc — the LCC (series-parallel) resonant converter (ABT #1438). A half or full bridge drives a
// square ±Vb into a series Lr–Cs, then a parallel capacitor Cp across the transformer, a full-bridge diode
// rectifier and a capacitive output filter. Cp sits on the secondary by default — the high-voltage case, where
// the winding capacitance IS the parallel capacitor — or on the primary as a discrete part
// (config.parallelCapacitorSide). Frequency-controlled, operated above the tank's load-dependent resonance so
// the bridge commutates on the tank current (ZVS).
//
// No MKF model exists, and FHA is poor for a capacitive-filter LCC (Cp charges between rectifier conduction
// intervals), so the design is solved on the exact steady state (solve_lcc) and validated against ngspice.

#include <optional>
#include <nlohmann/json.hpp>
#include <array>
#include <vector>
#include "Fidelity.hpp"

namespace Kirchhoff {

namespace analytical {

// The tank referred to the primary. The bridge applies +Vb for half the period and −Vb for the other (50 %,
// commutation inside the dead time ignored); the rectifier clamps the parallel capacitor at ±Vc =
// ±n·(Vo + Vd_path) while it conducts (the output capacitor taken as a stiff voltage).
struct LccCircuit {
    double busVoltage;              // Vb
    double clampVoltage;            // Vc, primary-referred
    double seriesInductance;        // Lr
    double seriesCapacitance;       // Cs
    double parallelCapacitance;     // Cp, primary-referred (a secondary Cp is Cp_sec / n²)
    double magnetizingInductance;   // Lm, across Cp
    double switchingFrequency;
    double rectifierLeakage = 0;    // the transformer's leakage between Cp and the rectifier (Cp on the primary)
};

// One period of the steady state (half-wave antisymmetric). Currents primary-referred, the rectifier current
// signed (+ while the +Vc clamp conducts).
struct LccSteadyState {
    double period;
    std::vector<double> time, bridgeVoltage, tankCurrent, seriesCapacitorVoltage, parallelCapacitorVoltage,
        magnetizingCurrent, rectifierCurrent,
        rectifierVoltage;           // at the rectifier: ±Vc while it conducts, else the parallel capacitor's
    double rectifierCurrentMean;    // mean |rectifier current| over the period (primary-referred)
    double tankCurrentAtTurnOff;    // tank current as the +Vb half ends: > 0 is inductive (the node swings
                                    // onto the other rail in the dead time, ZVS)
    std::array<double, 5> initialState;   // (i, vs, vp, im, ir) at t = 0: a warm start for a nearby solve; ir, the
                                          // rectifier current, is 0 without a leakage before the rectifier
};

// Throws on non-positive elements, and when the periodic state does not converge. `guess` (a nearby solution's
// initialState) skips the cold settling.
LccSteadyState solve_lcc(const LccCircuit& c, const std::array<double, 5>* guess = nullptr);

// The clamp voltage a resistive load R (at the clamp, primary-referred) settles at: Vc = R·mean|irect|.
// c.clampVoltage is ignored and set in the returned state's circuit; Throws if no Vc in (0, ∞) balances.
struct LccLoadedState { double clampVoltage; LccSteadyState state; };
LccLoadedState solve_lcc_loaded(LccCircuit c, double loadResistance);

} // namespace analytical

struct LccDesign {
    double inputVoltage, inputVoltageMin, inputVoltageMax;
    double outputVoltage, outputPower, efficiency;
    double switchingFrequency;            // the drive frequency at the operating point (the spec's unless n is pinned)
    double frequencyAtMinimumInput;       // frequency control range across the input range, full load
    double frequencyAtMaximumInput;
    double seriesResonantFrequency;       // 1/(2π√(Lr·Cs))
    double diodeDrop;
    double turnsRatio;                    // the tank's n: Np/Ns times the coupling (Cp on the secondary) or over it (primary)
    double windingTurnsRatio;             // Np/Ns
    double seriesInductance, seriesCapacitance;   // the tank's Lr: discreteSeriesInductance + the leakage, Cp on the secondary
    double discreteSeriesInductance;
    double parallelCapacitance;           // the tank's parallel capacitance, on its side (secondary: secondary-side value)
    // config.rectifierJunctionCapacitance (per diode, F; 0 when not given): the full-bridge rectifier's own capacitance
    // (Cj across the winding while every diode blocks — exactly when Cp acts), referred to Cp's side. The discrete
    // Cp part is parallelCapacitance − this, so the bound rectifier and the part together make the designed tank.
    double rectifierCapacitance = 0;
    double discreteParallelCapacitance;
    bool parallelOnSecondary = true;
    double magnetizingInductance;         // the tank's, across Cp
    double windingInductance;             // the primary's self inductance
    double leakageInductance;             // of the transformer, seen at the primary: windingInductance (1 − coupling²)
    double rectifierLeakage;              // the same between Cp and the rectifier, 0 with Cp on the secondary
    bool fullBridge = false;
    double splitCapacitance, balancingResistance;   // half bridge
    double splitCapacitorPeakVoltage = 0.0;   // each one's, ripple included, at the highest input
    double deadTimeFraction;
    double loadResistance, outputCapacitance;
    nlohmann::json config;
    std::optional<double> isolationVoltage;   // [V] as the spec states it: the transformer then has an insulation requirement
};

/**
 * @brief Design an LCC resonant converter (capacitive output filter, full-bridge rectifier).
 *
 * config: parallelCapacitorSide (secondary | primary), bridgeType (halfBridge | fullBridge),
 * qualityFactor Q = √(Lr/Cs)/Rac (1.0), capacitanceRatio Cp/Cs (1.0), resonanceRatio fs/fr (1.6),
 * inductanceRatio Lm/Lr (10), transformerCoupling (0.999: its leakage is part of the tank on either side of Cp),
 * deadTimeFraction (0.02), outputVoltageRipple (0.01).
 * The turns ratio follows from the exact gain at the spec frequency; a pinned turns ratio moves the frequency
 * instead. Throws when Vin_min needs more gain than the tank has above its peak, or a corner loses ZVS.
 */
LccDesign design_lcc(const nlohmann::json& tasInputs);
nlohmann::json build_lcc_tas(const LccDesign& d);

} // namespace Kirchhoff
