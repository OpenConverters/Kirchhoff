#pragma once

// The current a capacitor of the power stage carries in steady state, at the worst point of the input range: what its
// designRequirements state as minimumRippleCurrent, and what bounds its series resistance (ABT #3968). Its mean is zero.

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace Kirchhoff {

struct CapacitorCurrent {
    double rms = 0.0;          // [A]
    double peakToPeak = 0.0;   // [A]
};

// The larger of two operating points, each figure on its own.
inline CapacitorCurrent worst_of(const CapacitorCurrent& a, const CapacitorCurrent& b) {
    return {std::max(a.rms, b.rms), std::max(a.peakToPeak, b.peakToPeak)};
}

// Behind an inductor: the inductor's triangular ripple.
inline CapacitorCurrent inductor_fed(double ripplePeakToPeak) {
    return {ripplePeakToPeak / std::sqrt(12.0), ripplePeakToPeak};
}

// The same with a dead time after each of the bridge's two intervals (all three as fractions of the period): the winding has
// no voltage in it and the current drops by `deadDrop`. The current rises over the whole ripple, drops, covers what the two
// drops leave of the ripple in the other interval, and drops again, so it stays closer to its mean than a triangle.
inline CapacitorCurrent inductor_fed(double ripplePeakToPeak, double rise, double other, double dead, double deadDrop) {
    const double top = 0.5 * ripplePeakToPeak, next = top - deadDrop;
    const double meanSquare = (rise * top * top + other * next * next + 2.0 * dead * (top * top + top * next + next * next)) / 3.0;
    return {std::sqrt(meanSquare), ripplePeakToPeak};
}

// Fed by a current that is on for part of the period and zero for the rest, with the load drawing its mean all the time.
inline CapacitorCurrent pulse_fed(double pulseRmsOverPeriod, double pulsePeak, double loadCurrent) {
    const double square = pulseRmsOverPeriod * pulseRmsOverPeriod - loadCurrent * loadCurrent;
    if (!(square > 0.0)) throw std::logic_error("pulse_fed: a pulsed current's rms must exceed its mean");
    return {std::sqrt(square), pulsePeak};
}

// Between two inductors (SEPIC, Cuk, Zeta): one inductor's current for `duty` of the period, the other's, in the opposite
// direction, for the rest.
inline CapacitorCurrent between_inductors(double duty, double onCurrent, double onRipple, double offCurrent, double offRipple) {
    return {std::sqrt(duty * (onCurrent * onCurrent + onRipple * onRipple / 12.0) +
                      (1.0 - duty) * (offCurrent * offCurrent + offRipple * offRipple / 12.0)),
            onCurrent + 0.5 * onRipple + offCurrent + 0.5 * offRipple};
}

// Behind a full-wave rectifier fed by a resonant tank: half-sine pulses of the tank's own width, two per switching
// period, touching at or above the resonance (the shape cfg::capacitance_for_resonant_pulses sizes for).
inline CapacitorCurrent resonant_fed(double loadCurrent, double switchingFrequency, double resonantFrequency) {
    const double pulse = std::max(switchingFrequency, resonantFrequency);
    const double peak = 0.5 * M_PI * pulse / switchingFrequency * loadCurrent;
    return pulse_fed(peak * std::sqrt(0.5 * switchingFrequency / pulse), peak, loadCurrent);
}

}  // namespace Kirchhoff
