#pragma once
/// @file RectifiedRipple.hpp
/// @brief What the capacitor behind a full-wave rectifier fed by a solved resonant tank carries, per ampere of load.
#include <algorithm>
#include <cmath>
#include <vector>
#include "CapacitorCurrent.hpp"
#include "ConverterAnalytical.hpp"

namespace Kirchhoff {

/// `perAmpere`: the rectified current less its mean. `chargeTime`: the time for which one ampere would move the charge the
/// capacitor takes in while that is positive (ripple voltage = load current * chargeTime / C).
/// secondCapacitorPeak: the receiving side's resonant capacitor's peak voltage, normalised as the tank's (0 without one).
struct RectifiedRipple { CapacitorCurrent perAmpere; double chargeTime; double secondCapacitorPeak; };

/// The tank's current less the magnetizing one, which makes its pulses sharper than half sines (ABT #4084).
inline RectifiedRipple rectified_ripple(const analytical::SrcExactTank& tank, double resonantFrequency) {
    constexpr int kSamples = 100;   // of the half period
    double mean = 0.0, square = 0.0, peak = 0.0, above = 0.0, second = 0.0;
    std::vector<double> currents;
    for (int s = 0; s < kSamples; ++s) {
        const auto state = tank.state(tank.halfPeriod * (s + 0.5) / kSamples);
        const double current = std::fabs(state.i - state.im);
        mean += current / kSamples;
        square += current * current / kSamples;
        peak = std::max(peak, current);
        second = std::max(second, std::fabs(state.v2));
        currents.push_back(current);
    }
    for (double current : currents) above += std::max(0.0, current - mean) / kSamples;
    return {CapacitorCurrent{std::sqrt(std::max(0.0, square / (mean * mean) - 1.0)), peak / mean},
            above / mean / (2.0 * tank.frequencyRatio * resonantFrequency), second};
}
inline RectifiedRipple worst_of(const RectifiedRipple& a, const RectifiedRipple& b) {
    return {worst_of(a.perAmpere, b.perAmpere), std::max(a.chargeTime, b.chargeTime), std::max(a.secondCapacitorPeak, b.secondCapacitorPeak)};
}

}  // namespace Kirchhoff
