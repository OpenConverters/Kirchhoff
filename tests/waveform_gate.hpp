#pragma once
// Gate-side policy for the shared waveform comparison methods (src/WaveformCompare.*, ABT #2721): ONE set of
// edge-aware / periodic tolerances for every analytical-vs-ngspice gate, the switching corners read from the
// converter model's own TAS drive (no deck parsing), and a one-line report per check so a failing window is
// named with its numbers.
#include <nlohmann/json.hpp>

#include "WaveformCompare.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace wavegate {

using namespace Kirchhoff::wavecmp;

// Edge-aware policy: each window's integral within 5 % of the largest window integral (or 5 % of the reference
// peak-to-peak × the window length), each settled level within 5 % of the reference peak-to-peak, read 5 % of
// the window before its end corner.
constexpr double kEdgeFraction = 0.05;
constexpr double kSettledGuard = 0.05;
// Periodic policy (the ticket's numbers): period within 1 %, mean / RMS / quantiles within 1 % of the reference
// peak-to-peak (tails 3 % on spiky waves), crossings re-armed 10 % of peak-to-peak below mid-level.
constexpr double kPeriodTolerance = 0.01;
constexpr double kLevelTolerance = 0.01;
constexpr double kSpikyTailTolerance = 0.03;
constexpr double kHysteresis = 0.10;

inline double peak_to_peak(const Trace& t) {
    const auto mm = std::minmax_element(t.value.begin(), t.value.end());
    return *mm.second - *mm.first;
}

// Every gate-edge instant in one switching period [0, period), from the TAS pwm stimuli (phase → delay, duty →
// on-time; the same numbers the deck's PULSE sources are written from). A held gate (duty 0 or 1) has no edge.
// Throws if a stimulus runs at another frequency: its edges do not repeat every `period`.
inline std::vector<double> pwm_corners(const nlohmann::json& tas, double period) {
    std::vector<double> corners;
    for (const auto& st : tas.at("simulation").at("stimulus")) {
        const auto& wf = st.at("waveform");
        if (wf.at("type").get<std::string>() != "pwm") continue;
        const double f = wf.at("frequency").get<double>();
        if (std::abs(f * period - 1.0) > 1e-9)
            throw std::invalid_argument("pwm_corners: stimulus " + st.at("component").get<std::string>() + " runs at " +
                                        std::to_string(f) + " Hz, not 1/period");
        const double duty = wf.at("dutyCycle").get<double>();
        if (duty <= 0.0 || duty >= 1.0) continue;
        // `phase` is optional in the pwm waveform schema; absent means the gate rises at t = 0 (TasAssembler
        // writes PULSE delay 0 for it), so this mirrors the deck writer rather than inventing a value.
        const double phase = wf.contains("phase") ? wf.at("phase").get<double>() : 0.0;
        double rise = std::fmod(phase / 360.0, 1.0);
        if (rise < 0.0) rise += 1.0;
        corners.push_back(period * rise);
        corners.push_back(period * std::fmod(rise + duty, 1.0));
    }
    if (corners.empty()) throw std::invalid_argument("pwm_corners: the TAS has no switching pwm stimulus");
    return corners;
}

inline EdgeAwareOptions edge_options(const Trace& reference) {
    const double pp = peak_to_peak(reference);
    return EdgeAwareOptions{kEdgeFraction, kEdgeFraction * pp, kSettledGuard, 1e-9};
}

inline PeriodicOptions periodic_options(bool spiky) {
    return PeriodicOptions{0.0, kHysteresis, kPeriodTolerance, kLevelTolerance,
                           spiky ? kSpikyTailTolerance : kLevelTolerance};
}

inline std::vector<double> negated(std::vector<double> v) {
    for (double& x : v) x = -x;
    return v;
}

inline Trace flipped(Trace t) {
    for (double& v : t.value) v = -v;
    return t;
}

// The polarity of the deck's period that matches the solver's on the ALIGNED time base (the smaller time-weighted
// RMS error on the common grid). For gates that fold the branch-current sign: the phase-invariant NRMSE cannot
// choose it for a half-wave-symmetric waveform, where −x(t) = x(t + T/2) scores the same either way.
inline Trace aligned_polarity(const Trace& deckPeriod, const Trace& solverPeriod) {
    const Trace neg = flipped(deckPeriod);
    const double ePos = compare_on_common_grid(deckPeriod, solverPeriod, 1e-9).rmsError;
    const double eNeg = compare_on_common_grid(neg, solverPeriod, 1e-9).rmsError;
    return eNeg < ePos ? neg : deckPeriod;
}

// The edge-aware check over one period [0, period]: reference = the deck's last whole period, test = the
// solver's period, windows between the TAS corners. Prints one line, the worst windows named in units of T.
inline EdgeAwareResult edge_gate(const std::string& label, const Trace& reference, const Trace& test,
                                 const std::vector<double>& corners, double period) {
    const EdgeAwareResult r = edge_aware_compare(reference, test, corners, 0.0, period, edge_options(reference));
    const WindowComparison& wi = r.windows[r.worstIntegralWindow];
    const WindowComparison& ws = r.windows[r.worstSettledWindow];
    std::cerr << "    [edge " << label << "] " << to_string(r.verdict) << "  " << r.windows.size() << " windows"
              << "  worst integral [" << wi.tBegin / period << ", " << wi.tEnd / period << "]T ratio "
              << r.worstIntegralRatio << " (ref " << wi.referenceIntegral << ", test " << wi.testIntegral << ")"
              << "  worst settled [" << ws.tBegin / period << ", " << ws.tEnd / period << "]T ratio "
              << r.worstSettledRatio << " (ref " << ws.referenceSettled << ", test " << ws.testSettled << ")\n";
    return r;
}

// The periodic check: reference = the deck's last `periods` periods (any phase), test = the solver's single
// period tiled to the same count.
inline PeriodicComparison periodic_gate(const std::string& label, const Trace& deck, const Trace& solverPeriod,
                                        double period, std::size_t periods, bool spiky) {
    const Trace ref = last_span(deck, period * static_cast<double>(periods));
    const Trace test = tile_period(solverPeriod, period, periods);
    const PeriodicComparison c = periodic_compare(ref, test, periodic_options(spiky));
    std::cerr << "    [periodic " << label << "] " << to_string(c.verdict) << "  period ref/test "
              << c.reference.period / period << "/" << c.test.period / period << " T"
              << "  errors (of ref p-p " << c.reference.peakToPeak << "): mean " << c.meanError << " rms " << c.rmsError
              << " q02 " << c.quantile02Error << " q98 " << c.quantile98Error;
    for (PeriodicMetric m : c.failed) std::cerr << "  FAIL:" << to_string(m);
    std::cerr << "\n";
    return c;
}

}  // namespace wavegate
