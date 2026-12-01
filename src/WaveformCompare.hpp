#pragma once
// Waveform comparison: ONE shared set of methods for every gate that compares a Kirchhoff waveform (analytical
// solver, MKF, a second simulator) against a reference trace (ngspice), and for plots/reports that need a
// spike-preserving thinned trace (ABT #2721).
//
//   1. Common grid + linear interpolation, with error statistics (max |a-b| with where it happens, RMS, range).
//   2. Edge-aware comparison for switched circuits: the trace is cut at the switching corners the converter
//      model already knows (fsw, duty, dead time, phase), and each window is compared by its integral
//      (volt-seconds / charge, on each trace's OWN samples) and by its settled value just before the corner
//      that ends it. Pointwise error AT an edge is dominated by where each simulator happened to put its time
//      points; the window integral and the settled level are not.
//   3. Periodic steady-state comparison for free-running / phase-drifting waveforms (QR valleys, resonant
//      tanks): period from the median spacing of rising mid-level crossings, then mean, RMS and 2 % / 98 %
//      quantile levels over a whole number of periods.
//   4. Min/max bucket decimation (per bucket and per series the min and max sample survive, plus both ends).
//   5. Phase wrapping for AC comparisons.
//   6. The phase-invariant NRMSE the gates have always used (one copy instead of nine).
//
// Every method THROWS a WaveformCompareError (with a Reason enum) on malformed input: empty or mismatched
// vectors, non-monotonic time, a request outside the data, a zero reference. Nothing is clamped, held or
// extrapolated. Verdicts are enums.
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {
namespace wavecmp {

enum class Reason {
    EMPTY_INPUT,             // a vector has fewer samples than the method needs
    SIZE_MISMATCH,           // time and value (or two compared sequences) differ in length
    NON_MONOTONIC_TIME,      // time decreases somewhere (equal consecutive times are allowed)
    OUT_OF_RANGE,            // a requested time / window / corner lies outside the data
    NO_OVERLAP,              // the two traces share no time span
    ZERO_REFERENCE,          // the normalisation (reference RMS / peak-to-peak) is zero
    INVALID_PARAMETER,       // a tolerance, count or fraction is not a usable number
    TOO_FEW_CROSSINGS,       // the periodic check found fewer than 3 rising mid-level crossings
    NO_COMMON_SAMPLES,       // no window shares a computed time point between the two traces
};

class WaveformCompareError : public std::invalid_argument {
public:
    WaveformCompareError(Reason reason, const std::string& message)
        : std::invalid_argument(message), reason_(reason) {}
    Reason reason() const { return reason_; }
private:
    Reason reason_;
};

enum class Verdict { PASS, FAIL };

// A sampled trace. time must be non-decreasing and the same length as value.
struct Trace {
    std::vector<double> time;
    std::vector<double> value;
};

// Throws unless the trace is well formed (>= 2 samples, same lengths, non-decreasing time).
void validate(const Trace& trace, const std::string& who);

// ---- 1. interpolation, resampling, common grid, error statistics ----

// Linear interpolation at t. Throws OUT_OF_RANGE when t is outside [time.front(), time.back()].
double interpolate(const Trace& trace, double t);

// N uniform samples at tBegin + span·k/N, k = 0..N-1 (one period, end excluded: the periodic sequence the
// phase-invariant NRMSE expects). Throws OUT_OF_RANGE when the window is not inside the trace.
std::vector<double> resample_uniform(const Trace& trace, double tBegin, double span, std::size_t n);

// The last whole `period` that ends on or before the trace's end and starts at a whole number of periods from
// t = 0 (switching decks count every PULSE delay from t = 0), rebased to [0, period]. The ends are
// interpolated, the inner samples kept as computed. Throws OUT_OF_RANGE when no whole period fits.
Trace last_whole_period(const Trace& trace, double period);

// A periodic waveform stored as one period WITHOUT its closing point (MAS waveforms: N samples at T·k/N, the last
// at T·(N−1)/N) closed at t = period with its first value, so it can be interpolated over all of [0, period].
// Returned unchanged when it already ends at `period` (within 1e-9 relative). Throws OUT_OF_RANGE unless it starts
// at 0 and ends at or before `period`.
Trace close_period(const Trace& onePeriod, double period);

// The last `span` of the trace, whatever its phase, rebased to [0, span] (ends interpolated). For phase-free
// comparisons (periodic_compare) of a deck whose stop time is not on a period boundary. Throws OUT_OF_RANGE
// when the trace is shorter than `span`.
Trace last_span(const Trace& trace, double span);

// Union of both time grids over their overlap; points closer than relativeMergeTolerance × overlap span are
// merged into one. Throws NO_OVERLAP when the traces share no span.
std::vector<double> common_grid(const Trace& a, const Trace& b, double relativeMergeTolerance);

struct ErrorStats {
    double maxAbsError;           // max |test - reference| on the common grid
    double timeOfMaxError;
    double referenceAtMaxError;
    double testAtMaxError;
    double rmsError;              // time-weighted (trapezoid) RMS of test - reference
    double referenceRange;        // max - min of the reference on the grid
    double maxAbsReference;
    std::size_t gridSize;
};

ErrorStats compare_on_common_grid(const Trace& reference, const Trace& test, double relativeMergeTolerance);

// ---- 6. phase-invariant NRMSE (the historical gate metric) ----

enum class NrmseNormalisation {
    REFERENCE_RMS,      // error RMS / reference RMS
    REFERENCE_AC_RMS,   // both means removed, error RMS / reference AC RMS (ripple SHAPE only)
};

struct ShiftedNrmse {
    double nrmse;
    std::size_t bestShift;   // a[(k + bestShift) % N] aligns with b[k]
};

// Minimum over every circular shift of `test` of RMS(test_shifted - reference) / normalisation(reference).
// Both sequences are one period of N uniform samples. Throws SIZE_MISMATCH / EMPTY_INPUT / ZERO_REFERENCE.
ShiftedNrmse phase_invariant_nrmse_with_shift(const std::vector<double>& test, const std::vector<double>& reference,
                                              NrmseNormalisation normalisation);
double phase_invariant_nrmse(const std::vector<double>& test, const std::vector<double>& reference,
                             NrmseNormalisation normalisation);

// ---- 2. edge-aware comparison ----

struct EdgeAwareOptions {
    double integralFraction;      // window-integral diff allowed as a fraction of the largest |window integral|
    double pointwiseTolerance;    // settled-value tolerance (signal units); also tol × window length for integrals
    double settledGuardFraction;  // the settled value is read this fraction of the window before its end corner
    double relativeMergeTolerance;// corners / shared samples closer than this × span are the same point
};

enum class SettledStatus {
    COMPARED,            // both settled values were read and compared
    NO_COMMON_SAMPLE,    // (uniform-window mode only) no time point both traces computed lies in this window
};

struct WindowComparison {
    double tBegin;
    double tEnd;
    double referenceIntegral;
    double testIntegral;
    double integralError;          // |test - reference|
    double integralAllowance;      // max(integralFraction × largest, pointwiseTolerance × window length)
    SettledStatus settledStatus;
    double settledTime;            // where the settled values were read
    double referenceSettled;
    double testSettled;
    double settledError;           // |test - reference| (0 when not compared)
    Verdict integralVerdict;
    Verdict settledVerdict;        // PASS when not compared
};

struct EdgeAwareResult {
    std::vector<WindowComparison> windows;
    double largestReferenceIntegral;  // max |window integral| of the reference
    std::size_t worstIntegralWindow;  // window with the largest integralError / integralAllowance
    double worstIntegralRatio;
    std::size_t worstSettledWindow;   // window with the largest settledError / pointwiseTolerance
    double worstSettledRatio;
    Verdict verdict;
};

// Windows between the switching corners (plus tBegin and tEnd). Corners must lie inside [tBegin, tEnd].
EdgeAwareResult edge_aware_compare(const Trace& reference, const Trace& test, std::vector<double> corners,
                                   double tBegin, double tEnd, const EdgeAwareOptions& options);

// No corners (sinusoidal drive): `windowCount` equal windows; the settled values are read only at time points
// both traces computed (the last shared one in each window). Throws NO_COMMON_SAMPLES if no window has one.
EdgeAwareResult edge_aware_compare_uniform(const Trace& reference, const Trace& test, double tBegin, double tEnd,
                                           std::size_t windowCount, const EdgeAwareOptions& options);

// Trapezoid integral of the trace over [a, b] on its own samples, the ends interpolated.
double window_integral(const Trace& trace, double a, double b);

// ---- 3. periodic steady-state comparison ----

struct PeriodicOptions {
    double settleTime;              // samples before this are ignored
    double hysteresisFraction;      // re-arm below mid − hysteresisFraction × peak-to-peak (ticket: 0.10)
    double periodRelativeTolerance; // ticket: 0.01
    double levelTolerance;          // mean / RMS / quantile tolerance, fraction of reference peak-to-peak (0.01)
    double tailQuantileTolerance;   // 2 % / 98 % quantile tolerance (fraction of ref p-p) — 0.03 for spiky waves
};

struct PeriodicSignature {
    double period;          // median spacing of the rising mid-level crossings
    std::size_t crossings;
    double tBegin;          // first crossing used
    double tEnd;            // tBegin + a whole number of periods (a crossing)
    double mean;            // time-weighted over [tBegin, tEnd]
    double rms;
    double quantile02;
    double quantile98;
    double peakToPeak;      // of the settled part
};

PeriodicSignature periodic_signature(const Trace& trace, double settleTime, double hysteresisFraction);

enum class PeriodicMetric { PERIOD, MEAN, RMS, QUANTILE_02, QUANTILE_98 };

struct PeriodicComparison {
    PeriodicSignature reference;
    PeriodicSignature test;
    double periodRelativeError;
    double meanError;        // all level errors are |test - reference| / reference peak-to-peak
    double rmsError;
    double quantile02Error;
    double quantile98Error;
    std::vector<PeriodicMetric> failed;
    Verdict verdict;
};

PeriodicComparison periodic_compare(const Trace& reference, const Trace& test, const PeriodicOptions& options);

// One period [0, period] of a closed waveform repeated `count` times (for comparing an analytical single period
// with a multi-period simulation). The duplicated seam point is dropped. Throws OUT_OF_RANGE unless the trace
// spans exactly [0, period] (within 1e-9 relative).
Trace tile_period(const Trace& onePeriod, double period, std::size_t count);

// ---- 4. min/max bucket decimation ----

struct Decimated {
    std::vector<std::size_t> indices;           // kept sample indices, ascending
    std::vector<double> time;
    std::vector<std::vector<double>> series;    // one per input series, at `indices`
};

// Keeps both ends and, per bucket of equal TIME span and per series, the index of the min and the max sample.
// Every series must have time.size() samples.
Decimated decimate_min_max(const std::vector<double>& time, const std::vector<std::vector<double>>& series,
                           std::size_t buckets);

// ---- 5. phase wrap ----

double wrap_phase_degrees(double degrees);   // into (-180, 180]
double wrap_phase_radians(double radians);   // into (-pi, pi]
double phase_difference_degrees(double a, double b);   // wrap(a - b)

std::string to_string(Reason reason);
std::string to_string(Verdict verdict);
std::string to_string(PeriodicMetric metric);

}  // namespace wavecmp
}  // namespace Kirchhoff
