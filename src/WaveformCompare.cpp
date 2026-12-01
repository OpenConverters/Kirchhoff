// Waveform comparison methods (ABT #2721). See WaveformCompare.hpp for the contract of each method.
#include "WaveformCompare.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace Kirchhoff {
namespace wavecmp {

namespace {

[[noreturn]] void fail(Reason reason, const std::string& message) {
    throw WaveformCompareError(reason, "wavecmp: " + message);
}

std::string num(double v) {
    std::ostringstream o;
    o.precision(12);
    o << v;
    return o.str();
}

void require_finite_positive(double v, const char* name) {
    if (!std::isfinite(v) || !(v > 0))
        fail(Reason::INVALID_PARAMETER, std::string(name) + " must be a finite number > 0, got " + num(v));
}

void require_fraction(double v, const char* name) {
    if (!std::isfinite(v) || !(v > 0) || !(v < 1))
        fail(Reason::INVALID_PARAMETER, std::string(name) + " must lie in (0, 1), got " + num(v));
}

// Index of the first sample with time > t (upper bound), so the bracket of t is [k-1, k].
std::size_t bracket(const std::vector<double>& time, double t) {
    return static_cast<std::size_t>(std::upper_bound(time.begin(), time.end(), t) - time.begin());
}

double lerp_at(const Trace& tr, std::size_t k, double t) {
    // k = upper bound of t, 1 <= k <= size-1 (callers guarantee t inside the trace and t < time.back()).
    const double t0 = tr.time[k - 1], t1 = tr.time[k];
    if (!(t1 > t0)) return tr.value[k];
    const double f = (t - t0) / (t1 - t0);
    return tr.value[k - 1] + f * (tr.value[k] - tr.value[k - 1]);
}

// Time-weighted samples of the trace over [a, b]: the ends interpolated, the inner samples as computed.
void clip(const Trace& tr, double a, double b, std::vector<double>& t, std::vector<double>& v) {
    t.clear();
    v.clear();
    t.push_back(a);
    v.push_back(interpolate(tr, a));
    for (std::size_t k = bracket(tr.time, a); k < tr.time.size() && tr.time[k] < b; ++k) {
        t.push_back(tr.time[k]);
        v.push_back(tr.value[k]);
    }
    t.push_back(b);
    v.push_back(interpolate(tr, b));
}

// Time-weighted quantile of the piecewise-linear signal sampled by (t, v): each sample carries half of each
// neighbouring interval.
double weighted_quantile(const std::vector<double>& t, const std::vector<double>& v, double q) {
    const std::size_t n = v.size();
    std::vector<std::pair<double, double>> vw(n);
    double total = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        double w = 0.0;
        if (i > 0) w += 0.5 * (t[i] - t[i - 1]);
        if (i + 1 < n) w += 0.5 * (t[i + 1] - t[i]);
        vw[i] = {v[i], w};
        total += w;
    }
    if (!(total > 0)) fail(Reason::EMPTY_INPUT, "quantile over a zero-length span");
    std::sort(vw.begin(), vw.end());
    const double target = q * total;
    double cum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double next = cum + vw[i].second;
        if (next >= target) {
            if (i == 0 || !(vw[i].second > 0)) return vw[i].first;
            const double f = (target - cum) / vw[i].second;
            return vw[i - 1].first + f * (vw[i].first - vw[i - 1].first);
        }
        cum = next;
    }
    return vw.back().first;
}

}  // namespace

void validate(const Trace& trace, const std::string& who) {
    if (trace.time.size() != trace.value.size())
        fail(Reason::SIZE_MISMATCH, who + ": " + std::to_string(trace.time.size()) + " time points but " +
                                    std::to_string(trace.value.size()) + " values");
    if (trace.time.size() < 2)
        fail(Reason::EMPTY_INPUT, who + ": " + std::to_string(trace.time.size()) + " samples, need at least 2");
    for (std::size_t i = 1; i < trace.time.size(); ++i)
        if (trace.time[i] < trace.time[i - 1])
            fail(Reason::NON_MONOTONIC_TIME, who + ": time decreases at sample " + std::to_string(i) + " (" +
                                             num(trace.time[i - 1]) + " -> " + num(trace.time[i]) + ")");
    for (std::size_t i = 0; i < trace.time.size(); ++i)
        if (!std::isfinite(trace.time[i]) || !std::isfinite(trace.value[i]))
            fail(Reason::INVALID_PARAMETER, who + ": non-finite sample at index " + std::to_string(i));
}

double interpolate(const Trace& trace, double t) {
    const double t0 = trace.time.front(), t1 = trace.time.back();
    if (!(t >= t0) || !(t <= t1))
        fail(Reason::OUT_OF_RANGE, "interpolate at t=" + num(t) + " outside the trace [" + num(t0) + ", " + num(t1) + "]");
    if (t == t1) return trace.value.back();
    return lerp_at(trace, bracket(trace.time, t), t);
}

std::vector<double> resample_uniform(const Trace& trace, double tBegin, double span, std::size_t n) {
    validate(trace, "resample_uniform");
    require_finite_positive(span, "span");
    if (n == 0) fail(Reason::INVALID_PARAMETER, "resample_uniform needs n > 0");
    std::vector<double> out(n);
    for (std::size_t k = 0; k < n; ++k)
        out[k] = interpolate(trace, tBegin + span * static_cast<double>(k) / static_cast<double>(n));
    return out;
}

Trace last_whole_period(const Trace& trace, double period) {
    validate(trace, "last_whole_period");
    require_finite_positive(period, "period");
    // Tolerate a stop time a rounding error short of a whole period.
    const double cycles = std::floor(trace.time.back() / period + 1e-9);
    const double tEnd = cycles * period, tBeg = tEnd - period;
    if (cycles < 1.0 || tBeg < trace.time.front())
        fail(Reason::OUT_OF_RANGE, "last_whole_period: trace [" + num(trace.time.front()) + ", " +
                                   num(trace.time.back()) + "] holds no whole period of " + num(period));
    const double tEndClamped = std::min(tEnd, trace.time.back());   // a rounding error short of the period
    Trace out;
    clip(trace, tBeg, tEndClamped, out.time, out.value);
    for (double& t : out.time) t -= tBeg;
    out.time.back() = period;
    return out;
}

Trace close_period(const Trace& onePeriod, double period) {
    validate(onePeriod, "close_period");
    require_finite_positive(period, "period");
    const double eps = 1e-9 * period;
    if (std::abs(onePeriod.time.front()) > eps || onePeriod.time.back() > period + eps)
        fail(Reason::OUT_OF_RANGE, "close_period: trace spans [" + num(onePeriod.time.front()) + ", " +
                                   num(onePeriod.time.back()) + "], not inside one period [0, " + num(period) + "]");
    Trace out = onePeriod;
    if (period - out.time.back() > eps) {
        out.time.push_back(period);
        out.value.push_back(out.value.front());
    } else {
        out.time.back() = period;
    }
    return out;
}

Trace last_span(const Trace& trace, double span) {
    validate(trace, "last_span");
    require_finite_positive(span, "span");
    const double tEnd = trace.time.back(), tBeg = tEnd - span;
    if (tBeg < trace.time.front())
        fail(Reason::OUT_OF_RANGE, "last_span: trace [" + num(trace.time.front()) + ", " + num(tEnd) +
                                   "] is shorter than " + num(span));
    Trace out;
    clip(trace, tBeg, tEnd, out.time, out.value);
    for (double& t : out.time) t -= tBeg;
    out.time.back() = span;
    return out;
}

std::vector<double> common_grid(const Trace& a, const Trace& b, double relativeMergeTolerance) {
    validate(a, "common_grid (a)");
    validate(b, "common_grid (b)");
    require_finite_positive(relativeMergeTolerance, "relativeMergeTolerance");
    const double lo = std::max(a.time.front(), b.time.front());
    const double hi = std::min(a.time.back(), b.time.back());
    if (!(hi > lo))
        fail(Reason::NO_OVERLAP, "common_grid: [" + num(a.time.front()) + ", " + num(a.time.back()) + "] and [" +
                                 num(b.time.front()) + ", " + num(b.time.back()) + "] do not overlap");
    const double tol = relativeMergeTolerance * (hi - lo);
    std::vector<double> all;
    all.reserve(a.time.size() + b.time.size() + 2);
    all.push_back(lo);
    all.push_back(hi);
    for (double t : a.time) if (t > lo && t < hi) all.push_back(t);
    for (double t : b.time) if (t > lo && t < hi) all.push_back(t);
    std::sort(all.begin(), all.end());
    std::vector<double> grid;
    grid.push_back(all.front());
    for (std::size_t i = 1; i < all.size(); ++i)
        if (all[i] - grid.back() > tol) grid.push_back(all[i]);
    // Keep the overlap's end exactly (a merged neighbour may have taken its place).
    if (grid.back() != hi) {
        if (hi - grid.back() > tol) grid.push_back(hi);
        else grid.back() = hi;
    }
    return grid;
}

ErrorStats compare_on_common_grid(const Trace& reference, const Trace& test, double relativeMergeTolerance) {
    const std::vector<double> grid = common_grid(reference, test, relativeMergeTolerance);
    ErrorStats s{};
    s.gridSize = grid.size();
    s.maxAbsError = -1.0;
    double refMin = std::numeric_limits<double>::max(), refMax = std::numeric_limits<double>::lowest();
    s.maxAbsReference = 0.0;
    double sq = 0.0, prevT = 0.0, prevE2 = 0.0;
    for (std::size_t i = 0; i < grid.size(); ++i) {
        const double t = grid[i];
        const double r = interpolate(reference, t), x = interpolate(test, t);
        const double e = std::abs(x - r);
        if (e > s.maxAbsError) {
            s.maxAbsError = e;
            s.timeOfMaxError = t;
            s.referenceAtMaxError = r;
            s.testAtMaxError = x;
        }
        refMin = std::min(refMin, r);
        refMax = std::max(refMax, r);
        s.maxAbsReference = std::max(s.maxAbsReference, std::abs(r));
        const double e2 = (x - r) * (x - r);
        if (i > 0) sq += 0.5 * (e2 + prevE2) * (t - prevT);
        prevT = t;
        prevE2 = e2;
    }
    s.rmsError = std::sqrt(sq / (grid.back() - grid.front()));
    s.referenceRange = refMax - refMin;
    return s;
}

ShiftedNrmse phase_invariant_nrmse_with_shift(const std::vector<double>& test, const std::vector<double>& reference,
                                              NrmseNormalisation normalisation) {
    const std::size_t n = reference.size();
    if (n == 0) fail(Reason::EMPTY_INPUT, "phase_invariant_nrmse: empty reference");
    if (test.size() != n)
        fail(Reason::SIZE_MISMATCH, "phase_invariant_nrmse: " + std::to_string(test.size()) + " test samples vs " +
                                    std::to_string(n) + " reference samples");
    const double nd = static_cast<double>(n);
    double meanTest = 0.0, meanRef = 0.0;
    if (normalisation == NrmseNormalisation::REFERENCE_AC_RMS) {
        for (std::size_t k = 0; k < n; ++k) {
            meanTest += test[k] / nd;
            meanRef += reference[k] / nd;
        }
    }
    double ss = 0.0;
    for (double x : reference) ss += (x - meanRef) * (x - meanRef);
    const double norm = std::sqrt(ss / nd);
    if (!(norm > 0))
        fail(Reason::ZERO_REFERENCE, "phase_invariant_nrmse: the reference has zero " +
                                     std::string(normalisation == NrmseNormalisation::REFERENCE_AC_RMS ? "AC " : "") +
                                     "RMS; there is nothing to normalise by");
    ShiftedNrmse best{std::numeric_limits<double>::infinity(), 0};
    for (std::size_t s = 0; s < n; ++s) {
        double acc = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            const double d = (test[(k + s) % n] - meanTest) - (reference[k] - meanRef);
            acc += d * d;
        }
        const double e = std::sqrt(acc / nd) / norm;
        if (e < best.nrmse) best = {e, s};
    }
    return best;
}

double phase_invariant_nrmse(const std::vector<double>& test, const std::vector<double>& reference,
                             NrmseNormalisation normalisation) {
    return phase_invariant_nrmse_with_shift(test, reference, normalisation).nrmse;
}

double window_integral(const Trace& trace, double a, double b) {
    if (!(b > a)) fail(Reason::INVALID_PARAMETER, "window_integral: empty window [" + num(a) + ", " + num(b) + "]");
    std::vector<double> t, v;
    clip(trace, a, b, t, v);
    double s = 0.0;
    for (std::size_t i = 1; i < t.size(); ++i) s += 0.5 * (v[i] + v[i - 1]) * (t[i] - t[i - 1]);
    return s;
}

namespace {

void validate_edge_options(const EdgeAwareOptions& o) {
    require_finite_positive(o.integralFraction, "integralFraction");
    require_finite_positive(o.pointwiseTolerance, "pointwiseTolerance");
    require_fraction(o.settledGuardFraction, "settledGuardFraction");
    require_finite_positive(o.relativeMergeTolerance, "relativeMergeTolerance");
}

void check_window_span(const Trace& reference, const Trace& test, double tBegin, double tEnd) {
    validate(reference, "edge-aware reference");
    validate(test, "edge-aware test");
    if (!(tEnd > tBegin)) fail(Reason::INVALID_PARAMETER, "edge-aware span [" + num(tBegin) + ", " + num(tEnd) + "] is empty");
    for (const Trace* tr : {&reference, &test})
        if (tBegin < tr->time.front() || tEnd > tr->time.back())
            fail(Reason::OUT_OF_RANGE, "edge-aware span [" + num(tBegin) + ", " + num(tEnd) + "] is not inside a trace [" +
                                       num(tr->time.front()) + ", " + num(tr->time.back()) + "]");
}

// Fills integrals + allowances + verdicts and the worst-window summary once the settled values are in.
EdgeAwareResult finish(std::vector<WindowComparison> windows, const EdgeAwareOptions& o) {
    EdgeAwareResult r{};
    r.largestReferenceIntegral = 0.0;
    for (const auto& w : windows) r.largestReferenceIntegral = std::max(r.largestReferenceIntegral, std::abs(w.referenceIntegral));
    r.worstIntegralRatio = std::numeric_limits<double>::lowest();
    r.worstSettledRatio = std::numeric_limits<double>::lowest();
    r.verdict = Verdict::PASS;
    for (std::size_t i = 0; i < windows.size(); ++i) {
        WindowComparison& w = windows[i];
        w.integralError = std::abs(w.testIntegral - w.referenceIntegral);
        w.integralAllowance = std::max(o.integralFraction * r.largestReferenceIntegral,
                                       o.pointwiseTolerance * (w.tEnd - w.tBegin));
        w.integralVerdict = (w.integralError <= w.integralAllowance) ? Verdict::PASS : Verdict::FAIL;
        if (w.settledStatus == SettledStatus::COMPARED) {
            w.settledError = std::abs(w.testSettled - w.referenceSettled);
            w.settledVerdict = (w.settledError <= o.pointwiseTolerance) ? Verdict::PASS : Verdict::FAIL;
        } else {
            w.settledError = 0.0;
            w.settledVerdict = Verdict::PASS;
        }
        const double iRatio = w.integralError / w.integralAllowance;
        if (iRatio > r.worstIntegralRatio) { r.worstIntegralRatio = iRatio; r.worstIntegralWindow = i; }
        const double sRatio = w.settledError / o.pointwiseTolerance;
        if (sRatio > r.worstSettledRatio) { r.worstSettledRatio = sRatio; r.worstSettledWindow = i; }
        if (w.integralVerdict == Verdict::FAIL || w.settledVerdict == Verdict::FAIL) r.verdict = Verdict::FAIL;
    }
    r.windows = std::move(windows);
    return r;
}

}  // namespace

EdgeAwareResult edge_aware_compare(const Trace& reference, const Trace& test, std::vector<double> corners,
                                   double tBegin, double tEnd, const EdgeAwareOptions& options) {
    validate_edge_options(options);
    check_window_span(reference, test, tBegin, tEnd);
    const double tol = options.relativeMergeTolerance * (tEnd - tBegin);
    for (double c : corners)
        if (!std::isfinite(c) || c < tBegin - tol || c > tEnd + tol)
            fail(Reason::OUT_OF_RANGE, "edge-aware corner " + num(c) + " outside [" + num(tBegin) + ", " + num(tEnd) + "]");
    std::vector<double> bp = std::move(corners);
    bp.push_back(tBegin);
    bp.push_back(tEnd);
    std::sort(bp.begin(), bp.end());
    std::vector<double> breaks{tBegin};
    for (double c : bp) {
        const double cc = std::min(std::max(c, tBegin), tEnd);   // only within-tolerance overshoots reach here
        if (cc - breaks.back() > tol) breaks.push_back(cc);
    }
    if (tEnd - breaks.back() > tol) breaks.push_back(tEnd);
    else breaks.back() = tEnd;
    if (breaks.size() < 2) fail(Reason::INVALID_PARAMETER, "edge-aware span collapses to a single point");

    std::vector<WindowComparison> windows;
    for (std::size_t i = 1; i < breaks.size(); ++i) {
        WindowComparison w{};
        w.tBegin = breaks[i - 1];
        w.tEnd = breaks[i];
        w.referenceIntegral = window_integral(reference, w.tBegin, w.tEnd);
        w.testIntegral = window_integral(test, w.tBegin, w.tEnd);
        w.settledStatus = SettledStatus::COMPARED;
        w.settledTime = w.tEnd - options.settledGuardFraction * (w.tEnd - w.tBegin);
        w.referenceSettled = interpolate(reference, w.settledTime);
        w.testSettled = interpolate(test, w.settledTime);
        windows.push_back(w);
    }
    return finish(std::move(windows), options);
}

EdgeAwareResult edge_aware_compare_uniform(const Trace& reference, const Trace& test, double tBegin, double tEnd,
                                           std::size_t windowCount, const EdgeAwareOptions& options) {
    validate_edge_options(options);
    check_window_span(reference, test, tBegin, tEnd);
    if (windowCount == 0) fail(Reason::INVALID_PARAMETER, "edge_aware_compare_uniform needs windowCount > 0");
    const double span = tEnd - tBegin, tol = options.relativeMergeTolerance * span;
    // Time points both traces computed (within tol), ascending.
    std::vector<std::pair<std::size_t, std::size_t>> shared;   // (reference index, test index)
    {
        std::size_t j = 0;
        for (std::size_t i = 0; i < reference.time.size(); ++i) {
            const double t = reference.time[i];
            if (t < tBegin || t > tEnd) continue;
            while (j < test.time.size() && test.time[j] < t - tol) ++j;
            if (j < test.time.size() && std::abs(test.time[j] - t) <= tol) shared.push_back({i, j});
        }
    }
    std::vector<WindowComparison> windows;
    bool anyCompared = false;
    std::size_t s = 0;
    for (std::size_t k = 0; k < windowCount; ++k) {
        WindowComparison w{};
        w.tBegin = tBegin + span * static_cast<double>(k) / static_cast<double>(windowCount);
        w.tEnd = (k + 1 == windowCount) ? tEnd : tBegin + span * static_cast<double>(k + 1) / static_cast<double>(windowCount);
        w.referenceIntegral = window_integral(reference, w.tBegin, w.tEnd);
        w.testIntegral = window_integral(test, w.tBegin, w.tEnd);
        // Last shared point inside [tBegin, tEnd] of this window.
        bool found = false;
        std::pair<std::size_t, std::size_t> last{0, 0};
        while (s < shared.size() && reference.time[shared[s].first] <= w.tEnd) {
            if (reference.time[shared[s].first] >= w.tBegin) { last = shared[s]; found = true; }
            ++s;
        }
        if (found) {
            w.settledStatus = SettledStatus::COMPARED;
            w.settledTime = reference.time[last.first];
            w.referenceSettled = reference.value[last.first];
            w.testSettled = test.value[last.second];
            anyCompared = true;
        } else {
            w.settledStatus = SettledStatus::NO_COMMON_SAMPLE;
            w.settledTime = std::numeric_limits<double>::quiet_NaN();
        }
        windows.push_back(w);
    }
    if (!anyCompared)
        fail(Reason::NO_COMMON_SAMPLES, "edge_aware_compare_uniform: no time point both traces computed lies in [" +
                                        num(tBegin) + ", " + num(tEnd) + "]");
    return finish(std::move(windows), options);
}

PeriodicSignature periodic_signature(const Trace& trace, double settleTime, double hysteresisFraction) {
    validate(trace, "periodic_signature");
    require_fraction(hysteresisFraction, "hysteresisFraction");
    if (!(settleTime >= trace.time.front()) || !(settleTime < trace.time.back()))
        fail(Reason::OUT_OF_RANGE, "periodic_signature: settle time " + num(settleTime) + " outside the trace [" +
                                   num(trace.time.front()) + ", " + num(trace.time.back()) + "]");
    const std::size_t first = bracket(trace.time, settleTime) - 1;   // last sample at or before settleTime
    double vMin = std::numeric_limits<double>::max(), vMax = std::numeric_limits<double>::lowest();
    for (std::size_t i = first; i < trace.value.size(); ++i) {
        vMin = std::min(vMin, trace.value[i]);
        vMax = std::max(vMax, trace.value[i]);
    }
    const double pp = vMax - vMin;
    if (!(pp > 0)) fail(Reason::ZERO_REFERENCE, "periodic_signature: the settled trace is flat");
    const double mid = 0.5 * (vMin + vMax), arm = mid - hysteresisFraction * pp;
    std::vector<double> crossings;
    bool armed = false;
    for (std::size_t i = first + 1; i < trace.value.size(); ++i) {
        const double v0 = trace.value[i - 1], v1 = trace.value[i];
        if (armed && v0 < mid && v1 >= mid) {
            const double t0 = trace.time[i - 1], t1 = trace.time[i];
            crossings.push_back(t0 + (mid - v0) / (v1 - v0) * (t1 - t0));
            armed = false;
        }
        if (v1 <= arm) armed = true;
    }
    if (crossings.size() < 3)
        fail(Reason::TOO_FEW_CROSSINGS, "periodic_signature: " + std::to_string(crossings.size()) +
                                        " rising mid-level crossings after the settle time, need at least 3");
    std::vector<double> spacing;
    for (std::size_t i = 1; i < crossings.size(); ++i) spacing.push_back(crossings[i] - crossings[i - 1]);
    std::sort(spacing.begin(), spacing.end());
    const std::size_t m = spacing.size();
    const double period = (m % 2 == 1) ? spacing[m / 2] : 0.5 * (spacing[m / 2 - 1] + spacing[m / 2]);

    PeriodicSignature sig{};
    sig.period = period;
    sig.crossings = crossings.size();
    sig.tBegin = crossings.front();
    sig.tEnd = crossings.back();   // a whole number of (measured) cycles after tBegin
    sig.peakToPeak = pp;
    std::vector<double> t, v;
    clip(trace, sig.tBegin, sig.tEnd, t, v);
    double s1 = 0.0, s2 = 0.0;
    for (std::size_t i = 1; i < t.size(); ++i) {
        const double dt = t[i] - t[i - 1];
        s1 += 0.5 * (v[i] + v[i - 1]) * dt;
        // exact integral of a linear segment squared
        s2 += (v[i - 1] * v[i - 1] + v[i - 1] * v[i] + v[i] * v[i]) / 3.0 * dt;
    }
    const double span = sig.tEnd - sig.tBegin;
    sig.mean = s1 / span;
    sig.rms = std::sqrt(s2 / span);
    sig.quantile02 = weighted_quantile(t, v, 0.02);
    sig.quantile98 = weighted_quantile(t, v, 0.98);
    return sig;
}

PeriodicComparison periodic_compare(const Trace& reference, const Trace& test, const PeriodicOptions& o) {
    require_fraction(o.periodRelativeTolerance, "periodRelativeTolerance");
    require_fraction(o.levelTolerance, "levelTolerance");
    require_fraction(o.tailQuantileTolerance, "tailQuantileTolerance");
    PeriodicComparison c{};
    c.reference = periodic_signature(reference, o.settleTime, o.hysteresisFraction);
    c.test = periodic_signature(test, o.settleTime, o.hysteresisFraction);
    const double pp = c.reference.peakToPeak;
    c.periodRelativeError = std::abs(c.test.period - c.reference.period) / c.reference.period;
    c.meanError = std::abs(c.test.mean - c.reference.mean) / pp;
    c.rmsError = std::abs(c.test.rms - c.reference.rms) / pp;
    c.quantile02Error = std::abs(c.test.quantile02 - c.reference.quantile02) / pp;
    c.quantile98Error = std::abs(c.test.quantile98 - c.reference.quantile98) / pp;
    if (c.periodRelativeError > o.periodRelativeTolerance) c.failed.push_back(PeriodicMetric::PERIOD);
    if (c.meanError > o.levelTolerance) c.failed.push_back(PeriodicMetric::MEAN);
    if (c.rmsError > o.levelTolerance) c.failed.push_back(PeriodicMetric::RMS);
    if (c.quantile02Error > o.tailQuantileTolerance) c.failed.push_back(PeriodicMetric::QUANTILE_02);
    if (c.quantile98Error > o.tailQuantileTolerance) c.failed.push_back(PeriodicMetric::QUANTILE_98);
    c.verdict = c.failed.empty() ? Verdict::PASS : Verdict::FAIL;
    return c;
}

Trace tile_period(const Trace& onePeriod, double period, std::size_t count) {
    validate(onePeriod, "tile_period");
    require_finite_positive(period, "period");
    if (count == 0) fail(Reason::INVALID_PARAMETER, "tile_period needs count > 0");
    const double eps = 1e-9 * period;
    if (std::abs(onePeriod.time.front()) > eps || std::abs(onePeriod.time.back() - period) > eps)
        fail(Reason::OUT_OF_RANGE, "tile_period: trace spans [" + num(onePeriod.time.front()) + ", " +
                                   num(onePeriod.time.back()) + "], not one period [0, " + num(period) + "]");
    Trace out;
    const std::size_t n = onePeriod.time.size();
    out.time.reserve(count * (n - 1) + 1);
    out.value.reserve(count * (n - 1) + 1);
    for (std::size_t c = 0; c < count; ++c)
        for (std::size_t i = (c == 0 ? 0 : 1); i < n; ++i) {
            out.time.push_back(static_cast<double>(c) * period + onePeriod.time[i]);
            out.value.push_back(onePeriod.value[i]);
        }
    return out;
}

Decimated decimate_min_max(const std::vector<double>& time, const std::vector<std::vector<double>>& series,
                           std::size_t buckets) {
    if (time.size() < 2) fail(Reason::EMPTY_INPUT, "decimate_min_max: " + std::to_string(time.size()) + " samples");
    if (series.empty()) fail(Reason::EMPTY_INPUT, "decimate_min_max: no series");
    if (buckets == 0) fail(Reason::INVALID_PARAMETER, "decimate_min_max needs buckets > 0");
    for (std::size_t s = 0; s < series.size(); ++s)
        if (series[s].size() != time.size())
            fail(Reason::SIZE_MISMATCH, "decimate_min_max: series " + std::to_string(s) + " has " +
                                        std::to_string(series[s].size()) + " samples, time has " + std::to_string(time.size()));
    validate(Trace{time, series.front()}, "decimate_min_max");
    const std::size_t n = time.size();
    const double t0 = time.front(), span = time.back() - t0;
    if (!(span > 0)) fail(Reason::INVALID_PARAMETER, "decimate_min_max: zero time span");
    std::vector<char> keep(n, 0);
    keep.front() = keep.back() = 1;
    const std::size_t ns = series.size();
    std::vector<std::size_t> argMin(ns), argMax(ns);
    std::size_t i = 0;
    for (std::size_t b = 0; b < buckets && i < n; ++b) {
        const double edge = t0 + span * static_cast<double>(b + 1) / static_cast<double>(buckets);
        const bool lastBucket = (b + 1 == buckets);
        bool any = false;
        for (; i < n && (lastBucket || time[i] < edge); ++i) {
            for (std::size_t s = 0; s < ns; ++s) {
                if (!any || series[s][i] < series[s][argMin[s]]) argMin[s] = i;
                if (!any || series[s][i] > series[s][argMax[s]]) argMax[s] = i;
            }
            any = true;
        }
        if (any)
            for (std::size_t s = 0; s < ns; ++s) keep[argMin[s]] = keep[argMax[s]] = 1;
    }
    Decimated d;
    d.series.resize(ns);
    for (std::size_t k = 0; k < n; ++k)
        if (keep[k]) {
            d.indices.push_back(k);
            d.time.push_back(time[k]);
            for (std::size_t s = 0; s < ns; ++s) d.series[s].push_back(series[s][k]);
        }
    return d;
}

double wrap_phase_degrees(double degrees) {
    if (!std::isfinite(degrees)) fail(Reason::INVALID_PARAMETER, "wrap_phase_degrees of a non-finite angle");
    double w = std::fmod(degrees, 360.0);   // (-360, 360)
    if (w > 180.0) w -= 360.0;
    else if (w <= -180.0) w += 360.0;
    return w;
}

double wrap_phase_radians(double radians) {
    if (!std::isfinite(radians)) fail(Reason::INVALID_PARAMETER, "wrap_phase_radians of a non-finite angle");
    const double twoPi = 2.0 * M_PI;
    double w = std::fmod(radians, twoPi);
    if (w > M_PI) w -= twoPi;
    else if (w <= -M_PI) w += twoPi;
    return w;
}

double phase_difference_degrees(double a, double b) { return wrap_phase_degrees(a - b); }

std::string to_string(Reason reason) {
    switch (reason) {
        case Reason::EMPTY_INPUT: return "EMPTY_INPUT";
        case Reason::SIZE_MISMATCH: return "SIZE_MISMATCH";
        case Reason::NON_MONOTONIC_TIME: return "NON_MONOTONIC_TIME";
        case Reason::OUT_OF_RANGE: return "OUT_OF_RANGE";
        case Reason::NO_OVERLAP: return "NO_OVERLAP";
        case Reason::ZERO_REFERENCE: return "ZERO_REFERENCE";
        case Reason::INVALID_PARAMETER: return "INVALID_PARAMETER";
        case Reason::TOO_FEW_CROSSINGS: return "TOO_FEW_CROSSINGS";
        case Reason::NO_COMMON_SAMPLES: return "NO_COMMON_SAMPLES";
    }
    return "UNKNOWN_REASON";
}

std::string to_string(Verdict verdict) { return verdict == Verdict::PASS ? "PASS" : "FAIL"; }

std::string to_string(PeriodicMetric metric) {
    switch (metric) {
        case PeriodicMetric::PERIOD: return "PERIOD";
        case PeriodicMetric::MEAN: return "MEAN";
        case PeriodicMetric::RMS: return "RMS";
        case PeriodicMetric::QUANTILE_02: return "QUANTILE_02";
        case PeriodicMetric::QUANTILE_98: return "QUANTILE_98";
    }
    return "UNKNOWN_METRIC";
}

}  // namespace wavecmp
}  // namespace Kirchhoff
