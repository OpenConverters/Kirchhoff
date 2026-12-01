// Unit tests of the shared waveform comparison methods (src/WaveformCompare.*, ABT #2721): every method on
// synthetic traces whose answer is known in closed form, plus the malformed inputs each must refuse.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "WaveformCompare.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

using namespace Kirchhoff::wavecmp;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

Trace sampled(double t0, double t1, std::size_t n, double (*f)(double)) {
    Trace tr;
    for (std::size_t i = 0; i < n; ++i) {
        const double t = t0 + (t1 - t0) * static_cast<double>(i) / static_cast<double>(n - 1);
        tr.time.push_back(t);
        tr.value.push_back(f(t));
    }
    return tr;
}

Reason reason_of(const std::function<void()>& f) {
    try { f(); } catch (const WaveformCompareError& e) { return e.reason(); }
    FAIL("no WaveformCompareError thrown");
    return Reason::EMPTY_INPUT;
}

// A square wave of period 1, high (1.0) for `duty`, edges `rise` wide starting at the switching instants.
double square(double t, double duty, double rise) {
    const double ph = t - std::floor(t);
    if (ph < rise) return ph / rise;
    if (ph < duty) return 1.0;
    if (ph < duty + rise) return 1.0 - (ph - duty) / rise;
    return 0.0;
}

// The square wave sampled every dt from t0 + offset (plus both ends): each grid puts its samples on the
// edges differently.
Trace square_trace(double t0, double t1, double dt, double offset, double duty, double rise) {
    Trace tr;
    tr.time.push_back(t0);
    tr.value.push_back(square(t0, duty, rise));
    for (double t = t0 + offset; t < t1; t += dt)
        if (t > t0) { tr.time.push_back(t); tr.value.push_back(square(t, duty, rise)); }
    tr.time.push_back(t1);
    tr.value.push_back(square(t1, duty, rise));
    return tr;
}

}  // namespace

TEST_CASE("wavecmp: interpolation, uniform resampling and malformed traces", "[wavecmp][interp]") {
    const Trace ramp{{0.0, 1.0, 3.0}, {0.0, 2.0, 0.0}};
    CHECK_THAT(interpolate(ramp, 0.5), WithinAbs(1.0, 1e-15));
    CHECK_THAT(interpolate(ramp, 2.0), WithinAbs(1.0, 1e-15));
    CHECK_THAT(interpolate(ramp, 3.0), WithinAbs(0.0, 1e-15));
    CHECK(reason_of([&] { interpolate(ramp, 3.0001); }) == Reason::OUT_OF_RANGE);
    CHECK(reason_of([&] { interpolate(ramp, -1e-9); }) == Reason::OUT_OF_RANGE);

    const auto r = resample_uniform(ramp, 0.0, 2.0, 4);   // t = 0, 0.5, 1, 1.5
    REQUIRE(r.size() == 4);
    CHECK_THAT(r[1], WithinAbs(1.0, 1e-15));
    CHECK_THAT(r[3], WithinAbs(1.5, 1e-15));
    CHECK(reason_of([&] { resample_uniform(ramp, 2.0, 2.0, 4); }) == Reason::OUT_OF_RANGE);   // 3.5 > 3

    CHECK(reason_of([&] { validate(Trace{{0, 1}, {0}}, "x"); }) == Reason::SIZE_MISMATCH);
    CHECK(reason_of([&] { validate(Trace{{0}, {0}}, "x"); }) == Reason::EMPTY_INPUT);
    CHECK(reason_of([&] { validate(Trace{{0, 2, 1}, {0, 0, 0}}, "x"); }) == Reason::NON_MONOTONIC_TIME);

    // last whole period: trace on [0, 3.5], period 1 -> [2, 3] rebased.
    const Trace lin = sampled(0.0, 3.5, 351, [](double t) { return t; });
    const Trace lp = last_whole_period(lin, 1.0);
    CHECK_THAT(lp.time.front(), WithinAbs(0.0, 1e-15));
    CHECK_THAT(lp.time.back(), WithinAbs(1.0, 1e-15));
    CHECK_THAT(lp.value.front(), WithinAbs(2.0, 1e-12));
    CHECK_THAT(lp.value.back(), WithinAbs(3.0, 1e-12));
    CHECK(reason_of([&] { last_whole_period(Trace{{0.5, 0.9}, {0, 0}}, 1.0); }) == Reason::OUT_OF_RANGE);
    // close_period: N samples at T·k/N get their closing sample at T (the first value), a closed one is untouched.
    const Trace open{{0.0, 0.25, 0.5, 0.75}, {1.0, 2.0, 3.0, 4.0}};
    const Trace closed = close_period(open, 1.0);
    REQUIRE(closed.time.size() == 5);
    CHECK(closed.time.back() == 1.0);
    CHECK(closed.value.back() == 1.0);
    CHECK_THAT(interpolate(closed, 0.875), WithinAbs(2.5, 1e-15));   // wraps 4 -> 1, no hold at 4
    CHECK(close_period(closed, 1.0).time.size() == 5);
    CHECK(reason_of([&] { close_period(open, 0.5); }) == Reason::OUT_OF_RANGE);
    CHECK(reason_of([&] { close_period(Trace{{0.1, 0.5}, {0, 0}}, 1.0); }) == Reason::OUT_OF_RANGE);
    // last span: the last 1.25 of [0, 3.5] -> [2.25, 3.5] rebased, whatever the phase.
    const Trace ls = last_span(lin, 1.25);
    CHECK_THAT(ls.time.back(), WithinAbs(1.25, 1e-15));
    CHECK_THAT(ls.value.front(), WithinAbs(2.25, 1e-12));
    CHECK_THAT(ls.value.back(), WithinAbs(3.5, 1e-12));
    CHECK(reason_of([&] { last_span(lin, 3.6); }) == Reason::OUT_OF_RANGE);
}

TEST_CASE("wavecmp: common grid merges near-duplicates and reports the worst point", "[wavecmp][grid]") {
    const Trace a{{0.0, 1.0, 2.0, 3.0}, {0.0, 1.0, 2.0, 3.0}};
    const Trace b{{0.5, 1.0 + 1e-12, 2.5, 4.0}, {0.5, 1.0, 2.5, 4.0}};
    const auto g = common_grid(a, b, 1e-9);
    // overlap [0.5, 3]: 0.5, 1 (merged with 1+1e-12), 2, 2.5, 3
    REQUIRE(g.size() == 5);
    CHECK(g.front() == 0.5);
    CHECK(g.back() == 3.0);
    CHECK(reason_of([&] { common_grid(Trace{{0, 1}, {0, 0}}, Trace{{2, 3}, {0, 0}}, 1e-9); }) == Reason::NO_OVERLAP);

    // test = ref + a bump of height 0.5 at t = 2 (triangular, base [1.5, 2.5]).
    const Trace ref = sampled(0.0, 4.0, 401, [](double t) { return std::sin(t); });
    Trace test = sampled(0.0, 4.0, 161, [](double t) {
        return std::sin(t) + std::max(0.0, 0.5 - std::abs(t - 2.0));
    });
    const ErrorStats s = compare_on_common_grid(ref, test, 1e-9);
    CHECK_THAT(s.maxAbsError, WithinAbs(0.5, 1e-3));
    CHECK_THAT(s.timeOfMaxError, WithinAbs(2.0, 1e-9));
    CHECK_THAT(s.testAtMaxError - s.referenceAtMaxError, WithinAbs(0.5, 1e-3));
    // RMS of a triangle of height h over base w within span L: h·sqrt(w / (3 L)).
    CHECK_THAT(s.rmsError, WithinRel(0.5 * std::sqrt(1.0 / 12.0), 0.01));
    CHECK_THAT(s.maxAbsReference, WithinAbs(1.0, 1e-4));
    CHECK_THAT(s.referenceRange, WithinAbs(1.0 - std::sin(4.0), 1e-4));
}

TEST_CASE("wavecmp: phase-invariant NRMSE finds the shift and normalises as asked", "[wavecmp][nrmse]") {
    const std::size_t n = 64;
    std::vector<double> ref(n), shifted(n), scaled(n), offset(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double ph = 2.0 * M_PI * static_cast<double>(k) / static_cast<double>(n);
        ref[k] = std::sin(ph);
        shifted[k] = std::sin(ph - 2.0 * M_PI * 10.0 / static_cast<double>(n));   // delayed by 10 samples
        scaled[k] = 1.1 * std::sin(ph);
        offset[k] = std::sin(ph) + 3.0;
    }
    const auto s = phase_invariant_nrmse_with_shift(shifted, ref, NrmseNormalisation::REFERENCE_RMS);
    CHECK_THAT(s.nrmse, WithinAbs(0.0, 1e-12));
    CHECK(s.bestShift == 10);
    CHECK_THAT(phase_invariant_nrmse(scaled, ref, NrmseNormalisation::REFERENCE_RMS), WithinRel(0.1, 1e-9));
    // AC normalisation ignores the offset; RMS normalisation does not.
    CHECK_THAT(phase_invariant_nrmse(offset, ref, NrmseNormalisation::REFERENCE_AC_RMS), WithinAbs(0.0, 1e-12));
    CHECK_THAT(phase_invariant_nrmse(offset, ref, NrmseNormalisation::REFERENCE_RMS),
               WithinRel(3.0 / std::sqrt(0.5), 1e-9));
    CHECK(reason_of([&] { phase_invariant_nrmse(scaled, std::vector<double>(n, 0.0), NrmseNormalisation::REFERENCE_RMS); })
          == Reason::ZERO_REFERENCE);
    CHECK(reason_of([&] { phase_invariant_nrmse(ref, std::vector<double>(n, 2.0), NrmseNormalisation::REFERENCE_AC_RMS); })
          == Reason::ZERO_REFERENCE);
    CHECK(reason_of([&] { phase_invariant_nrmse(std::vector<double>(n - 1, 0.0), ref, NrmseNormalisation::REFERENCE_RMS); })
          == Reason::SIZE_MISMATCH);
}

TEST_CASE("wavecmp: edge-aware check passes edge-jitter and catches a wrong level", "[wavecmp][edge]") {
    const double duty = 0.3;
    const EdgeAwareOptions opt{0.02, 0.02, 0.05, 1e-9};
    // Reference: a fine grid with 1e-3-wide edges. Test: a coarse grid (step 0.013) whose samples straddle
    // the edges, edges 0.004 wide. Pointwise error at the edges is huge, the windows agree.
    const Trace ref = square_trace(0.0, 3.0, 1e-4, 0.0, duty, 1e-3);
    const Trace test = square_trace(0.0, 3.0, 0.013, 0.0071, duty, 4e-3);
    const ErrorStats pointwise = compare_on_common_grid(ref, test, 1e-9);
    CHECK(pointwise.maxAbsError > 0.3);   // the premise: pointwise comparison at the edges would fail

    std::vector<double> corners;
    for (int c = 0; c < 3; ++c) { corners.push_back(c + 0.0); corners.push_back(c + duty); }
    const EdgeAwareResult ok = edge_aware_compare(ref, test, corners, 0.0, 3.0, opt);
    CHECK(ok.verdict == Verdict::PASS);
    REQUIRE(ok.windows.size() == 6);   // corners at 0 and 3 merge with the span ends
    CHECK_THAT(ok.windows[0].referenceIntegral, WithinRel(duty, 0.01));
    CHECK_THAT(ok.largestReferenceIntegral, WithinRel(duty, 0.01));

    // A wrong high level (1.05 instead of 1.0) fails the settled check of every high window...
    Trace high = test;
    for (double& v : high.value) v *= 1.05;
    const EdgeAwareResult bad = edge_aware_compare(ref, high, corners, 0.0, 3.0, opt);
    CHECK(bad.verdict == Verdict::FAIL);
    CHECK(bad.windows[bad.worstSettledWindow].settledVerdict == Verdict::FAIL);
    CHECK_THAT(bad.worstSettledRatio, WithinRel(0.05 / 0.02, 0.01));
    // ...and a late edge (duty 0.33) fails the volt-second integral of the windows around it.
    const Trace late = square_trace(0.0, 3.0, 0.013, 0.0071, 0.33, 4e-3);
    const EdgeAwareResult lateR = edge_aware_compare(ref, late, corners, 0.0, 3.0, opt);
    CHECK(lateR.verdict == Verdict::FAIL);
    CHECK(lateR.windows[lateR.worstIntegralWindow].integralVerdict == Verdict::FAIL);

    CHECK(reason_of([&] { edge_aware_compare(ref, test, {3.5}, 0.0, 3.0, opt); }) == Reason::OUT_OF_RANGE);
    CHECK(reason_of([&] { edge_aware_compare(ref, test, corners, 0.0, 3.5, opt); }) == Reason::OUT_OF_RANGE);
    CHECK(reason_of([&] { edge_aware_compare(ref, test, corners, 0.0, 3.0, {0.02, 0.0, 0.05, 1e-9}); })
          == Reason::INVALID_PARAMETER);
}

TEST_CASE("wavecmp: window integral is the trapezoid on each trace's own samples", "[wavecmp][edge]") {
    const Trace tri{{0.0, 1.0, 2.0}, {0.0, 2.0, 0.0}};
    CHECK_THAT(window_integral(tri, 0.0, 2.0), WithinAbs(2.0, 1e-15));
    CHECK_THAT(window_integral(tri, 0.5, 1.5), WithinAbs(1.5, 1e-15));   // ends interpolated (1, 2, 1)
    CHECK(reason_of([&] { window_integral(tri, 1.0, 1.0); }) == Reason::INVALID_PARAMETER);
}

TEST_CASE("wavecmp: uniform-window mode compares only shared time points", "[wavecmp][edge]") {
    // Sinusoid on two grids that share every 4th reference point (multiples of 0.04).
    const Trace ref = sampled(0.0, 1.0, 101, [](double t) { return std::sin(2.0 * M_PI * t); });
    Trace test = sampled(0.0, 1.0, 26, [](double t) { return std::sin(2.0 * M_PI * t); });
    const EdgeAwareOptions opt{0.02, 0.01, 0.05, 1e-9};
    const EdgeAwareResult r = edge_aware_compare_uniform(ref, test, 0.0, 1.0, 10, opt);
    CHECK(r.verdict == Verdict::PASS);
    REQUIRE(r.windows.size() == 10);
    std::size_t compared = 0;
    for (const auto& w : r.windows) {
        if (w.settledStatus == SettledStatus::COMPARED) {
            ++compared;
            CHECK_THAT(std::fmod(w.settledTime + 1e-12, 0.04), WithinAbs(0.0, 1e-9));
            CHECK_THAT(w.settledError, WithinAbs(0.0, 1e-12));   // a shared sample: no interpolation error
        }
    }
    CHECK(compared == 10);
    // An amplitude error fails it.
    for (double& v : test.value) v *= 1.05;
    CHECK(edge_aware_compare_uniform(ref, test, 0.0, 1.0, 10, opt).verdict == Verdict::FAIL);
    // No shared sample inside the span: refused, not passed. The test grid sits half a reference step off
    // (only the trace ends, outside [0.1, 0.9], coincide).
    Trace half;
    half.time.push_back(0.0); half.value.push_back(0.0);
    for (int k = 0; k < 100; ++k) {
        const double t = 0.005 + 0.01 * k;
        half.time.push_back(t);
        half.value.push_back(std::sin(2.0 * M_PI * t));
    }
    half.time.push_back(1.0); half.value.push_back(0.0);
    CHECK(reason_of([&] { edge_aware_compare_uniform(ref, half, 0.1, 0.9, 4, opt); }) == Reason::NO_COMMON_SAMPLES);
}

TEST_CASE("wavecmp: periodic signature measures period and levels over whole cycles", "[wavecmp][periodic]") {
    // 1 kHz sine + 0.2 offset, started at an arbitrary phase, sampled non-uniformly.
    Trace tr;
    for (double t = 0.0; t <= 10.3e-3; t += 1.7e-6 * (1.0 + 0.5 * std::sin(t * 3.1e4))) {
        tr.time.push_back(t);
        tr.value.push_back(0.2 + std::sin(2.0 * M_PI * 1e3 * t + 0.7));
    }
    const PeriodicSignature s = periodic_signature(tr, 1e-3, 0.10);
    CHECK_THAT(s.period, WithinRel(1e-3, 1e-4));
    CHECK(s.crossings >= 9);
    CHECK_THAT(std::fmod(s.tEnd - s.tBegin + 1e-9, 1e-3), WithinAbs(0.0, 1e-7));   // whole number of periods
    CHECK_THAT(s.mean, WithinAbs(0.2, 1e-4));
    CHECK_THAT(s.rms, WithinRel(std::sqrt(0.04 + 0.5), 1e-4));
    // Time-weighted 2 % quantile of a sine: -cos(pi·0.02)·A + offset.
    CHECK_THAT(s.quantile02, WithinAbs(0.2 - std::cos(M_PI * 0.02), 2e-3));
    CHECK_THAT(s.quantile98, WithinAbs(0.2 + std::cos(M_PI * 0.02), 2e-3));
    CHECK_THAT(s.peakToPeak, WithinAbs(2.0, 1e-4));

    // Noise riding on the crossing must not double-count it: hysteresis.
    Trace noisy = tr;
    for (std::size_t i = 0; i < noisy.value.size(); ++i) noisy.value[i] += 0.03 * ((i % 2) ? 1.0 : -1.0);
    CHECK_THAT(periodic_signature(noisy, 1e-3, 0.10).period, WithinRel(1e-3, 1e-3));

    CHECK(reason_of([&] { periodic_signature(tr, 9.5e-3, 0.10); }) == Reason::TOO_FEW_CROSSINGS);
    CHECK(reason_of([&] { periodic_signature(tr, 20e-3, 0.10); }) == Reason::OUT_OF_RANGE);
    CHECK(reason_of([&] { periodic_signature(Trace{{0, 1, 2}, {1, 1, 1}}, 0.0, 0.10); }) == Reason::ZERO_REFERENCE);
}

TEST_CASE("wavecmp: periodic compare passes a phase drift and fails a wrong period or level", "[wavecmp][periodic]") {
    auto wave = [](double f, double amp, double phase) {
        Trace tr;
        for (int i = 0; i <= 20000; ++i) {
            const double t = 10e-3 * i / 20000.0;
            tr.time.push_back(t);
            tr.value.push_back(amp * std::sin(2.0 * M_PI * f * t + phase));
        }
        return tr;
    };
    const PeriodicOptions opt{1e-3, 0.10, 0.01, 0.01, 0.03};
    const Trace ref = wave(1e3, 1.0, 0.0);
    // Different phase: a pointwise comparison fails, the steady state is the same.
    const PeriodicComparison drift = periodic_compare(ref, wave(1e3, 1.0, 2.0), opt);
    CHECK(drift.verdict == Verdict::PASS);
    // 2 % off in frequency -> PERIOD fails.
    const PeriodicComparison fast = periodic_compare(ref, wave(1.02e3, 1.0, 0.0), opt);
    CHECK(fast.verdict == Verdict::FAIL);
    CHECK(std::find(fast.failed.begin(), fast.failed.end(), PeriodicMetric::PERIOD) != fast.failed.end());
    // 5 % amplitude -> RMS fails (0.05·0.707/2 = 1.8 % of p-p > 1 %); the tails (5 % of 0.998/2 = 2.5 %) stay
    // inside the 3 % spiky-wave allowance.
    const PeriodicComparison big = periodic_compare(ref, wave(1e3, 1.05, 0.0), opt);
    CHECK(big.verdict == Verdict::FAIL);
    CHECK(std::find(big.failed.begin(), big.failed.end(), PeriodicMetric::RMS) != big.failed.end());
    CHECK(std::find(big.failed.begin(), big.failed.end(), PeriodicMetric::PERIOD) == big.failed.end());
    CHECK(std::find(big.failed.begin(), big.failed.end(), PeriodicMetric::QUANTILE_98) == big.failed.end());

    // Tiling one analytical period reproduces the period exactly.
    Trace one;
    for (int i = 0; i <= 200; ++i) {
        one.time.push_back(1e-3 * i / 200.0);
        one.value.push_back(std::sin(2.0 * M_PI * i / 200.0));
    }
    const Trace tiled = tile_period(one, 1e-3, 10);
    CHECK(tiled.time.size() == 10 * 200 + 1);
    CHECK_THAT(tiled.time.back(), WithinRel(10e-3, 1e-12));
    CHECK(periodic_compare(ref, tiled, opt).verdict == Verdict::PASS);
    CHECK(reason_of([&] { tile_period(one, 2e-3, 3); }) == Reason::OUT_OF_RANGE);
}

TEST_CASE("wavecmp: min/max decimation keeps the spikes of every series", "[wavecmp][decimate]") {
    const std::size_t n = 10001;
    std::vector<double> t(n), a(n), b(n);
    for (std::size_t i = 0; i < n; ++i) {
        t[i] = static_cast<double>(i) * 1e-6;
        a[i] = std::sin(static_cast<double>(i) * 1e-3);
        b[i] = 0.0;
    }
    a[1234] = 50.0;     // one-sample spike up in series a
    b[7777] = -40.0;    // one-sample spike down in series b
    const Decimated d = decimate_min_max(t, {a, b}, 100);
    CHECK(d.indices.front() == 0);
    CHECK(d.indices.back() == n - 1);
    CHECK(std::is_sorted(d.indices.begin(), d.indices.end()));
    CHECK(d.indices.size() <= 2 + 100 * 4);
    CHECK(std::find(d.indices.begin(), d.indices.end(), 1234) != d.indices.end());
    CHECK(std::find(d.indices.begin(), d.indices.end(), 7777) != d.indices.end());
    CHECK(*std::max_element(d.series[0].begin(), d.series[0].end()) == 50.0);
    CHECK(*std::min_element(d.series[1].begin(), d.series[1].end()) == -40.0);
    REQUIRE(d.time.size() == d.indices.size());
    for (std::size_t k = 0; k < d.indices.size(); ++k) CHECK(d.time[k] == t[d.indices[k]]);
    CHECK(reason_of([&] { decimate_min_max(t, {std::vector<double>(n - 1, 0.0)}, 10); }) == Reason::SIZE_MISMATCH);
    CHECK(reason_of([&] { decimate_min_max(t, {a}, 0); }) == Reason::INVALID_PARAMETER);
}

TEST_CASE("wavecmp: phase wrap", "[wavecmp][phase]") {
    CHECK_THAT(wrap_phase_degrees(190.0), WithinAbs(-170.0, 1e-12));
    CHECK_THAT(wrap_phase_degrees(-190.0), WithinAbs(170.0, 1e-12));
    CHECK_THAT(wrap_phase_degrees(180.0), WithinAbs(180.0, 1e-12));
    CHECK_THAT(wrap_phase_degrees(-180.0), WithinAbs(180.0, 1e-12));
    CHECK_THAT(wrap_phase_degrees(725.0), WithinAbs(5.0, 1e-12));
    CHECK_THAT(wrap_phase_degrees(-725.0), WithinAbs(-5.0, 1e-12));
    CHECK_THAT(wrap_phase_radians(3.5 * M_PI), WithinAbs(-0.5 * M_PI, 1e-12));
    CHECK_THAT(phase_difference_degrees(10.0, 350.0), WithinAbs(20.0, 1e-12));
    CHECK_THAT(phase_difference_degrees(350.0, 10.0), WithinAbs(-20.0, 1e-12));
    CHECK(reason_of([&] { wrap_phase_degrees(std::nan("")); }) == Reason::INVALID_PARAMETER);
}
