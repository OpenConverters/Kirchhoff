#pragma once
// Gate-side policy for the shared waveform comparison methods (src/WaveformCompare.*, ABT #2721): ONE set of
// edge-aware / periodic tolerances for every analytical-vs-ngspice gate, the switching corners read from the
// converter model's own TAS drive (no deck parsing), and a one-line report per check so a failing window is
// named with its numbers.
#include <nlohmann/json.hpp>

#include "WaveformCompare.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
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

// Every report line prints its numbers at 6 significant digits, whatever format a gate left on std::cerr (the
// resonant grid sets fixed/2, which printed 0.0134 as 0.01).
struct CerrFormat {
    std::ios_base::fmtflags flags = std::cerr.flags();
    std::streamsize precision = std::cerr.precision();
    CerrFormat() { std::cerr << std::defaultfloat << std::setprecision(6); }
    ~CerrFormat() { std::cerr.flags(flags); std::cerr.precision(precision); }
};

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
    const CerrFormat fmt;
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
    const CerrFormat fmt;
    std::cerr << "    [periodic " << label << "] " << to_string(c.verdict) << "  period ref/test "
              << c.reference.period / period << "/" << c.test.period / period << " T"
              << "  errors (of ref p-p " << c.reference.peakToPeak << "): mean " << c.meanError << " rms " << c.rmsError
              << " q02 " << c.quantile02Error << " q98 " << c.quantile98Error;
    for (PeriodicMetric m : c.failed) std::cerr << "  FAIL:" << to_string(m);
    std::cerr << "\n";
    return c;
}

// ---- Known differences (ABT #2721, seed of ABT #2722) ----
// A case where the solver differs from its deck for a reason Alf accepted as a model limit is recorded here, one
// record per (case, signal, check). Such a check reports PASS_KNOWN_DIFFERENCE while it stays within the record's
// bound and FAIL beyond it; a covered check is never reported as a plain PASS, even when it is back inside the
// policy tolerance (the log then says the record can be retired). Every other check is PASS or FAIL as before.
enum class GateStatus { PASS, PASS_KNOWN_DIFFERENCE, FAIL };

enum class GateCheck {
    EDGE_INTEGRAL,          // metric: worstIntegralRatio (window-integral error / its allowance)
    EDGE_SETTLED,           // metric: worstSettledRatio (settled-level error / its allowance)
    PERIODIC_PERIOD,        // metric: periodRelativeError
    PERIODIC_MEAN,          // metric: meanError (fraction of the reference peak-to-peak)
    PERIODIC_RMS,           // metric: rmsError (fraction of the reference peak-to-peak)
    PERIODIC_QUANTILE_02,   // metric: quantile02Error (fraction of the reference peak-to-peak)
    PERIODIC_QUANTILE_98,   // metric: quantile98Error (fraction of the reference peak-to-peak)
};

inline const char* to_string(GateStatus s) {
    switch (s) {
    case GateStatus::PASS: return "PASS";
    case GateStatus::PASS_KNOWN_DIFFERENCE: return "PASS_KNOWN_DIFFERENCE";
    case GateStatus::FAIL: return "FAIL";
    }
    throw std::logic_error("wavegate::to_string: unknown GateStatus");
}

inline const char* to_string(GateCheck c) {
    switch (c) {
    case GateCheck::EDGE_INTEGRAL: return "EDGE_INTEGRAL";
    case GateCheck::EDGE_SETTLED: return "EDGE_SETTLED";
    case GateCheck::PERIODIC_PERIOD: return "PERIODIC_PERIOD";
    case GateCheck::PERIODIC_MEAN: return "PERIODIC_MEAN";
    case GateCheck::PERIODIC_RMS: return "PERIODIC_RMS";
    case GateCheck::PERIODIC_QUANTILE_02: return "PERIODIC_QUANTILE_02";
    case GateCheck::PERIODIC_QUANTILE_98: return "PERIODIC_QUANTILE_98";
    }
    throw std::logic_error("wavegate::to_string: unknown GateCheck");
}

struct KnownDifference {
    const char* caseId;   // gate-qualified case, exactly as the gate passes it to edge_status / periodic_status
    const char* signal;   // the compared waveform
    GateCheck check;
    double bound;         // absolute bound on the check's metric (see GateCheck), set just above the MEASURED value
    const char* cause;
};

// Bounds: measured 2026-12-01 at the ABT #2721 fixes (duty_rectifier_drop, series-RC LLC snubbers), +10 %.
// Edge bounds are on the worst ratio (error / allowance), periodic bounds on the error as a fraction of the deck's
// peak-to-peak; only the checks that exceed the policy are recorded.
inline const std::vector<KnownDifference>& known_differences() {
    static constexpr const char* kCause_acf = "clamp-pulse ramp (Vc - vr)/Lk: deck Vc 0.6 V lower, reflected voltage 0.5 V higher (Vout 20.04 vs nominal 20 V) -> slope -12 %";
    static constexpr const char* kCause_fcmlbuck = "lossless solver: deck Vout 11.70 V through 3 Ron (mean 9.75 vs 10.0 A); 128-point MAS resample smears the T/3 valley";
    static constexpr const char* kCause_fcmlboost = "lossless, stiff-Cf, untrimmed solver: deck mean 2.510 vs 2.500 A, ripple 0.309 vs 0.293 A (balanced-orbit duty trims, Cf ripple)";
    static constexpr const char* kCause_src = "gate calls analytical_src without the deck circuit (no Lm, split caps, Vf) at the design Vout: deck tank RMS 3.2 % below (unconfirmed)";
    static constexpr const char* kCause_fha = "FHA tank current is a pure sine; the deck carries H3/H1 up to 0.14 and its fundamental differs by 1-11 % off resonance / at part load";
    static const std::vector<KnownDifference> table = {
        {"acf nonComplementary/high", "primary current", GateCheck::EDGE_SETTLED, 1.27, kCause_acf},   // measured 1.149
        {"acf nonComplementary/low", "primary current", GateCheck::EDGE_SETTLED, 1.27, kCause_acf},   // measured 1.149
        {"fcml buck N=4", "inductor current", GateCheck::EDGE_SETTLED, 2.79, kCause_fcmlbuck},   // measured 2.534
        {"fcml boost N=4", "inductor current", GateCheck::EDGE_SETTLED, 1.19, kCause_fcmlboost},   // measured 1.074
        {"nrmse_gate SRC", "tank current", GateCheck::PERIODIC_RMS, 0.0132, kCause_src},   // measured 0.01191
        // nrmse_gate CLLC / CLLLC re-measured 2026-12-05 (Alf approval 2026-12-05) on the UCC24612 SR turn-off law
        // (1844a38) with the CLLLC forward Vout precharged to the SR-conducting output the design predicts (aa1ecaf),
        // measured x1.1, rounded up to 3 s.f.; CLLC is unchanged (its deck is unchanged).
        {"nrmse_gate CLLC", "tank current", GateCheck::PERIODIC_RMS, 0.0117, kCause_fha},   // measured 0.01056
        {"nrmse_gate CLLC", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0213, kCause_fha},   // measured 0.01936 with the leg capacitances (Alf approval 2026-12-24)
        {"nrmse_gate CLLC", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0213, kCause_fha},   // measured 0.01933 with the leg capacitances (Alf approval 2026-12-24)
        {"nrmse_gate CLLLC", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0199, kCause_fha},   // measured 0.01806
        {"nrmse_gate CLLLC", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0199, kCause_fha},   // measured 0.01807
        // resval LLC / CLLLC re-pinned 2026-12-08 (Alf approval 2026-12-08, ABT #3016) from CONVERGED decks (reltol 1e-5,
        // tmax 5e-9; ngspice 42 and 47 agree there to 4 digits) x1.1, rounded up to 3 s.f.; the grid now runs these decks
        // at tmax 1e-8 (kGridMaxTimeStep). The old pins were measured at the 5e-8 default, where the metrics carry
        // discretisation error (LLC 1.1/0.5 RMS 0.0187..0.0200 non-periodic on ngspice 42 vs 0.0220 converged).
        // LLC f/fr=0.95 load=1 and f/fr=1 load=1 need no record (every check inside the policy).
        {"resval LLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0146, kCause_fha},   // converged 0.01326
        {"resval LLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0409, kCause_fha},   // converged 0.03709
        {"resval LLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0408, kCause_fha},   // converged 0.03707
        {"resval LLC f/fr=0.85 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0301, kCause_fha},   // converged 0.0273
        {"resval LLC f/fr=0.85 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0278, kCause_fha},   // converged 0.02524
        {"resval LLC f/fr=0.85 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0279, kCause_fha},   // converged 0.02529
        {"resval LLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.03, kCause_fha},   // converged 0.02719
        {"resval LLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0365, kCause_fha},   // converged 0.03309
        {"resval LLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0365, kCause_fha},   // converged 0.03314
        {"resval LLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.03, kCause_fha},   // converged 0.02726
        {"resval LLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0408, kCause_fha},   // converged 0.03704
        {"resval LLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0408, kCause_fha},   // converged 0.03702
        {"resval LLC f/fr=1.1 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0138, kCause_fha},   // converged 0.01247
        {"resval LLC f/fr=1.1 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0138, kCause_fha},   // converged 0.01248
        {"resval LLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0242, kCause_fha},   // converged 0.02196
        {"resval LLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0431, kCause_fha},   // converged 0.03912
        {"resval LLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0431, kCause_fha},   // converged 0.03911
        // resval CLLC/CLLLC re-measured 2026-12-05 (Alf approval 2026-12-05) on the UCC24612 SR turn-off law (1844a38),
        // the secondary-bridge leg capacitances (cfg::kClllcRectifierLegCap) and, for CLLLC, the forward Vout precharged
        // to the SR-conducting output the design predicts (aa1ecaf): measured on the 4 ms grid deck x1.1, rounded up to
        // 3 s.f. Every CLLC/CLLLC grid point is now periodic with the SR conducting (2 gate edges per period); the
        // f/fr 0.95 and 1.0 load=0.5 points no longer sit in the light-load limit cycle, so they are pinned like the rest.
        // CLLLC f/fr=1 load=1 needs no record (every check inside the policy).
        {"resval CLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0343, kCause_fha},   // measured 0.03114
        {"resval CLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0377, kCause_fha},   // measured 0.03422
        {"resval CLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0377, kCause_fha},   // measured 0.03419
        {"resval CLLC f/fr=0.85 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0224, kCause_fha},   // measured 0.02033
        {"resval CLLC f/fr=0.95 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0179, kCause_fha},   // measured 0.01621
        {"resval CLLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0272, kCause_fha},   // measured 0.02468
        {"resval CLLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0158, kCause_fha},   // measured 0.01435
        {"resval CLLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0158, kCause_fha},   // measured 0.01435
        {"resval CLLC f/fr=1 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0127, kCause_fha},   // measured 0.01148
        {"resval CLLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0284, kCause_fha},   // measured 0.0258
        {"resval CLLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0319, kCause_fha},   // measured 0.029
        {"resval CLLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0319, kCause_fha},   // measured 0.02894
        {"resval CLLC f/fr=1.1 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0134, kCause_fha},   // measured 0.01216
        {"resval CLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0298, kCause_fha},   // measured 0.02703
        {"resval CLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.061, kCause_fha},   // measured 0.05543
        {"resval CLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.061, kCause_fha},   // measured 0.0554
        // resval CLLLC: see the LLC note above (converged, 2026-12-08). CLLC keeps its 2026-12-05 pins and the 5e-8 default:
        // its light-load decks do not complete at a finer step (ABT #3016).
        {"resval CLLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0462, kCause_fha},   // converged 0.042
        {"resval CLLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0872, kCause_fha},   // converged 0.07925
        {"resval CLLLC f/fr=0.85 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0872, kCause_fha},   // converged 0.07925
        {"resval CLLLC f/fr=0.85 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0187, kCause_fha},   // converged 0.01693
        {"resval CLLLC f/fr=0.95 load=1", "tank current", GateCheck::PERIODIC_RMS, 0.0142, kCause_fha},   // converged 0.01282
        {"resval CLLLC f/fr=0.95 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0212, kCause_fha},   // converged 0.01921
        {"resval CLLLC f/fr=0.95 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0212, kCause_fha},   // converged 0.01921
        {"resval CLLLC f/fr=0.95 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0141, kCause_fha},   // converged 0.01279
        {"resval CLLLC f/fr=1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0118, kCause_fha},   // converged 0.01071
        {"resval CLLLC f/fr=1.1 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.0192, kCause_fha},   // converged 0.01739
        {"resval CLLLC f/fr=1.1 load=1", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.0192, kCause_fha},   // converged 0.01739
        {"resval CLLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_RMS, 0.0147, kCause_fha},   // converged 0.01334
        {"resval CLLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_02, 0.014, kCause_fha},   // converged 0.01269
        {"resval CLLLC f/fr=1.1 load=0.5", "tank current", GateCheck::PERIODIC_QUANTILE_98, 0.014, kCause_fha},   // converged 0.01269
    };
    return table;
}

namespace detail {
inline const KnownDifference* find_known(const std::string& caseId, const std::string& signal, GateCheck check) {
    const KnownDifference* hit = nullptr;
    for (const auto& k : known_differences())
        if (caseId == k.caseId && signal == k.signal && check == k.check) {
            if (hit) throw std::logic_error("wavegate: two known-difference records for " + caseId + " / " + signal +
                                            " / " + to_string(check));
            hit = &k;
        }
    return hit;
}

struct CheckOutcome { GateCheck check; double metric; bool failsPolicy; };

inline GateStatus resolve(const std::string& caseId, const std::string& signal,
                          const std::vector<CheckOutcome>& outcomes) {
    const CerrFormat fmt;
    GateStatus status = GateStatus::PASS;
    for (const CheckOutcome& o : outcomes) {
        const KnownDifference* k = find_known(caseId, signal, o.check);
        if (!k) {
            if (o.failsPolicy) status = GateStatus::FAIL;
            continue;
        }
        const bool within = o.metric <= k->bound;
        std::cerr << "    [known difference " << caseId << " / " << signal << " / " << to_string(o.check) << "] "
                  << (within ? "within" : "EXCEEDS") << " bound: measured " << o.metric << ", bound " << k->bound
                  << (o.failsPolicy ? "" : " (inside the policy tolerance: the record can be retired)")
                  << ". Cause: " << k->cause << "\n";
        if (!within) status = GateStatus::FAIL;
        else if (status == GateStatus::PASS) status = GateStatus::PASS_KNOWN_DIFFERENCE;
    }
    return status;
}
}  // namespace detail

inline GateStatus edge_status(const std::string& caseId, const std::string& signal, const EdgeAwareResult& r) {
    bool integralFails = false, settledFails = false;
    for (const WindowComparison& w : r.windows) {
        integralFails = integralFails || w.integralVerdict == Verdict::FAIL;
        settledFails = settledFails || w.settledVerdict == Verdict::FAIL;
    }
    const GateStatus s = detail::resolve(caseId, signal, {{GateCheck::EDGE_INTEGRAL, r.worstIntegralRatio, integralFails},
                                                          {GateCheck::EDGE_SETTLED, r.worstSettledRatio, settledFails}});
    std::cerr << "    [edge status " << caseId << " / " << signal << "] " << to_string(s) << "\n";
    return s;
}

inline GateStatus periodic_status(const std::string& caseId, const std::string& signal, const PeriodicComparison& c) {
    auto fails = [&](PeriodicMetric m) { return std::find(c.failed.begin(), c.failed.end(), m) != c.failed.end(); };
    const GateStatus s = detail::resolve(caseId, signal, {
        {GateCheck::PERIODIC_PERIOD, c.periodRelativeError, fails(PeriodicMetric::PERIOD)},
        {GateCheck::PERIODIC_MEAN, c.meanError, fails(PeriodicMetric::MEAN)},
        {GateCheck::PERIODIC_RMS, c.rmsError, fails(PeriodicMetric::RMS)},
        {GateCheck::PERIODIC_QUANTILE_02, c.quantile02Error, fails(PeriodicMetric::QUANTILE_02)},
        {GateCheck::PERIODIC_QUANTILE_98, c.quantile98Error, fails(PeriodicMetric::QUANTILE_98)}});
    std::cerr << "    [periodic status " << caseId << " / " << signal << "] " << to_string(s) << "\n";
    return s;
}

}  // namespace wavegate
