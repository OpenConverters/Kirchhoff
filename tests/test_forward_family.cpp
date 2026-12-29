// Forward family (single-switch forward, two-switch forward, active-clamp forward): the design, the TAS deck and
// the analytical model must describe the SAME converter. Each case below was a disagreement found by running the
// web's wizards through both engines (2026-12-01): the deck drove one duty while the model solved another, a
// part was rated for a stress it does not see, or the simulated converter was read before it had settled.
//
// The design point is the web wizard's: 36-72 V in, 12 V / 3 A out, 200 kHz, efficiency 92 %, a stated 0.7 V
// rectifier drop. Decks run through Kirchhoff's in-process libngspice.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <regex>
#include <sstream>
#include <string>
#include <vector>
#include "KirchhoffApi.hpp"
#include "conduction.hpp"
#include "leakage_expectation.hpp"
#include "KirchhoffConfig.hpp"
#include "Forward.hpp"
#include "TwoSwitchForward.hpp"
#include "Acf.hpp"
#include "ConverterAnalytical.hpp"
#include "TasAssembler.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "KirchhoffError.hpp"

using json = nlohmann::json;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double kVinMin = 36.0, kVinMax = 72.0, kVo = 12.0, kIo = 3.0, kFsw = 200e3, kEta = 0.92, kVd = 0.7;

// The web wizard's spec at one operating input voltage. turnsRatio / lm <= 0: not pinned (the design sizes them).
// The single-switch forward's turnsRatios list starts with its demagnetizing winding (Np/Nd = 1), so a pinned
// Np/Ns is its SECOND entry there (demagFirst); the two-switch and active-clamp lists start at the secondary.
json web_spec(double vop, double turnsRatio = 0.0, double lm = 0.0, bool demagFirst = false) {
    json s;
    json& dr = s["designRequirements"];
    dr["inputVoltage"] = {{"minimum", kVinMin}, {"maximum", kVinMax}};
    dr["switchingFrequency"]["nominal"] = kFsw;
    dr["efficiency"] = kEta;
    dr["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", kVo}}}, {"regulation", "voltage"}}});
    if (turnsRatio > 0.0) {
        dr["turnsRatios"] = json::array();
        if (demagFirst) dr["turnsRatios"].push_back(json{{"nominal", 1.0}});
        dr["turnsRatios"].push_back(json{{"nominal", turnsRatio}});
    }
    if (lm > 0.0) dr["magnetizingInductance"]["nominal"] = lm;
    s["operatingPoints"] = json::array({{{"name", "op"}, {"inputVoltage", vop}, {"ambientTemperature", 25.0},
                                         {"outputs", json::array({{{"name", "out"}, {"power", kVo * kIo}}})}}});
    s["config"]["diodeVoltageDrop"] = kVd;
    return s;
}

json process(const std::string& topology, const json& s) {
    const std::string out = Kirchhoff::api::process_converter(topology, s.dump(), "analytical");
    INFO(out.substr(0, 400));
    REQUIRE(out.rfind("Exception", 0) != 0);
    return json::parse(out);
}

// The fraction of the period the switch conducts (conduction.hpp: the commanded duty less its stated dead time).
double stimulus_duty(const json& tas, const std::string& component) {
    return stimulus_conduction(tas, component).onFraction;
}

const json& component(const json& tas, const std::string& name) {
    for (const auto& stage : tas.at("topology").at("stages"))
        if (stage.contains("circuit") && stage.at("circuit").contains("components"))
            for (const auto& c : stage.at("circuit").at("components"))
                if (c.at("name") == name) return c;
    FAIL("no component " << name);
    static const json none;
    return none;
}

std::string num(double v) { std::ostringstream o; o.precision(12); o << v; return o.str(); }

// The model's ACF clamp voltage at a response's operating point, read from its analytical primary excitation: the
// clamp holds the primary at -Vr (its most negative level), Vc = Vin + Vr (AN::acf_switching_transitions).
double acf_model_vc(const json& r, double vin) {
    const auto& v = r.at("operatingPoint").at("excitationsPerWinding").at(0).at("voltage").at("waveform").at("data");
    double lo = 0.0;
    for (const auto& x : v) lo = std::min(lo, x.get<double>());
    REQUIRE(lo < 0.0);
    return vin - lo;
}

// The clamp's current and its capacitor's ripple (ABT #3973, #4227): the magnetizing ramp plus the current the transformer's
// leakage still carries at turn-off. acf_model_vc is the capacitor's mean over the clamp interval; outside it the capacitor
// rests at the bottom of its ripple.
constexpr double kAcfVolts = kVo + kIo * 0.01;   // the output plus its synchronous rectifier's drop (design_acf)
leakage_expectation::Clamp acf_clamp(const json& r, double vin) {
    const json& tas = r.at("tas");
    return leakage_expectation::clamp(tas, leakage_expectation::active_clamp(tas, vin, kFsw), kAcfVolts, kIo, acf_model_vc(r, vin) - vin);
}
// The clamp capacitor's mean over the whole period.
double acf_mean_vc(const json& r, double vin) {
    const auto clamp = acf_clamp(r, vin);
    return acf_model_vc(r, vin) - clamp.belowMean * (1.0 - clamp.interval * kFsw);
}

// Run the TAS's own ideal deck for `stop` seconds (its own initial conditions, its own step).
Kirchhoff::NgspiceRunResult run_deck(const json& tas, double stop) {
    json t = tas;
    for (auto& an : t.at("simulation").at("analyses"))
        if (an.value("type", "") == "transient") an["stopTime"] = stop;
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    const std::string deck = Kirchhoff::tas_to_ngspice(t, ideal);
    Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    INFO("ngspice error: " << r.error);
    REQUIRE(r.success);
    return r;
}

double average(const Kirchhoff::NgspiceRunResult& r, const std::string& v, double from, double to) {
    const auto a = r.average(v, from, to);
    INFO("vector " << v);
    REQUIRE(a.has_value());
    return *a;
}

}  // namespace

// ── A pinned turns ratio drives the deck at the duty the model solves ───────────────────────────────────────
// design_forward / design_two_switch_forward took the deck duty n·(Vo+Vd)/Vin from the duty-SIZED ratio even when
// the spec pinned one, while the analytical solver re-derived the duty from the pinned ratio. Two-switch, n = 1
// at 36 V: model D = 0.3528, deck D = 0.4586 (the sized n = 1.30), simulated Vout 15.6 V for a 12 V design.
TEST_CASE("Forward family with a pinned turns ratio: deck duty = model duty, and the deck delivers Vout",
          "[forward-family][pinned-ratio]") {
    const double n = 1.0, lm = 200e-6;
    for (const char* topo : {"two_switch_forward", "forward"}) {
        for (const double vin : {kVinMin, kVinMax}) {
            INFO(topo << " at " << vin << " V");
            const json r = process(topo, web_spec(vin, n, lm, std::string(topo) == "forward"));
            const json& tas = r.at("tas");
            const double ideal = n * (kVo + kVd) / vin;   // what the output sees; the switch stays on longer (ABT #4227)
            const auto parts = leakage_expectation::forward(tas, vin, kFsw, std::string(topo) == "forward" ? 1 : 0);
            const double expected = leakage_expectation::duty(parts, kVo + kVd, kIo);
            CHECK(expected > ideal);
            CHECK_THAT(r.at("diagnostics").at("dutyCycle").get<double>(), WithinRel(expected, 1e-9));
            CHECK_THAT(stimulus_duty(tas, "Q1"), WithinRel(expected, 1e-9));
            // The magnetizing reset peak (reset/clamp diode rating) is the pinned-ratio duty's Vin·D·T/Lm.
            const std::string resetDiode = std::string(topo) == "forward" ? "Ddemag" : "D1";
            const double imagPk = vin * ideal / kFsw / lm;
            CHECK_THAT(component(tas, resetDiode).at("data").at("inputs").at("designRequirements")
                           .at("ratedForwardCurrent").get<double>(), WithinRel(imagPk / 0.7, 1e-9));
        }
        // The deck at 36 V lands on the 12 V it was designed for (ideal switches, the stated 0.7 V diodes).
        const json tas = process(topo, web_spec(kVinMin, n, lm, std::string(topo) == "forward")).at("tas");
        const double stop = 4e-3;
        const auto rr = run_deck(tas, stop);
        const double vout = average(rr, "v(Vout)", stop - 0.5e-3, stop);
        INFO(topo << ": simulated Vout = " << vout);
        CHECK_THAT(vout, WithinRel(kVo, 0.03));
    }
}

namespace {
// Raw vector by name, case-insensitively (ngspice lower-cases node names).
const std::vector<double>& vec(const Kirchhoff::NgspiceRunResult& r, const std::string& name) {
    std::string lower = name;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
    for (const auto& [k, v] : r.vectors) {
        std::string kl = k;
        std::transform(kl.begin(), kl.end(), kl.begin(), [](unsigned char c) { return std::tolower(c); });
        if (kl == lower) return v;
    }
    FAIL("no vector " << name);
    static const std::vector<double> none;
    return none;
}

// max over [from, to] of a(t) - b(t).
double max_difference(const Kirchhoff::NgspiceRunResult& r, const std::string& a, const std::string& b,
                      double from, double to) {
    const auto& va = vec(r, a);
    const auto& vb = vec(r, b);
    double m = -1e300;
    for (size_t i = 0; i < r.time.size(); ++i)
        if (r.time[i] >= from && r.time[i] <= to) m = std::max(m, va[i] - vb[i]);
    return m;
}
}  // namespace

// ── The single-switch forward's demag diode is rated for the voltage it blocks ─────────────────────────────
// During the on-time the reversed 1:1 demag winding drives the diode's anode to -Vin while its cathode sits on
// Vin: it blocks 2·Vin (Vin·(1 + 1/n_d) in general). It was rated for Vin_max / derate, half that.
TEST_CASE("Single-switch forward: the demag diode is rated for Vin_max(1 + Nd/Np)", "[forward-family][demag-diode]") {
    const json spec = web_spec(kVinMax);
    const json r = process("forward", spec);
    const json& tas = r.at("tas");
    const double derate = Kirchhoff::cfg::v_derate_diode(spec.at("config"));
    const double rated = component(tas, "Ddemag").at("data").at("inputs").at("designRequirements")
                             .at("ratedReverseVoltage").get<double>();
    CHECK_THAT(rated, WithinRel(2.0 * kVinMax / derate, 1e-9));
    // The deck at Vin_max: the diode's reverse voltage V(vin) - V(demag_in) reaches 2·Vin_max during the on-time.
    const double stop = 2e-3;
    const auto rr = run_deck(tas, stop);
    const double vrPeak = max_difference(rr, "vin", "xforwardcell.demag_in", stop - 0.2e-3, stop);
    INFO("simulated demag-diode reverse peak = " << vrPeak << " V, rated " << rated << " V (derate " << derate << ")");
    CHECK(vrPeak > 1.9 * kVinMax);
    CHECK(vrPeak <= rated * derate * 1.05);
}

// ── The single-switch forward's reset limit is n_d/(1+n_d), refused with a code ────────────────────────────
// analytical_forward refused any t_on > T/2, the 1:1 demag winding's limit, whatever the demag ratio. The core
// resets in t_on/n_d, so the limit is D <= n_d/(1+n_d): a 2:1 (Np/Nd = 2) winding runs at D = 0.6. Above the
// limit it now throws KirchhoffError(FORWARD_DUTY_ABOVE_RESET_LIMIT) with the duty asked for, the limit and the
// largest Np/Ns that runs at that input, so a caller can act on the code instead of the sentence.
TEST_CASE("Single-switch forward: reset limit n_d/(1+n_d), coded refusal above it", "[forward-family][reset-limit]") {
    using Kirchhoff::analytical::analytical_forward;
    const double vin = 36.0, lm = 200e-6, lout = 20e-6, ripple = 0.4, T = 1.0 / kFsw;
    // Np/Nd = 2 -> limit 2/3. Np/Ns sized for D = 0.6 at 36 V.
    {
        const double n = 0.6 * vin / (kVo + kVd);
        MAS::OperatingPoint op;
        REQUIRE_NOTHROW(op = analytical_forward(vin, {kVo}, {kIo}, {2.0, n}, kFsw, lm, lout, ripple, kVd));
        // The demag winding clamps -Vin for the reset t_on/n_d = 0.3 T (Vin·t_on = n_d·Vin·t_d).
        const auto& demag = op.get_excitations_per_winding().at(1);
        REQUIRE(demag.get_voltage().has_value());
        REQUIRE(demag.get_voltage()->get_waveform().has_value());
        const MAS::Waveform w = *demag.get_voltage()->get_waveform();
        REQUIRE(w.get_time().has_value());
        const auto& t = *w.get_time();
        const auto& y = w.get_data();
        double conducting = 0.0;   // time spent clamped at -Vin (piecewise-linear samples)
        for (size_t i = 1; i < t.size(); ++i)
            if (y[i] < -0.5 * vin && y[i - 1] < -0.5 * vin) conducting += t[i] - t[i - 1];
        INFO("demag reset interval " << conducting / T << " T");
        CHECK_THAT(conducting / T, WithinAbs(0.3, 0.01));
    }
    // Np/Nd = 1 -> limit 1/2. A turns ratio needing D = 0.55 is refused with the code and the numbers.
    {
        const double n = 0.55 * vin / (kVo + kVd);
        bool thrown = false;
        try {
            analytical_forward(vin, {kVo}, {kIo}, {1.0, n}, kFsw, lm, lout, ripple, kVd);
        } catch (const Kirchhoff::KirchhoffError& e) {
            thrown = true;
            CHECK(e.code() == Kirchhoff::KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT);
            CHECK_THAT(e.required(), WithinRel(0.55, 1e-6));
            CHECK_THAT(e.limit(), WithinRel(0.5, 1e-12));
            CHECK_THAT(e.maximumTurnsRatio(), WithinRel(0.5 * vin / (kVo + kVd), 1e-12));
        }
        CHECK(thrown);
    }
    // The design path (design_forward -> build_forward_tas) carries the same coded error for a pinned ratio
    // that needs D > 1/2 at the operating input. (The string api carries it as data: see [api-error].)
    {
        const double n = 0.55 * vin / (kVo + kVd);
        const auto d = Kirchhoff::design_forward(web_spec(vin, n, lm, true));
        bool thrown = false;
        try {
            Kirchhoff::build_forward_tas(d);
        } catch (const Kirchhoff::KirchhoffError& e) {
            thrown = true;
            CHECK(e.code() == Kirchhoff::KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT);
        }
        CHECK(thrown);
    }
}

namespace {
const json& excitation(const json& tas, const std::string& magnetic, size_t winding) {
    return component(tas, magnetic).at("data").at("inputs").at("operatingPoints").at(0)
        .at("excitationsPerWinding").at(winding).at("current").at("processed");
}
}  // namespace

// ── The transformer's secondary ripple is the output inductor's ripple at the operating input ──────────────
// Lout is sized at Vin_max for the configured ripple ratio (0.4); the builders passed that 0.4 to the solvers at
// every input, while at 36 V the inductor's ripple is (Vo+Vd)(1-D)/(fsw·Lout·Io) = 0.30. The transformer's
// secondary (and reflected primary) current then carried a 1.2 A ripple the deck's 0.89 A does not have.
TEST_CASE("Forward family: the transformer secondary carries the output inductor's actual ripple",
          "[forward-family][ripple]") {
    for (const char* topo : {"forward", "two_switch_forward", "acf"}) {
        INFO(topo);
        const json tas = process(topo, web_spec(kVinMin)).at("tas");
        const size_t secondary = std::string(topo) == "forward" ? 2 : 1;
        const double secPeak = excitation(tas, "T1", secondary).at("peak").get<double>();
        const double loutRipple = excitation(tas, "Lout", 0).at("peakToPeak").get<double>();
        INFO("secondary peak " << secPeak << " A, Lout ripple " << loutRipple << " A");
        // The secondary carries the inductor current during the on-time: its peak is Io + ΔI_L/2.
        CHECK_THAT(secPeak, WithinRel(kIo + loutRipple / 2.0, 0.005));
        if (std::string(topo) == "acf") continue;   // the ACF deck is checked by its own cases
        // The deck's inductor ripple is the model's.
        const double stop = 4e-3;
        const auto rr = run_deck(tas, stop);
        const std::string iL = "l.xforwardcell.llout_pri#branch";   // both decks name their cell forwardCell
        const auto& i = vec(rr, iL);
        double mx = -1e300, mn = 1e300;
        for (size_t k = 0; k < rr.time.size(); ++k)
            if (rr.time[k] >= stop - 0.1e-3) { mx = std::max(mx, i[k]); mn = std::min(mn, i[k]); }
        INFO("simulated Lout ripple " << (mx - mn) << " A");
        CHECK_THAT(mx - mn, WithinRel(loutRipple, 0.03));
    }
}

// ── The active-clamp forward is sized with its synchronous rectifier's drop ─────────────────────────────────
// Every ACF deck rectifies with gated SR switches (Ron 0.01 Ω): the drop is Io·Ron, 0.03 V here. A stated
// config.diodeVoltageDrop (the web sends 0.7 V for every wizard) sized n and the duty around a diode the deck
// does not have, and the deck over-delivered: 12.77 V at 36 V, 13.08 V at 72 V for a 12 V design.
TEST_CASE("Active-clamp forward: sized with the SR drop, the deck delivers Vout", "[forward-family][acf][acf-sr-drop]") {
    for (const double vin : {kVinMin, kVinMax}) {
        INFO("acf at " << vin << " V");
        const json spec = web_spec(vin);
        const auto d = Kirchhoff::design_acf(spec);
        CHECK_THAT(d.diodeDrop, WithinRel(kIo * 0.01, 1e-12));
        const json tas = process("acf", spec).at("tas");
        const double stop = 4e-3;
        const auto rr = run_deck(tas, stop);
        const double vout = average(rr, "v(Vout)", stop - 0.5e-3, stop);
        INFO("simulated Vout = " << vout);
        // What remains above 12 V (+1.0 % at 36 V, +3.3 % at 72 V) is the switching-node transition after Q1
        // turns off: the primary current slews the 2 x 2.2 nF numerical node snubbers (Csn, Csn2) through
        // zero, and the secondary delivers through the forward SR's body diode until it gets there, more volt-
        // seconds the higher Vin is. A deck artifact of the numerical aid, reported, not compensated here.
        CHECK_THAT(vout, WithinRel(kVo, 0.04));
    }
}

namespace {
// The name of the acfCell net a component pin is on.
std::string net_of(const json& tas, const std::string& comp, const std::string& pinName) {
    for (const auto& stage : tas.at("topology").at("stages"))
        if (stage.contains("circuit") && stage.at("circuit").contains("connections"))
            for (const auto& c : stage.at("circuit").at("connections"))
                for (const auto& ep : c.at("endpoints"))
                    if (ep.value("component", "") == comp && ep.value("pin", "") == pinName)
                        return c.at("name").get<std::string>();
    FAIL("no connection for " << comp << "." << pinName);
    return {};
}

double max_over(const Kirchhoff::NgspiceRunResult& r, const std::vector<double>& v, double from, double to) {
    double m = -1e300;
    for (size_t i = 0; i < r.time.size(); ++i)
        if (r.time[i] >= from && r.time[i] <= to) m = std::max(m, v[i]);
    return m;
}
}  // namespace

// ── The active-clamp switch blocks the clamp voltage; both primary FETs carry body diodes ──────────────────
// Sc was wired drain = Vin, source = clamp_node. The clamp node rides Vc = Vin/(1-D) above the switching node,
// so during the on-time V(clamp) - Vin = +Vc: Sc's body diode would have conducted for the whole on-time and
// shorted the clamp capacitor (the ideal switch without one hid it). Q1 and Sc had no body diodes at all.
TEST_CASE("Active-clamp forward: Sc oriented to block Vc, Q1 and Sc carry body diodes",
          "[forward-family][acf][acf-clamp-switch]") {
    const json r = process("acf", web_spec(kVinMin));
    const json& tas = r.at("tas");
    CHECK(net_of(tas, "Sc", "drain") == "clamp_node");
    CHECK(net_of(tas, "Sc", "source") == "vin_net");
    CHECK(net_of(tas, "DSc", "anode") == "vin_net");
    CHECK(net_of(tas, "DSc", "cathode") == "clamp_node");
    CHECK(net_of(tas, "DQ1", "anode") == "sw_node");
    CHECK(net_of(tas, "DQ1", "cathode") == "vin_net");
    CHECK(component(tas, "DQ1").at("data").at("inputs").at("designRequirements").at("role") == "bodyDiode");
    CHECK(component(tas, "DSc").at("data").at("inputs").at("designRequirements").at("role") == "bodyDiode");

    // In the deck the clamp holds: Vc = V(clamp) - V(sw) ~ Vin/(1-D), Q1 and Sc both block it, and Sc's
    // body diode is never reverse-driven past its drop (V(clamp) - Vin >= -1 V).
    const double D = r.at("diagnostics").at("dutyCycle").get<double>();
    // Was Vin/(1-D) = 61.47 V; now the model's Vc, 64.77 V: the derived dead times shorten the clamp window and the
    // transitions' own volt-seconds count (acf_switching_transitions).
    const double vc = acf_model_vc(r, kVinMin);
    INFO("ideal-switch Vc " << kVinMin / (1.0 - D) << " V");
    const double stop = 4e-3, from = stop - 0.1e-3;
    const auto rr = run_deck(tas, stop);
    const auto& vin = vec(rr, "vin");
    const auto& sw = vec(rr, "xacfcell.sw_node");
    const auto& cl = vec(rr, "xacfcell.clamp_node");
    std::vector<double> vdsQ1(vin.size()), vdsSc(vin.size()), vcap(vin.size());
    double scMin = 1e300;
    for (size_t i = 0; i < vin.size(); ++i) {
        vdsQ1[i] = vin[i] - sw[i];
        vdsSc[i] = cl[i] - vin[i];
        vcap[i] = cl[i] - sw[i];
        if (rr.time[i] >= from) scMin = std::min(scMin, vdsSc[i]);
    }
    INFO("Vc model " << vc << " V; Q1 Vds peak " << max_over(rr, vdsQ1, from, stop) << ", Sc Vds peak "
         << max_over(rr, vdsSc, from, stop) << ", Sc Vds min " << scMin);
    CHECK_THAT(average(rr, "xacfcell.clamp_node", from, stop) - average(rr, "xacfcell.sw_node", from, stop),
               WithinRel(vc, 0.03));
    CHECK_THAT(max_over(rr, vdsQ1, from, stop), WithinRel(vc, 0.05));
    CHECK_THAT(max_over(rr, vdsSc, from, stop), WithinRel(vc, 0.05));
    CHECK(scMin >= -1.0);
}

namespace {
double rms_over(const Kirchhoff::NgspiceRunResult& r, const std::vector<double>& v, double from, double to) {
    double acc = 0.0, span = 0.0;
    for (size_t i = 1; i < r.time.size(); ++i)
        if (r.time[i - 1] >= from && r.time[i] <= to) {
            const double h = r.time[i] - r.time[i - 1];
            acc += 0.5 * (v[i] * v[i] + v[i - 1] * v[i - 1]) * h;
            span += h;
        }
    REQUIRE(span > 0.0);
    return std::sqrt(acc / span);
}
}  // namespace

// ── The ACF deck starts at its operating point ─────────────────────────────────────────────────────────────
// The deck declared no initial conditions, so every run (the converter view reads one) started from 0 V and
// excited the lossless Cc–Lm mode (~3.6 kHz), still ringing at the end of the 4 ms run: per-period averages of
// Vc spread 6.0 V over the last 0.6 ms, and the primary rms read 2.14 A against the model's 1.61 A at 36 V.
TEST_CASE("Active-clamp forward: the deck starts at the operating point, no clamp ring",
          "[forward-family][acf][acf-initial-conditions]") {
    const json r = process("acf", web_spec(kVinMin));
    const json& tas = r.at("tas");
    const double D = r.at("diagnostics").at("dutyCycle").get<double>();
    // Was Vin/(1-D) = 61.47 V; now the model's Vc, 64.77 V: the derived dead times shorten the clamp window and the
    // transitions' own volt-seconds count (acf_switching_transitions).
    const double vc = acf_model_vc(r, kVinMin);
    INFO("ideal-switch Vc " << kVinMin / (1.0 - D) << " V");
    REQUIRE(tas.at("simulation").contains("initialConditions"));
    bool swSeen = false, clSeen = false;
    for (const auto& ic : tas.at("simulation").at("initialConditions")) {
        if (ic.value("node", "") == "acfCell.sw_node") { swSeen = true; CHECK_THAT(ic.at("voltage").get<double>(), WithinRel(kVinMin, 1e-12)); }
        if (ic.value("node", "") == "acfCell.clamp_node") { clSeen = true; CHECK_THAT(ic.at("voltage").get<double>(), WithinRel(kVinMin + vc - acf_clamp(r, kVinMin).belowMean, 1e-5)); }
    }
    CHECK(swSeen);
    CHECK(clSeen);

    const double stop = 4e-3, T = 1.0 / kFsw;
    const auto rr = run_deck(tas, stop);
    const auto& sw = vec(rr, "xacfcell.sw_node");
    const auto& cl = vec(rr, "xacfcell.clamp_node");
    std::vector<double> vcap(sw.size());
    for (size_t i = 0; i < sw.size(); ++i) vcap[i] = cl[i] - sw[i];
    // Per-period average of Vc over the last 0.6 ms: a settled clamp holds it flat.
    double lo = 1e300, hi = -1e300;
    for (int p = 0; p < 120; ++p) {
        const double a = stop - 0.6e-3 + p * T;
        double acc = 0.0, span = 0.0;
        for (size_t i = 1; i < rr.time.size(); ++i)
            if (rr.time[i - 1] >= a && rr.time[i] <= a + T) {
                acc += 0.5 * (vcap[i] + vcap[i - 1]) * (rr.time[i] - rr.time[i - 1]);
                span += rr.time[i] - rr.time[i - 1];
            }
        REQUIRE(span > 0.0);
        lo = std::min(lo, acc / span);
        hi = std::max(hi, acc / span);
    }
    const double priRms = rms_over(rr, vec(rr, "l.xacfcell.lt1_pri#branch"), stop - 20 * T, stop);
    const double anaRms = r.at("diagnostics").at("primaryRmsCurrent").get<double>();
    INFO("Vc per-period spread " << (hi - lo) << " V (Vc " << vc << " V); primary rms deck " << priRms
         << " A, model " << anaRms << " A");
    CHECK(hi - lo < 0.5);
    CHECK_THAT(0.5 * (hi + lo), WithinRel(vc, 0.02));
    CHECK_THAT(priRms, WithinRel(anaRms, 0.06));
}

// ── ACF ratings: each part rated for the stress it sees, at its worst input corner ─────────────────────────────
// build_acf_tas rated Q1 and Sc for Vin_max + Vin_max·Dn/(1-Dn), with the OPERATING point's duty (153.7 V required
// at the web spec, for a 90.8 V stress), the clamp switch for the full magnetizing swing Im (it carries ±Im/2), and
// Cc, Csn and Csn2 alike for 4·Vin_op. Vc = Vin/(1-D(Vin)) with D(Vin) = n(Vo+Vd)/Vin peaks at an input corner.
TEST_CASE("Active-clamp forward: Q1, Sc, Cc, Csn and Csn2 rated for the stress they see",
          "[forward-family][acf][acf-ratings]") {
    const double vop = 48.0;
    const json r = process("acf", web_spec(vop));
    const json& tas = r.at("tas");
    const double D = r.at("diagnostics").at("dutyCycle").get<double>();
    const double k = D * vop;   // n(Vo+Vd): the forward volt-seconds per period, the same at every input
    const double vcMin = kVinMin / (1.0 - k / kVinMin), vcMax = kVinMax / (1.0 - k / kVinMax);
    // The model's Vc at the corners. Was Vin/(1-D) = 61.47 / 90.82 V (vcMin / vcMax, still used below where the
    // check was not re-approved); now 64.77 / 93.16 V: the derived dead times shorten the clamp window and the
    // transitions' own volt-seconds count (acf_switching_transitions).
    const json r36 = process("acf", web_spec(kVinMin)), r72 = process("acf", web_spec(kVinMax));
    const double vcMinModel = acf_model_vc(r36, kVinMin), vcMaxModel = acf_model_vc(r72, kVinMax);
    // Rated at the top of the clamp ripple (Alf, 2026-12-27: the 5 % ripple of ABT #3973).
    const auto clamp36 = acf_clamp(r36, kVinMin), clamp72 = acf_clamp(r72, kVinMax);
    const double vcMinPeak = vcMinModel + clamp36.aboveMean, vcMaxPeak = vcMaxModel + clamp72.aboveMean;
    const double vds = std::max(vcMinPeak, vcMaxPeak);
    // Sc carries the leakage's current on top of the magnetizing ramp (ABT #4227, Alf 2026-12-29): its peak was Im/2 = 0.53 A
    // and its rms 0.26 A without it.
    const double T = 1.0 / kFsw, scPeak = std::max(clamp36.peak, clamp72.peak), scRms = std::max(clamp36.rms, clamp72.rms);
    const json none = json::object();
    const double derFet = Kirchhoff::cfg::v_derate_mosfet(none), derCap = Kirchhoff::cfg::v_derate_capacitor(none);
    auto req = [&](const char* c) { return component(tas, c).at("data").at("inputs").at("designRequirements"); };
    INFO("Vc at 36 / 72 V: model " << vcMinModel << " / " << vcMaxModel << " V, ideal switch " << vcMin << " / "
         << vcMax << " V; Sc peak " << scPeak << " A, rms " << scRms << " A");

    CHECK_THAT(req("Q1").at("ratedDrainSourceVoltage").get<double>(), WithinRel(vds / derFet, 1e-5));
    CHECK_THAT(req("Sc").at("ratedDrainSourceVoltage").get<double>(), WithinRel(vds / derFet, 1e-5));
    CHECK_THAT(req("Sc").at("ratedContinuousDrainCurrent").get<double>(), WithinRel(scPeak, 1e-4));
    CHECK_THAT(req("Sc").at("maximumOnResistance").get<double>(),
               WithinRel(Kirchhoff::cfg::rds_on_loss_fraction(none) * kVo * kIo / (scRms * scRms), 1e-3));
    CHECK_THAT(req("DSc").at("ratedForwardCurrent").get<double>(), WithinRel(scPeak, 1e-4));
    CHECK_THAT(req("Cc").at("ratedVoltage").get<double>(), WithinRel(vds / derCap, 1e-5));
    CHECK_THAT(req("Csn").at("ratedVoltage").get<double>(),
               WithinRel(std::max({kVinMin, vcMinModel - kVinMin, kVinMax, vcMaxModel - kVinMax}) / derCap, 1e-9));
    CHECK_THAT(req("Csn2").at("ratedVoltage").get<double>(),
               WithinRel(std::max(kVinMin + vcMinPeak, kVinMax + vcMaxPeak) / derCap, 1e-5));

    // The deck at the worst corner (72 V) sees those stresses.
    const double stop = 4e-3, from = stop - 20 * T;
    const auto rr = run_deck(r72.at("tas"), stop);
    const auto& vin = vec(rr, "vin");
    const auto& sw = vec(rr, "xacfcell.sw_node");
    const auto& cl = vec(rr, "xacfcell.clamp_node");
    const auto& ip = vec(rr, "l.xacfcell.lt1_pri#branch");
    std::vector<double> vdsQ1(vin.size()), vdsSc(vin.size()), swAbs(vin.size()), iSc(vin.size());
    for (size_t i = 0; i < vin.size(); ++i) {
        vdsQ1[i] = vin[i] - sw[i];
        vdsSc[i] = cl[i] - vin[i];
        swAbs[i] = std::fabs(sw[i]);
        iSc[i] = (std::fabs(cl[i] - vin[i]) < 1.0) ? ip[i] : 0.0;   // Sc conducts while the clamp node sits at Vin
    }
    std::vector<double> iScAbs(iSc.size());
    for (size_t i = 0; i < iSc.size(); ++i) iScAbs[i] = std::fabs(iSc[i]);
    const double scRmsDeck = rms_over(rr, iSc, from, stop), scPkDeck = max_over(rr, iScAbs, from, stop);
    INFO("deck at 72 V: Q1 Vds " << max_over(rr, vdsQ1, from, stop) << ", Sc Vds " << max_over(rr, vdsSc, from, stop)
         << ", |V(sw)| " << max_over(rr, swAbs, from, stop) << ", V(clamp) " << max_over(rr, cl, from, stop)
         << " V; Sc rms " << scRmsDeck << " A, Sc peak (with its commutation edges) " << scPkDeck << " A");
    CHECK_THAT(max_over(rr, vdsQ1, from, stop), WithinRel(vcMaxModel, 0.03));   // was vcMax 90.82, now 93.16 V
    // Sc blocks during Q1's on-time, when the clamp capacitor rests at the bottom of its ripple.
    CHECK_THAT(max_over(rr, vdsSc, from, stop), WithinRel(vcMaxModel - clamp72.belowMean, 0.03));
    CHECK_THAT(max_over(rr, swAbs, from, stop), WithinRel(kVinMax, 0.03));
    CHECK_THAT(max_over(rr, cl, from, stop), WithinRel(kVinMax + vcMax, 0.03));
    CHECK_THAT(scRmsDeck, WithinRel(clamp72.rms, 0.10));   // Alf, 2026-12-29
    CHECK_THAT(scPkDeck, WithinRel(clamp72.peak, 0.05));
}

// ── A coded refusal crosses the string api as data, not only as a sentence ─────────────────────────────────
// guarded() flattened every exception into "Exception: <what()>", so the web (embind) and PyKirchhoff got the
// FORWARD_DUTY_ABOVE_RESET_LIMIT refusal as text only and could not offer the largest turns ratio without
// parsing a message. The error string is now "Exception: " + {"error":{code, codeNumber, message, data}}, the
// same shape for every error; an uncoded exception carries UNCLASSIFIED / 0 and empty data. Asserts the code and
// the numbers, never the text.
namespace {
json api_error(const std::string& out) {
    const std::string prefix = "Exception: ";
    INFO(out.substr(0, 400));
    REQUIRE(out.rfind(prefix, 0) == 0);
    const json envelope = json::parse(out.substr(prefix.size()));
    REQUIRE(envelope.contains("error"));
    return envelope.at("error");
}
}  // namespace

TEST_CASE("API: a KirchhoffError reaches the caller as its code and numbers", "[forward-family][api-error]") {
    // Single-switch forward, 1:1 demag winding (limit 1/2), Np/Ns pinned for D = 0.55 at 36 V.
    const double vin = kVinMin, lm = 200e-6;
    const double n = 0.55 * vin / (kVo + kVd);
    const json err = api_error(Kirchhoff::api::process_converter("forward", web_spec(vin, n, lm, true).dump(),
                                                                 "analytical"));
    CHECK(err.at("code") == "FORWARD_DUTY_ABOVE_RESET_LIMIT");
    CHECK(err.at("codeNumber") == static_cast<int>(Kirchhoff::KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT));
    CHECK(err.at("message").is_string());
    const json& data = err.at("data");
    // 0.55 without the leakage; the switch would need more (ABT #4227).
    CHECK(data.at("required").get<double>() > 0.55);
    CHECK_THAT(data.at("limit").get<double>(), WithinRel(0.5, 1e-12));
    // The largest ratio is accepted and one 1 % larger is refused. It is the largest for the refused design's own leakage; a
    // design at that ratio allows a little less leakage, so its switch stays just below the limit (0.496).
    const double largest = data.at("maximumTurnsRatio").get<double>();
    CHECK(largest < 0.5 * vin / (kVo + kVd));
    CHECK_THAT(process("forward", web_spec(vin, largest, lm, true)).at("diagnostics").at("dutyCycle").get<double>(),
               WithinRel(0.5, 0.01));
    CHECK(api_error(Kirchhoff::api::process_converter("forward", web_spec(vin, largest * 1.01, lm, true).dump(), "analytical"))
              .at("code") == "FORWARD_DUTY_ABOVE_RESET_LIMIT");

    // Every other entry point carries the same envelope (design_tas here).
    const json err2 = api_error(Kirchhoff::api::design_tas("forward", web_spec(vin, n, lm, true).dump()));
    CHECK(err2.at("code") == "FORWARD_DUTY_ABOVE_RESET_LIMIT");
    CHECK_THAT(err2.at("data").at("maximumTurnsRatio").get<double>(), WithinRel(largest, 1e-9));

    // Refused only at a corner of the input range (the operating point is 72 V, the 36 V corner needs D = 0.55):
    // the input-range rating adds where it happened and keeps the code and the numbers of the 36 V refusal.
    const json errCorner = api_error(Kirchhoff::api::process_converter("forward",
                                         web_spec(kVinMax, n, lm, true).dump(), "analytical"));
    CHECK(errCorner.at("code") == "FORWARD_DUTY_ABOVE_RESET_LIMIT");
    CHECK_THAT(errCorner.at("data").at("required").get<double>(), WithinRel(data.at("required").get<double>(), 1e-6));
    CHECK_THAT(errCorner.at("data").at("maximumTurnsRatio").get<double>(), WithinRel(largest, 1e-9));

    // An uncoded exception: same shape, UNCLASSIFIED / 0, no fields.
    const json other = api_error(Kirchhoff::api::process_converter("forward", "{}", "analytical"));
    CHECK(other.at("code") == "UNCLASSIFIED");
    CHECK(other.at("codeNumber") == 0);
    CHECK(other.at("data") == json::object());
    CHECK(!other.at("message").get<std::string>().empty());
}

// ── ACF: both dead times wait for the switching node to swing; the clamp voltage counts them ─────────────────────
// Both edges used the design dead time (1 % of the period, 50 ns at 200 kHz). At Q1 turn-off the reflected load
// plus Im/2 carries the node from +Vin to 0, then Im/2 alone on to -Vr; after 50 ns Sc turned on hard at sw ~ +33 V
// (72 V in) and the primary peaked at 6.84 A against the model's 3.37 A. At Sc turn-off Im/2 must carry the node
// back from -Vr (~20-28 V, 2 x 2.2 nF node snubbers, ~180-260 ns); after 50 ns Q1 turned on hard at Vds ~ Vc. Both
// edges now get the transition time (AN::acf_switching_transitions), and the model's reset voltage balances the
// volt-seconds counting the transitions' own: Vr·W = Vin·D·T + Vin·tFall/2 - 2·Lm·(Im/2 - Is), W the clamp interval
// they leave, Vc = Vin + Vr (the deck's Vc within 2 %).
TEST_CASE("Active-clamp forward: both dead times let the node swing; the clamp voltage counts them",
          "[forward-family][acf][acf-dead-time]") {
    const double T = 1.0 / kFsw, stop = 4e-3, designDead = 0.01;
    for (const double vin : {kVinMin, kVinMax}) {
        INFO("Vin " << vin);
        const json r = process("acf", web_spec(vin));
        const json& tas = r.at("tas");
        double dQ1 = -1.0, dSc = -1.0, phSc = -1.0, vClampIc = -1.0;
        dQ1 = stimulus_conduction(tas, "Q1").onFraction;
        dSc = stimulus_conduction(tas, "Sc").onFraction;
        phSc = stimulus_conduction(tas, "Sc").startFraction;   // Sc's turn-on edge
        for (const auto& ic : tas.at("simulation").at("initialConditions"))
            if (ic.value("node", "") == "acfCell.clamp_node") vClampIc = ic.at("voltage").get<double>();
        REQUIRE(dQ1 > 0.0);
        REQUIRE(dSc > 0.0);
        REQUIRE(vClampIc > 0.0);
        const double deadOff = phSc - dQ1;          // Q1 off -> Sc on
        const double deadOn = 1.0 - (phSc + dSc);   // Sc off -> Q1 on
        CHECK_THAT(vClampIc - vin, WithinRel(acf_model_vc(r, vin) - acf_clamp(r, vin).belowMean, 1e-5));
        const double vcModel = acf_mean_vc(r, vin);
        INFO("dead times: Q1-off->Sc-on " << deadOff * T << " s, Sc-off->Q1-on " << deadOn * T << " s; Vc model "
             << vcModel << " V (ideal switch " << vin / (1.0 - dQ1) << " V)");
        CHECK(deadOn > 2.0 * designDead);
        // The Q1-off edge lasts until the node has swung to -Vr, carried there by the leakage's current (ABT #4227: faster
        // than the Sc-off edge, which has the magnetizing current only).
        CHECK_THAT(deadOff * T, WithinRel(acf_clamp(r, vin).swingTime, 1e-4));

        const auto rr = run_deck(tas, stop);
        const auto& vinV = vec(rr, "vin");
        const auto& sw = vec(rr, "xacfcell.sw_node");
        const auto& cl = vec(rr, "xacfcell.clamp_node");
        // A node voltage at the last edge at phase `ph` (fraction of the period) inside the run, interpolated.
        auto at_edge = [&](const std::vector<double>& v, double ph) {
            const double t = (std::floor(stop / T - 1.0) + ph) * T;
            size_t j = 0;
            while (j + 1 < rr.time.size() && rr.time[j + 1] <= t) ++j;
            REQUIRE(j + 1 < rr.time.size());
            const double f = (t - rr.time[j]) / (rr.time[j + 1] - rr.time[j]);
            return v[j] + f * (v[j + 1] - v[j]);
        };
        const double vdsQ1On = vin - at_edge(sw, 1.0);          // Q1 turns on at the period boundary
        const double vdsScOn = at_edge(cl, phSc) - at_edge(vinV, phSc);
        const double from = stop - 0.1e-3;
        const double vcDeck = average(rr, "xacfcell.clamp_node", from, stop) - average(rr, "xacfcell.sw_node", from, stop);
        std::vector<double> ipAbs = vec(rr, "l.xacfcell.lt1_pri#branch");
        for (double& x : ipAbs) x = std::fabs(x);
        const double ipDeck = max_over(rr, ipAbs, stop - 20 * T, stop);
        const double ipModel = r.at("diagnostics").at("primaryPeakCurrent").get<double>();
        INFO("Q1 Vds at turn-on " << vdsQ1On << " V, Sc Vds at turn-on " << vdsScOn << " V; Vc deck " << vcDeck
             << " V; primary peak deck " << ipDeck << " A, model " << ipModel << " A");
        CHECK(vdsQ1On < 1.1 * vin);              // the node reached 0 V on the primary: Q1 switches at Vin, not Vc
        CHECK(std::fabs(vdsScOn) < 0.05 * vin);  // the node reached -Vr: Sc switches across its conducting body diode
        CHECK_THAT(vcDeck, WithinRel(vcModel, 0.02));
        CHECK_THAT(ipDeck, WithinRel(ipModel, 0.10));
    }
    // A node the magnetizing current cannot swing: Lm = 10 mH leaves Im/2 ~ 4 mA, whose energy carries the 4.4 nF
    // node only Z·Im/2 ~ 6 V, short of the ~29 V reset voltage at 36 V. It was refused; the derived edges do not fit
    // the off-time, so both take the design dead time (the stated-dead-time model, hard steps counted in Vc), and
    // the deck's Vc matches the model (Alf, 2026-12-03: "Assert it runs").
    {
        const json r = process("acf", web_spec(kVinMin, 0.0, 10e-3));
        const double stop = 4e-3;
        const auto rr = run_deck(r.at("tas"), stop);
        const double from = stop - 0.1e-3;
        const double vcDeck = average(rr, "xacfcell.clamp_node", from, stop) - average(rr, "xacfcell.sw_node", from, stop);
        const double vcModel = acf_mean_vc(r, kVinMin);
        INFO("Lm = 10 mH: Vc deck " << vcDeck << " V, model " << vcModel << " V");
        CHECK_THAT(vcDeck, WithinRel(vcModel, 0.02));
    }
}

// ── ACF with a STATED dead time: the same transition model inside the stated edges ─────────────────────────────
// A stated dead time (1 % of the period, 50 ns at 200 kHz) is the design's: both edges keep it. The model's reset
// voltage only took the stated edges out of the clamp interval (Vr = Vin·D·T / ((1-D)·T - 2·dead)) and ignored the
// swing inside them. The swing is now computed as for derived edges, and where an edge ends before the swing does,
// the switch turns on hard there (72 V: the fall takes ~90 ns, so Sc turns on hard 50 ns in, at sw ~ +33 V).
TEST_CASE("Active-clamp forward: a stated dead time keeps its edges; the clamp voltage counts the swing inside them",
          "[forward-family][acf][acf-dead-time-stated]") {
    const double stop = 4e-3, designDead = 0.01;
    for (const double vin : {kVinMin, kVinMax}) {
        INFO("Vin " << vin);
        json s = web_spec(vin);
        s["config"]["deadTimeFraction"] = designDead;
        const json r = process("acf", s);
        const json& tas = r.at("tas");
        const double dQ1 = stimulus_duty(tas, "Q1"), dSc = stimulus_duty(tas, "Sc");
        const double phSc = stimulus_conduction(tas, "Sc").startFraction;   // Sc's turn-on edge
        CHECK_THAT(phSc - dQ1, WithinRel(designDead, 1e-9));
        CHECK_THAT(1.0 - (phSc + dSc), WithinRel(designDead, 1e-9));
        // The deck's mean over the whole period: outside the clamp interval Cc rests at the bottom of its ripple.
        const double vcModel = acf_mean_vc(r, vin);
        const auto rr = run_deck(tas, stop);
        const double from = stop - 0.1e-3;
        const double vcDeck = average(rr, "xacfcell.clamp_node", from, stop) - average(rr, "xacfcell.sw_node", from, stop);
        INFO("Vc deck " << vcDeck << " V, model " << vcModel << " V, edges only " << vin + vin * dQ1 / (1.0 - dQ1 - 2.0 * designDead)
             << " V");
        CHECK_THAT(vcDeck, WithinRel(vcModel, 0.02));
        // The ideal-switch Vc was already within 2 % here (61.47 vs 62.2 V at 36 V, 90.82 vs 91.7 V at 72 V); the
        // swing inside the stated edges brings the model to 0.1 %, so 0.5 % tells the two apart.
        CHECK_THAT(vcDeck, WithinRel(vcModel, 0.005));
    }
}


// ── ACF: a node the magnetizing current cannot swing to -Vr: Sc turns on at the valley ──────────────────────────
// Kirchhoff 8eb4f22 derived the Q1-off -> Sc-on dead time from the node swing and refused a design whose Im/2
// cannot carry the node to the reset voltage: a plain 48 V -> 3.3 V, 30 W, 250 kHz ACF (MKF's bridge smoke case)
// refused at 43.2 V (Im/2 = 0.36 A, 67.8 V reset). The node's arc turns back at -Z·(Im/2), a quarter resonant
// period after the fall (TI SLUA303 eq. 77); the derived dead time now turns Sc on there (valley switching) and
// the rest of the swing is a hard step, the model a short stated dead time already had.
TEST_CASE("Active-clamp forward: a swing short of the reset voltage turns Sc on at its valley",
          "[forward-family][acf][acf-dead-time-valley]") {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", 43.2}, {"nominal", 48.0}, {"maximum", 52.8}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 250e3;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 3.3}}}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", 48.0}, {"outputs", json::array({{{"power", 30.0}}})}}});

    const std::string designed = Kirchhoff::api::design_tas("acf", s.dump());
    INFO(designed.substr(0, 400));
    REQUIRE(designed.rfind("Exception", 0) != 0);

    // The transitions at the corner that refused: the swing falls short, Sc turns on at the valley, hard.
    const double vin = 43.2, fsw = 250e3, T = 1.0 / fsw;
    const json r = process("acf", s);
    const json& tas = r.at("tas");
    const double D = stimulus_duty(tas, "Q1");
    REQUIRE(D > 0.0);
    const double phSc = stimulus_conduction(tas, "Sc").startFraction;   // Sc's turn-on edge
    REQUIRE(phSc > D);
    INFO("Q1-off -> Sc-on dead time " << (phSc - D) * T << " s");

    const double stop = 4e-3;
    const auto rr = run_deck(tas, stop);
    const double from = stop - 0.1e-3;
    const double vcDeck = average(rr, "xacfcell.clamp_node", from, stop) - average(rr, "xacfcell.sw_node", from, stop);
    const double vcModel = acf_model_vc(r, 48.0);
    INFO("Vc deck " << vcDeck << " V, model " << vcModel << " V");
    CHECK_THAT(vcDeck, WithinRel(vcModel, 0.05));
    (void)vin;
}

// ── ABT #3501: the diagnostics give each winding's mean current, not only the offset ──────────────────────────
// The web's Windings table showed current_offset (a pulse's ramp midpoint, a shape parameter) as "Average current":
// on the single-switch forward at 36 V it read 1.965 A on the primary against an RMS of 1.942 A. The envelope now
// carries current_average, the waveform's mean. The secondary carries the inductor current Io +- dI/2, symmetric
// about Io, during the on-time and nothing after it, so its mean is exactly D * Io.
TEST_CASE("Forward family: the diagnostics carry each winding's mean current, D * Io on the secondary",
          "[forward-family][diagnostics-average][abt3501]") {
    for (const char* topo : {"forward", "two_switch_forward"}) {
        INFO(topo);
        const json out = process(topo, web_spec(kVinMin));
        const json& diag = out.at("diagnostics");
        const double duty = diag.at("dutyCycle").get<double>();
        const json& windings = diag.at("operatingPoints").at(0).at("windings");
        const size_t secondary = std::string(topo) == "forward" ? 2 : 1;
        for (size_t w = 0; w < windings.size(); ++w) {
            INFO("winding " << w);
            REQUIRE(windings.at(w).contains("current_average"));
            CHECK(std::abs(windings.at(w).at("current_average").get<double>()) <= windings.at(w).at("current_rms").get<double>());
        }
        // The switch's duty, less the ramp and plus the fall through the leakage: 1.3 % apart (Alf, 2026-12-29).
        CHECK_THAT(windings.at(secondary).at("current_average").get<double>(), WithinRel(duty * kIo, 0.02));
    }
}
