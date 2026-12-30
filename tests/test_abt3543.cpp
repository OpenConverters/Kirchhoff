// ABT #3543: the four-switch buck-boost controller (CTAS controlLaw.controlScheme fourSwitchBuckBoost), lowered from
// the part's record and the circuit around it.
//
//   [osc]        the printed f_SW equations: reciprocalLinearR (LM5175 eq.5), inverseROffset, inverseAffineR, a
//                one-sided validRange, OutOfCurveRange
//   [modestrap]  the MODE strap voltage -> the printed light-load / overload level (ties, R_MODE, threshold bands)
//   [refusal]    typed CtasConversionError / AssemblerError reasons
//   [leaf]       the lowered leaf's ports and drivers
//   [sim]        a synthetic control stage simulated in Kirchhoff's in-process libngspice: buck and boost mode
//   [runtime]    in-process timing of the lowering and of the simulation (reported, not asserted)
//
// Record: deps/CTAS/examples/lm5175-four-switch-buck-boost.json at the pinned CTAS commit (the LM5175 staged in
// TAS/staging/vendor_pull/refdes_ctl_groupD/FIXES.jsonl). Every mutation of it, and every circuit, is a TEST INPUT
// and is marked where it is made. Run directly:  ./build/test_abt3543 "[abt3543]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CtasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using nlohmann::json;
using Catch::Approx;

#ifndef KH_CTAS_DIR
#define KH_CTAS_DIR ""
#endif

namespace {

using Reason = CTAS::CtasConversionReason;

json lm5175() {
    const std::string path = std::string(KH_CTAS_DIR) + "/examples/lm5175-four-switch-buck-boost.json";
    INFO("fixture " << path);
    std::ifstream f(path);
    REQUIRE(f.good());
    return json::parse(f);
}
json& el(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]; }
json& beh(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["controlLaw"]; }

// TEST INPUT: the circuit values a lowering reads from around the part. R_T 100 kohm, C_SLOPE 22 pF, MODE tied to
// VCC (ccm / cycleByCycle), DITH tied to AGND, FB wired.
CTAS::CtasContext base_ctx() {
    CTAS::CtasContext c;
    c.timingResistance = 100e3;
    c.slopeCapacitance = 22e-12;
    c.modeStrapTie = CTAS::CtasContext::StrapTie::BiasSupply;
    c.ditherDisabled = true;
    c.internalErrorAmplifier = true;
    c.solverVoltageTolerance = 1e-6;
    return c;
}

template <class E, class F>
E expect_error(F&& f) {
    try { f(); } catch (const E& e) { return e; }
    FAIL("expected the typed exception");
    throw std::logic_error("unreachable");
}
CTAS::CtasConversionError ctas_error(const json& peas, const CTAS::CtasContext& ctx) {
    const PEAS::Fidelity req(PEAS::Fidelity::Origin::REQUIREMENTS);
    return expect_error<CTAS::CtasConversionError>([&] { CTAS::ctas_to_cias(peas, req, "U1", ctx); });
}
bool names(const CTAS::CtasConversionError& e, const std::string& field) {
    return std::find(e.missing().begin(), e.missing().end(), field) != e.missing().end();
}
const std::string kEl = "manufacturerInfo.datasheetInfo.electrical.";

// ── deck helpers (as test_abt2730.cpp) ───────────────────────────────────────────────────────────────
json comp(const std::string& name, const json& data) { return json{{"name", name}, {"data", data}}; }
json net(const std::string& name, std::vector<std::pair<std::string, std::string>> pins, const std::string& port = "") {
    json eps = json::array();
    for (const auto& [c, p] : pins) eps.push_back(json{{"component", c}, {"pin", p}});
    if (!port.empty()) eps.push_back(json{{"port", port}});
    return json{{"name", name}, {"endpoints", eps}};
}
json resistor_seed(double r) {
    json d;
    d["resistor"] = json::object();
    d["inputs"]["designRequirements"] = json{{"deviceType", "resistor"}, {"resistance", json{{"nominal", r}}}};
    return d;
}
json capacitor_seed(double c) {
    json d;
    d["capacitor"] = json::object();
    d["inputs"]["designRequirements"] = json{{"capacitance", json{{"nominal", c}}}};
    return d;
}
json brick(const std::string& name, const std::vector<std::string>& ports, const json& comps, const json& conns) {
    json p = json::array();
    for (const auto& n : ports) p.push_back(json{{"name", n}});
    return json{{"name", name + "-brick"}, {"ports", p}, {"components", comps}, {"connections", conns}};
}
json stage_net(const std::string& name, const std::string& kind, const std::string& dir,
               const std::vector<std::pair<std::string, std::string>>& eps) {
    json e = json::array();
    for (const auto& [s, p] : eps) e.push_back(json{{"stage", s}, {"port", p}});
    json c{{"name", name}, {"kind", kind}, {"endpoints", e}};
    if (!dir.empty()) c["direction"] = dir;
    return c;
}

// TEST INPUT: the synthetic LM5175 control stage. Vin 24 V on VSUP. U1 with R_T 100 kohm (RT/SYNC), C_SLOPE 22 pF,
// C_SS 1 nF, C_VCC 1 uF, MODE / BOOT1 / BOOT2 on VCC, SW1 / SW2 / CS / CSG / ISNS(+) / ISNS(-) / BIAS / DITH / AGND /
// PGND on GND, 1 nF on each gate pin, FB on Ra 330 kohm / Rb 10 kohm from VSUP (0.706 V, below the 0.8 V reference,
// so COMP rises to its printed 3.0 V level once soft start passes FB), COMP through Rc 10 kohm + Cc 1 nF. VISNS and
// VOSNS sit on dividers from VSUP that scale the rails the mode comparator sees: buck VISNS 12 V / VOSNS 5 V, boost
// VISNS 5 V / VOSNS 12 V. EN/UVLO and PGOOD are not wired.
struct Fsbb {
    json u1;
    bool boost = false;
    double vout = 10.0;   // the declared output (the operating-point check): buck 24 -> 10 V, boost 24 -> 57.6 V,
                          // the sense dividers' ratios
    json extraComps = json::array();
    std::vector<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>> extraNets;
    std::vector<std::pair<std::string, std::string>> extraOnGnd;   // more (component, pin) on GND
    std::vector<std::pair<std::string, std::string>> extraOnVsup;  // more (component, pin) on VSUP
};
json fsbb_deck(const Fsbb& s) {
    const double ri1 = s.boost ? 38e3 : 10e3, ri2 = 10e3;   // VISNS = 24 ri2/(ri1+ri2): 5 V boost, 12 V buck
    const double ro1 = s.boost ? 10e3 : 38e3, ro2 = 10e3;   // VOSNS: 12 V boost, 5 V buck
    json cc = json::array({comp("U1", s.u1), comp("RT", resistor_seed(100e3)), comp("CSL", capacitor_seed(22e-12)),
                           comp("CSS", capacitor_seed(1e-9)), comp("CVCC", capacitor_seed(1e-6)),
                           comp("Rc", resistor_seed(10e3)), comp("Cc", capacitor_seed(1e-9)),
                           comp("Ra", resistor_seed(330e3)), comp("Rb", resistor_seed(10e3)),
                           comp("Ri1", resistor_seed(ri1)), comp("Ri2", resistor_seed(ri2)),
                           comp("Ro1", resistor_seed(ro1)), comp("Ro2", resistor_seed(ro2)),
                           comp("Cg1", capacitor_seed(1e-9)), comp("Cg2", capacitor_seed(1e-9)),
                           comp("Cg3", capacitor_seed(1e-9)), comp("Cg4", capacitor_seed(1e-9))});
    for (const auto& c : s.extraComps) cc.push_back(c);
    std::vector<std::pair<std::string, std::string>> gnd{
        {"U1", "AGND"}, {"U1", "PGND"}, {"U1", "SW1"}, {"U1", "SW2"}, {"U1", "CS"}, {"U1", "CSG"}, {"U1", "ISNS(+)"},
        {"U1", "ISNS(–)"}, {"U1", "BIAS"}, {"U1", "DITH"}, {"RT", "2"}, {"CSL", "2"}, {"CSS", "2"}, {"CVCC", "2"},
        {"Cc", "2"}, {"Rb", "2"}, {"Ri2", "2"}, {"Ro2", "2"}, {"Cg1", "2"}, {"Cg2", "2"}, {"Cg3", "2"}, {"Cg4", "2"}};
    for (const auto& e : s.extraOnGnd) gnd.push_back(e);
    std::vector<std::pair<std::string, std::string>> vsup{{"U1", "VIN"}, {"Ra", "1"}, {"Ri1", "1"}, {"Ro1", "1"}};
    for (const auto& e : s.extraOnVsup) vsup.push_back(e);
    json cn = json::array({net("vsup", vsup, "VSUP"),
                           net("gnd", gnd, "GND"),
                           net("vcc", {{"U1", "VCC"}, {"U1", "BOOT1"}, {"U1", "BOOT2"}, {"U1", "MODE"}, {"CVCC", "1"}}),
                           net("rt", {{"U1", "RT/SYNC"}, {"RT", "1"}}), net("slope", {{"U1", "SLOPE"}, {"CSL", "1"}}),
                           net("ss", {{"U1", "SS"}, {"CSS", "1"}}), net("comp", {{"U1", "COMP"}, {"Rc", "1"}}),
                           net("cmid", {{"Rc", "2"}, {"Cc", "1"}}), net("fb", {{"U1", "FB"}, {"Ra", "2"}, {"Rb", "1"}}),
                           net("visns", {{"U1", "VISNS"}, {"Ri1", "2"}, {"Ri2", "1"}}),
                           net("vosns", {{"U1", "VOSNS"}, {"Ro1", "2"}, {"Ro2", "1"}}),
                           net("hdrv1", {{"U1", "HDRV1"}, {"Cg1", "1"}}), net("ldrv1", {{"U1", "LDRV1"}, {"Cg2", "1"}}),
                           net("hdrv2", {{"U1", "HDRV2"}, {"Cg3", "1"}}), net("ldrv2", {{"U1", "LDRV2"}, {"Cg4", "1"}})});
    for (const auto& [n, pins] : s.extraNets) cn.push_back(net(n, pins));
    // TEST INPUT power stage: VIN -> R1 1 kohm -> VOUT -> R2 1 kohm -> GND (the controller's gates drive only their
    // 1 nF loads; no power switching is simulated).
    json pc = json::array({comp("R1", resistor_seed(1e3)), comp("R2", resistor_seed(1e3))});
    json pn = json::array({net("vin", {{"R1", "1"}}, "VIN"), net("vout", {{"R1", "2"}, {"R2", "1"}}, "VOUT"),
                           net("gnd", {{"R2", "2"}}, "GND")});
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", 24.0}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", s.vout}}}, {"regulation", "voltage"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", 24.0}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"power", 1e-3}}})}}});
    json pwr{{"name", "pwr"}, {"role", "switchingCell"}, {"circuit", brick("pwr", {"VIN", "VOUT", "GND"}, pc, pn)},
             {"inputPort", {{"port", "VIN"}, {"type", "dcBus"}}}, {"outputPort", {{"port", "VOUT"}, {"type", "dcOutput"}}}};
    json ctl{{"name", "ctl"}, {"role", "control"}, {"circuit", brick("ctl", {"VSUP", "GND"}, cc, cn)}};
    tas["topology"]["stages"] = json::array({pwr, ctl});
    tas["topology"]["interStageConnections"] =
        json::array({stage_net("Vin", "externalPort", "input", {{"pwr", "VIN"}, {"ctl", "VSUP"}}),
                     stage_net("Vout", "externalPort", "output", {{"pwr", "VOUT"}}),
                     stage_net("GND", "externalPort", "bidirectional", {{"pwr", "GND"}, {"ctl", "GND"}})});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 4e-4}, {"maximumTimeStep", 2e-8}}});
    // TEST INPUT: a start from rest (uic, no operating point): C_SS and C_VCC at 0 V. The operating point would place
    // VCC at 7.35 V with UVLO released, where the soft-start current source alone holds SS (no DC path: singular).
    tas["simulation"]["initialConditions"] = json::array({json{{"node", "ctl.ss"}, {"voltage", 0.0}},
                                                          json{{"node", "ctl.vcc"}, {"voltage", 0.0}}});
    return tas;
}

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);
Kirchhoff::AssemblyReport assemble(const json& tas, std::string* deckOut = nullptr) {
    Kirchhoff::AssemblyReport report;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, Kirchhoff::AssemblyOptions{}, report);
    if (deckOut) *deckOut = d;
    return report;
}

// The raw vector of node `node` = "<stage>.<net>" (ngspice names a net inside stage X<stage> "xctl.hdrv1", in any case).
const std::vector<double>& vec(const Kirchhoff::NgspiceRunResult& r, const std::string& node) {
    auto lower = [](std::string x) { for (auto& ch : x) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return x; };
    const std::string want = "x" + lower(node);
    for (const auto& [k, v] : r.vectors)
        if (lower(k) == want || lower(k) == "v(" + want + ")") return v;
    std::string keys;
    for (const auto& [k, v] : r.vectors) keys += k + " ";
    INFO("vectors: " << keys);
    FAIL("no vector " << node);
    throw std::logic_error("unreachable");
}
struct Stats { double lo, hi, highFraction; int rises; };
// Over [t0, t1]: min, max, the time fraction above `threshold`, and the count of upward crossings.
Stats stats(const Kirchhoff::NgspiceRunResult& r, const std::string& node, double t0, double t1, double threshold) {
    const std::vector<double>& v = vec(r, node);
    REQUIRE(v.size() == r.time.size());
    Stats s{1e300, -1e300, 0.0, 0};
    double above = 0.0, span = 0.0;
    for (size_t i = 1; i < r.time.size(); ++i) {
        const double ta = r.time[i - 1], tb = r.time[i];
        if (tb <= t0 || ta >= t1) continue;
        const double dt = std::min(tb, t1) - std::max(ta, t0);
        s.lo = std::min(s.lo, v[i]);
        s.hi = std::max(s.hi, v[i]);
        if (0.5 * (v[i - 1] + v[i]) > threshold) above += dt;
        if (v[i - 1] <= threshold && v[i] > threshold) ++s.rises;
        span += dt;
    }
    REQUIRE(span > 0.0);
    s.highFraction = above / span;
    return s;
}

}  // namespace

// ---------------------------------------------------------------------------------------------- [osc]

TEST_CASE("LM5175 f_SW: the printed equations at the circuit's R_T, and their valid ranges", "[abt3543][osc]") {
    CTAS::CtasContext ctx;
    ctx.timingResistance = 100e3;
    json d = lm5175();
    // reciprocalLinearR (LM5175 SNVSA37A eq.5, R_T = (1/f - 200 ns) / 37 pF): f = 1 / (3.7e-11 R + 2e-7).
    CHECK(*CTAS::oscillator_frequency(d, ctx) == Approx(1.0 / (3.7e-11 * 100e3 + 2e-7)));   // 256.4 kHz
    ctx.timingResistance = 84.5e3;   // the sheet's design example: 84.5 kohm for 300 kHz
    CHECK(*CTAS::oscillator_frequency(d, ctx) == Approx(300.6e3).epsilon(1e-3));
    ctx.timingResistance = 100e3;
    json& eq = el(d)["oscillator"]["frequencyEquation"];
    SECTION("inverseROffset f = k / (R + r0)") {
        eq = {{"form", "inverseROffset"}, {"k", 5.2e9}, {"r0", 948.0}, {"validRange", {{"maximum", 1e6}}}};   // TEST INPUT
        CHECK(*CTAS::oscillator_frequency(d, ctx) == Approx(5.2e9 / (100e3 + 948.0)));
        ctx.timingResistance = 474.0;
        eq["r0"] = -948.0;   // TEST INPUT: a negative offset leaving R + r0 <= 0
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::oscillator_frequency(d, ctx); });
        CHECK(e.reason() == Reason::InvalidCircuitValue);
    }
    SECTION("reciprocalLinearR 1/f = a R + b") {
        eq = {{"form", "reciprocalLinearR"}, {"a", 8.6e-12}, {"b", 2.16e-8}, {"validRange", {{"minimum", 1e5}}}};   // TEST INPUT
        CHECK(*CTAS::oscillator_frequency(d, ctx) == Approx(1.0 / (2.16e-8 + 8.6e-12 * 100e3)));   // 1.14 MHz
    }
    SECTION("a validRange with only a maximum checks only the maximum") {
        eq["validRange"] = {{"maximum", 600e3}};   // TEST INPUT
        ctx.timingResistance = 1e6;                // 24.9 kHz, below the sheet's 100 kHz, which this range does not state
        CHECK(*CTAS::oscillator_frequency(d, ctx) == Approx(1.0 / (3.7e-11 * 1e6 + 2e-7)));
        ctx.timingResistance = 20e3;               // 1.06 MHz, above the stated maximum
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::oscillator_frequency(d, ctx); });
        CHECK(e.reason() == Reason::OutOfCurveRange);
    }
    SECTION("outside the printed 100 - 600 kHz: OutOfCurveRange") {
        ctx.timingResistance = 33.2e3;   // 700 kHz on the LM5175's eq.5
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::oscillator_frequency(d, ctx); });
        CHECK(e.reason() == Reason::OutOfCurveRange);
        CHECK(names(e, kEl + "oscillator.frequencyEquation.validRange"));
    }
    SECTION("a validRange stating neither bound: MissingDatasheetField") {
        eq["validRange"] = json::object();   // TEST INPUT
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::oscillator_frequency(d, ctx); });
        CHECK(e.reason() == Reason::MissingDatasheetField);
    }
}

// ---------------------------------------------------------------------------------------------- [modestrap]

TEST_CASE("LM5175 MODE strap: the voltage selects the printed level; a threshold band between modes is refused",
          "[abt3543][modestrap]") {
    using LL = CTAS::ModeStrapSelection::LightLoad;
    using OV = CTAS::ModeStrapSelection::Overload;
    const json d = lm5175();
    CTAS::CtasContext ctx;
    auto with_r = [&](double r) { CTAS::CtasContext c; c.modeStrapResistance = r; return c; };
    auto with_tie = [&](CTAS::CtasContext::StrapTie t) { CTAS::CtasContext c; c.modeStrapTie = t; return c; };
    {
        const auto s = CTAS::mode_strap_selection(d, with_tie(CTAS::CtasContext::StrapTie::AnalogGround));
        CHECK(s.voltage == 0.0);
        CHECK(s.lightLoad == LL::DiodeEmulation);
        CHECK(s.overload == OV::CycleByCycle);
    }
    {
        const auto s = CTAS::mode_strap_selection(d, with_tie(CTAS::CtasContext::StrapTie::BiasSupply));
        CHECK(s.voltage == Approx(7.35));
        CHECK(s.lightLoad == LL::Ccm);
        CHECK(s.overload == OV::CycleByCycle);
    }
    {
        const auto s = CTAS::mode_strap_selection(d, with_r(50e3));   // 50 kohm x 20 uA = 1.0 V
        CHECK(s.voltage == Approx(1.0));
        CHECK(s.lightLoad == LL::DiodeEmulation);
        CHECK(s.overload == OV::Hiccup);
    }
    {
        const auto s = CTAS::mode_strap_selection(d, with_r(36e3));   // 0.72 V: inside the 0.6 - 0.76 V band
        CHECK(s.lightLoad == LL::DiodeEmulation);
        CHECK(s.overload == OV::Ambiguous);
    }
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::mode_strap_selection(d, with_r(64e3)); });
        CHECK(e.reason() == Reason::InvalidCircuitValue);   // 1.28 V: between diodeEmulation and ccm
        CHECK(names(e, kEl + "modePin.levels[2].fromVoltage"));
    }
    {
        json d2 = d;
        el(d2)["modePin"]["levels"][0]["fromVoltage"] = {{"nominal", 0.2}};   // TEST INPUT: the first level from 0.2 V
        const auto e = expect_error<CTAS::CtasConversionError>(
            [&] { CTAS::mode_strap_selection(d2, with_tie(CTAS::CtasContext::StrapTie::AnalogGround)); });
        CHECK(e.reason() == Reason::InvalidCircuitValue);
    }
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { CTAS::mode_strap_selection(d, ctx); });
        CHECK(e.reason() == Reason::MissingCircuitValue);
    }
}

// ---------------------------------------------------------------------------------------------- [refusal]

TEST_CASE("LM5175 lowering refusals are typed and name their fields", "[abt3543][refusal]") {
    SECTION("controlInput absent / its gain absent: MissingDatasheetField") {
        json d = lm5175();
        el(d).erase("controlInput");   // TEST INPUT
        auto e = ctas_error(d, base_ctx());
        CHECK(e.reason() == Reason::MissingDatasheetField);
        CHECK(names(e, kEl + "controlInput"));
        d = lm5175();
        el(d)["controlInput"].erase("gain");   // TEST INPUT
        e = ctas_error(d, base_ctx());
        CHECK(e.reason() == Reason::MissingDatasheetField);
        CHECK(names(e, kEl + "controlInput.gain"));
    }
    SECTION("a design value on the part: DesignValueOnPart") {
        json d = lm5175();
        beh(d)["switchingFrequency"] = 300e3;   // TEST INPUT
        CHECK(ctas_error(d, base_ctx()).reason() == Reason::DesignValueOnPart);
    }
    SECTION("an unlowered buck modulation: Unsupported") {
        json d = lm5175();
        beh(d)["buckModulation"] = "voltageMode";   // TEST INPUT
        CHECK(ctas_error(d, base_ctx()).reason() == Reason::Unsupported);
    }
    SECTION("circuit values not supplied: MissingCircuitValue") {
        const json d = lm5175();
        auto c = base_ctx();
        c.slopeCapacitance.reset();
        auto e = ctas_error(d, c);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e, "context.slopeCapacitance"));
        c = base_ctx();
        c.internalErrorAmplifier = false;
        e = ctas_error(d, c);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e, "context.internalErrorAmplifier"));
        c = base_ctx();
        c.ditherDisabled = false;   // neither a C_DITH nor a dither-off tie
        e = ctas_error(d, c);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e, "context.ditherCapacitance"));
    }
    SECTION("a C_DITH on a record without frequencyDither: MissingDatasheetField") {
        json d = lm5175();
        el(d).erase("frequencyDither");   // TEST INPUT
        auto c = base_ctx();
        c.ditherDisabled = false;
        c.ditherCapacitance = 10e-9;
        const auto e = ctas_error(d, c);
        CHECK(e.reason() == Reason::MissingDatasheetField);
        CHECK(names(e, kEl + "frequencyDither"));
    }
    SECTION("the transition region near V_IN = V_OUT: UnmodelledOperatingRegion") {
        const json d = lm5175();
        const auto c = base_ctx();   // f_SW 256.4 kHz, t_DT1 + t_DT2 = 110 ns: 1 - 0.0282
        for (const auto& [vin, vout] : std::vector<std::pair<double, double>>{{12.0, 12.0}, {12.0, 11.8}, {12.0, 12.2}}) {
            INFO("vin " << vin << ", vout " << vout);
            const auto e = expect_error<CTAS::CtasConversionError>(
                [&] { CTAS::check_four_switch_operating_point(d, c, vin, vout); });
            CHECK(e.reason() == Reason::UnmodelledOperatingRegion);
            CHECK(names(e, kEl + "gateDrive.deadTimes"));
        }
        // Just outside the band on both sides (buck D 0.9667, boost D 0.0476): accepted.
        CHECK_NOTHROW(CTAS::check_four_switch_operating_point(d, c, 12.0, 11.6));
        CHECK_NOTHROW(CTAS::check_four_switch_operating_point(d, c, 12.0, 12.6));
    }
    SECTION("the assembler: EN wired -> MissingField; PGOOD into a capacitor -> PowerGoodNetLoaded; Vout = Vin -> "
            "UnmodelledOperatingRegion") {
        using AR = Kirchhoff::AssemblerErrorReason;
        Fsbb en{lm5175()};
        en.extraComps.push_back(comp("Ren", resistor_seed(10e3)));   // TEST INPUT: EN/UVLO pulled up from VSUP
        en.extraNets.push_back({"en", {{"U1", "EN/UVLO"}, {"Ren", "2"}}});
        en.extraOnGnd.push_back({"Ren", "1"});
        auto ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(fsbb_deck(en)); });
        CHECK(ae.reason() == AR::MissingField);
        CHECK(std::find(ae.fields().begin(), ae.fields().end(), "ctl.U1.EN/UVLO") != ae.fields().end());

        Fsbb pg{lm5175()};
        pg.extraComps.push_back(comp("Cpg", capacitor_seed(1e-9)));   // TEST INPUT: PGOOD into a capacitor
        pg.extraNets.push_back({"pg", {{"U1", "PGOOD"}, {"Cpg", "1"}}});
        pg.extraOnGnd.push_back({"Cpg", "2"});
        ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(fsbb_deck(pg)); });
        CHECK(ae.reason() == AR::PowerGoodNetLoaded);

        Fsbb pr{lm5175()};
        pr.extraComps.push_back(comp("Rpg", resistor_seed(100e3)));   // TEST INPUT: PGOOD pulled up: accepted
        pr.extraNets.push_back({"pg", {{"U1", "PGOOD"}, {"Rpg", "1"}}});
        pr.extraOnGnd.push_back({"Rpg", "2"});
        CHECK_NOTHROW(assemble(fsbb_deck(pr)));

        // ABT #3049: the amplifier switched off (TEST INPUT: LM5175 prints no such mode; FB above 2.7 V typ / 3.4 V max, as
        // LM25122-Q1) by FB on VCC, which the printed regulator holds above it from 24 V. The four-switch leaf reads its
        // own amplifier only: a typed refusal, not an amplifier that is not there.
        json dis = lm5175();
        el(dis)["errorAmplifier"]["disable"] = {{"pin", "FB"}, {"aboveVoltage", {{"nominal", 2.7}, {"maximum", 3.4}}}};
        CHECK_NOTHROW(assemble(fsbb_deck(Fsbb{dis})));   // FB on its divider: the amplifier stays
        json off = fsbb_deck(Fsbb{dis});
        for (auto& s : off["topology"]["stages"]) {
            if (s["name"] != "ctl") continue;
            for (auto& n : s["circuit"]["connections"]) {
                if (n["name"] == "fb") n["endpoints"].erase(0);
                if (n["name"] == "vcc") n["endpoints"].push_back({{"component", "U1"}, {"pin", "FB"}});
            }
        }
        const auto oe = expect_error<Kirchhoff::AssemblerError>([&] { assemble(off); });
        CHECK(oe.reason() == AR::SlaveErrorAmplifierNotModelled);
        CHECK(oe.fields() == std::vector<std::string>{"ctl.U1.FB"});

        Fsbb eq{lm5175()};
        eq.vout = 24.0;   // TEST INPUT: the declared output equals Vin
        const auto ce = expect_error<CTAS::CtasConversionError>([&] { assemble(fsbb_deck(eq)); });
        CHECK(ce.reason() == Reason::UnmodelledOperatingRegion);
    }
}

// ---------------------------------------------------------------------------------------------- [leaf]

TEST_CASE("LM5175 leaf: the four gate outputs, the internal amplifier, no errP", "[abt3543][leaf]") {
    const json leaf = CTAS::ctas_to_cias(lm5175(), kReq, "U1", base_ctx());
    std::vector<std::string> ports;
    for (const auto& p : leaf.at("ports")) ports.push_back(p.at("name"));
    INFO("ports: " << json(ports).dump());
    for (const char* p : {"vinSense", "voutSense", "csP", "csM", "slope", "ss", "isnsP", "isnsM", "vin", "bias", "vcc",
                          "pgnd", "boot1", "sw1", "boot2", "sw2", "gBuckH", "gBuckL", "gBoostH", "gBoostL", "comp", "fb",
                          "ampRef", "eaHighRef", "eaLowRef"})
        CHECK(std::count(ports.begin(), ports.end(), p) == 1);
    CHECK(std::count(ports.begin(), ports.end(), "errP") == 0);
    CHECK(std::count(ports.begin(), ports.end(), "dith") == 0);   // dither tied off
    std::vector<std::string> comps;
    for (const auto& c : leaf.at("components")) comps.push_back(c.at("name"));
    for (const char* c : {"DrvgBuckH", "DrvgBuckL", "DrvgBoostH", "DrvgBoostL"})
        CHECK(std::count(comps.begin(), comps.end(), c) == 1);
    // The four-pin assignment the assembler aliases: every gate pin and its rails.
    const auto fp = CTAS::four_switch_buck_boost_pins(lm5175());
    auto has = [&](const std::string& pin, const std::string& port) {
        return std::find(fp.pinPorts.begin(), fp.pinPorts.end(), std::make_pair(pin, port)) != fp.pinPorts.end();
    };
    CHECK(has("HDRV1", "gBuckH"));
    CHECK(has("LDRV1", "gBuckL"));
    CHECK(has("HDRV2", "gBoostH"));
    CHECK(has("LDRV2", "gBoostL"));
    CHECK(has("BOOT1", "boot1"));
    CHECK(has("SW2", "sw2"));
    CHECK(fp.timingPin == "RT/SYNC");
    CHECK(fp.modePin == "MODE");
    REQUIRE(fp.ditherPin);
    CHECK(*fp.ditherPin == "DITH");
}

// ---------------------------------------------------------------------------------------------- [sim]

// The boost leg resets on G V_CS + V_SLOPE > E with E = gain (V_COMP - offset) (controlInput 1.6 V, gain 1) and
// V_SLOPE = (gm |V_VISNS - V_VOSNS| + I_offset) t / C_SLOPE. With CS at GND and COMP at its 3.0 V printed level:
// E = 1.4 V, boost slope (2 uS x 7 V + 5 uA) / C_SLOPE: D = E f C_SLOPE / 19 uA = 0.4157, less the 55 ns rising-edge
// blanking of LDRV2. In buck mode the valley comparator sets at once (E > 0): HDRV1 drops only for the dead times.
TEST_CASE("LM5175 simulated: buck mode switches HDRV1 with HDRV2 held, boost mode switches LDRV2 at the slope law's "
          "duty with HDRV1 held", "[abt3543][sim]") {
    const double f = 1.0 / (3.7e-11 * 100e3 + 2e-7);
    for (const bool boost : {false, true}) {
        Fsbb s{lm5175()};
        s.boost = boost;
        s.vout = boost ? 57.6 : 10.0;
        std::string d;
        const auto rep = assemble(fsbb_deck(s), &d);
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        CHECK(*v.switchingFrequency == Approx(f));
        CHECK(v.modeStrapTie == "biasSupply");
        CHECK(v.modeLightLoad == "ccm");
        CHECK(v.modeOverload == "cycleByCycle");
        CHECK(v.ditherDisabled);
        REQUIRE(v.slopeCapacitor);
        CHECK(v.slopeCapacitor->value == Approx(22e-12));
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        INFO((boost ? "boost" : "buck") << " deck:\n" << d << "\nngspice status " << static_cast<int>(r.status) << ", "
             << r.time.size() << " points to t = " << (r.time.empty() ? 0.0 : r.time.back()) << ": " << r.error);
        REQUIRE(r.success);
        const double t0 = 0.25e-3, t1 = 0.4e-3;
        CHECK(*r.average("v(ctl.vcc)", t0, t1) == Approx(7.35).epsilon(0.01));
        CHECK(*r.average("v(ctl.comp)", t0, t1) == Approx(3.0).epsilon(0.01));
        CHECK(*r.average("v(ctl.ss)", t0, t1) == Approx(1.27).epsilon(0.01));   // soft start at its clamp
        const Stats h1 = stats(r, "ctl.hdrv1", t0, t1, 3.6), l1 = stats(r, "ctl.ldrv1", t0, t1, 3.6);
        const Stats h2 = stats(r, "ctl.hdrv2", t0, t1, 3.6), l2 = stats(r, "ctl.ldrv2", t0, t1, 3.6);
        const int periods = static_cast<int>((t1 - t0) * f);
        INFO("HDRV1 " << h1.lo << ".." << h1.hi << " high " << h1.highFraction << " rises " << h1.rises
             << "; LDRV1 " << l1.lo << ".." << l1.hi << " high " << l1.highFraction
             << "; HDRV2 " << h2.lo << ".." << h2.hi << " high " << h2.highFraction << " rises " << h2.rises
             << "; LDRV2 " << l2.lo << ".." << l2.hi << " high " << l2.highFraction << " rises " << l2.rises);
        if (!boost) {
            CHECK(h1.lo < 0.5);
            CHECK(h1.hi > 7.0);
            CHECK(std::abs(h1.rises - periods) <= 1);
            CHECK(h1.highFraction > 0.9);
            CHECK(h2.lo > 7.0);   // boost high side held on
            CHECK(l2.hi < 0.5);   // boost low side held off
        } else {
            CHECK(l2.lo < 0.5);
            CHECK(l2.hi > 7.0);
            CHECK(std::abs(l2.rises - periods) <= 1);
            CHECK(l2.highFraction == Approx(1.4 * f * 22e-12 / 19e-6 - 55e-9 * f).margin(0.02));
            CHECK(h1.lo > 7.0);   // buck high side held on
            CHECK(l1.hi < 0.5);   // buck low side held off
        }
    }
}

// ABT #3049 (census 2026-12-29, PMP10726: LM5175 EN/UVLO on a divider from VIN). The leaf takes the enable input the record
// states, as the other leaves do: a latch on V(EN/UVLO, AGND) that holds the four gates off below its threshold, the
// printed hysteresis current out of the pin while it is set, and the bias regulator off below standbyThreshold. The enable
// block is the catalogue row's (TAS/data/controllers.ndjson at c7e5c3d, LM5175, verbatim; SNVSA37 EN/UVLO: 1.17 / 1.23 /
// 1.29 V, 1.5 / 3.5 / 5.5 uA, standby 0.55 / 0.79 / 0.97 V), added to the CTAS example record, which has none.
namespace {
json lm5175_enabled() {
    json d = lm5175();
    el(d)["enable"] = json::parse(R"({"pin": "EN/UVLO", "startThreshold": {"minimum": 1.17, "nominal": 1.23, "maximum": 1.29},
        "hysteresisCurrent": {"minimum": 1.5e-06, "nominal": 3.5e-06, "maximum": 5.5e-06},
        "standbyThreshold": {"minimum": 0.55, "nominal": 0.79, "maximum": 0.97}})");
    return d;
}
// TEST INPUT: EN/UVLO on a divider Ren1 (VSUP -> EN) / Ren2 (EN -> GND) from the 24 V supply.
Fsbb with_enable(double top, double bottom) {
    Fsbb s{lm5175_enabled()};
    s.extraComps.push_back(comp("Ren1", resistor_seed(top)));
    s.extraComps.push_back(comp("Ren2", resistor_seed(bottom)));
    s.extraNets.push_back({"en", {{"U1", "EN/UVLO"}, {"Ren1", "2"}, {"Ren2", "1"}}});
    s.extraOnGnd.push_back({"Ren2", "2"});
    s.extraOnVsup.push_back({"Ren1", "1"});
    return s;
}
}  // namespace

TEST_CASE("LM5175 EN/UVLO: the four-switch leaf takes the enable input the record states", "[abt3543][abt3049][enable]") {
    // The leaf: ports en / enRef, the enable latch, its hysteresis current, the run gate, the regulator held in standby.
    CTAS::CtasContext c = base_ctx();
    c.enableInput = true;
    const json leaf = CTAS::ctas_to_cias(lm5175_enabled(), kReq, "U1", c);
    std::vector<std::string> ports, comps;
    for (const auto& p : leaf.at("ports")) ports.push_back(p.at("name"));
    for (const auto& x : leaf.at("components")) comps.push_back(x.at("name"));
    for (const char* p : {"en", "enRef"}) CHECK(std::count(ports.begin(), ports.end(), p) == 1);
    for (const char* x : {"Enable", "Ihys", "RunOk", "Uvlo"}) CHECK(std::count(comps.begin(), comps.end(), x) == 1);
    for (const auto& x : leaf.at("components"))
        if (x.at("name") == "VinReg") CHECK(x.dump().find("v(en,enr)-(0.79)") != std::string::npos);
    // Without the enable input the leaf is as before: no en port, no Enable latch.
    const json plain = CTAS::ctas_to_cias(lm5175_enabled(), kReq, "U1", base_ctx());
    for (const auto& p : plain.at("ports")) CHECK(p.at("name") != "en");
    for (const auto& x : plain.at("components")) CHECK(x.at("name") != "Enable");
    // A record without the enable block, with the input wired: typed refusal naming it.
    CHECK(names(ctas_error(lm5175(), c), kEl + "enable"));
    // A record whose enable block prints no standby threshold: the regulator cannot be held off, typed refusal.
    json noStandby = lm5175_enabled();
    el(noStandby)["enable"].erase("standbyThreshold");
    CHECK(names(ctas_error(noStandby, c), kEl + "enable.standbyThreshold"));

    // The assembler and the simulation: 24 V x 10k / 110k = 2.18 V on EN runs the part; 24 V x 10k / 270k = 0.89 V is
    // above standby (VCC up) and below the 1.23 V threshold, so every gate stays low.
    for (const auto& [top, run] : std::vector<std::pair<double, bool>>{{100e3, true}, {260e3, false}}) {
        INFO("Ren1 " << top << (run ? " (enabled)" : " (held off)"));
        std::string d;
        const auto rep = assemble(fsbb_deck(with_enable(top, 10e3)), &d);
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.enableInput);
        CHECK(v.enableInput->pin == "EN/UVLO");
        CHECK(v.enableInput->startThreshold == Approx(1.23));
        CHECK(v.enableInput->stopThreshold == Approx(1.23));   // the sheet sets the hysteresis by its current only
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        INFO("ngspice status " << static_cast<int>(r.status) << ": " << r.error);
        REQUIRE(r.success);
        const double t0 = 0.25e-3, t1 = 0.4e-3;
        CHECK(*r.average("v(ctl.vcc)", t0, t1) == Approx(7.35).epsilon(0.01));
        const Stats h1 = stats(r, "ctl.hdrv1", t0, t1, 3.6), l1 = stats(r, "ctl.ldrv1", t0, t1, 3.6);
        const Stats h2 = stats(r, "ctl.hdrv2", t0, t1, 3.6), l2 = stats(r, "ctl.ldrv2", t0, t1, 3.6);
        INFO("HDRV1 " << h1.lo << ".." << h1.hi << " rises " << h1.rises << "; LDRV1 " << l1.hi << "; HDRV2 " << h2.lo
             << ".." << h2.hi << "; LDRV2 " << l2.hi);
        if (run) {   // buck mode, as the [sim] case without EN
            CHECK(h1.hi > 7.0);
            CHECK(h1.rises > 10);
            CHECK(h2.lo > 7.0);
        } else {
            for (const Stats* g : {&h1, &l1, &h2, &l2}) CHECK(g->hi < 0.5);
        }
    }
}

// ---------------------------------------------------------------------------------------------- [runtime]

TEST_CASE("LM5175 runtime, in process: the lowering and the simulation per switching period", "[abt3543][runtime]") {
    const json d = lm5175();
    const auto c = base_ctx();
    const int n = 200;
    const auto a = std::chrono::steady_clock::now();
    size_t sink = 0;
    for (int i = 0; i < n; ++i) sink += CTAS::ctas_to_cias(d, kReq, "U1", c).at("components").size();
    const auto b = std::chrono::steady_clock::now();
    REQUIRE(sink > 0);
    const double lowerUs = std::chrono::duration<double, std::micro>(b - a).count() / n;

    Fsbb s{d};
    s.boost = true;
    s.vout = 57.6;
    std::string deck;
    const auto a2 = std::chrono::steady_clock::now();
    assemble(fsbb_deck(s), &deck);
    const auto b2 = std::chrono::steady_clock::now();
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    const auto c2 = std::chrono::steady_clock::now();
    REQUIRE(r.success);
    const double f = 1.0 / (3.7e-11 * 100e3 + 2e-7);
    const double simMs = std::chrono::duration<double, std::milli>(c2 - b2).count();
    std::cout << "[abt3543 runtime] ctas_to_cias (fourSwitchBuckBoost) " << lowerUs << " us/call; assemble "
              << std::chrono::duration<double, std::milli>(b2 - a2).count() << " ms; ngspice 0.4 ms transient "
              << simMs << " ms = " << simMs / (4e-4 * f) << " ms per switching period (" << r.time.size()
              << " points)\n";
}
