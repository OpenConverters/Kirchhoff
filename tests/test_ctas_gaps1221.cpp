// ABT #3049: CTAS controller gaps 1-8 (CTAS 428f8d0), lowered from the part's record and the circuit around it.
//
//   [osc]       oscillator forms: onOffTimeR (LM25037 RT1 / RT2), pinSelection (LM5141 OSC tie, R_T window)
//   [duty]      duty limits: the onOffTimeR clock, dutyCycleClamp (LM5026 DCL), lineDutyLimiter (LM5026 UVLO, linear
//               between its two printed rows)
//   [leaf]      the lowered leaf's ports: gateA / gateB, gateClamp, rampP / rampM, lineP / lineM, dis / disRef, ssSrc
//   [refusal]   typed CtasConversionError / AssemblerError reasons (UnprintedBehaviour, OutOfCurveRange, missing values)
//   [assembler] the values the assembler reads from a circuit around LM25037, LM5026 and TPS40210
//
// Records: deps/CTAS/examples/{lm25037-push-pull, lm5026-active-clamp-forward, lm5141-pin-strapped-oscillator,
// tps40210-current-mode-boost}.json at the pinned CTAS commit. Every mutation of a record, and every circuit, is a TEST INPUT
// and is marked where it is made. Run directly:  ./build/test_ctas_gaps1221 "[gaps1221]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CtasConverter.hpp"
#include "Fidelity.hpp"
#include "NgspiceRunner.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

using nlohmann::json;
using Catch::Approx;

#ifndef KH_CTAS_DIR
#define KH_CTAS_DIR ""
#endif

namespace {

using Reason = CTAS::CtasConversionReason;
using Ctx = CTAS::CtasContext;
const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);

json example(const std::string& file) {
    const std::string path = std::string(KH_CTAS_DIR) + "/examples/" + file;
    INFO("fixture " << path);
    std::ifstream f(path);
    REQUIRE(f.good());
    return json::parse(f);
}
json& ds(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]; }
json& el(json& d) { return ds(d)["electrical"]; }
json& law(json& d) { return ds(d)["controlLaw"]; }

json lm25037() { return example("lm25037-push-pull.json"); }
json lm5141() { return example("lm5141-pin-strapped-oscillator.json"); }
json tps40210() { return example("tps40210-current-mode-boost.json"); }
// TEST INPUT: the LM5026 example states the gaps-1-8 fields only. For a lowering it gets a SYNTHETIC controlInput
// (COMP - 1.0 V, gain 0.5: not LM5026's printed values) and slopeCompensation none (no ramp is added).
json lm5026() {
    json d = example("lm5026-active-clamp-forward.json");
    el(d)["controlInput"] = json{{"pin", "COMP"}, {"offset", {{"nominal", 1.0}}}, {"gain", {{"nominal", 0.5}}}};
    el(d)["slopeCompensation"] = json{{"source", "external"}, {"ramp", {{"kind", "none"}}}};
    return d;
}

template <class E, class F>
E expect_error(F&& f) {
    try { f(); } catch (const E& e) { return e; }
    FAIL("expected the typed exception");
    throw std::logic_error("unreachable");
}
CTAS::CtasConversionError ctas_error(const json& peas, const Ctx& ctx) {
    return expect_error<CTAS::CtasConversionError>([&] { CTAS::ctas_to_cias(peas, kReq, "U1", ctx); });
}
bool names(const std::vector<std::string>& fields, const std::string& f) {
    return std::find(fields.begin(), fields.end(), f) != fields.end();
}
std::vector<std::string> port_names(const json& leaf) {
    std::vector<std::string> out;
    for (const auto& p : leaf.at("ports")) out.push_back(p.at("name").get<std::string>());
    return out;
}
const json& component(const json& leaf, const std::string& name) {
    for (const auto& c : leaf.at("components"))
        if (c.at("name") == name) return c;
    FAIL("leaf has no component " << name);
    throw std::logic_error("unreachable");
}
const json& oscillator(const json& leaf, const std::string& name) {
    return component(leaf, name).at("data").at("timeBase").at("oscillator").at("behavioral");
}

// TEST INPUTS: circuit values for the CTAS-level cases.
Ctx lm25037_ctx(double r1, double r2) {
    Ctx c;
    c.onTimeResistance = r1;
    c.offTimeResistance = r2;
    c.solverVoltageTolerance = 1e-6;
    return c;
}
Ctx lm5026_ctx() {
    Ctx c;
    c.timingResistance = 20e3;
    c.currentSenseResistance = 0.1;
    c.dutyClampPinRatio = 1.0;
    c.lineLimiterPinVoltage = Ctx::VoltageRange{1.5, 2.5};
    c.clampDelayProgramming = Ctx::ProgrammedTiming{0, 50e3};
    c.solverVoltageTolerance = 1e-6;
    return c;
}

}  // namespace

TEST_CASE("LM25037 onOffTimeR: f = 1 / (t_on + t_off), each output at half, duty t_on / (t_on + t_off)",
          "[gaps1221][osc][duty][leaf]") {
    // SNVS681 printed law (the record): t_on = 1.62e-10 s/ohm R_T1, t_off = 5e-12 s/ohm R_T2.
    for (const auto& [r1, r2] : std::vector<std::pair<double, double>>{{20e3, 20e3}, {10e3, 60e3}}) {
        const double ton = 1.62e-10 * r1, toff = 5e-12 * r2, f = 1.0 / (ton + toff);
        const json leaf = CTAS::ctas_to_cias(lm25037(), kReq, "U1", lm25037_ctx(r1, r2));
        const auto ports = port_names(leaf);
        for (const char* p : {"gateA", "gateB", "rampP", "rampM", "errP", "errM"}) CHECK(names(ports, p));
        CHECK_FALSE(names(ports, "gate"));
        CHECK(oscillator(leaf, "Clk").at("frequency").get<double>() == Approx(f).epsilon(1e-12));
        CHECK(oscillator(leaf, "Clk").at("dutyCycle").get<double>() == Approx(ton / (ton + toff)).epsilon(1e-12));
        CHECK(oscillator(leaf, "Steer").at("frequency").get<double>() == Approx(f / 2).epsilon(1e-12));
        const auto clk = CTAS::oscillator_clock(lm25037(), lm25037_ctx(r1, r2));
        REQUIRE(clk);
        CHECK(clk->frequency == Approx(f).epsilon(1e-12));
    }
}

TEST_CASE("LM5141 pinSelection: the OSC tie picks the setting; R_T open / outside its window runs fixedFrequency",
          "[gaps1221][osc]") {
    // SNVSAU0 Table 1 (the record): low 440 kHz fixed, 1 / (4.5e-11 R + 1.38e-8) inside 27-95 kohm; high 2.2 MHz fixed,
    // 1 / (8.6e-12 R + 2.16e-8).
    Ctx c;
    c.oscillatorSelectTie = Ctx::StrapTie::AnalogGround;
    c.timingPinUnprogrammed = true;
    CHECK(CTAS::oscillator_clock(lm5141(), c)->frequency == Approx(440e3));
    c.timingPinUnprogrammed = false;
    c.timingResistance = 50e3;
    CHECK(CTAS::oscillator_clock(lm5141(), c)->frequency == Approx(1.0 / (4.5e-11 * 50e3 + 1.38e-8)).epsilon(1e-12));
    c.timingResistance = 20e3;   // below the 27 kohm window
    CHECK(CTAS::oscillator_clock(lm5141(), c)->frequency == Approx(440e3));
    c.oscillatorSelectTie = Ctx::StrapTie::BiasSupply;
    c.timingResistance = 50e3;
    CHECK(CTAS::oscillator_clock(lm5141(), c)->frequency == Approx(1.0 / (8.6e-12 * 50e3 + 2.16e-8)).epsilon(1e-12));
    c.timingPinUnprogrammed = true;
    c.timingResistance.reset();
    CHECK(CTAS::oscillator_clock(lm5141(), c)->frequency == Approx(2.2e6));
}

TEST_CASE("LM5026 active clamp: gate + gateClamp, DCL and the UVLO line limiter set the duty limit",
          "[gaps1221][duty][leaf]") {
    const json leaf = CTAS::ctas_to_cias(lm5026(), kReq, "U1", lm5026_ctx());
    const auto ports = port_names(leaf);
    for (const char* p : {"gate", "gateClamp", "lineP", "lineM", "gateClampDrvHigh", "gateClampDrvLow"}) CHECK(names(ports, p));
    // Limiter rows (SNVS363E p6-p7): 0.8 at 1.3 V, 0.4 at 2.92 V -> slope (0.4 - 0.8) / (2.92 - 1.3) per volt, capped by
    // maximumDutyCycle 0.8 and DCL 0.8 x V(DCL) / V(RT) = 0.8 at ratio 1.
    const std::string cmp = component(leaf, "CmpD").dump();
    CHECK(cmp.find("(-0.2469135802)") != std::string::npos);
    CHECK(cmp.find("min(0.8,(0.8)+") != std::string::npos);
    Ctx half = lm5026_ctx();
    half.dutyClampPinRatio = 0.5;   // DCL at half of V(RT): 0.8 x 0.5 = 0.4
    CHECK(component(CTAS::ctas_to_cias(lm5026(), kReq, "U1", half), "CmpD").dump().find("min(0.4,(0.8)+") != std::string::npos);
    // The limiter itself, as CTAS reads it: linear between the rows.
    const auto ldl = CTAS::line_duty_limiter(lm5026());
    REQUIRE(ldl);
    CHECK(CTAS::line_duty_limit(*ldl, 2.11, "x") == Approx(0.8 + (0.4 - 0.8) / (2.92 - 1.3) * (2.11 - 1.3)));
    // The TIME resistor: 50 kohm to AGND = overlap 2.8e-12 R + 2 ns; to REF = dead time 2.9e-12 R + 14 ns.
    const auto ac = CTAS::active_clamp_gate_drive(lm5026());
    REQUIRE(ac);
    REQUIRE(ac->delayProgramming);
    CHECK(CTAS::programmed_time(*ac->delayProgramming, Ctx::ProgrammedTiming{0, 50e3}, "x") == Approx(2.8e-12 * 50e3 + 2e-9));
    CHECK(CTAS::programmed_time(*ac->delayProgramming, Ctx::ProgrammedTiming{1, 50e3}, "x") == Approx(2.9e-12 * 50e3 + 14e-9));
}

TEST_CASE("TPS40210: the active-high disable and the resistive soft start add their ports", "[gaps1221][leaf]") {
    Ctx c;
    c.timingResistance = 200e3;
    c.timingCapacitance = 470e-12;
    c.currentSenseResistance = 0.05;
    c.internalErrorAmplifier = true;
    c.softStart = true;
    c.disableInput = true;
    c.solverVoltageTolerance = 1e-6;
    const auto ports = port_names(CTAS::ctas_to_cias(tps40210(), kReq, "U1", c));
    for (const char* p : {"dis", "disRef", "ss", "ssSrc"}) CHECK(names(ports, p));
}

TEST_CASE("Gaps 1-8 refusals are typed and name their fields", "[gaps1221][refusal]") {
    SECTION("the line limiter outside its printed rows: OutOfCurveRange on the bound that leaves them") {
        Ctx c = lm5026_ctx();
        c.lineLimiterPinVoltage = Ctx::VoltageRange{1.5, 3.0};
        auto e = ctas_error(lm5026(), c);
        CHECK(e.reason() == Reason::OutOfCurveRange);
        CHECK(names(e.missing(), "context.lineLimiterPinVoltage.maximum"));
        c.lineLimiterPinVoltage = Ctx::VoltageRange{1.2, 2.5};
        e = ctas_error(lm5026(), c);
        CHECK(e.reason() == Reason::OutOfCurveRange);
        CHECK(names(e.missing(), "context.lineLimiterPinVoltage.minimum"));
        c.lineLimiterPinVoltage = Ctx::VoltageRange{1.3, 2.92};   // the printed rows themselves are inside
        CHECK_NOTHROW(CTAS::ctas_to_cias(lm5026(), kReq, "U1", c));
    }
    SECTION("circuit values the new forms need and were not given: MissingCircuitValue") {
        Ctx c = lm5026_ctx();
        c.lineLimiterPinVoltage.reset();
        auto e = ctas_error(lm5026(), c);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e.missing(), "context.lineLimiterPinVoltage"));
        c = lm5026_ctx();
        c.dutyClampPinRatio.reset();
        e = ctas_error(lm5026(), c);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e.missing(), "context.dutyClampPinRatio"));
        Ctx t = lm25037_ctx(20e3, 20e3);
        t.offTimeResistance.reset();
        e = ctas_error(lm25037(), t);
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e.missing(), "context.offTimeResistance"));
        Ctx s;
        s.timingResistance = 50e3;
        e = expect_error<CTAS::CtasConversionError>([&] { CTAS::oscillator_clock(lm5141(), s); });
        CHECK(e.reason() == Reason::MissingCircuitValue);
        CHECK(names(e.missing(), "context.oscillatorSelectTie"));
    }
    SECTION("a cascodeFlyback law refuses between its printed corners: UnprintedBehaviour") {
        // TEST INPUT: a SYNTHETIC UCC28610-shaped record (pins and law fields as CTAS 428f8d0 names them; the values are
        // not the sheet's, except k = 1e5 V of Eq.15).
        json d;
        d["controller"]["manufacturerInfo"]["name"] = "Texas Instruments";
        d["controller"]["manufacturerInfo"]["reference"] = "synthetic-cascode";
        ds(d)["pins"] = json::array({{{"name", "DRV"}, {"function", "gate"}}, {{"name", "GD"}, {"function", "other"}},
                                     {{"name", "MAXP"}, {"function", "other"}}, {{"name", "FB"}, {"function", "feedback"}},
                                     {{"name", "ZCD"}, {"function", "other"}}, {{"name", "GND"}, {"function", "ground"}}});
        law(d) = json{{"controlScheme", "cascodeFlyback"},
                      {"cascodeDrive", {{"sourceDrivePin", "DRV"}, {"gateBiasPin", "GD"}, {"driverOnResistance", {{"nominal", 1.0}}}}},
                      {"peakCurrent", {{"programmingPin", "MAXP"}, {"constant", 1e5},
                                       {"clVoltage", {{"atMaximumPeak", {{"nominal", 0.8}}}, {"atMinimumPeak", {{"nominal", 0.3}}}}}}},
                      {"feedback", {{"pin", "FB"}, {"minimumPeriod", {{"nominal", 7.7e-6}}}, {"maximumPeriod", {{"nominal", 30e-3}}}}},
                      {"valley", {{"pin", "ZCD"}}}};
        auto e = ctas_error(d, Ctx{});
        CHECK(e.reason() == Reason::UnprintedBehaviour);
        CHECK(names(e.missing(), "manufacturerInfo.datasheetInfo.controlLaw.feedback.minimumPeriod"));
        law(d)["feedback"].erase("maximumPeriod");   // an incomplete record refuses on the missing field first
        e = ctas_error(d, Ctx{});
        CHECK(e.reason() == Reason::MissingDatasheetField);
        CHECK(names(e.missing(), "manufacturerInfo.datasheetInfo.controlLaw.feedback.maximumPeriod"));
    }
    SECTION("gate outputs listed as pwmOutput lower as gate outputs (Alf ruling 206)") {
        json d = lm5026();
        for (auto& p : ds(d)["pins"])
            if (p["name"] == "OUT_A" || p["name"] == "OUT_B") p["function"] = "pwmOutput";   // TEST INPUT
        const auto ports = port_names(CTAS::ctas_to_cias(d, kReq, "U1", lm5026_ctx()));
        CHECK(names(ports, "gate"));
        CHECK(names(ports, "gateClamp"));
    }
}

// ── The assembler: the circuit around the part ──────────────────────────────────────────────────────────────────────
namespace {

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
json mosfet_seed() {
    json d;
    d["semiconductor"]["mosfet"] = json::object();
    d["inputs"]["designRequirements"] = json{{"channel", "nChannel"}, {"deviceType", "mosfet"},
                                             {"maximumOnResistance", 0.05}, {"ratedContinuousDrainCurrent", 2.0},
                                             {"ratedDrainSourceVoltage", 60.0}, {"role", "mainSwitch"},
                                             {"onResistance", 0.01}, {"gateThresholdVoltage", 3.0}};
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
// TEST INPUT power stage: VIN -> R2 1 kohm -> Q1 drain (VOUT); Q1 source -> shunt Rs 0.1 ohm -> GND (port CS on the
// source). The controller's gate drives Q1 (port GATE). vinRange: designRequirements.inputVoltage {min, nominal, max}.
json deck(const json& ctlComps, const json& ctlConns, std::vector<double> vinRange = {12.0, 12.0, 12.0}) {
    const json pc = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3)), comp("Rs", resistor_seed(0.1))});
    const json pn = json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                                 net("src", {{"Q1", "source"}, {"Rs", "1"}}, "CS"), net("gnd", {{"Rs", "2"}}, "GND"),
                                 net("g", {{"Q1", "gate"}}, "GATE")});
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"minimum", vinRange[0]}, {"nominal", vinRange[1]}, {"maximum", vinRange[2]}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "unregulated"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", vinRange[1]}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"power", 1e-3}}})}}});
    json pwr{{"name", "pwr"}, {"role", "switchingCell"}, {"circuit", brick("pwr", {"VIN", "VOUT", "GND", "GATE", "CS"}, pc, pn)},
             {"inputPort", {{"port", "VIN"}, {"type", "dcBus"}}}, {"outputPort", {{"port", "VOUT"}, {"type", "dcOutput"}}}};
    json ctl{{"name", "ctl"}, {"role", "control"}, {"circuit", brick("ctl", {"VSUP", "GND", "GATE", "CS"}, ctlComps, ctlConns)}};
    tas["topology"]["stages"] = json::array({pwr, ctl});
    tas["topology"]["interStageConnections"] =
        json::array({stage_net("Vin", "externalPort", "input", {{"pwr", "VIN"}, {"ctl", "VSUP"}}),
                     stage_net("Vout", "externalPort", "output", {{"pwr", "VOUT"}}),
                     stage_net("GND", "externalPort", "bidirectional", {{"pwr", "GND"}, {"ctl", "GND"}}),
                     stage_net("gate", "wire", "", {{"pwr", "GATE"}, {"ctl", "GATE"}}),
                     stage_net("cs", "wire", "", {{"pwr", "CS"}, {"ctl", "CS"}})});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 2e-5}, {"maximumTimeStep", 2e-8}}});
    return tas;
}
Kirchhoff::AssemblyReport assemble(const json& tas, std::string* deckOut = nullptr) {
    Kirchhoff::AssemblyReport report;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, Kirchhoff::AssemblyOptions{}, report);
    if (deckOut) *deckOut = d;
    return report;
}
Kirchhoff::DerivedControllerValues only_derived(const Kirchhoff::AssemblyReport& r) {
    REQUIRE(r.derivedControllerValues.size() == 1);
    return r.derivedControllerValues.front();
}
Kirchhoff::AssemblerError assembler_error(const json& tas) {
    return expect_error<Kirchhoff::AssemblerError>([&] { assemble(tas); });
}

// TEST INPUT: LM25037 control stage. VCC on the 12 V input (the drive rails VCC / PGND), AGND / PGND on GND, R_T1 on RT1
// and R_T2 on RT2 to GND, the design's ramp RRAMP 100 kohm from the input + CRAMP 1 nF on RAMP, OUTA on the power
// switch's gate, OUTB into 1 nF, the modulator's error input (leaf ports errP / errM) on Ra 10 kohm / Rb 1 kohm.
json lm25037_deck(double r1, double r2, const json& u1 = lm25037()) {
    const json cc = json::array({comp("U1", u1), comp("RT1", resistor_seed(r1)), comp("RT2", resistor_seed(r2)),
                                 comp("RRAMP", resistor_seed(100e3)), comp("CRAMP", capacitor_seed(1e-9)),
                                 comp("CgB", capacitor_seed(1e-9)), comp("Ra", resistor_seed(10e3)), comp("Rb", resistor_seed(1e3))});
    const json cn = json::array({net("vsup", {{"U1", "VCC"}, {"RRAMP", "1"}, {"Ra", "1"}}, "VSUP"),
                                 net("gnd", {{"U1", "AGND"}, {"U1", "PGND"}, {"RT1", "2"}, {"RT2", "2"}, {"CRAMP", "2"},
                                             {"CgB", "2"}, {"Rb", "2"}, {"U1", "errM"}}, "GND"),
                                 net("rt1", {{"U1", "RT1"}, {"RT1", "1"}}), net("rt2", {{"U1", "RT2"}, {"RT2", "1"}}),
                                 net("ramp", {{"U1", "RAMP"}, {"RRAMP", "2"}, {"CRAMP", "1"}}),
                                 net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                 net("outa", {{"U1", "OUTA"}}, "GATE"), net("outb", {{"U1", "OUTB"}, {"CgB", "1"}}),
                                 net("cs", {}, "CS")});
    return deck(cc, cn);
}

// TEST INPUT: LM5026 control stage. VCC on the 12 V input, AGND / PGND on GND, R_T 20 kohm on RT, DCL tied to RT, TIME
// through RTIME 50 kohm to AGND, UVLO on Ru1 / Ru2 from the input, CS on the power stage's shunt through Rf 1 kohm,
// OUT_A on the power switch's gate, OUT_B into 1 nF, errP / errM on Ra / Rb. The input runs 10-14 V.
struct Lm5026Deck {
    double ru1 = 85e3, ru2 = 15e3;   // 0.15: the UVLO pin at 1.5-2.1 V over 10-14 V
    bool timeResistor = true, secondTimeResistor = false;
    json u1 = lm5026();
};
json lm5026_deck(const Lm5026Deck& s) {
    json cc = json::array({comp("U1", s.u1), comp("RT", resistor_seed(20e3)), comp("Ru1", resistor_seed(s.ru1)),
                           comp("Ru2", resistor_seed(s.ru2)), comp("Rf", resistor_seed(1e3)), comp("CgB", capacitor_seed(1e-9)),
                           comp("Ra", resistor_seed(10e3)), comp("Rb", resistor_seed(1e3))});
    std::vector<std::pair<std::string, std::string>> gnd{{"U1", "AGND"}, {"U1", "PGND"}, {"RT", "2"}, {"Ru2", "2"},
                                                         {"CgB", "2"}, {"Rb", "2"}, {"U1", "errM"}};
    std::vector<std::pair<std::string, std::string>> time{{"U1", "TIME"}};
    if (s.timeResistor) {
        cc.push_back(comp("RTIME", resistor_seed(50e3)));
        time.push_back({"RTIME", "1"});
        gnd.push_back({"RTIME", "2"});
    }
    if (s.secondTimeResistor) {
        cc.push_back(comp("RTIME2", resistor_seed(80e3)));
        time.push_back({"RTIME2", "1"});
        gnd.push_back({"RTIME2", "2"});
    }
    const json cn = json::array({net("vsup", {{"U1", "VCC"}, {"Ru1", "1"}, {"Ra", "1"}}, "VSUP"), net("gnd", gnd, "GND"),
                                 net("rt", {{"U1", "RT"}, {"U1", "DCL"}, {"RT", "1"}}), net("time", time),
                                 net("uvlo", {{"U1", "UVLO"}, {"Ru1", "2"}, {"Ru2", "1"}}),
                                 net("csp", {{"U1", "CS"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS"),
                                 net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                 net("outa", {{"U1", "OUT_A"}}, "GATE"), net("outb", {{"U1", "OUT_B"}, {"CgB", "1"}})});
    return deck(cc, cn, {10.0, 12.0, 14.0});
}

}  // namespace

TEST_CASE("Assembler, LM25037: RT1 / RT2 -> the onOffTimeR clock, RAMP -> rampP, OUTA / OUTB -> gateA / gateB",
          "[gaps1221][assembler]") {
    std::string d;
    const auto v = only_derived(assemble(lm25037_deck(20e3, 20e3), &d));
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(1.0 / (1.62e-10 * 20e3 + 5e-12 * 20e3)).epsilon(1e-9));
    CHECK(v.rampKind == "rampPin");
    CHECK(v.oscillatorProgramming == "resistorPair");
    // Each time pin needs exactly one resistor to the ground.
    json t = lm25037_deck(20e3, 20e3);
    for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
        if (c["name"] == "rt2") c["endpoints"] = json::array({{{"component", "U1"}, {"pin", "RT2"}}});
    auto e = assembler_error(t);
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::ProgrammingComponentNotFound);
    CHECK(names(e.fields(), "U1.RT2"));
    // OUTA / OUTB listed as pwmOutput (the schema allows it; Alf ruling 206): the same assembly.
    json u1 = lm25037();
    for (auto& p : ds(u1)["pins"])
        if (p["name"] == "OUTA" || p["name"] == "OUTB") p["function"] = "pwmOutput";   // TEST INPUT
    std::string d2;
    CHECK_NOTHROW(assemble(lm25037_deck(20e3, 20e3, u1), &d2));
    CHECK(d2 == d);
}

TEST_CASE("Assembler, LM5026: DCL tie, UVLO divider x input range, TIME resistor", "[gaps1221][assembler]") {
    CHECK_NOTHROW(assemble(lm5026_deck(Lm5026Deck{})));
    // The divider at 0.25 puts the UVLO pin at 3.5 V at 14 V, above the printed 2.92 V row: refused (ruling 206).
    Lm5026Deck hi;
    hi.ru1 = 75e3;
    hi.ru2 = 25e3;
    auto ce = expect_error<CTAS::CtasConversionError>([&] { assemble(lm5026_deck(hi)); });
    CHECK(ce.reason() == Reason::OutOfCurveRange);
    CHECK(names(ce.missing(), "context.lineLimiterPinVoltage.maximum"));
    // At 0.1 the pin sits at 1.0 V at 10 V, below the 1.3 V row.
    Lm5026Deck lo;
    lo.ru1 = 90e3;
    lo.ru2 = 10e3;
    ce = expect_error<CTAS::CtasConversionError>([&] { assemble(lm5026_deck(lo)); });
    CHECK(ce.reason() == Reason::OutOfCurveRange);
    CHECK(names(ce.missing(), "context.lineLimiterPinVoltage.minimum"));
    // The delay resistor: none -> ProgrammingComponentNotFound; two to AGND -> AmbiguousTimingComponent.
    Lm5026Deck none;
    none.timeResistor = false;
    auto ae = assembler_error(lm5026_deck(none));
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::ProgrammingComponentNotFound);
    CHECK(names(ae.fields(), "ctl.U1.TIME"));
    Lm5026Deck two;
    two.secondTimeResistor = true;
    ae = assembler_error(lm5026_deck(two));
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::AmbiguousTimingComponent);
    CHECK(names(ae.fields(), "ctl.U1.TIME"));
}

namespace {
// TEST INPUT: TPS40210 control stage on the internal error amplifier. The record gets COMP output levels 8 V / 0.1 V from
// GND (the TPS40210 simulation model's static levels, as ruled for the -Q1 record; the sheet prints none). R_T 261 kohm
// from the input and C_T 100 pF on RC (the sheet's 600 kHz design, SLUS772G p.31), BP and VDD on the 12 V input, SS on
// CSS 10 nF, DIS/EN on GND through RDIS 10 kohm (below the 1.2 V threshold: running), FB on Ra 39 kohm / Rb 10 kohm from the
// input, COMP on Rc 10 kohm + Cc 10 nF to GND, ISNS on the shunt through Rf 1 kohm, GDRV on the power switch's gate.
json tps40210_deck(bool disWired = true, json u1 = tps40210()) {
    el(u1)["errorAmplifier"]["outputLevels"] = {{"high", {{"referencePin", "GND"}, {"level", {{"nominal", 8.0}}}}},
                                                {"low", {{"referencePin", "GND"}, {"level", {{"nominal", 0.1}}}}}};
    json cc = json::array({comp("U1", u1), comp("RT", resistor_seed(261e3)), comp("CT", capacitor_seed(100e-12)),
                           comp("CSS", capacitor_seed(10e-9)), comp("Ra", resistor_seed(39e3)), comp("Rb", resistor_seed(10e3)),
                           comp("Rc", resistor_seed(10e3)), comp("Cc", capacitor_seed(10e-9)), comp("Rf", resistor_seed(1e3))});
    std::vector<std::pair<std::string, std::string>> gnd{{"U1", "GND"}, {"CT", "2"}, {"CSS", "2"}, {"Rb", "2"}, {"Cc", "2"}};
    json cn = json::array({net("vsup", {{"U1", "BP"}, {"U1", "VDD"}, {"RT", "1"}, {"Ra", "1"}}, "VSUP"),
                           net("rc", {{"U1", "RC"}, {"RT", "2"}, {"CT", "1"}}), net("ss", {{"U1", "SS"}, {"CSS", "1"}}),
                           net("fb", {{"U1", "FB"}, {"Ra", "2"}, {"Rb", "1"}}), net("comp", {{"U1", "COMP"}, {"Rc", "1"}}),
                           net("cmid", {{"Rc", "2"}, {"Cc", "1"}}), net("isns", {{"U1", "ISNS"}, {"Rf", "1"}}),
                           net("csf", {{"Rf", "2"}}, "CS"), net("gate", {{"U1", "GDRV"}}, "GATE")});
    if (disWired) {
        cc.push_back(comp("RDIS", resistor_seed(10e3)));
        cn.push_back(net("dis", {{"U1", "DIS/EN"}, {"RDIS", "1"}}));
        gnd.push_back({"RDIS", "2"});
    }
    cn.push_back(net("gnd", gnd, "GND"));
    return deck(cc, cn);
}
}  // namespace

TEST_CASE("Assembler, TPS40210: DIS/EN -> the disable gate, BP -> the resistive soft start's source", "[gaps1221][assembler]") {
    std::string d;
    const auto v = only_derived(assemble(tps40210_deck(), &d));
    CHECK(v.softStartPin == "SS");
    INFO(d);
    CHECK(d.find("Latchdis") != std::string::npos);
    std::string d0;
    assemble(tps40210_deck(false), &d0);   // DIS/EN open: no disable gate
    CHECK(d0.find("Latchdis") == std::string::npos);
}

namespace {
const std::vector<double>& vec(const Kirchhoff::NgspiceRunResult& r, const std::string& node) {
    auto lower = [](std::string x) { for (auto& ch : x) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return x; };
    const std::string want = lower(node);
    for (const auto& [k, v] : r.vectors)
        if (lower(k) == want || lower(k) == "v(" + want + ")") return v;
    std::string keys;
    for (const auto& [k, v] : r.vectors) keys += k + " ";
    INFO("vectors: " << keys);
    FAIL("no vector " << node);
    throw std::logic_error("unreachable");
}
}  // namespace

TEST_CASE("LM25037 simulated: OUTA and OUTB take the clock's pulses in turn, never together", "[gaps1221][sim]") {
    // TEST INPUT: the LM25037 deck above, run 40 us. Clock 1 / (3.24 us + 0.1 us) = 299.4 kHz; the error input 12 V x
    // 1k / 11k = 1.09 V minus the printed 1.0 V offset meets the RAMP pin's RC ramp (100 kohm, 1 nF from 12 V) after about
    // 0.09 V / (12 V / 100 us) = 0.75 us, so each output is high about 0.75 us once every two clock periods.
    json t = lm25037_deck(20e3, 20e3);
    t["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 4e-5}, {"maximumTimeStep", 1e-8}}});
    std::string d;
    assemble(t, &d);
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    INFO(d << "\nngspice: " << r.error);
    REQUIRE(r.success);
    // OUTA's net is the stage's GATE port (top-level node "gate"); OUTB's stays inside the ctl subcircuit.
    const std::vector<double>& a = vec(r, "gate");
    const std::vector<double>& b = vec(r, "xctl.outb");
    const double t0 = 5e-6, t1 = 4e-5, th = 6.0, f = 1.0 / (1.62e-10 * 20e3 + 5e-12 * 20e3);
    int risesA = 0, risesB = 0;
    double highA = 0.0, highB = 0.0, both = 0.0, span = 0.0, hiA = -1e300, hiB = -1e300;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i] <= t0 || r.time[i - 1] >= t1) continue;
        const double dt = std::min(r.time[i], t1) - std::max(r.time[i - 1], t0);
        const bool ah = 0.5 * (a[i - 1] + a[i]) > th, bh = 0.5 * (b[i - 1] + b[i]) > th;
        span += dt;
        if (ah) highA += dt;
        if (bh) highB += dt;
        if (ah && bh) both += dt;
        if (a[i - 1] <= th && a[i] > th) ++risesA;
        if (b[i - 1] <= th && b[i] > th) ++risesB;
        hiA = std::max(hiA, a[i]);
        hiB = std::max(hiB, b[i]);
    }
    const double halfPeriods = (t1 - t0) * f / 2.0;   // 5.2 pulses per output
    INFO("OUTA rises " << risesA << " high " << highA / span << " max " << hiA << "; OUTB rises " << risesB << " high "
         << highB / span << " max " << hiB << "; both high " << both << " s");
    CHECK(hiA > 11.0);
    CHECK(hiB > 11.0);
    CHECK(std::abs(risesA - halfPeriods) <= 1.0);
    CHECK(std::abs(risesB - halfPeriods) <= 1.0);
    CHECK(both == 0.0);
    CHECK(highA / span == Approx(0.75e-6 * f / 2.0).margin(0.03));
    CHECK(highB / span == Approx(0.75e-6 * f / 2.0).margin(0.03));
}

TEST_CASE("Assembler: a record with no gateDrive.outputLevels finds its gate output listed as gate or as pwmOutput",
          "[gaps1221][assembler]") {
    // TEST INPUT: the TPS40210 record without gateDrive.outputLevels (DIS/EN left open), so the gate output is found by pin function (the
    // schema allows both gate and pwmOutput; Alf ruling 206). Both spellings assemble the same deck.
    json u1 = tps40210();
    el(u1)["gateDrive"].erase("outputLevels");
    if (el(u1)["gateDrive"].empty()) el(u1).erase("gateDrive");
    // The levels such a part's output swings between are the caller's (ControllerSettings): 12 V / 0 V, TEST INPUT.
    Kirchhoff::AssemblyOptions opt;
    opt.controllers["ctl.U1"].driveHigh = 12.0;
    opt.controllers["ctl.U1"].driveLow = 0.0;
    auto run = [&](const json& u) {
        Kirchhoff::AssemblyReport report;
        return Kirchhoff::tas_to_ngspice(tps40210_deck(false, u), kReq, opt, report);   // DIS/EN open: the disable gate needs outputLevels
    };
    const std::string dGate = run(u1);
    for (auto& p : ds(u1)["pins"])
        if (p["name"] == "GDRV") p["function"] = "pwmOutput";
    std::string dPwm;
    CHECK_NOTHROW(dPwm = run(u1));
    CHECK(dPwm == dGate);
    CHECK(dPwm.find("GATE") != std::string::npos);
}
