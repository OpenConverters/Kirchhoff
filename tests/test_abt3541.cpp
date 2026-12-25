// ABT #3541 (proposal B, CTAS 83ccfde): converter ICs with integrated switches.
//
//   [ctas]     the CTAS lowering of the LM5017 record (CTAS examples/lm5017-cot-integrated-switches.json, SNVS783K)
//   [refusal]  typed CtasConversionError / AssemblerError reasons, one per refusal
//   [cot]      a synthetic constant-on-time buck around the LM5017 record, simulated in-process (libngspice)
//
// TEST INPUTS, marked where set: offStateLeakage {1 uA at 24 V} on both switches (the record prints none); the circuit
// values (R_ON, L, C, divider, load). Run directly:  ./build/test_abt3541 "[abt3541]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CtasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <chrono>
#include <map>
#include <regex>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using nlohmann::json;
using Catch::Approx;
using R = CTAS::CtasConversionReason;

#ifndef KH_PSMA_ROOT
#define KH_PSMA_ROOT ""
#endif

namespace {

json psma_file(const std::string& rel) {
    const std::string path = std::string(KH_PSMA_ROOT) + "/" + rel;
    INFO("fixture " << path);
    std::ifstream f(path);
    REQUIRE(f.good());
    return json::parse(f);
}

json& electrical(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]; }
json& control_law(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["controlLaw"]; }
json& switches(json& d) { return electrical(d)["integratedPowerStage"]["switches"]; }

// The LM5017 record as the CTAS example states it; with TEST INPUT offStateLeakage 1 uA at 24 V on both switches.
json lm5017(bool leakage = true) {
    json d = psma_file("CTAS/examples/lm5017-cot-integrated-switches.json");
    if (leakage)
        for (auto& s : switches(d)) s["offStateLeakage"] = {{"current", {{"nominal", 1e-6}}}, {"voltage", 24.0}};
    return d;
}

CTAS::CtasContext lm5017_ctx() {
    CTAS::CtasContext c;
    c.solverVoltageTolerance = 1e-6;
    c.junctionTemperature = 25.0;
    c.lawProgrammingResistance = 166.7e3;
    return c;
}

json lower(const json& d, const CTAS::CtasContext& c) { return CTAS::ctas_to_cias(d, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), "controller", c); }

template <class F>
CTAS::CtasConversionError ctas_error(F&& f) {
    try { f(); } catch (const CTAS::CtasConversionError& e) { return e; }
    FAIL("expected CtasConversionError");
    throw std::logic_error("unreachable");
}

std::vector<std::string> port_names(const json& leaf) {
    std::vector<std::string> out;
    for (const auto& p : leaf.at("ports")) out.push_back(p.at("name").get<std::string>());
    return out;
}
const json& component(const json& leaf, const std::string& name) {
    for (const auto& c : leaf.at("components"))
        if (c.at("name") == name) return c.at("data");
    FAIL("no component " << name);
    throw std::logic_error("unreachable");
}

}  // namespace

// ---------------------------------------------------------------------------------------------- CTAS lowering

TEST_CASE("LM5017: the switches, pin ports, law resistor and steady-state frequency from the record",
          "[abt3541][ctas]") {
    const json d = lm5017();
    REQUIRE(CTAS::has_integrated_switches(d));
    const auto sws = CTAS::integrated_switches(d, lm5017_ctx());
    REQUIRE(sws.size() == 2);
    CHECK(sws[0].role == CTAS::IntegratedSwitchModel::Role::Main);
    CHECK(sws[0].onResistance == Approx(0.8));
    CHECK(sws[0].offResistance == Approx(24.0 / 1e-6));
    CHECK(sws[0].offResistanceSource == "offStateLeakage");
    REQUIRE(sws[0].peak);
    CHECK(*sws[0].peak == Approx(1.02));
    CHECK(sws[1].role == CTAS::IntegratedSwitchModel::Role::Synchronous);
    CHECK(sws[1].onResistance == Approx(0.45));
    CHECK_FALSE(sws[1].zeroCross);
    const auto pp = CTAS::integrated_pin_ports(d);
    const std::vector<std::pair<std::string, std::string>> want{
        {"VIN", "sw0D"}, {"SW", "sw0S"}, {"SW", "sw1D"}, {"RTN", "sw1S"}, {"VIN", "tonIn"}};
    CHECK(pp == want);
    const auto lp = CTAS::law_programming(d);
    REQUIRE(lp);
    CHECK(lp->pin == "RON");
    CHECK(lp->farEndPin == "VIN");
    CHECK(CTAS::feedback_input(d) == CTAS::FeedbackInput::Comparator);
    CHECK_FALSE(CTAS::fixed_output_sense_pin(d));
    // f = V_out / (k R) = 5 / (1e-10 x 166.7e3) = 299.9 kHz, independent of V_in.
    const auto f = CTAS::steady_state_switching_frequency(d, lm5017_ctx(), 24.0, 5.0);
    REQUIRE(f);
    CHECK(*f == Approx(5.0 / (1e-10 * 166.7e3)));
    CHECK_FALSE(CTAS::lowered_switching_frequency(d, lm5017_ctx()));
}

TEST_CASE("LM5017: the lowered leaf runs the on-time law on the switch ports, no gate port", "[abt3541][ctas]") {
    const json leaf = lower(lm5017(), lm5017_ctx());
    CHECK(port_names(leaf) == std::vector<std::string>{"fb", "ampRef", "tonIn", "sw0D", "sw0S", "sw1D", "sw1S"});
    // On-time rate V(VIN) / (k R_ON); off-time decay to w within minOffTime = 144 ns.
    const std::string ton = component(leaf, "Ton").at("behavioral").at("output").at("expression");
    CHECK(ton.rfind("v(q,ref)*v(vi,vr)/(1.667e-05)-max(v(b,ref),(time>0)?(0):(1))*v(ts,ref)/(", 0) == 0);
    CHECK(component(leaf, "Blank").at("timeBase").at("timer").at("behavioral").at("onTime") == Approx(1.44e-7));
    const std::string swm = component(leaf, "SwM").at("behavioral").at("output").at("expression");
    CHECK(swm == "v(d,s)*(v(g,ref)/(0.8)+(1-v(g,ref))/(24000000))");
    // Peak limit printed on main (1.02 A): its comparator exists; no valley / zero-cross on the synchronous switch.
    CHECK_NOTHROW(component(leaf, "Pk"));
    for (const auto& c : leaf.at("components")) {
        CHECK(c.at("name") != "Z");
        CHECK(c.at("name") != "Vly");
    }
    CHECK(component(leaf, "Qs").at("behavioral").at("output").at("expression") == "(1-v(q,ref))");
}

// ---------------------------------------------------------------------------------------------- CTAS refusals

TEST_CASE("Integrated switches: R_DS(on) at the junction temperature, R_off from leakage or a staged vendor value",
          "[abt3541][ctas][refusal]") {
    // No offStateLeakage on either switch: one refusal naming both.
    {
        const auto e = ctas_error([&] { lower(lm5017(false), lm5017_ctx()); });
        CHECK(e.reason() == R::VendorModelValueNotStored);
        CHECK(e.missing() == std::vector<std::string>{"electrical.integratedPowerStage.switches[0]#offStateResistance",
                                                      "electrical.integratedPowerStage.switches[1]#offStateResistance"});
    }
    // A staged vendor-model value fills what is not printed.
    {
        CTAS::CtasContext c = lm5017_ctx();
        c.vendorModelValues["electrical.integratedPowerStage.switches[0]#offStateResistance"] = 1e7;
        c.vendorModelValues["electrical.integratedPowerStage.switches[1]#offStateResistance"] = 2e7;
        const auto sws = CTAS::integrated_switches(lm5017(false), c);
        CHECK(sws[1].offResistance == Approx(2e7));
        CHECK(sws[1].offResistanceSource == "vendorModel");
    }
    // The row is printed at Tj = 25 degC: the context must state the junction temperature, and it must be on a row.
    {
        CTAS::CtasContext c = lm5017_ctx();
        c.junctionTemperature.reset();
        const auto e = ctas_error([&] { CTAS::integrated_switches(lm5017(), c); });
        CHECK(e.reason() == R::MissingCircuitValue);
        CHECK(e.missing() == std::vector<std::string>{"context.junctionTemperature"});
        c.junctionTemperature = 40.0;
        CHECK(ctas_error([&] { CTAS::integrated_switches(lm5017(), c); }).reason() == R::OutOfCurveRange);
    }
    // TEST INPUT: rows 0.8 ohm at 25 degC and 1.2 ohm at 125 degC -> 1.0 ohm at 75 degC (synchronous 0.45 / 0.65 ->
    // 0.55); two rows at one Tj refuse.
    {
        json d = lm5017();
        switches(d)[0]["onResistancePoints"].push_back({{"onResistance", {{"nominal", 1.2}}}, {"junctionTemperature", 125}});
        switches(d)[1]["onResistancePoints"].push_back({{"onResistance", {{"nominal", 0.65}}}, {"junctionTemperature", 125}});
        CTAS::CtasContext c = lm5017_ctx();
        c.junctionTemperature = 75.0;
        CHECK(CTAS::integrated_switches(d, c)[0].onResistance == Approx(1.0));
        CHECK(CTAS::integrated_switches(d, c)[1].onResistance == Approx(0.55));
        switches(d)[0]["onResistancePoints"][1]["junctionTemperature"] = 25;
        const auto e = ctas_error([&] { CTAS::integrated_switches(d, c); });
        CHECK(e.reason() == R::Unsupported);
        CHECK(e.missing() == std::vector<std::string>{
            "manufacturerInfo.datasheetInfo.electrical.integratedPowerStage.switches[0].onResistancePoints"});
    }
    // A switch characterised by a semiconductorRef, a second converter channel: not lowered.
    {
        json d = lm5017();
        switches(d)[1].erase("onResistancePoints");
        switches(d)[1]["semiconductorRef"] = "SAS/data/x.ndjson?partNumber=X";
        CHECK(ctas_error([&] { CTAS::integrated_switches(d, lm5017_ctx()); }).reason() == R::Unsupported);
        json d2 = lm5017();
        switches(d2)[1]["converterChannel"] = 2;
        CHECK(ctas_error([&] { CTAS::integrated_switches(d2, lm5017_ctx()); }).missing() == std::vector<std::string>{
            "manufacturerInfo.datasheetInfo.electrical.integratedPowerStage.switches[1].converterChannel"});
    }
}

TEST_CASE("Constant-on-time part form: refusals of the law, the reference and the ripple", "[abt3541][ctas][refusal]") {
    {
        CTAS::CtasContext c = lm5017_ctx();
        c.lawProgrammingResistance.reset();
        const auto e = ctas_error([&] { lower(lm5017(), c); });
        CHECK(e.reason() == R::MissingCircuitValue);
        CHECK(e.missing() == std::vector<std::string>{"context.lawProgrammingResistance"});
    }
    {
        json d = lm5017();
        electrical(d).erase("minOffTime");
        const auto e = ctas_error([&] { lower(d, lm5017_ctx()); });
        CHECK(e.reason() == R::MissingDatasheetField);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.electrical.minOffTime"});
    }
    {
        json d = lm5017();
        control_law(d).erase("feedbackReference");
        CHECK(ctas_error([&] { lower(d, lm5017_ctx()); }).reason() == R::MissingBehavioralField);
        control_law(d)["feedbackReference"] = "errorAmplifierOutput";
        CHECK(ctas_error([&] { CTAS::feedback_input(d); }).reason() == R::Unsupported);
    }
    {
        json d = lm5017();
        control_law(d)["rippleSource"] = "internalEmulated";
        const auto e = ctas_error([&] { lower(d, lm5017_ctx()); });
        CHECK(e.reason() == R::VendorModelValueNotStored);
        CHECK(e.missing() == std::vector<std::string>{"controlLaw#internalRipple"});
    }
    // The same law without integrated switches drives no switch it knows of.
    {
        json d = lm5017();
        electrical(d).erase("integratedPowerStage");
        const auto e = ctas_error([&] { lower(d, lm5017_ctx()); });
        CHECK(e.reason() == R::MissingDatasheetField);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.electrical.integratedPowerStage.switches"});
    }
    // Drive rails on a part whose switches are its own.
    {
        json d = lm5017();
        control_law(d)["driveHigh"] = 5.0;
        const auto e = ctas_error([&] { lower(d, lm5017_ctx()); });
        CHECK(e.reason() == R::DesignValueOnPart);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.controlLaw.driveHigh"});
    }
}

TEST_CASE("Converter ICs: wired bootstrap / VCC pins and the unprinted error-to-current laws refuse",
          "[abt3541][ctas][refusal]") {
    {
        CTAS::CtasContext c = lm5017_ctx();
        c.wiredPins = {"VIN", "SW", "RTN", "RON", "FB", "BST"};
        const auto e = ctas_error([&] { lower(lm5017(), c); });
        CHECK(e.reason() == R::VendorModelValueNotStored);
        CHECK(e.missing() == std::vector<std::string>{"pins[BST]#bootstrapRechargeDiode"});
        c.vendorModelValues["pins[BST]#bootstrapRechargeDiode"] = 1.0;
        CHECK(ctas_error([&] { lower(lm5017(), c); }).reason() == R::Unsupported);
    }
    {
        CTAS::CtasContext c = lm5017_ctx();
        c.wiredPins = {"VCC"};
        const auto e = ctas_error([&] { lower(lm5017(), c); });
        CHECK(e.reason() == R::Unsupported);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.pins[VCC]"});
    }
    // TEST INPUTS: the LM5017 record's switches under the Part 5 boost schemes.
    {
        json d = lm5017();
        control_law(d) = {{"controlScheme", "hystereticCurrentMode"}, {"currentRipple", {{"nominal", 0.3}}}};
        const auto e = ctas_error([&] { lower(d, lm5017_ctx()); });
        CHECK(e.reason() == R::VendorModelValueNotStored);
        CHECK(e.missing() == std::vector<std::string>{"controlLaw#errorToCurrentLaw"});
        control_law(d) = {{"controlScheme", "valleyCurrentConstantOnTime"}};
        CHECK(ctas_error([&] { lower(d, lm5017_ctx()); }).reason() == R::MissingBehavioralField);
        control_law(d)["onTimeLaw"] = {{"form", "outputOverInput"}, {"k", 1e-6}, {"inputPin", "VIN"}, {"outputPin", "SW"}};
        CHECK(ctas_error([&] { lower(d, lm5017_ctx()); }).reason() == R::VendorModelValueNotStored);
    }
}

namespace {
// TEST INPUT: a synthetic adaptive constant-off-time boost IC (TPS61089-like, SLVSD38C Eq 3 constants k 4, C 24 pF,
// delay 86 ns) built on the LM5017 record's switch table; pins VIN (offIn), VOUT (offOut), FSW, COMP, FB, GND.
json cofft_part() {
    json d = lm5017();
    json& di = d["controller"]["manufacturerInfo"]["datasheetInfo"];
    di["electrical"]["minOnTime"] = 1e-7;
    di["electrical"]["integratedPowerStage"]["switches"][0]["drainPin"] = "SW";
    di["electrical"]["integratedPowerStage"]["switches"][0]["sourcePin"] = "GND";
    di["electrical"]["integratedPowerStage"]["switches"][1]["drainPin"] = "VOUT";
    di["electrical"]["integratedPowerStage"]["switches"][1]["sourcePin"] = "SW";
    di["pins"] = json::array({{{"pin", "1"}, {"name", "VIN"}, {"function", "vin"}}, {{"pin", "2"}, {"name", "SW"}, {"function", "switchNode"}},
                              {{"pin", "3"}, {"name", "VOUT"}, {"function", "vout"}}, {{"pin", "4"}, {"name", "FSW"}, {"function", "frequencySet"}},
                              {{"pin", "5"}, {"name", "COMP"}, {"function", "compensation"}}, {{"pin", "6"}, {"name", "FB"}, {"function", "feedback"}},
                              {{"pin", "7"}, {"name", "GND"}, {"function", "ground"}}});
    control_law(d) = {{"controlScheme", "constantOffTime"},
                                     {"currentSense", {{"switch", "main"}, {"transresistance", 0.1}}},
                                     {"offTimeLaw", {{"form", "boostFrequencyResistor"}, {"k", 4.0}, {"capacitance", 24e-12},
                                                     {"delay", 86e-9}, {"programmingPin", "FSW"}, {"inputPin", "VIN"},
                                                     {"outputPin", "VOUT"}}}};
    return d;
}
}  // namespace

TEST_CASE("constantOffTime and internal-sense peakCurrentMode leaves (TEST INPUT records)", "[abt3541][ctas]") {
    CTAS::CtasContext c = lm5017_ctx();
    c.lawProgrammingResistance = 100e3;
    const json leaf = lower(cofft_part(), c);
    CHECK(port_names(leaf) == std::vector<std::string>{"errP", "errM", "offIn", "offOut", "sw0D", "sw0S", "sw1D", "sw1S"});
    // t_off = (C R / k) V_in / V_out + delay: f = (V_in / V_out) / t_off at 5 -> 12 V.
    const double toff = 24e-12 * 100e3 / 4.0 * 5.0 / 12.0 + 86e-9;
    CHECK(*CTAS::steady_state_switching_frequency(cofft_part(), c, 5.0, 12.0) == Approx((5.0 / 12.0) / toff));
    {
        json d = cofft_part();
        electrical(d).erase("minOnTime");
        CHECK(ctas_error([&] { lower(d, c); }).missing() == std::vector<std::string>{
            "manufacturerInfo.datasheetInfo.electrical.minOnTime"});
    }
    // peakCurrentMode, internal sense, perCycle ramp 0.45 V at a fixed 500 kHz oscillator (TEST INPUT).
    json p = cofft_part();
    electrical(p)["oscillator"] = {{"programming", "fixed"}, {"fixedFrequency", {{"nominal", 500e3}}}};
    control_law(p) = {{"controlScheme", "peakCurrentMode"},
                                     {"currentSense", {{"switch", "main"}, {"transresistance", 0.1}}}};
    electrical(p)["slopeCompensation"]["ramp"] = {{"kind", "perCycle"}, {"amplitude", 0.45}};
    // TEST INPUT: COMP law offset 0, gain 1 (the comparator reads the error input as it is).
    electrical(p)["controlInput"] = {{"pin", "COMP"}, {"offset", {{"nominal", 0.0}}}, {"gain", {{"nominal", 1.0}}}};
    const json pl = lower(p, c);
    CHECK(port_names(pl) == std::vector<std::string>{"errP", "errM", "sw0D", "sw0S", "sw1D", "sw1S"});
    CHECK(component(pl, "Slope").at("timeBase").at("oscillator").at("behavioral").at("amplitude") == Approx(0.45));
    CHECK(component(pl, "Sense").at("behavioral").at("output").at("expression") == "(0)+((0.125)*v(d,s)*v(g,gr)+v(rampP,rampM))/(1)");   // offset + (sense + ramp) / gain
    CHECK(component(pl, "OrR").at("behavioral").at("output").at("expression") == "max(v(a,ref),v(p,ref))");
    electrical(p)["slopeCompensation"]["ramp"] = {{"kind", "notPrinted"}};
    CHECK(ctas_error([&] { lower(p, c); }).reason() == R::MissingDatasheetField);
    // The amplifier is compensated inside when the record lists no compensation pin.
    for (auto& pin : p["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"])
        if (pin["name"] == "COMP") pin["function"] = "other";
    const auto e = ctas_error([&] { CTAS::feedback_input(p); });
    CHECK(e.reason() == R::VendorModelValueNotStored);
    CHECK(e.missing() == std::vector<std::string>{"electrical.errorAmplifier#internalCompensation"});
}

TEST_CASE("Light-load mode: modePin needs the circuit's level; auto light load needs the zero-cross limit",
          "[abt3541][ctas][refusal]") {
    json d = lm5017();
    electrical(d)["modePin"] = {{"pin", "UVLO"}, {"levels", {{{"logicLevel", "low"}, {"lightLoad", "forcedPwm"}}, {{"logicLevel", "high"}, {"lightLoad", "autoLightLoad"}}}}};   // TEST INPUT
    CHECK(ctas_error([&] { lower(d, lm5017_ctx()); }).reason() == R::MissingCircuitValue);
    CTAS::CtasContext c = lm5017_ctx();
    c.lightLoadMode = CTAS::CtasContext::LightLoadMode::AutoLightLoad;
    CHECK(ctas_error([&] { lower(d, c); }).reason() == R::MissingDatasheetField);
    switches(d)[1]["currentLimits"] = json::array({{{"kind", "zeroCross"}, {"current", {{"nominal", 0.0}}}}});
    const json leaf = lower(d, c);
    CHECK(component(leaf, "Qs").at("behavioral").at("output").at("expression") == "(1-v(q,ref))*(1-v(z,ref))");
    c.lightLoadMode = CTAS::CtasContext::LightLoadMode::ForcedPwm;   // no negative limit printed: no latch
    CHECK(component(lower(d, c), "Qs").at("behavioral").at("output").at("expression") == "(1-v(q,ref))");
}

// ---------------------------------------------------------------------------------------------- assembled COT buck

namespace {
json jcomp(const std::string& name, const json& data) { return json{{"name", name}, {"data", data}}; }
json jnet(const std::string& name, std::vector<std::pair<std::string, std::string>> pins, const std::string& port = "") {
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
json inductor_seed(double l) {
    json d;
    d["magnetic"] = json::object();
    d["inputs"]["designRequirements"] = json{{"magnetizingInductance", {{"nominal", l}}}, {"turnsRatios", json::array()}};
    return d;
}
json ext(const std::string& name, const std::string& dir, const std::string& port) {
    return json{{"name", name}, {"kind", "externalPort"}, {"direction", dir},
                {"endpoints", json::array({json{{"stage", "pwr"}, {"port", port}}})}};
}

// TEST INPUT circuit: a synthetic LM5017 constant-on-time buck, one switchingCell stage. 24 V in; R_ON 166.7 kohm from
// VIN (t_on = 1e-10 x 166.7k / 24 = 694.6 ns, f = 5 / (1e-10 x 166.7k) = 299.9 kHz); L 22 uH; C 22 uF + ESR 0.1 ohm (the
// comparator's ripple); divider 30.8k / 10k (V_out = 1.225 x 4.08 = 4.998 V); 0.5 A load. BST / VCC / UVLO unwired.
json cot_deck(const json& u1, double vin = 24.0) {
    const json comps = json::array({jcomp("U1", u1), jcomp("RON", resistor_seed(166.7e3)), jcomp("L1", inductor_seed(22e-6)),
                                    jcomp("Cout", capacitor_seed(22e-6)), jcomp("Resr", resistor_seed(0.1)),
                                    jcomp("Rtop", resistor_seed(30.8e3)), jcomp("Rbot", resistor_seed(10e3))});
    const json conns = json::array({jnet("vin", {{"U1", "VIN"}, {"RON", "1"}}, "VIN"), jnet("ron", {{"U1", "RON"}, {"RON", "2"}}),
                                    jnet("sw", {{"U1", "SW"}, {"L1", "primary_start"}}),
                                    jnet("vout", {{"L1", "primary_end"}, {"Resr", "1"}, {"Rtop", "1"}}, "VOUT"),
                                    jnet("cesr", {{"Resr", "2"}, {"Cout", "1"}}),
                                    jnet("fb", {{"U1", "FB"}, {"Rtop", "2"}, {"Rbot", "1"}}),
                                    jnet("gnd", {{"U1", "RTN"}, {"Cout", "2"}, {"Rbot", "2"}}, "GND")});
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", vin}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "voltage"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", vin}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"current", 0.5}}})}}});
    json ports = json::array({json{{"name", "VIN"}}, json{{"name", "VOUT"}}, json{{"name", "GND"}}});
    json pwr{{"name", "pwr"}, {"role", "switchingCell"},
             {"circuit", {{"name", "pwr-brick"}, {"ports", ports}, {"components", comps}, {"connections", conns}}},
             {"inputPort", {{"port", "VIN"}, {"type", "dcBus"}}}, {"outputPort", {{"port", "VOUT"}, {"type", "dcOutput"}}}};
    tas["topology"]["stages"] = json::array({pwr});
    tas["topology"]["interStageConnections"] = json::array({ext("Vin", "input", "VIN"), ext("Vout", "output", "VOUT"),
                                                            ext("GND", "bidirectional", "GND")});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 4e-4}, {"maximumTimeStep", 2e-8}}});
    return tas;
}
json& cot_conns(json& tas) { return tas["topology"]["stages"][0]["circuit"]["connections"]; }
json& cot_comps(json& tas) { return tas["topology"]["stages"][0]["circuit"]["components"]; }

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);
Kirchhoff::AssemblyReport assemble(const json& tas, std::string* deckOut = nullptr) {
    Kirchhoff::AssemblyReport report;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, Kirchhoff::AssemblyOptions{}, report);
    if (deckOut) *deckOut = d;
    return report;
}
template <class E, class F>
E expect_error(F&& f) {
    try { f(); } catch (const E& e) { return e; }
    FAIL("expected the typed exception");
    throw std::logic_error("unreachable");
}
const std::vector<double>& raw_vector(const Kirchhoff::NgspiceRunResult& r, const std::string& node) {
    for (const auto& [k, v] : r.vectors) {
        std::string n = k;
        for (auto& ch : n) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        if (n == node || n == "v(" + node + ")") return v;
    }
    FAIL("no vector " << node);
    throw std::logic_error("unreachable");
}
}  // namespace

TEST_CASE("LM5017 constant-on-time buck: V_out regulates at the divider, on-time and frequency follow the printed law",
          "[abt3541][cot]") {
    std::string d;
    const auto t0 = std::chrono::steady_clock::now();
    const auto rep = assemble(cot_deck(lm5017()), &d);
    const auto t1 = std::chrono::steady_clock::now();
    REQUIRE(rep.derivedControllerValues.size() == 1);
    const auto& v = rep.derivedControllerValues.front();
    CHECK(v.feedbackPin == "FB");
    CHECK(v.amplifierReferencePin == "RTN");
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(5.0 / (1e-10 * 166.7e3)));
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    const auto t2 = std::chrono::steady_clock::now();
    INFO(d << "\nngspice: " << r.error);
    REQUIRE(r.success);
    const double tA = 3e-4, tB = 4e-4;
    const double vout = *r.average("v(vout)", tA, tB);
    // On-time and period from the switch node's crossings of V_in / 2 in the window.
    const std::vector<double>& sw = raw_vector(r, "xpwr.sw");
    std::vector<double> rise, fall;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i] < tA) continue;
        const double a = sw[i - 1] - 12.0, b = sw[i] - 12.0;
        const double tc = r.time[i - 1] + (r.time[i] - r.time[i - 1]) * a / (a - b);
        if (a < 0 && b >= 0) rise.push_back(tc);
        if (a >= 0 && b < 0 && !rise.empty()) fall.push_back(tc);
    }
    REQUIRE(rise.size() > 10);
    REQUIRE(fall.size() > 10);
    double ton = 0.0;
    for (size_t i = 0; i < fall.size(); ++i) ton += fall[i] - rise[i];
    ton /= static_cast<double>(fall.size());
    const double f = static_cast<double>(rise.size() - 1) / (rise.back() - rise.front());
    const double assembleMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const double runMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    std::cout << "[abt3541][cot] V_out " << vout << " V, t_on " << ton * 1e9 << " ns, f " << f / 1e3 << " kHz; assemble "
              << assembleMs << " ms, ngspice " << runMs << " ms (" << r.time.size() << " points)\n";
    INFO("V_out " << vout << " t_on " << ton << " f " << f);
    CHECK(vout == Approx(1.225 * (1.0 + 30.8 / 10.0)).epsilon(0.02));   // regulated at V_ref through the divider
    CHECK(ton == Approx(1e-10 * 166.7e3 / 24.0).epsilon(0.05));           // t_on = k R_ON / V_in
    CHECK(f == Approx(*v.switchingFrequency).epsilon(0.10));               // D = V_out / V_in, losses shift it
}

TEST_CASE("LM5017 constant-on-time buck: the assembler's refusals", "[abt3541][cot][refusal]") {
    using A = Kirchhoff::AssemblerErrorReason;
    // An unwired switch pin.
    {
        json t = cot_deck(lm5017());
        for (auto& c : cot_conns(t))
            if (c["name"] == "sw") c["endpoints"] = json::array({{{"component", "L1"}, {"pin", "primary_start"}}});
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"U1.SW"});
    }
    // R_ON's far end on the output instead of VIN: the law t_on = k R / V_in does not hold.
    {
        json t = cot_deck(lm5017());
        for (auto& c : cot_conns(t)) {
            if (c["name"] == "vin") c["endpoints"] = json::array({{{"component", "U1"}, {"pin", "VIN"}}, {{"port", "VIN"}}});
            if (c["name"] == "vout") c["endpoints"].push_back({{"component", "RON"}, {"pin", "1"}});
        }
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::ProgrammingComponentNotFound);
        CHECK(e.fields() == std::vector<std::string>{"U1.RON", "U1.VIN"});
    }
    // FB unwired: the comparator has nothing to compare.
    {
        json t = cot_deck(lm5017());
        for (auto& c : cot_conns(t))
            if (c["name"] == "fb") c["endpoints"] = json::array({{{"component", "Rtop", }, {"pin", "2"}}, {{"component", "Rbot"}, {"pin", "1"}}});
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"U1.FB"});
    }
    // modePin (TEST INPUT on UVLO) tied to the feedback divider: neither ground nor supply.
    {
        json u1 = lm5017();
        electrical(u1)["modePin"] = {{"pin", "UVLO"}, {"levels", {{{"logicLevel", "low"}, {"lightLoad", "forcedPwm"}}, {{"logicLevel", "high"}, {"lightLoad", "autoLightLoad"}}}}};
        json t = cot_deck(u1);
        for (auto& c : cot_conns(t))
            if (c["name"] == "fb") c["endpoints"].push_back({{"component", "U1"}, {"pin", "UVLO"}});
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::ModeSelectLevelUnknown);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.UVLO"});
    }
    // A wired bootstrap pin reaches CTAS, which refuses it.
    {
        json t = cot_deck(lm5017());
        cot_comps(t).push_back(jcomp("Cbst", capacitor_seed(10e-9)));
        cot_conns(t).push_back(jnet("bst", {{"U1", "BST"}, {"Cbst", "1"}}));
        for (auto& c : cot_conns(t))
            if (c["name"] == "sw") c["endpoints"].push_back({{"component", "Cbst"}, {"pin", "2"}});
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(t); });
        CHECK(e.reason() == R::VendorModelValueNotStored);
        CHECK(e.missing() == std::vector<std::string>{"pins[BST]#bootstrapRechargeDiode"});
    }
}

// ABT #3049 (census 2026-12-11: PMP10733 / PMP15006 / PMP20330 / PMP30165 / TIDA-00688, Fly-Buck LM5160 / LM5017 with two or
// three outputs): the timing law is solved at the output the IC regulates, the output terminal its feedback divider reaches,
// joined to designRequirements.outputs[] by name, whatever the outputs' order. Deck: cot_deck plus an auxiliary 3 V output
// "Vaux" (a resistor to ground, not on the divider), listed FIRST.
namespace {
json two_output_cot_deck() {
    json t = cot_deck(lm5017());
    cot_comps(t).push_back(jcomp("Raux", resistor_seed(100.0)));
    cot_conns(t).push_back(jnet("aux", {{"Raux", "1"}}, "AUX"));
    for (auto& c : cot_conns(t)) if (c["name"] == "gnd") c["endpoints"].push_back({{"component", "Raux"}, {"pin", "2"}});
    t["topology"]["stages"][0]["circuit"]["ports"].push_back(json{{"name", "AUX"}});
    t["topology"]["interStageConnections"] = json::array({ext("Vin", "input", "VIN"), ext("Vaux", "output", "AUX"),
                                                          ext("Vout", "output", "VOUT"), ext("GND", "bidirectional", "GND")});
    json& dr = t["inputs"]["designRequirements"];
    dr["outputs"] = json::array({json{{"name", "Vaux"}, {"voltage", json{{"nominal", 3.0}}}, {"regulation", "unregulated"}},
                                 json{{"name", "Vout"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "voltage"}}});
    t["inputs"]["operatingPoints"][0]["outputs"] = json::array({json{{"name", "Vaux"}, {"current", 0.01}},
                                                                json{{"name", "Vout"}, {"current", 0.5}}});
    return t;
}
}  // namespace

TEST_CASE("Several outputs: the timing law is solved at the output the feedback divider regulates", "[abt3541][abt3049][cot]") {
    using A = Kirchhoff::AssemblerErrorReason;
    {
        const auto rep = assemble(two_output_cot_deck());
        REQUIRE(rep.derivedControllerValues.size() == 1);
        REQUIRE(rep.derivedControllerValues.front().switchingFrequency);
        CHECK(*rep.derivedControllerValues.front().switchingFrequency == Approx(5.0 / (1e-10 * 166.7e3)));   // Vout, not Vaux
    }
    // A second divider resistor from FB to the auxiliary output: the IC senses both, no single regulated output.
    {
        json t = two_output_cot_deck();
        cot_comps(t).push_back(jcomp("Rx", resistor_seed(1e6)));
        for (auto& c : cot_conns(t)) {
            if (c["name"] == "fb") c["endpoints"].push_back({{"component", "Rx"}, {"pin", "1"}});
            if (c["name"] == "aux") c["endpoints"].push_back({{"component", "Rx"}, {"pin", "2"}});
        }
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::RegulatedOutputAmbiguous);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB", "Vaux", "Vout"});
    }
    // The divider's top moved off the output onto an internal net (to ground through Rpull): no output terminal.
    {
        json t = two_output_cot_deck();
        cot_comps(t).push_back(jcomp("Rpull", resistor_seed(10e3)));
        for (auto& c : cot_conns(t)) {
            if (c["name"] == "vout")
                c["endpoints"] = json::array({{{"component", "L1"}, {"pin", "primary_end"}}, {{"component", "Resr"}, {"pin", "1"}},
                                              {{"port", "VOUT"}}});
            if (c["name"] == "gnd") c["endpoints"].push_back({{"component", "Rpull"}, {"pin", "2"}});
        }
        cot_conns(t).push_back(jnet("top", {{"Rtop", "1"}, {"Rpull", "1"}}));
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::RegulatedOutputNotFound);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB"});
    }
}

// ABT #3049 (census 2026-12-11b: PMP15006 refused RegulatedOutputNotFound): the feedback net is also a stage port, joined
// to a control stage by an inter-stage "wire" (not an externalPort), and the divider's bottom resistor sits in that
// control stage. The walk continues through the wire and still crosses the top resistor to the output terminal. Deck:
// two_output_cot_deck with Rbot moved into a physical control stage "ctl" (ports FB, GND), the pwr brick's fb net
// exposing port FB, and the wire FBW joining pwr/FB and ctl/FB.
TEST_CASE("Several outputs: the feedback net continues through an inter-stage wire", "[abt3541][abt3049][cot]") {
    json t = two_output_cot_deck();
    json& comps = cot_comps(t);
    for (auto it = comps.begin(); it != comps.end(); ++it)
        if ((*it)["name"] == "Rbot") { comps.erase(it); break; }
    for (auto& c : cot_conns(t)) {
        if (c["name"] == "fb") c["endpoints"] = json::array({{{"component", "U1"}, {"pin", "FB"}},
                                                             {{"component", "Rtop"}, {"pin", "2"}}, {{"port", "FB"}}});
        if (c["name"] == "gnd") {
            json eps = json::array();
            for (const auto& ep : c["endpoints"]) if (ep.value("component", "") != "Rbot") eps.push_back(ep);
            c["endpoints"] = eps;
        }
    }
    t["topology"]["stages"][0]["circuit"]["ports"].push_back(json{{"name", "FB"}});
    json ctl{{"name", "ctl"}, {"role", "control"}, {"controlImplementation", "physical"},
             {"ports", json::array({json{{"port", "FB"}, {"type", "control"}}, json{{"port", "GND"}, {"type", "control"}}})},
             {"circuit", {{"name", "ctl-brick"}, {"ports", json::array({json{{"name", "FB"}}, json{{"name", "GND"}}})},
                          {"components", json::array({jcomp("Rbot", resistor_seed(10e3))})},
                          {"connections", json::array({jnet("fb", {{"Rbot", "1"}}, "FB"), jnet("gnd", {{"Rbot", "2"}}, "GND")})}}}};
    t["topology"]["stages"].push_back(ctl);
    json& isc = t["topology"]["interStageConnections"];
    for (auto& ic : isc)
        if (ic["name"] == "GND") ic["endpoints"].push_back({{"stage", "ctl"}, {"port", "GND"}});
    isc.push_back(json{{"name", "FBW"}, {"kind", "wire"},
                       {"endpoints", json::array({json{{"stage", "pwr"}, {"port", "FB"}}, json{{"stage", "ctl"}, {"port", "FB"}}})}});
    {
        const auto rep = assemble(t);
        REQUIRE(rep.derivedControllerValues.size() == 1);
        REQUIRE(rep.derivedControllerValues.front().switchingFrequency);
        CHECK(*rep.derivedControllerValues.front().switchingFrequency == Approx(5.0 / (1e-10 * 166.7e3)));   // Vout, not Vaux
    }
    // PMP10733's shape: the IC's ground pin (RTN, function ground) sits on the output terminal the divider's top reaches.
    // That terminal is the IC's reference (an inverting Fly-Buck), not an output it regulates; the divider's far end
    // (Rbot, in the control stage) is node 0, so the IC regulates V(0) - V(Vout). Vout is stated at +5 V, so the IC's
    // ground rail is ABOVE the net it regulates: RegulatedVoltageNotPositive (Alf 2026-12-12, ABT #3049: the inverting
    // law is implemented; this case refused RegulatedOutputNotFound before it was).
    for (auto& c : cot_conns(t)) {
        if (c["name"] == "gnd") {
            json eps = json::array();
            for (const auto& ep : c["endpoints"]) if (ep.value("component", "") != "U1") eps.push_back(ep);
            c["endpoints"] = eps;
        }
        if (c["name"] == "vout") c["endpoints"].push_back({{"component", "U1"}, {"pin", "RTN"}});
    }
    const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::RegulatedVoltageNotPositive);
    CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB", "Vout"});
}

// ABT #3049 (census 2026-12-11c: PMP10733 / PMP30165, inverting Fly-Buck LM5160 with its AGND / PGND on the negative
// rail): an IC whose ground is a negative rail runs a buck between its VIN pin and that rail, with the converter's
// ground as its output. Its timing law reads V_in - V_neg and 0 - V_neg (LM5160 SNVSA03E Eq. 3 / 4, relative to the IC's
// ground), and the divider regulates V(0) - V_neg.
// TEST INPUT circuit: a synthetic LM5017 inverting buck-boost, one switchingCell stage. 24 V in; R_ON 166.7 kohm from VIN;
// L 22 uH from SW to the converter's ground; C 4.7 uF + ESR 0.1 ohm from ground to the -5 V rail VNEG, which carries the
// IC's RTN; divider 30.8k (ground -> FB) / 10k (FB -> VNEG): V(0) - V_neg = 1.225 x 4.08 = 4.998 V. 0.3 A load. The
// output ripple of a buck-boost falls while the switch is on, so the comparator is fed the inductor ripple the way
// PMP10733 does it: Rr 20k / Cr 10 nF across the inductor, Cac 1 nF from their junction to FB.
// The IC sees V_in 29 V and V_out 5 V: t_on = 1e-10 x 166.7k / 29 = 574.8 ns, f = 5 / (1e-10 x 166.7k) = 299.9 kHz.
namespace {
json inverting_cot_deck() {
    const json comps = json::array({jcomp("U1", lm5017()), jcomp("RON", resistor_seed(166.7e3)), jcomp("L1", inductor_seed(22e-6)),
                                    jcomp("Cout", capacitor_seed(4.7e-6)), jcomp("Resr", resistor_seed(0.1)),
                                    jcomp("Rtop", resistor_seed(30.8e3)), jcomp("Rbot", resistor_seed(10e3)),
                                    jcomp("Rr", resistor_seed(20e3)), jcomp("Cr", capacitor_seed(10e-9)),
                                    jcomp("Cac", capacitor_seed(1e-9))});
    const json conns = json::array({jnet("vin", {{"U1", "VIN"}, {"RON", "1"}}, "VIN"), jnet("ron", {{"U1", "RON"}, {"RON", "2"}}),
                                    jnet("sw", {{"U1", "SW"}, {"L1", "primary_start"}, {"Rr", "1"}}),
                                    jnet("gnd", {{"L1", "primary_end"}, {"Cout", "2"}, {"Rtop", "1"}, {"Cr", "2"}}, "GND"),
                                    jnet("rr", {{"Rr", "2"}, {"Cr", "1"}, {"Cac", "1"}}),
                                    jnet("cesr", {{"Resr", "2"}, {"Cout", "1"}}),
                                    jnet("fb", {{"U1", "FB"}, {"Rtop", "2"}, {"Rbot", "1"}, {"Cac", "2"}}),
                                    jnet("vneg", {{"U1", "RTN"}, {"Resr", "1"}, {"Rbot", "2"}}, "VNEG")});
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", 24.0}};
    dr["outputs"] = json::array({json{{"name", "Vneg"}, {"voltage", json{{"nominal", -5.0}}}, {"regulation", "voltage"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", 24.0}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "Vneg"}, {"current", 0.3}}})}}});
    json ports = json::array({json{{"name", "VIN"}}, json{{"name", "VNEG"}}, json{{"name", "GND"}}});
    json pwr{{"name", "pwr"}, {"role", "switchingCell"},
             {"circuit", {{"name", "pwr-brick"}, {"ports", ports}, {"components", comps}, {"connections", conns}}},
             {"inputPort", {{"port", "VIN"}, {"type", "dcBus"}}}, {"outputPort", {{"port", "VNEG"}, {"type", "dcOutput"}}}};
    tas["topology"]["stages"] = json::array({pwr});
    tas["topology"]["interStageConnections"] = json::array({ext("Vin", "input", "VIN"), ext("Vneg", "output", "VNEG"),
                                                            ext("GND", "bidirectional", "GND")});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 4e-4}, {"maximumTimeStep", 2e-8}}});
    return tas;
}
}  // namespace

TEST_CASE("Inverting constant-on-time: the law reads the voltages relative to the IC's ground rail", "[abt3541][abt3049][cot]") {
    using A = Kirchhoff::AssemblerErrorReason;
    const double fWant = 5.0 / (1e-10 * 166.7e3);
    // The rail is a stated output (PMP10733's VPRI): V_neg = -5 V, the IC regulates 0 - (-5 V); simulated.
    {
        std::string d;
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = assemble(inverting_cot_deck(), &d);
        const auto t1 = std::chrono::steady_clock::now();
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        CHECK(v.amplifierReferencePin == "RTN");
        REQUIRE(v.switchingFrequency);
        CHECK(*v.switchingFrequency == Approx(fWant));
        REQUIRE(v.groundRail);                                    // ruling 41: where the rail's voltage comes from
        CHECK(v.groundRail->source == Kirchhoff::RailVoltageSource::DeclaredOutput);
        CHECK(v.groundRail->voltage == Approx(-5.0).epsilon(1e-12));
        CHECK_FALSE(v.groundRail->net.empty());
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        const auto t2 = std::chrono::steady_clock::now();
        INFO(d << "\nngspice: " << r.error);
        REQUIRE(r.success);
        const double tA = 3e-4, tB = 4e-4;
        const double vneg = *r.average("v(vneg)", tA, tB);
        // On-time and period from the switch node's crossings of the midpoint between V_neg and V_in.
        const std::vector<double>& sw = raw_vector(r, "xpwr.sw");
        std::vector<double> rise, fall;
        const double mid = (24.0 - 5.0) / 2.0;
        for (size_t i = 1; i < r.time.size(); ++i) {
            if (r.time[i] < tA) continue;
            const double a = sw[i - 1] - mid, b = sw[i] - mid;
            const double tc = r.time[i - 1] + (r.time[i] - r.time[i - 1]) * a / (a - b);
            if (a < 0 && b >= 0) rise.push_back(tc);
            if (a >= 0 && b < 0 && !rise.empty()) fall.push_back(tc);
        }
        REQUIRE(rise.size() > 10);
        REQUIRE(fall.size() > 10);
        double ton = 0.0;
        for (size_t i = 0; i < fall.size(); ++i) ton += fall[i] - rise[i];
        ton /= static_cast<double>(fall.size());
        const double f = static_cast<double>(rise.size() - 1) / (rise.back() - rise.front());
        std::cout << "[abt3049][inverting] V_neg " << vneg << " V, t_on " << ton * 1e9 << " ns, f " << f / 1e3
                  << " kHz; assemble " << std::chrono::duration<double, std::milli>(t1 - t0).count() << " ms, ngspice "
                  << std::chrono::duration<double, std::milli>(t2 - t1).count() << " ms (" << r.time.size() << " points)\n";
        INFO("V_neg " << vneg << " t_on " << ton << " f " << f);
        // Regulated at V_ref through the divider. The comparator regulates the VALLEY of FB, and the injected ripple
        // (about 0.1 V at FB) lifts its average about half of that above V_ref: 1.27 V, V_neg -5.18 V (+3.6 %).
        CHECK(vneg == Approx(-1.225 * (1.0 + 30.8 / 10.0)).epsilon(0.05));
        CHECK(ton == Approx(1e-10 * 166.7e3 / 29.0).epsilon(0.05));            // t_on = k R_ON / (V_in - V_neg)
        CHECK(f == Approx(fWant).epsilon(0.10));
    }
    // The rail is not an output terminal (PMP30165's -12 V): its voltage is the one the divider regulates it to,
    // V_neg = 0 - V_ref (R_top + R_bot) / R_bot = -4.998 V. The design's output is an auxiliary rail (TEST INPUT).
    auto unstated_rail = [] {
        json t = inverting_cot_deck();
        cot_comps(t).push_back(jcomp("Raux", resistor_seed(100.0)));
        cot_conns(t).push_back(jnet("aux", {{"Raux", "1"}}, "AUX"));
        for (auto& c : cot_conns(t)) if (c["name"] == "gnd") c["endpoints"].push_back({{"component", "Raux"}, {"pin", "2"}});
        t["topology"]["stages"][0]["circuit"]["ports"].push_back(json{{"name", "AUX"}});
        t["topology"]["interStageConnections"] = json::array({ext("Vin", "input", "VIN"), ext("Vneg", "bidirectional", "VNEG"),
                                                              ext("Vaux", "output", "AUX"), ext("GND", "bidirectional", "GND")});
        t["inputs"]["designRequirements"]["outputs"] =
            json::array({json{{"name", "Vaux"}, {"voltage", json{{"nominal", 3.0}}}, {"regulation", "unregulated"}}});
        t["inputs"]["operatingPoints"][0]["outputs"] = json::array({json{{"name", "Vaux"}, {"current", 0.01}}});
        return t;
    };
    {
        const auto rep = assemble(unstated_rail());
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& g = rep.derivedControllerValues.front().groundRail;
        REQUIRE(g);
        CHECK(g->source == Kirchhoff::RailVoltageSource::FeedbackDivider);
        CHECK(g->voltage == Approx(-4.998).epsilon(1e-9));        // -1.225 V x 40.8 / 10
        CHECK(Kirchhoff::to_json(rep.derivedControllerValues.front()).at("groundRail").at("source") == "FeedbackDivider");
        REQUIRE(rep.derivedControllerValues.front().switchingFrequency);
        CHECK(*rep.derivedControllerValues.front().switchingFrequency ==
              Approx(1.225 * (1.0 + 30.8 / 10.0) / (1e-10 * 166.7e3)));
    }
    // A second resistor from FB to ground: no single two-resistor divider to read the rail's voltage from.
    {
        json t = unstated_rail();
        cot_comps(t).push_back(jcomp("Rx", resistor_seed(1e6)));
        for (auto& c : cot_conns(t)) {
            if (c["name"] == "fb") c["endpoints"].push_back({{"component", "Rx"}, {"pin", "1"}});
            if (c["name"] == "gnd") c["endpoints"].push_back({{"component", "Rx"}, {"pin", "2"}});
        }
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::RegulatedRailVoltageUnknown);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB"});
    }
    // The divider's top lifted off ground onto an open net: it regulates nothing the design names.
    {
        json t = unstated_rail();
        for (auto& c : cot_conns(t))
            if (c["name"] == "gnd") {
                json eps = json::array();
                for (const auto& ep : c["endpoints"]) if (ep.value("component", "") != "Rtop") eps.push_back(ep);
                c["endpoints"] = eps;
            }
        cot_conns(t).push_back(jnet("top", {{"Rtop", "1"}}));
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == A::RegulatedOutputNotFound);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB"});
    }
}

// ABT #3049 (PMP20330 declares V5 then V3V3; its output terminals sort V3V3 first): with several outputs, each output
// terminal's load is sized from the outputs[] entry and operating-point load OF ITS NAME, and Rload<i> is outputs[i]
// (orp reads Rload<i> as outputs[i]). Deck: two_output_cot_deck with the outputs declared Vout, Vaux (name order: Vaux,
// Vout) and the operating point listing them in the other order.
TEST_CASE("Several outputs: each terminal's load is its own output's, joined by name", "[abt3541][abt3049][loads]") {
    json t = two_output_cot_deck();
    json& outs = t["inputs"]["designRequirements"]["outputs"];
    outs = json::array({outs[1], outs[0]});                       // Vout (5 V), Vaux (3 V)
    std::string d;
    assemble(t, &d);
    INFO(d);
    // Vaux: 3 V at 10 mA -> 300 ohm, element Rload1 (outputs[1]); Vout: 5 V at 0.5 A -> 10 ohm, element Rload.
    const std::regex rl(R"(^(Rload\d*) (\S+) 0 (\S+)$)", std::regex::multiline);
    std::map<std::string, std::pair<std::string, double>> loads;
    for (auto it = std::sregex_iterator(d.begin(), d.end(), rl); it != std::sregex_iterator(); ++it)
        loads[(*it)[1]] = {(*it)[2], std::stod((*it)[3])};
    REQUIRE(loads.size() == 2);
    CHECK(loads.at("Rload").second == Approx(10.0));
    CHECK(loads.at("Rload1").second == Approx(300.0));
    CHECK(loads.at("Rload").first != loads.at("Rload1").first);
    // An output terminal no outputs[] entry names: MissingField, never a guess by position.
    outs[1]["name"] = "Vaux2";
    const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"inputs.designRequirements.outputs[Vaux]"});
}

// ABT #3049 (PMP20330's internal primary rail is stated at 0 A): an operating-point load current of exactly 0 is "no load".
// The deck gets no load element for that rail, whatever its loadType; the other rail keeps its own.
TEST_CASE("A 0 A rail gets no load element", "[abt3541][abt3049][loads]") {
    const std::regex load(R"(^([RIB]load\d*) )", std::regex::multiline);
    for (const char* type : {"resistive", "constantCurrent", "constantPower"}) {
        json t = two_output_cot_deck();
        for (auto& o : t["inputs"]["operatingPoints"][0]["outputs"])
            if (o.at("name") == "Vaux") { o.erase("power"); o["current"] = 0.0; o["loadType"] = type; }
        std::string d;
        const auto rep = assemble(t, &d);
        INFO(type << "\n" << d);
        REQUIRE(rep.unloadedOutputs.size() == 1);
        CHECK(rep.unloadedOutputs.front().name == "Vaux");
        CHECK(rep.unloadedOutputs.front().index == 0);
        CHECK(d.find(" " + rep.unloadedOutputs.front().node + " ") != std::string::npos);
        std::vector<std::string> loads;
        for (auto it = std::sregex_iterator(d.begin(), d.end(), load); it != std::sregex_iterator(); ++it) loads.push_back((*it)[1]);
        CHECK(loads.size() == 1);                                 // Vout's only
        CHECK(d.find("* no load on output Vaux (0 A)") != std::string::npos);
        CHECK(d.find("inf") == std::string::npos);
        CHECK(d.find("nan") == std::string::npos);
    }
    // 0 W is not a spelling of no load: still refused.
    json t = two_output_cot_deck();
    for (auto& o : t["inputs"]["operatingPoints"][0]["outputs"])
        if (o.at("name") == "Vaux") { o.erase("current"); o["power"] = 0.0; }
    CHECK_THROWS(assemble(t));
}

// ABT #3049, sync input (the rest is in test_abt2730.cpp [sync]): a constant-on-time IC has no fixed clock. Its steady-state
// frequency is an average at the deck's voltages, so a controller clocked by its sync output would drift out of phase.
// TEST INPUT: LM5017 has no sync output; pin 9 SYNCOUT is added, and a second controller (the LM3478 fixture with a
// resistor-programmed oscillator on FA/SD and no R_T) is driven by it.
TEST_CASE("A variable-frequency controller's sync output clocks no other controller", "[abt3541][abt3049][cot][sync]") {
    json u1 = lm5017();
    u1["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back({{"pin", "9"}, {"name", "SYNCOUT"}, {"function", "syncOut"}});
    electrical(u1)["synchronization"]["phaseShift"] = 180.0;
    json u2 = psma_file("CTAS/tests/fixtures/lm3478.json");
    electrical(u2)["oscillator"] = {{"programming", "resistor"}, {"programmingPin", "FA/SD"},
                                    {"frequencyCurve", {{"xData", {10e3, 100e3}}, {"yData", {1e6, 120e3}}}}};
    control_law(u2) = {{"controlScheme", "peakCurrentMode"}, {"currentSense", {{"pin", "ISEN"}, {"internalGain", 1.0}}}};
    electrical(u2)["slopeCompensation"] = {{"source", "internal"},
        {"ramp", {{"kind", "perCycle"}, {"amplitude", 0.092}, {"pinCurrentAmplitude", 40e-6}}}};   // LM3478's own (SNVS085Y p.5, p.14 Eq 5)
    // From TI's own unencrypted model SNVMAW9 (LM3478_TRANS.lib line 111: 1.08 V(COMP) - 1.48 - ramp), not from the sheet.
    electrical(u2)["controlInput"] = {{"pin", "COMP"}, {"offset", {{"nominal", 1.48 / 1.08}}}, {"gain", {{"nominal", 1.08}}}};
    json t = cot_deck(u1);
    cot_comps(t).push_back(jcomp("U2", u2));
    cot_conns(t).push_back(jnet("sync", {{"U1", "SYNCOUT"}, {"U2", "FA/SD"}}));
    const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::SynchronizationSourceClockless);
    CHECK(e.fields() == std::vector<std::string>{"pwr.U2.FA/SD", "pwr.U1.SYNCOUT"});
}

// ---------------------------------------------------------------------------------------------- ruling 216
// Ruling 216 of ABT #3049 (CTAS 20179c7): the circuit context read around a constant-on-time part.
// TEST INPUTS: LM5017 with a logic mode pin MODE (pins[] += {10, MODE, modeSelect}) whose levels select the ripple source
// (controlLaw.rippleSource 'selectedByModePin'), shaped after CTAS examples/lm5161-q1-cot-fpwm-ripple.json (SNVSAF9A
// Table 2) but with forcedPwm at both levels (LM5017 prints no zero-cross limit, which auto light load needs): low
// {forcedPwm, internalEmulated}, high {from 3 V, forcedPwm, external}; openLevel as each case states.
namespace {
json mode_part(const std::string& openLevel) {
    json u1 = lm5017();
    u1["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back({{"pin", "10"}, {"name", "MODE"}, {"function", "modeSelect"}});
    electrical(u1)["modePin"] = {{"pin", "MODE"},
                                 {"levels", {{{"logicLevel", "low"}, {"lightLoad", "forcedPwm"}, {"rippleSource", "internalEmulated"}},
                                             {{"logicLevel", "high"}, {"fromVoltage", {{"minimum", 3.0}}}, {"lightLoad", "forcedPwm"},
                                              {"rippleSource", "external"}}}}};
    if (!openLevel.empty()) electrical(u1)["modePin"]["openLevel"] = openLevel;
    control_law(u1)["rippleSource"] = "selectedByModePin";
    return u1;
}
}  // namespace

TEST_CASE("A logic mode pin: the level the circuit puts on it, open read through the record's openLevel",
          "[abt3541][abt3049][ruling216][modepin]") {
    using L = CTAS::CtasContext::ModePinLevel;
    // MODE on VIN: high, the external (output) ripple; the deck lowers as cot_deck does.
    {
        json t = cot_deck(mode_part(""));
        for (auto& c : cot_conns(t))
            if (c["name"] == "vin") c["endpoints"].push_back({{"component", "U1"}, {"pin", "MODE"}});
        const auto rep = assemble(t);
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.modePinLevel);
        CHECK(*v.modePinLevel == L::High);
        CHECK(Kirchhoff::to_json(v).at("modePinLevel") == "High");
    }
    // MODE not wired, and the record prints no openLevel: CTAS refuses on the field it needs.
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(cot_deck(mode_part(""))); });
        CHECK(e.reason() == R::MissingDatasheetField);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.electrical.modePin.openLevel"});
    }
    // MODE not wired, openLevel high: Open, read as high.
    {
        const auto rep = assemble(cot_deck(mode_part("high")));
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.modePinLevel);
        CHECK(*v.modePinLevel == L::Open);
        CHECK(Kirchhoff::to_json(v).at("modePinLevel") == "Open");
    }
}

// TEST INPUT: LM5017 with a TPS62821-style on-time law (SLUSC27 p9 Eq. 1: t_on = k V_OUT / V_IN, no output-sense pin, V_OUT
// from the regulation setpoint), k = 3.333 us (f = 1 / k = 300 kHz), and R_ON taken out of the circuit: V_OUT is V_REF x
// the feedback divider, 1.225 x (30.8k + 10k) / 10k = 4.998 V.
namespace {
json setpoint_deck() {
    json u1 = lm5017();
    control_law(u1)["onTimeLaw"] = {{"form", "outputOverInput"}, {"k", 3.333e-6}, {"inputPin", "VIN"},
                                    {"outputVoltageFrom", "regulationSetpoint"}};
    json t = cot_deck(u1);
    json comps = json::array(), conns = json::array();
    for (const auto& c : cot_comps(t)) if (c["name"] != "RON") comps.push_back(c);
    for (auto c : cot_conns(t)) {
        if (c["name"] == "ron") continue;
        json eps = json::array();
        for (const auto& e : c["endpoints"]) if (e.value("component", "") != "RON") eps.push_back(e);
        c["endpoints"] = eps;
        conns.push_back(c);
    }
    cot_comps(t) = comps;
    cot_conns(t) = conns;
    return t;
}
}  // namespace

TEST_CASE("An on-time law reading V_OUT from the regulation setpoint: V_REF x the feedback divider, never the declared output",
          "[abt3541][abt3049][ruling216][setpoint]") {
    {
        const auto rep = assemble(setpoint_deck());
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.regulatedOutputVoltage);
        CHECK(*v.regulatedOutputVoltage == Approx(1.225 * (30.8e3 + 10e3) / 10e3).epsilon(1e-12));
        CHECK(Kirchhoff::to_json(v).at("regulatedOutputVoltage").get<double>() == Approx(1.225 * 4.08).epsilon(1e-12));
        REQUIRE(v.switchingFrequency);
        CHECK(*v.switchingFrequency == Approx(1.0 / 3.333e-6).epsilon(1e-12));
    }
    // Rbot taken out: one resistor to the output and none to the IC's ground: the setpoint cannot be read.
    {
        json t = setpoint_deck();
        json comps = json::array();
        for (const auto& c : cot_comps(t)) if (c["name"] != "Rbot") comps.push_back(c);
        cot_comps(t) = comps;
        for (auto& c : cot_conns(t)) {
            json eps = json::array();
            for (const auto& e : c["endpoints"]) if (e.value("component", "") != "Rbot") eps.push_back(e);
            c["endpoints"] = eps;
        }
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t); });
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::RegulatedOutputVoltageUnknown);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.FB"});
    }
}

// ---------------------------------------------------------------------------------------------- ruling 218
// Alf ruling 218 (CTAS e71d7b6): the strap the circuit puts on a configuration pin selects the printed row.
// The part: CTAS examples/tps62903-smartconfig.json as stated (SLVSES3A Table 7-1, MODE/S-CONF, 16 rows).
// TEST INPUT circuit: a synthetic TPS62903 buck, one switchingCell stage. 12 V in; L 1 uH; C 22 uF + ESR 10 mohm;
// FB/VSET divider 20k / 10k (V_out = 0.6 x 3 = 1.8 V); VOS on the output; 1 A load; EN / SS/TR / PG unwired. MODE/S-CONF
// as each case states: on GND, on VIN, on VOUT, through 13.7 kohm to GND, through 13.7 kohm to VIN, unwired.
namespace {
json tps62903() { return psma_file("CTAS/examples/tps62903-smartconfig.json"); }
// The record lowers no deck as stated: its constant-on-time part form names no feedbackReference / rippleSource and its
// FB/VSET pin has function 'other'. TEST INPUTS so the deck lowers and the selected row is observable in the report:
// controlLaw.feedbackReference 'internal', controlLaw.rippleSource 'external' (the output capacitor's ESR, as cot_deck's),
// pins[] FB/VSET function 'feedback', offStateLeakage {1 uA at 12 V} on both switches (as lm5017()),
// electrical.minOffTime 100 ns.
// They are not the part's printed behaviour (SLVSES3A DCS-Control) and the deck is not a TPS62903 design.
json tps62903_lowerable() {
    json u1 = tps62903();
    control_law(u1)["feedbackReference"] = "internal";
    control_law(u1)["rippleSource"] = "external";
    for (auto& p : u1["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"])
        if (p["name"] == "FB/VSET") p["function"] = "feedback";
    for (auto& sw : switches(u1)) sw["offStateLeakage"] = {{"current", {{"nominal", 1e-6}}}, {"voltage", 12.0}};
    electrical(u1)["minOffTime"] = 1e-7;
    return u1;
}
json smartconfig_deck(const std::string& strap, const json& part = tps62903_lowerable()) {
    json comps = json::array({jcomp("U1", part), jcomp("L1", inductor_seed(1e-6)), jcomp("Cout", capacitor_seed(22e-6)),
                              jcomp("Resr", resistor_seed(0.01)), jcomp("Rtop", resistor_seed(20e3)),
                              jcomp("Rbot", resistor_seed(10e3))});
    json vin = jnet("vin", {{"U1", "VIN"}}, "VIN");
    json gnd = jnet("gnd", {{"U1", "GND"}, {"Cout", "2"}, {"Rbot", "2"}}, "GND");
    json conns = json::array({jnet("sw", {{"U1", "SW"}, {"L1", "primary_start"}}),
                              jnet("vout", {{"L1", "primary_end"}, {"Resr", "1"}, {"Rtop", "1"}, {"U1", "VOS"}}, "VOUT"),
                              jnet("cesr", {{"Resr", "2"}, {"Cout", "1"}}),
                              jnet("fb", {{"U1", "FB/VSET"}, {"Rtop", "2"}, {"Rbot", "1"}})});
    const json mode{{"component", "U1"}, {"pin", "MODE/S-CONF"}};
    if (strap == "gnd") gnd["endpoints"].push_back(mode);
    if (strap == "vin") vin["endpoints"].push_back(mode);
    if (strap == "vout")
        for (auto& c : conns) if (c["name"] == "vout") c["endpoints"].push_back(mode);
    if (strap == "rgnd" || strap == "rvin") {
        comps.push_back(jcomp("Rmode", resistor_seed(13.7e3)));
        conns.push_back(jnet("mode", {{"U1", "MODE/S-CONF"}, {"Rmode", "1"}}));
        (strap == "rgnd" ? gnd : vin)["endpoints"].push_back({{"component", "Rmode"}, {"pin", "2"}});
    }
    conns.push_back(vin);
    conns.push_back(gnd);
    json t = cot_deck(lm5017(), 12.0);
    cot_comps(t) = comps;
    cot_conns(t) = conns;
    json& dr = t["inputs"]["designRequirements"];
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 1.8}}}, {"regulation", "voltage"}}});
    t["inputs"]["operatingPoints"][0]["outputs"] = json::array({json{{"name", "out"}, {"current", 1.0}}});
    return t;
}
}  // namespace

TEST_CASE("TPS62903 MODE/S-CONF: the strap the circuit puts on the pin selects the printed row",
          "[abt3541][abt3049][ruling218]") {
    using K = CTAS::ConfigurationStrap::Kind;
    using A = Kirchhoff::AssemblerErrorReason;
    // 13.7 kohm to GND: row 6 (1 MHz, forced PWM, external FB): the law runs at the row's 1 MHz.
    {
        const auto rep = assemble(smartconfig_deck("rgnd"));
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.configurationStraps.size() == 1);
        const auto& s = v.configurationStraps.front();
        CHECK(s.pin == "MODE/S-CONF");
        CHECK(s.kind == K::ResistorToGround);
        REQUIRE(s.resistor);
        CHECK(s.resistor->stage == "pwr");
        CHECK(s.resistor->component == "Rmode");
        CHECK(s.resistor->value == Approx(13.7e3).epsilon(1e-12));
        CHECK(Kirchhoff::to_json(v).at("configurationStraps") ==
              json::parse(R"([{"pin":"MODE/S-CONF","kind":"ResistorToGround",)"
                          R"("resistor":{"stage":"pwr","component":"Rmode","value":13700.0}}])"));
        REQUIRE(v.switchingFrequency);
        CHECK(*v.switchingFrequency == Approx(1.0e6).epsilon(1e-9));
    }
    // On VIN (12 V, the converter input, >= V_IH,MODE 1.0 V): row 2 (tiedHigh: 2.5 MHz, forced PWM).
    {
        const auto rep = assemble(smartconfig_deck("vin"));
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.configurationStraps.size() == 1);
        CHECK(v.configurationStraps.front().kind == K::TiedHigh);
        CHECK_FALSE(v.configurationStraps.front().resistor);
        CHECK(Kirchhoff::to_json(v).at("configurationStraps") ==
              json::parse(R"([{"pin":"MODE/S-CONF","kind":"TiedHigh","resistor":null}])"));
        REQUIRE(v.switchingFrequency);
        CHECK(*v.switchingFrequency == Approx(2.5e6).epsilon(1e-9));
    }
    // On GND: row 1 (tiedLow), the only row of the two levels with auto light load, which needs the synchronous
    // switch's zero-cross limit; the record prints none, so CTAS refuses on exactly that field (row 2 would lower).
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(smartconfig_deck("gnd")); });
        CHECK(e.reason() == R::MissingDatasheetField);
        REQUIRE(e.missing().size() == 1);
        CHECK(e.missing().front() ==
              "manufacturerInfo.datasheetInfo.electrical.integratedPowerStage.switches[synchronous].currentLimits[zeroCross]");
    }
    // 13.7 kohm to VIN: not a strap the part decodes (a resistor to a rail).
    {
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(smartconfig_deck("rvin", tps62903())); });
        CHECK(e.reason() == A::UnsupportedStrap);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.MODE/S-CONF"});
    }
    // On VOUT: an output rail is not up when the part reads the pin at start-up: its level cannot be told.
    {
        const auto e = expect_error<Kirchhoff::AssemblerError>([&] { assemble(smartconfig_deck("vout", tps62903())); });
        CHECK(e.reason() == A::StrapLevelUnknown);
        CHECK(e.fields() == std::vector<std::string>{"pwr.U1.MODE/S-CONF"});
    }
    // Unwired: Open, which Table 7-1 does not list (p9: the pin must not be left floating).
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(smartconfig_deck("open")); });
        CHECK(e.reason() == R::StrapNotListed);
        REQUIRE_FALSE(e.missing().empty());
        CHECK(e.missing().front() == "context.configurationStraps[MODE/S-CONF]");
    }
}

// ---------------------------------------------------------------------------------------------- ruling 224
// Alf ruling 224: a 0 ohm resistor on a configuration pin is a direct tie, as for the mode pin. TEST INPUT circuit: the
// ruling 218 TPS62903 buck with MODE/S-CONF on its own net, joined through a 0 ohm resistor R0 to GND or to VIN.
namespace {
json smartconfig_zero_ohm_deck(const std::string& to) {
    json t = smartconfig_deck("open");
    cot_comps(t).push_back(jcomp("R0", resistor_seed(0.0)));
    cot_conns(t).push_back(jnet("mode", {{"U1", "MODE/S-CONF"}, {"R0", "1"}}));
    for (auto& c : cot_conns(t))
        if (c["name"] == to) c["endpoints"].push_back({{"component", "R0"}, {"pin", "2"}});
    return t;
}
}  // namespace

TEST_CASE("TPS62903 MODE/S-CONF through a 0 ohm resistor reads as the tie it makes", "[abt3541][abt3049][ruling224]") {
    using K = CTAS::ConfigurationStrap::Kind;
    // 0 ohm to VIN: TiedHigh, row 2 (2.5 MHz, forced PWM), as the pin on VIN itself.
    {
        const auto rep = assemble(smartconfig_zero_ohm_deck("vin"));
        REQUIRE(rep.derivedControllerValues.size() == 1);
        const auto& v = rep.derivedControllerValues.front();
        REQUIRE(v.configurationStraps.size() == 1);
        CHECK(v.configurationStraps.front().pin == "MODE/S-CONF");
        CHECK(v.configurationStraps.front().kind == K::TiedHigh);
        CHECK_FALSE(v.configurationStraps.front().resistor);
        REQUIRE(v.switchingFrequency);
        CHECK(*v.switchingFrequency == Approx(2.5e6).epsilon(1e-9));
    }
    // 0 ohm to GND: TiedLow, row 1, as the pin on GND itself: CTAS refuses on the same unprinted zero-cross limit (a
    // 0 ohm ResistorToGround would match no printed row).
    {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(smartconfig_zero_ohm_deck("gnd")); });
        CHECK(e.reason() == R::MissingDatasheetField);
        REQUIRE(e.missing().size() == 1);
        CHECK(e.missing().front() ==
              "manufacturerInfo.datasheetInfo.electrical.integratedPowerStage.switches[synchronous].currentLimits[zeroCross]");
    }
}
