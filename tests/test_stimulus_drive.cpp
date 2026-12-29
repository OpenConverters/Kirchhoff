// A pwm stimulus states its drive: onLevel / offLevel (volts) measured from a reference node
// (TAS pwmWaveform, proposal pwm-stimulus-relative-to-a-pin, approved 2026-12-02). The assembler emits the
// source from offLevel to onLevel between the gate's node and the reference node, and refuses a drive it
// cannot place with a typed AssemblerErrorReason.
#include "TasAssembler.hpp"
#include "IdealGateDrive.hpp"
#include "SasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "TwoSwitchForward.hpp"
#include "Cllc.hpp"
#include "Clllc.hpp"
#include "Acf.hpp"
#include "Llc.hpp"
#include "Src.hpp"
#include "Vienna.hpp"
#include "Pfc.hpp"
#include "Buck.hpp"
#include "InvertingBuckBoost.hpp"
#include "Cuk.hpp"
#include "Sepic.hpp"
#include "Zeta.hpp"
#include "DriveTiming.hpp"
#include "KirchhoffError.hpp"
#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <regex>
#include <array>
#include <functional>
#include <vector>
#include <string>

using json = nlohmann::json;
using Catch::Approx;

namespace {

json net(const std::string& name, std::vector<std::pair<std::string, std::string>> pins, const std::string& port = "") {
    json eps = json::array();
    for (const auto& [c, p] : pins) eps.push_back(json{{"component", c}, {"pin", p}});
    if (!port.empty()) eps.push_back(json{{"port", port}});
    return json{{"name", name}, {"endpoints", eps}};
}
json comp(const std::string& name, const json& data) { return json{{"name", name}, {"data", data}}; }
json resistor(double r) {
    json d;
    d["resistor"] = json::object();
    d["inputs"]["designRequirements"]["deviceType"] = "resistor";
    d["inputs"]["designRequirements"]["resistance"] = json{{"nominal", r}};
    return d;
}
json mosfet(const std::string& channel) {
    json d;
    d["semiconductor"]["mosfet"] = json::object();
    d["inputs"]["designRequirements"] = json{{"channel", channel}, {"deviceType", "mosfet"},
                                             {"maximumOnResistance", 0.05}, {"ratedContinuousDrainCurrent", 2.0},
                                             {"ratedDrainSourceVoltage", 60.0}, {"role", "mainSwitch"},
                                             {"onResistance", 0.01},
                                             {"gateThresholdVoltage", channel == "pChannel" ? -2.5 : 2.5}};
    return d;
}
json isc(const std::string& name, const std::string& kind, const std::string& dir,
         std::vector<std::pair<std::string, std::string>> eps) {
    json e = json::array();
    for (const auto& [s, p] : eps) e.push_back(json{{"stage", s}, {"port", p}});
    json c{{"name", name}, {"kind", kind}, {"endpoints", e}};
    if (!dir.empty()) c["direction"] = dir;
    return c;
}

// 12 V in, one stage "pwr" (ports VIN, VOUT, GND, plus GATE when the gate is exposed), a 100 ohm load (5 V, 0.25 W).
json deck_doc(const json& comps, const json& conns, bool gatePort, const json& stimulus) {
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", 12.0}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "unregulated"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", 12.0}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"power", 0.25}}})}}});
    json ports = json::array({json{{"name", "VIN"}}, json{{"name", "VOUT"}}, json{{"name", "GND"}}});
    if (gatePort) ports.push_back(json{{"name", "GATE"}});
    json stage{{"name", "pwr"}, {"role", "switchingCell"},
               {"circuit", json{{"name", "pwr-brick"}, {"ports", ports}, {"components", comps}, {"connections", conns}}},
               {"inputPort", json{{"port", "VIN"}, {"type", "dcBus"}}},
               {"outputPort", json{{"port", "VOUT"}, {"type", "dcOutput"}}}};
    tas["topology"]["stages"] = json::array({stage});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {{"pwr", "VIN"}}), isc("Vout", "externalPort", "output", {{"pwr", "VOUT"}}),
        isc("GND", "externalPort", "bidirectional", {{"pwr", "GND"}})});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 2e-4}, {"maximumTimeStep", 5e-8}}});
    tas["simulation"]["stimulus"] = json::array({stimulus});
    return tas;
}

json pwm(double on, double off, const json& reference, double duty = 0.5) {
    return json{{"stage", "pwr"}, {"component", "Q1"}, {"signal", "gate"},
                {"waveform", json{{"type", "pwm"}, {"frequency", 100e3}, {"dutyCycle", duty},
                                  {"onLevel", on}, {"offLevel", off}, {"reference", reference}}}};
}

// Low-side N-channel: VIN -> R2 1 kohm -> VOUT -> Q1 drain, Q1 source on GND, gate on the GATE port.
json lowside_comps() { return json::array({comp("Q1", mosfet("nChannel")), comp("R2", resistor(1e3))}); }
json lowside_conns() {
    return json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                        net("gnd", {{"Q1", "source"}}, "GND"), net("g", {{"Q1", "gate"}}, "GATE")});
}
// High-side P-channel, the PMP7207 arrangement: VIN -> R1 0.1 ohm shunt -> Q1 source (net N_Q1_1, no port),
// Q1 drain on VOUT; the gate net "g" is on no port either.
json pfet_comps() { return json::array({comp("Q1", mosfet("pChannel")), comp("R1", resistor(0.1))}); }
json pfet_conns() {
    return json::array({net("vin", {{"R1", "1"}}, "VIN"), net("N_Q1_1", {{"R1", "2"}, {"Q1", "source"}}),
                        net("vout", {{"Q1", "drain"}}, "VOUT"), net("g", {{"Q1", "gate"}}), net("gnd", {}, "GND")});
}

// High-side N-channel (a buck's upper switch): VIN -> R1 0.1 ohm -> Q1 drain; Q1 source on VOUT (the 100 ohm
// load). With gatePort the gate net is also on the GATE port, so a ground reference can reach it.
json nfet_hs_comps() { return json::array({comp("Q1", mosfet("nChannel")), comp("R1", resistor(0.1))}); }
json nfet_hs_conns(bool gatePort) {
    return json::array({net("vin", {{"R1", "1"}}, "VIN"), net("N_Q1_1", {{"R1", "2"}, {"Q1", "drain"}}),
                        net("vout", {{"Q1", "source"}}, "VOUT"), net("g", {{"Q1", "gate"}}, gatePort ? "GATE" : ""),
                        net("gnd", {}, "GND")});
}

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);

std::string deck_of(const json& doc) { return Kirchhoff::tas_to_ngspice(doc, kReq); }

// The text of the "pwr" subcircuit (between its .subckt and .ends lines).
std::string pwr_subckt(const std::string& deck) {
    const auto a = deck.find(".subckt pwr ");
    const auto b = deck.find("\n.ends pwr", a);
    REQUIRE(a != std::string::npos);
    REQUIRE(b != std::string::npos);
    return deck.substr(a, b + 1 - a);   // keeps the newline that ends its last card
}

Kirchhoff::NgspiceRunResult run(const std::string& deck) {
    auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(deck << "\nngspice: " << r.error);
    REQUIRE(r.success);
    return r;
}
double avg(const Kirchhoff::NgspiceRunResult& r, const std::string& v) {
    const auto x = r.average(v, 1e-4, 2e-4);
    INFO("vector " << v);
    REQUIRE(x.has_value());
    return *x;
}
// Time-average of V(a) - V(b) over the last half of the run.
double avg_diff(const Kirchhoff::NgspiceRunResult& r, const std::string& a, const std::string& b) {
    return avg(r, a) - avg(r, b);
}

Kirchhoff::AssemblerError refusal(const json& doc) {
    try { deck_of(doc); } catch (const Kirchhoff::AssemblerError& e) { return e; }
    FAIL("expected an AssemblerError");
    throw std::logic_error("unreachable");
}

}  // namespace

TEST_CASE("Stimulus drive: a ground reference emits the stated levels from node 0", "[stimulus][drive]") {
    const std::string deck = deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, json{{"kind", "ground"}})));
    INFO(deck);
    // Byte-for-byte the line every builder-made deck carried before the levels became explicit.
    CHECK(deck.find("\nVstim_pwr_Q1 pwr__GATE 0 PULSE(0 5 0 1n 1n 5e-06 1e-05)\n") != std::string::npos);
    const auto r = run(deck);
    CHECK(avg(r, "pwr__gate") == Approx(2.5).margin(0.05));
    // The low-side switch conducts half the time: VOUT averages about half of the 100 ohm / 1 kohm divider's 1.09 V.
    CHECK(avg(r, "vout") == Approx(0.5 * 12.0 * 100.0 / 1100.0).margin(0.05));
}

TEST_CASE("Stimulus drive: a bipolar drive emits off -> on (18 / -5 V)", "[stimulus][drive]") {
    const std::string deck = deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(18.0, -5.0, json{{"kind", "ground"}})));
    CHECK(deck.find("\nVstim_pwr_Q1 pwr__GATE 0 PULSE(-5 18 0 1n 1n 5e-06 1e-05)\n") != std::string::npos);
    CHECK(avg(run(deck), "pwr__gate") == Approx(6.5).margin(0.05));
}

TEST_CASE("Stimulus drive: duty 1 / 0 hold the on / off level as DC", "[stimulus][drive]") {
    CHECK(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(-8.0, 0.0, json{{"kind", "ground"}}, 1.0)))
              .find("\nVstim_pwr_Q1 pwr__GATE 0 DC -8\n") != std::string::npos);
    CHECK(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(-8.0, 1.5, json{{"kind", "ground"}}, 0.0)))
              .find("\nVstim_pwr_Q1 pwr__GATE 0 DC 1.5\n") != std::string::npos);
}

TEST_CASE("Stimulus drive: a top-level node reference is the source's negative terminal", "[stimulus][drive]") {
    const std::string deck = deck_of(deck_doc(lowside_comps(), lowside_conns(), true,
                                              pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "Vin"}})));
    INFO(deck);
    CHECK(deck.find("\nVstim_pwr_Q1 pwr__GATE Vin PULSE(0 -8 0 1n 1n 5e-06 1e-05)\n") != std::string::npos);
    // 12 V + (0 / -8 V at D = 0.5) -> 8 V average.
    CHECK(avg_diff(run(deck), "pwr__gate", "vin") == Approx(-4.0).margin(0.05));
}

TEST_CASE("Stimulus drive: a componentPin reference is emitted inside the stage, between the two nets",
          "[stimulus][drive][pchannel]") {
    const json doc = deck_doc(pfet_comps(), pfet_conns(), false,
                              pwm(-8.0, 0.0, json{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "source"}}));
    const std::string deck = deck_of(doc);
    INFO(deck);
    // Neither the gate net nor Q1's source net is a stage port: the source lives in the subcircuit.
    CHECK(pwr_subckt(deck).find("\nVstim_pwr_Q1 g N_Q1_1 PULSE(0 -8 0 1n 1n 5e-06 1e-05)\n") != std::string::npos);
    CHECK(deck.find("\nVstim_pwr_Q1", deck.find("\n.ends pwr")) == std::string::npos);   // and only there
    const auto r = run(deck);
    // V_GS of the P-FET: 0 V off, -8 V on, D = 0.5 -> -4 V average, with the source riding at ~12 V.
    CHECK(avg_diff(r, "xpwr.g", "xpwr.n_q1_1") == Approx(-4.0).margin(0.05));
}

TEST_CASE("Stimulus drive: a '<stage>.<net>' node reference is emitted inside that stage", "[stimulus][drive]") {
    const std::string deck = deck_of(deck_doc(pfet_comps(), pfet_conns(), false,
                                              pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "pwr.N_Q1_1"}})));
    INFO(deck);
    CHECK(pwr_subckt(deck).find("\nVstim_pwr_Q1 g N_Q1_1 PULSE(0 -8 0 1n 1n 5e-06 1e-05)\n") != std::string::npos);
    // A net exposed on a port is named by the port inside the subcircuit.
    const std::string onPort = deck_of(deck_doc(pfet_comps(), pfet_conns(), false,
                                                pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "pwr.vin"}})));
    CHECK(pwr_subckt(onPort).find("\nVstim_pwr_Q1 g VIN PULSE(0 -8 ") != std::string::npos);
}

TEST_CASE("Stimulus drive: a P-channel FET driven -8 V from its source switches", "[stimulus][drive][pchannel][switching]") {
    // PMP7207's arrangement. On (V_GS = -8 V) Q1 connects VIN to the 100 ohm load: VOUT ~ 12 V; off: VOUT ~ 0 V.
    // At D = 0.5 VOUT must average about 6 V; a switch that never opens would hold it at ~12 V.
    const std::string deck = deck_of(deck_doc(pfet_comps(), pfet_conns(), false,
                                              pwm(-8.0, 0.0, json{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "source"}})));
    INFO(deck);
    const auto r = run(deck);
    const double vout = avg(r, "vout");
    INFO("Vout average = " << vout);
    CHECK(vout == Approx(6.0).margin(0.5));
}

TEST_CASE("Stimulus drive: typed refusals", "[stimulus][drive][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    const json ground{{"kind", "ground"}};
    SECTION("a missing level or reference is MissingField naming it") {
        for (const char* f : {"onLevel", "offLevel", "reference"}) {
            json s = pwm(5.0, 0.0, ground);
            s["waveform"].erase(f);
            const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true, s));
            CHECK(e.reason() == R::MissingField);
            CHECK(e.fields() == std::vector<std::string>{std::string("simulation.stimulus[0].waveform.") + f});
        }
    }
    SECTION("onLevel == offLevel is InvalidStimulus") {
        CHECK(refusal(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 5.0, ground))).reason() == R::InvalidStimulus);
    }
    SECTION("an unknown reference kind is UnsupportedStimulus") {
        CHECK(refusal(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, json{{"kind", "supply"}})))
                  .reason() == R::UnsupportedStimulus);
    }
    SECTION("a '<stage>.<net>' of another stage is UnsupportedStimulus") {
        CHECK(refusal(deck_doc(pfet_comps(), pfet_conns(), false, pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "ctl.x"}})))
                  .reason() == R::UnsupportedStimulus);
    }
    SECTION("a componentPin no connection wires is StimulusReferenceNotFound") {
        const auto e = refusal(deck_doc(pfet_comps(), pfet_conns(), false,
                                        pwm(-8.0, 0.0, json{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "S"}})));
        CHECK(e.reason() == R::StimulusReferenceNotFound);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].waveform.reference"});
        CHECK(refusal(deck_doc(pfet_comps(), pfet_conns(), false,
                               pwm(-8.0, 0.0, json{{"kind", "componentPin"}, {"component", "Q9"}, {"pin", "source"}})))
                  .reason() == R::StimulusReferenceNotFound);
    }
    SECTION("a node naming nothing is StimulusReferenceNotFound") {
        CHECK(refusal(deck_doc(lowside_comps(), lowside_conns(), true, pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "nowhere"}})))
                  .reason() == R::StimulusReferenceNotFound);
        CHECK(refusal(deck_doc(pfet_comps(), pfet_conns(), false, pwm(-8.0, 0.0, json{{"kind", "node"}, {"node", "pwr.nowhere"}})))
                  .reason() == R::StimulusReferenceNotFound);
    }
    SECTION("a top-level reference with the gate on no stage port is PinNotExposed") {
        const auto e = refusal(deck_doc(pfet_comps(), pfet_conns(), false, pwm(-8.0, 0.0, ground)));
        CHECK(e.reason() == R::PinNotExposed);
        CHECK(e.fields() == std::vector<std::string>{"pwr.Q1.gate"});
    }
}

// The switch is controlled by V(gate) - V(source) with its channel's polarity (CIAS, Alf 2026-12-02). Duty 1 holds
// the on level, duty 0 the off level, so each case is one steady state.
TEST_CASE("Stimulus drive: N and P switches turn on and off on their gate-to-source voltage",
          "[stimulus][drive][channel][switching]") {
    const json fromSource{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "source"}};
    const json ground{{"kind", "ground"}};
    const double divider = 12.0 * 100.0 / 1100.0;   // low-side: VIN -> 1 kohm -> VOUT, 100 ohm load
    SECTION("low-side nChannel, 5 V from ground (its source): on pulls VOUT to 0, off leaves the divider") {
        CHECK(avg(run(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, ground, 1.0)))), "vout")
              == Approx(0.0).margin(0.01));
        CHECK(avg(run(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, ground, 0.0)))), "vout")
              == Approx(divider).margin(0.01));
    }
    SECTION("high-side nChannel, 5 V from its source: on passes VIN, off blocks it") {
        CHECK(avg(run(deck_of(deck_doc(nfet_hs_comps(), nfet_hs_conns(false), false, pwm(5.0, 0.0, fromSource, 1.0)))),
                  "vout") == Approx(12.0 * 100.0 / 100.11).margin(0.02));
        CHECK(avg(run(deck_of(deck_doc(nfet_hs_comps(), nfet_hs_conns(false), false, pwm(5.0, 0.0, fromSource, 0.0)))),
                  "vout") == Approx(0.0).margin(0.01));
    }
    SECTION("high-side nChannel: the switch's control is its gate-to-source voltage, not gate-to-ground") {
        // (Not simulated: an ideal switch held at V_G = 5 V from ground with its source on the load is a source
        // follower that chatters around Vt and does not converge.)
        const std::string deck =
            deck_of(deck_doc(nfet_hs_comps(), nfet_hs_conns(true), true, pwm(5.0, 0.0, ground, 1.0)));
        INFO(deck);
        CHECK(pwr_subckt(deck).find("\nSQ1 N_Q1_1 VOUT GATE VOUT SW_Q1\n") != std::string::npos);
    }
    SECTION("high-side pChannel, -8 V from its source: on passes VIN, 0 V blocks it") {
        CHECK(avg(run(deck_of(deck_doc(pfet_comps(), pfet_conns(), false, pwm(-8.0, 0.0, fromSource, 1.0)))), "vout")
              == Approx(12.0 * 100.0 / 100.11).margin(0.02));
        CHECK(avg(run(deck_of(deck_doc(pfet_comps(), pfet_conns(), false, pwm(-8.0, 0.0, fromSource, 0.0)))), "vout")
              == Approx(0.0).margin(0.01));
    }
}

TEST_CASE("Stimulus drive: a mosfet that states no channel is refused (typed, no default)", "[stimulus][drive][channel]") {
    json q = mosfet("nChannel");
    q["inputs"]["designRequirements"].erase("channel");
    const json doc = deck_doc(json::array({comp("Q1", q), comp("R2", resistor(1e3))}), lowside_conns(), true,
                              pwm(5.0, 0.0, json{{"kind", "ground"}}));
    bool threw = false;
    try { deck_of(doc); }
    catch (const SAS::SasConversionError& e) {
        threw = true;
        CHECK(e.reason() == SAS::SasErrorReason::MissingField);
    }
    CHECK(threw);
}

// The builders' drive (IdealGateDrive.hpp): a switch whose source is the deck's ground keeps the ground reference;
// any other switch is driven from its own source pin. Levels are untouched.
TEST_CASE("Stimulus drive: builder drives are referenced to the switch's source unless it is ground",
          "[stimulus][drive][builders]") {
    json low = deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, json{{"kind", "ground"}}));
    Kirchhoff::reference_ideal_gate_drives(low);
    CHECK(low["simulation"]["stimulus"][0]["waveform"]["reference"] == json{{"kind", "ground"}});
    json high = deck_doc(nfet_hs_comps(), nfet_hs_conns(true), true, pwm(5.0, 0.0, json{{"kind", "ground"}}));
    Kirchhoff::reference_ideal_gate_drives(high);
    const json& wf = high["simulation"]["stimulus"][0]["waveform"];
    CHECK(wf["reference"] == json{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "source"}});
    CHECK(wf["onLevel"] == 5.0);
    CHECK(wf["offLevel"] == 0.0);
}

// One stimulus per switch (Alf 2026-12-03): a switch is controlled by its gate-to-source voltage, so a pwm stimulus
// drives ONE switch's gate. Every builder whose gate nets used to join switches with different sources (two-switch
// forward Q1/Q2, CLLC/CLLLC bridge diagonals, ACF primary + synchronous rectifiers) must give each stimulus-driven
// switch its own gate net, with one stimulus each.
namespace {
// For each pwm stimulus: the gate pins that share its switch's gate net (the switch itself included).
std::vector<std::pair<std::string, size_t>> gates_on_stimulus_nets(const json& tas) {
    std::vector<std::pair<std::string, size_t>> out;
    for (const json& st : tas.at("simulation").at("stimulus")) {
        if (st.at("waveform").at("type") != "pwm") continue;
        const std::string stage = st.at("stage"), comp = st.at("component");
        const json* brick = nullptr;
        for (const json& s : tas.at("topology").at("stages"))
            if (s.at("name") == stage) brick = &s.at("circuit");
        REQUIRE(brick != nullptr);
        size_t gates = 0; bool found = false;
        for (const json& n : brick->at("connections")) {
            bool mine = false; size_t g = 0;
            for (const json& e : n.at("endpoints")) {
                if (!e.contains("component") || e.at("pin") != "gate") continue;
                ++g;
                if (e.at("component") == comp) mine = true;
            }
            if (mine) { found = true; gates = g; }
        }
        REQUIRE(found);
        out.emplace_back(stage + "." + comp, gates);
    }
    return out;
}
json multi_out_inputs() {
    return json::parse(R"({"designRequirements": {"efficiency": 1.0, "inputType": "dc",
        "inputVoltage": {"minimum": 38, "nominal": 40, "maximum": 42}, "switchingFrequency": {"nominal": 100000},
        "outputs": [{"name": "out", "voltage": {"nominal": 5}, "regulation": "voltage"},
                    {"name": "aux", "voltage": {"nominal": 12}, "regulation": "voltage"}]},
        "operatingPoints": [{"name": "f", "inputVoltage": 40, "ambientTemperature": 25,
                             "outputs": [{"name": "out", "power": 25}, {"name": "aux", "power": 12}]}]})");
}
json resonant_inputs(const char* direction) {
    json j = json::parse(R"({"designRequirements": {"efficiency": 0.9, "inputType": "dc",
        "inputVoltage": {"minimum": 380, "nominal": 400, "maximum": 420}, "switchingFrequency": {"nominal": 200000},
        "isolationVoltage": 3000, "outputs": [{"name": "o", "voltage": {"nominal": 48}, "regulation": "voltage"}]},
        "operatingPoints": [{"name": "f", "inputVoltage": 400, "ambientTemperature": 25,
                             "outputs": [{"name": "o", "power": 1000}]}]})");
    j["config"]["powerFlowDirection"] = direction;
    return j;
}
json full_bridge_inputs() {
    return json::parse(R"({"designRequirements": {"efficiency": 0.95, "inputType": "dc",
        "inputVoltage": {"minimum": 380, "nominal": 400, "maximum": 420}, "switchingFrequency": {"nominal": 100000},
        "outputs": [{"name": "out", "voltage": {"nominal": 12}, "regulation": "voltage"}]},
        "operatingPoints": [{"name": "f", "inputVoltage": 400, "outputs": [{"name": "out", "power": 500}]}],
        "config": {"bridgeType": "fullBridge"}})");
}
} // namespace

TEST_CASE("Stimulus drive: every stimulus-driven builder switch has its own gate net", "[stimulus][drive][builders][per-switch]") {
    auto check = [](const char* label, const json& tas, size_t expectStimuli) {
        INFO(label);
        const auto nets = gates_on_stimulus_nets(tas);
        CHECK(nets.size() == expectStimuli);
        for (const auto& [sw, gates] : nets) { INFO(sw); CHECK(gates == 1); }
    };
    check("two-switch forward, 2 outputs",
          Kirchhoff::build_two_switch_forward_tas(Kirchhoff::design_two_switch_forward(multi_out_inputs())), 2);
    check("acf, 2 outputs", Kirchhoff::build_acf_tas(Kirchhoff::design_acf(multi_out_inputs())), 6);
    check("cllc forward", Kirchhoff::build_cllc_tas(Kirchhoff::design_cllc(resonant_inputs("forward"))), 4);
    check("cllc reverse", Kirchhoff::build_cllc_tas(Kirchhoff::design_cllc(resonant_inputs("reverse"))), 8);
    check("clllc forward", Kirchhoff::build_clllc_tas(Kirchhoff::design_clllc(resonant_inputs("forward"))), 4);
    check("clllc reverse", Kirchhoff::build_clllc_tas(Kirchhoff::design_clllc(resonant_inputs("reverse"))), 8);
    check("llc full bridge", Kirchhoff::build_llc_tas(Kirchhoff::design_llc(full_bridge_inputs())), 4);
    check("src full bridge", Kirchhoff::build_src_tas(Kirchhoff::design_src(full_bridge_inputs())), 4);
}

// A floating-source switch whose gate signal comes from a CONTROL STAGE (ground-referenced) takes it through an
// explicit ideal isolated gate driver: a PEAS behavioral 'controlled' unity-gain VCVS, emitted as a native E
// between the switch's gate and source, controlled by the control signal and its ground (Alf 2026-12-03).
TEST_CASE("Stimulus drive: a control-stage-driven floating-source switch has an ideal isolated gate driver",
          "[stimulus][drive][builders][isolated-driver]") {
    auto check = [](const char* label, const json& tas, const std::string& stage,
                    const std::vector<std::array<std::string, 4>>& expect /* switch, source net, ctl net, ref net */) {
        INFO(label);
        const json* brick = nullptr;
        for (const auto& s : tas.at("topology").at("stages")) if (s.at("name") == stage) brick = &s.at("circuit");
        REQUIRE(brick != nullptr);
        size_t drivers = 0;
        for (const auto& c : brick->at("components"))
            if (c.at("data").is_object() && c.at("data").contains("behavioral")) ++drivers;
        CHECK(drivers == expect.size());
        const std::string deck = deck_of(tas);
        for (const auto& [sw, src, ctl, ref] : expect) {
            INFO(sw);
            bool found = false;
            for (const auto& c : brick->at("components"))
                if (c.at("name") == "GD" + sw) {
                    found = true;
                    CHECK(c.at("data").at("behavioral").at("nature") == "controlled");
                    CHECK(c.at("data").at("behavioral").at("output").at("expression") == "(1)*v(in,inReference)");
                }
            CHECK(found);
            CHECK(deck.find("EGD" + sw + " gate_" + sw + " " + src + " " + ctl + " " + ref + " 1") != std::string::npos);
        }
    };
    check("cllc forward", Kirchhoff::build_cllc_tas(Kirchhoff::design_cllc(resonant_inputs("forward"))), "cllcCell",
          {{"Qa", "senseM", "g3", "sgnd"}, {"Qc", "node_d", "g4", "sgnd"}});
    check("clllc forward", Kirchhoff::build_clllc_tas(Kirchhoff::design_clllc(resonant_inputs("forward"))), "clllcPower",
          {{"QE", "senseM", "g3", "sgnd"}, {"QG", "node_d", "g4", "sgnd"}});
    // Reverse, the secondary bridge is stimulus-driven: no driver.
    check("cllc reverse", Kirchhoff::build_cllc_tas(Kirchhoff::design_cllc(resonant_inputs("reverse"))), "cllcCell", {});
    // Vienna: each phase's common-source pair (SW<p>, SQ<p>) floats on cs<p>; the control's g<p> is measured from
    // the midpoint (net mid, on the brick's gnd port, which names it in the deck).
    json vi;
    vi["designRequirements"]["efficiency"] = 1.0;
    vi["designRequirements"]["inputType"] = "acThreePhase";
    vi["designRequirements"]["inputVoltage"]["nominal"] = 230.0;
    vi["designRequirements"]["lineFrequency"]["nominal"] = 50.0;
    vi["designRequirements"]["switchingFrequency"]["nominal"] = 20e3;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = 800.0; vi["designRequirements"]["outputs"] = json::array({o}); }
    { json op; op["inputVoltage"] = 230.0; json o; o["power"] = 5000.0; op["outputs"] = json::array({o});
      vi["operatingPoints"] = json::array({op}); }
    check("vienna", Kirchhoff::build_vienna_tas(Kirchhoff::design_vienna(vi)), "viennaPower",
          {{"SWa", "csa", "ga", "gnd"}, {"SQa", "csa", "ga", "gnd"},
           {"SWb", "csb", "gb", "gnd"}, {"SQb", "csb", "gb", "gnd"},
           {"SWc", "csc", "gc", "gnd"}, {"SQc", "csc", "gc", "gnd"}});
    // Totem-pole PFC: the high-side Q1 floats on swNode and takes the control's gHi (measured from ground) through a
    // driver; the low-side Q2 (source on ground) is driven directly.
    json tp;
    tp["designRequirements"]["efficiency"] = 1.0;
    tp["designRequirements"]["inputType"] = "acSinglePhase";
    tp["designRequirements"]["inputVoltage"]["nominal"] = 120.0;
    tp["designRequirements"]["lineFrequency"]["nominal"] = 400.0;
    tp["designRequirements"]["switchingFrequency"]["nominal"] = 20e3;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = 400.0; tp["designRequirements"]["outputs"] = json::array({o}); }
    { json op; op["inputVoltage"] = 120.0; json o; o["power"] = 300.0; op["outputs"] = json::array({o});
      tp["operatingPoints"] = json::array({op}); }
    tp["config"]["topologyVariant"] = "totemPole";
    check("totem-pole pfc", Kirchhoff::build_pfc_tas(Kirchhoff::design_pfc(tp)), "pfcPower",
          {{"Q1", "swNode", "gHi", "gnd"}});
}

// ---------------------------------------------------------------------------------------------------------------
// Ruling 167 of ABT #3049: a node stimulus (TAS nodeStimulus draft: signal "voltage", target net | componentPin,
// waveform constant {value, reference}) is a DC source between its target and its reference, inside the target's
// stage subcircuit. Every stimulus form the emitter cannot lower is refused (it used to be skipped silently).
namespace {

// The low-side fixture held OFF (pwm duty 0 -> DC 0 V gate) plus R3 1 kohm from VOUT to an open pin R3.2 (no
// connection wires it, like PMP21112's R13.2 once its single-pin test point is dropped). With R3.2 open, VOUT is
// the 1 kohm / 100 ohm divider of 12 V: 1.0909 V.
json open_pin_comps() {
    return json::array({comp("Q1", mosfet("nChannel")), comp("R2", resistor(1e3)), comp("R3", resistor(1e3))});
}
json open_pin_conns() {
    return json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}, {"R3", "1"}}, "VOUT"),
                        net("gnd", {{"Q1", "source"}}, "GND"), net("g", {{"Q1", "gate"}}, "GATE")});
}
// R3 from VOUT to net "fb", R4 1 kohm from "fb" to ground.
json fb_comps() {
    return json::array({comp("Q1", mosfet("nChannel")), comp("R2", resistor(1e3)), comp("R3", resistor(1e3)),
                        comp("R4", resistor(1e3))});
}
json fb_conns() {
    return json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}, {"R3", "1"}}, "VOUT"),
                        net("fb", {{"R3", "2"}, {"R4", "1"}}), net("gnd", {{"Q1", "source"}, {"R4", "2"}}, "GND"),
                        net("g", {{"Q1", "gate"}}, "GATE")});
}
json node_stim(const json& target, double value, const json& reference) {
    return json{{"stage", "pwr"}, {"signal", "voltage"}, {"target", target},
                {"waveform", json{{"type", "constant"}, {"value", value}, {"reference", reference}}}};
}
json pin_target(const std::string& c, const std::string& p) {
    return json{{"kind", "componentPin"}, {"component", c}, {"pin", p}};
}
json with_node_stim(const json& comps, const json& conns, const json& st) {
    json doc = deck_doc(comps, conns, true, pwm(5.0, 0.0, json{{"kind", "ground"}}, 0.0));
    doc["simulation"]["stimulus"].push_back(st);
    return doc;
}
const json kGround{{"kind", "ground"}};

}  // namespace

TEST_CASE("Node stimulus: a constant voltage on an open component pin is a DC source from ground", "[stimulus][node]") {
    const std::string deck = deck_of(with_node_stim(open_pin_comps(), open_pin_conns(), node_stim(pin_target("R3", "2"), 0.33, kGround)));
    const std::string sub = pwr_subckt(deck);
    INFO(sub);
    // The source sits on the open pin's own node (the one R3's card uses), referenced to node 0.
    CHECK(sub.find("\nVnode_R3_2 nfloat_R3_2 0 DC 0.33\n") != std::string::npos);
    CHECK(std::regex_search(sub, std::regex("\nRR3 [^ ]+ nfloat_R3_2 ")));
    const auto r = run(deck);
    CHECK(avg(r, "xpwr.nfloat_r3_2") == Approx(0.33).margin(1e-6));
    // VOUT: (12 - V)/1k = V/100 + (V - 0.33)/1k  ->  V = 12.33 / 12 = 1.0275 V (1.0909 V with the pin open).
    CHECK(avg(r, "vout") == Approx(12.33 / 12.0).margin(1e-3));
}

TEST_CASE("Node stimulus: a net target referenced to a component pin of its stage", "[stimulus][node]") {
    const std::string deck = deck_of(with_node_stim(fb_comps(), fb_conns(),
                                                    node_stim(json{{"kind", "net"}, {"net", "fb"}}, 0.5, pin_target("Q1", "source"))));
    const std::string sub = pwr_subckt(deck);
    INFO(sub);
    CHECK(std::regex_search(sub, std::regex("\nVnode_fb fb [^ ]+ DC 0\\.5\n")));
    const auto r = run(deck);
    CHECK(avg(r, "xpwr.fb") == Approx(0.5).margin(1e-6));
    // VOUT: (12 - V)/1k = V/100 + (V - 0.5)/1k  ->  V = 12.5 / 12 = 1.0417 V.
    CHECK(avg(r, "vout") == Approx(12.5 / 12.0).margin(1e-3));
}

TEST_CASE("Node stimulus: a node stimulus does not count as a pwm stimulus", "[stimulus][node]") {
    // The only pwm drive is the one on Q1: the deck's timescale is its 100 kHz, nothing comes from the node source.
    const std::string deck = deck_of(with_node_stim(open_pin_comps(), open_pin_conns(), node_stim(pin_target("R3", "2"), 0.33, kGround)));
    CHECK(deck.find("Vstim_pwr_Q1 pwr__GATE 0 DC 0\n") != std::string::npos);
}

TEST_CASE("Stimulus: forms the emitter does not lower are refused, never skipped", "[stimulus][node][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    SECTION("a constant drive on a switch is UnsupportedStimulus naming its waveform type") {
        json st{{"stage", "pwr"}, {"component", "Q1"}, {"signal", "gate"}, {"waveform", json{{"type", "constant"}, {"value", 1}}}};
        const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true, st));
        CHECK(e.reason() == R::UnsupportedStimulus);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].waveform.type"});
    }
    SECTION("a pwmSchedule drive on a switch is UnsupportedStimulus") {
        json st{{"stage", "pwr"}, {"component", "Q1"}, {"signal", "gate"}, {"waveform", json{{"type", "pwmSchedule"}}}};
        const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true, st));
        CHECK(e.reason() == R::UnsupportedStimulus);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].waveform.type"});
    }
    SECTION("an event drive on a switch is UnsupportedStimulus") {
        json st{{"stage", "pwr"}, {"component", "Q1"}, {"signal", "gate"}, {"waveform", json{{"type", "event"}}}};
        const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true, st));
        CHECK(e.reason() == R::UnsupportedStimulus);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].waveform.type"});
    }
    SECTION("a drive limited to some operating points is UnsupportedStimulus") {
        json st = pwm(5.0, 0.0, kGround);
        CHECK_NOTHROW(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, st)));
        st["operatingPoints"] = json::array({"full_load"});
        const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true, st));
        CHECK(e.reason() == R::UnsupportedStimulus);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].operatingPoints"});
    }
    SECTION("a pwm waveform on a node stimulus is UnsupportedStimulus") {
        json st = node_stim(pin_target("R3", "2"), 0.33, kGround);
        st["waveform"] = pwm(5.0, 0.0, kGround).at("waveform");
        const auto e = refusal(with_node_stim(open_pin_comps(), open_pin_conns(), st));
        CHECK(e.reason() == R::UnsupportedStimulus);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[1].waveform.type"});
    }
    SECTION("a node stimulus with no reference is MissingField") {
        json st = node_stim(pin_target("R3", "2"), 0.33, kGround);
        st["waveform"].erase("reference");
        const auto e = refusal(with_node_stim(open_pin_comps(), open_pin_conns(), st));
        CHECK(e.reason() == R::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[1].waveform.reference"});
    }
    SECTION("a top-level node reference is UnsupportedStimulus") {
        const auto e = refusal(with_node_stim(open_pin_comps(), open_pin_conns(),
                                              node_stim(pin_target("R3", "2"), 0.33, json{{"kind", "node"}, {"node", "GND"}})));
        CHECK(e.reason() == R::UnsupportedStimulus);
    }
    SECTION("an unknown net is StimulusTargetNotFound") {
        const auto e = refusal(with_node_stim(fb_comps(), fb_conns(), node_stim(json{{"kind", "net"}, {"net", "nowhere"}}, 0.5, kGround)));
        CHECK(e.reason() == R::StimulusTargetNotFound);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[1].target"});
    }
    SECTION("a pin no connection wires and no card uses is StimulusTargetNotFound") {
        const auto e = refusal(with_node_stim(open_pin_comps(), open_pin_conns(), node_stim(pin_target("R3", "7"), 0.33, kGround)));
        CHECK(e.reason() == R::StimulusTargetNotFound);
    }
    SECTION("a target in another stage is StimulusTargetNotFound") {
        json st = node_stim(pin_target("R3", "2"), 0.33, kGround);
        st["stage"] = "nowhere";
        const auto e = refusal(with_node_stim(open_pin_comps(), open_pin_conns(), st));
        CHECK(e.reason() == R::StimulusTargetNotFound);
    }
}

// TAS pwmWaveform.deadTime (Shannon WP0 B6): the delay before the turn-on edge, taken out of the commanded on-time.
// The edge into onLevel moves later by deadTime and the on-time shortens by it; the period and levels are unchanged.
namespace {
json with_dead_time(json s, double deadTime, double phaseDeg = 0.0) {
    s["waveform"]["deadTime"] = deadTime;
    if (phaseDeg != 0.0) s["waveform"]["phase"] = phaseDeg;
    return s;
}
// TD and TON of the one Vstim_pwr_Q1 PULSE card of a deck.
std::pair<double, double> pulse_td_ton(const std::string& deck) {
    static const std::regex card(R"(\nVstim_pwr_Q1 \S+ \S+ PULSE\(\S+ \S+ (\S+) 1n 1n (\S+) (\S+)\)\n)");
    std::smatch m;
    INFO(deck);
    REQUIRE(std::regex_search(deck, m, card));
    return {std::stod(m[1].str()), std::stod(m[2].str())};
}
}  // namespace

TEST_CASE("Stimulus drive: a stated deadTime delays the turn-on edge and shortens the on-time",
          "[stimulus][drive][deadtime]") {
    const json fromSource{{"kind", "componentPin"}, {"component", "Q1"}, {"pin", "source"}};
    const json ground{{"kind", "ground"}};
    SECTION("an active-low drive referenced to a floating pin: TD = deadTime, TON = D*T - deadTime") {
        const std::string deck =
            deck_of(deck_doc(pfet_comps(), pfet_conns(), false, with_dead_time(pwm(-8.0, 0.0, fromSource), 200e-9)));
        INFO(deck);
        CHECK(pwr_subckt(deck).find("\nVstim_pwr_Q1 g N_Q1_1 PULSE(0 -8 2e-07 1n 1n 4.8e-06 1e-05)\n")
              != std::string::npos);
        // V_GS averages -8 V over the shortened on-time: -8 * (0.5 - 0.02) = -3.84 V (without the dead time -4 V).
        CHECK(avg_diff(run(deck), "xpwr.g", "xpwr.n_q1_1") == Approx(-8.0 * 0.48).margin(0.03));
    }
    SECTION("deadTime 0 is the card of a drive that states none") {
        CHECK(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground), 0.0)))
              == deck_of(deck_doc(lowside_comps(), lowside_conns(), true, pwm(5.0, 0.0, ground))));
    }
    SECTION("a phase adds to it: 180 degrees + 200 ns starts the edge at 5.2 us") {
        const auto [td, ton] = pulse_td_ton(
            deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground), 200e-9, 180.0))));
        CHECK(td == Approx(5.2e-6).epsilon(1e-9));
        CHECK(ton == Approx(4.8e-6).epsilon(1e-9));
    }
    SECTION("the delay wraps into one period: 350 degrees + 2 us starts the edge at 1.722 us") {
        const auto [td, ton] = pulse_td_ton(
            deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground), 2e-6, 350.0))));
        CHECK(td == Approx(350.0 / 360.0 * 1e-5 + 2e-6 - 1e-5).epsilon(1e-9));
        CHECK(ton == Approx(3e-6).epsilon(1e-9));
    }
    SECTION("a phase of -deadTime/T*360 cancels it: the edge sits at 0, not at the end of the first period") {
        // The main switch of a complementary pair as the builders write it: duty D + t_d/T, phase -t_d/T*360.
        const double td0 = 300e-9, T = 1e-5;
        const auto [td, ton] = pulse_td_ton(deck_of(deck_doc(
            lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground, 0.4 + td0 / T), td0, -td0 / T * 360.0))));
        CHECK(td == Approx(0.0).margin(1e-15));
        CHECK(ton == Approx(0.4 * T).epsilon(1e-9));
    }
    SECTION("duty 1 / 0 stay DC: a held switch has no turn-on edge") {
        CHECK(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground, 1.0), 200e-9)))
                  .find("\nVstim_pwr_Q1 pwr__GATE 0 DC 5\n") != std::string::npos);
        CHECK(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground, 0.0), 200e-9)))
                  .find("\nVstim_pwr_Q1 pwr__GATE 0 DC 0\n") != std::string::npos);
    }
}

TEST_CASE("Stimulus drive: a dead time not shorter than the on-time is DeadTimeExceedsOnTime",
          "[stimulus][drive][deadtime][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    const json ground{{"kind", "ground"}};
    for (const double deadTime : {5e-6, 6e-6}) {   // the on-time is 0.5 / 100 kHz = 5 us
        INFO("deadTime " << deadTime);
        const auto e = refusal(deck_doc(lowside_comps(), lowside_conns(), true,
                                        with_dead_time(pwm(5.0, 0.0, ground), deadTime)));
        CHECK(e.reason() == R::DeadTimeExceedsOnTime);
        CHECK(e.fields() == std::vector<std::string>{"simulation.stimulus[0].waveform.deadTime",
                                                     "simulation.stimulus[0].waveform.dutyCycle"});
    }
    CHECK_NOTHROW(deck_of(deck_doc(lowside_comps(), lowside_conns(), true, with_dead_time(pwm(5.0, 0.0, ground), 4.9e-6))));
}

// The builders state the dead time before each turn-on (DriveTiming.hpp, Shannon WP0 B6) instead of folding it into
// duty and phase; the assembler emits the same gate edges as before the move.
namespace {
// TD and TON of the PULSE card of one switch's stimulus.
std::pair<double, double> pulse_of(const std::string& deck, const std::string& card) {
    const std::regex re("\\n" + card + R"( \S+ \S+ PULSE\(\S+ \S+ (\S+) 1n 1n (\S+) (\S+)\)\n)");
    std::smatch m;
    INFO(card << "\n" << deck);
    REQUIRE(std::regex_search(deck, m, re));
    return {std::stod(m[1].str()), std::stod(m[2].str())};
}
json buck_spec(double deadTimeFraction) {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", 21.6}, {"nominal", 24.0}, {"maximum", 26.4}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 100e3;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 12.0}}}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", 24.0}, {"outputs", json::array({{{"power", 24.0}}})}}});
    s["config"]["rectifier"] = "synchronous";
    s["config"]["deadTimeFraction"] = deadTimeFraction;
    return s;
}
const json& waveform_of(const json& tas, const std::string& comp) {
    for (const auto& st : tas.at("simulation").at("stimulus"))
        if (st.at("component") == comp) return st.at("waveform");
    FAIL("no stimulus for " << comp);
    throw std::logic_error("unreachable");
}
}  // namespace

TEST_CASE("Drive timing: what a switch conducts becomes the commanded interval plus deadTime",
          "[stimulus][deadtime][builder]") {
    namespace dt = Kirchhoff::drive_timing;
    SECTION("a complement conducting 0.68 from 108 degrees after 1 % dead time") {
        const auto t = dt::pwm_timing(0.68, 108.0, 0.01, 100e3);
        CHECK(t.dutyCycle == Approx(0.69));
        CHECK(t.phase == Approx(104.4));
        CHECK(t.deadTime == Approx(1e-7));
    }
    SECTION("a main switch conducting from 0 is commanded from 356.4 degrees (taken into [0, 360))") {
        CHECK(dt::pwm_timing(0.3, 0.0, 0.01, 100e3).phase == Approx(356.4));
    }
    SECTION("no on-time, a full-period command or a negative dead time is DEAD_TIME_INFEASIBLE") {
        using C = Kirchhoff::KirchhoffErrorCode;
        for (const auto& [on, dead] : std::vector<std::pair<double, double>>{{0.0, 0.01}, {-0.1, 0.3}, {0.99, 0.01},
                                                                            {0.52, -0.02}}) {
            INFO("on " << on << " dead " << dead);
            try {
                dt::pwm_timing(on, 0.0, dead, 100e3);
                FAIL("expected a KirchhoffError");
            } catch (const Kirchhoff::KirchhoffError& e) {
                CHECK(e.code() == C::DEAD_TIME_INFEASIBLE);
                CHECK(e.fields().at("onFraction") == on);
                CHECK(e.fields().at("deadFraction") == dead);
                CHECK(e.fields().at("switchingFrequency") == 100e3);
            }
        }
    }
}

TEST_CASE("Synchronous buck: the stated dead time gives the gate edges the folded one gave",
          "[stimulus][deadtime][builder][buck]") {
    const auto d = Kirchhoff::design_buck(buck_spec(0.01));
    REQUIRE(d.synchronousRectifier);
    const double D = d.dutyCycle, T = 1.0 / d.switchingFrequency, dtf = 0.01;
    const json tas = Kirchhoff::build_buck_tas(d);
    // The TAS states exact complements: Q1 commanded over [-dt, D), Q2 over [D, 1 - dt), each with deadTime dt.
    const json& q1 = waveform_of(tas, "Q1");
    const json& q2 = waveform_of(tas, "Q2");
    CHECK(q1.at("deadTime").get<double>() == Approx(dtf * T));
    CHECK(q2.at("deadTime").get<double>() == Approx(dtf * T));
    CHECK(q1.at("dutyCycle").get<double>() + q2.at("dutyCycle").get<double>() == Approx(1.0));
    CHECK(q2.at("phase").get<double>() == Approx(D * 360.0));
    // The deck: Q1 on [0, D*T), Q2 on [(D + dt)*T, (1 - dt)*T), as the folded duty and phase gave before.
    const std::string deck = deck_of(tas);
    const auto [td1, ton1] = pulse_of(deck, "Vstim_switchingCell_Q1");
    const auto [td2, ton2] = pulse_of(deck, "Vstim_switchingCell_Q2");
    CHECK(td1 == Approx(0.0).margin(1e-15));
    CHECK(ton1 == Approx(D * T).epsilon(1e-9));
    CHECK(td2 == Approx((D + dtf) * T).epsilon(1e-9));
    CHECK(ton2 == Approx((1.0 - D - 2.0 * dtf) * T).epsilon(1e-9));
}

TEST_CASE("Synchronous buck: dead bands that leave the rectifier no on-time are refused, not clamped",
          "[stimulus][deadtime][builder][buck][refusal]") {
    // D = 12 / 24 = 0.5 and two dead bands of 0.3: Q2 would conduct 1 - 0.5 - 0.6 < 0. It used to be clamped to a
    // dutyCycle of 0 (Q2 held off, the body diode rectifying), silently.
    const auto d = Kirchhoff::design_buck(buck_spec(0.3));
    try {
        Kirchhoff::build_buck_tas(d);
        FAIL("expected a KirchhoffError");
    } catch (const Kirchhoff::KirchhoffError& e) {
        CHECK(e.code() == Kirchhoff::KirchhoffErrorCode::DEAD_TIME_INFEASIBLE);
        CHECK(e.fields().at("onFraction") == Approx(1.0 - d.dutyCycle - 0.6));
        CHECK(e.fields().at("deadFraction") == 0.3);
    }
}

// ABT #3984: the other synchronous choppers clamped a rectifier without on-time to a duty of 0; now they refuse it too.
TEST_CASE("Synchronous inverting buck-boost, Cuk, SEPIC and Zeta: the dead time is stated, and refused when nothing is left",
          "[stimulus][deadtime][builder][refusal]") {
    const std::vector<std::pair<std::string, std::function<std::pair<json, double>(const json&)>>> choppers = {
        {"inverting buck-boost", [](const json& s) { const auto d = Kirchhoff::design_inverting_buck_boost(s);
             return std::pair{Kirchhoff::build_inverting_buck_boost_tas(d), d.dutyCycle}; }},
        {"Cuk", [](const json& s) { const auto d = Kirchhoff::design_cuk(s);
             return std::pair{Kirchhoff::build_cuk_tas(d), d.dutyCycle}; }},
        {"SEPIC", [](const json& s) { const auto d = Kirchhoff::design_sepic(s);
             return std::pair{Kirchhoff::build_sepic_tas(d), d.dutyCycle}; }},
        {"Zeta", [](const json& s) { const auto d = Kirchhoff::design_zeta(s);
             return std::pair{Kirchhoff::build_zeta_tas(d), d.dutyCycle}; }}};
    for (const auto& [name, build] : choppers) {
        INFO(name);
        const auto [tas, D] = build(buck_spec(0.01));
        const double T = 1.0 / 100e3;
        const std::string deck = deck_of(tas);
        std::string cell;
        for (const auto& st : tas.at("simulation").at("stimulus")) cell = st.at("stage").get<std::string>();
        const auto [td1, ton1] = pulse_of(deck, "Vstim_" + cell + "_Q1");
        const auto [td2, ton2] = pulse_of(deck, "Vstim_" + cell + "_Q2");
        CHECK(td1 == Approx(0.0).margin(1e-15));
        CHECK(ton1 == Approx(D * T).epsilon(1e-9));
        CHECK(td2 == Approx((D + 0.01) * T).epsilon(1e-9));
        CHECK(ton2 == Approx((1.0 - D - 0.02) * T).epsilon(1e-9));
        CHECK(waveform_of(tas, "Q1").at("deadTime").get<double>() == Approx(0.01 * T));
        try {
            build(buck_spec(0.35));   // D is about 1/3: two dead bands of 0.35 leave the rectifier nothing
            FAIL("expected a KirchhoffError");
        } catch (const Kirchhoff::KirchhoffError& e) {
            CHECK(e.code() == Kirchhoff::KirchhoffErrorCode::DEAD_TIME_INFEASIBLE);
        }
    }
}
