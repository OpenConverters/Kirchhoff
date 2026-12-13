// ABT #2730: a catalogue controller's design values come from the circuit around it (CTAS part form).
//
//   [lowside] / [highside] / [parallel]  the current-sense shunt found from controlLaw.currentSense.pin
//   [refusal]   typed AssemblerError / CtasConversionError reasons, and the api's coded envelope
//   [erroramp]  the internal error amplifier modelled from the record (Alf 2026-12-02): FB -> fb, COMP -> comp;
//               TPS40200's voltage amplifier and LM3478's transconductance amplifier (gm, source / sink clamps)
//   [vmpart]    TPS40200's printed f_SW law at its R / C and its VDD/10 feed-forward ramp, simulated
//   [drivelevels] the gate follows the part's pins through gateDrive.outputLevels (CTAS 404684e)
//   [shortduty] one gate rise per period with the on-time shorter than the clock pulse, at a 20 ns step
//   [abt3539]   R_T on the programming pin found across an interStageConnections wire; every family refusal raised
//               while lowering a TAS component names it (Located<E>: component / stage, and the api's data fields);
//               the clock of a controller without a control law is derived before a part needing f_SW is lowered
//   [sync]      a controller with no R_T takes its clock from another controller's sync output, delayed by the driving
//               record's phaseShift (Alf 2026-12-12, rulings 35 and 40 of ABT #3049)
//   [slaveamp]  a slave whose FB is tied above the printed errorAmplifier.disable threshold has its amplifier left out and
//               reads the master's COMP (ABT #3049, ruling 49)
//   [slopewiring] the slope ramp: the resistor on its programming pin, or the pin whose voltage sets it
//   [emulated]  LM5117: the RAMP capacitor and the low-side valley sample, simulated (CTAS currentSense.rampPin)
//   [settings]  AssemblyOptions::controllers: gate rails and vendor-model values the record does not state
//   [modepin]   a logic mode pin tied to a level its record does not list
//   [polynomialRC] TPS40210's printed R_T(f_SW, C_T) solved for f_SW at the circuit's R_T / C_T (ABT #3049, ruling 43)
//
// Records: CTAS/tests/fixtures/{lm3478,tps40200}.json (exact TAS/data rows). TEST INPUTS, marked where set: the
// LM3478 R_T curve and part-form block; the pins[] tables, LM3478's errorAmplifier and referenceVoltage (copied from
// the TAS rows of 475838b / 8c78d71); gateDrive.outputLevels in the array form as the TAS
// rows of ca7dff9 state it (LM3478 regulatedCappedBySupply VIN / PGND 7.2 V, single DR 16 / 4.5 ohm; TPS40200
// belowSupply VDD, swing 6 / 8 / 10 V, single GDRV).
// Simulations run through Kirchhoff's in-process libngspice only. Run directly:  ./build/test_abt2730 "[abt2730]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CtasConverter.hpp"
#include "SasConverter.hpp"
#include "RasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

using nlohmann::json;
using Catch::Approx;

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
json ctas_fixture(const std::string& file) { return psma_file("CTAS/tests/fixtures/" + file); }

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

// A DC deck at `vin`: power stage "pwr" (inputPort VIN) and control stage "ctl"; Vin = pwr.VIN + ctl.VSUP, GND both,
// wire "gate" = pwr.GATE + ctl.GATE, plus any extra wires (pwr port, ctl port). Vout loads 1 mW at 5 V.
json deck(double vin, const json& pwrComps, const json& pwrConns, const std::vector<std::string>& pwrPorts,
          const json& ctlComps, const json& ctlConns, const std::vector<std::string>& ctlPorts,
          const std::vector<std::pair<std::string, std::string>>& wires) {
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", vin}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "unregulated"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", vin}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"power", 1e-3}}})}}});
    json pwr{{"name", "pwr"}, {"role", "switchingCell"}, {"circuit", brick("pwr", pwrPorts, pwrComps, pwrConns)},
             {"inputPort", {{"port", "VIN"}, {"type", "dcBus"}}}, {"outputPort", {{"port", "VOUT"}, {"type", "dcOutput"}}}};
    json ctl{{"name", "ctl"}, {"role", "control"}, {"circuit", brick("ctl", ctlPorts, ctlComps, ctlConns)}};
    tas["topology"]["stages"] = json::array({pwr, ctl});
    json isc = json::array({stage_net("Vin", "externalPort", "input", {{"pwr", "VIN"}, {"ctl", "VSUP"}}),
                            stage_net("Vout", "externalPort", "output", {{"pwr", "VOUT"}}),
                            stage_net("GND", "externalPort", "bidirectional", {{"pwr", "GND"}, {"ctl", "GND"}}),
                            stage_net("gate", "wire", "", {{"pwr", "GATE"}, {"ctl", "GATE"}})});
    for (const auto& [pp, cp] : wires) isc.push_back(stage_net("w_" + pp, "wire", "", {{"pwr", pp}, {"ctl", cp}}));
    tas["topology"]["interStageConnections"] = isc;
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 2e-4}, {"maximumTimeStep", 5e-8}}});
    return tas;
}

json& electrical(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]; }
json& control_law(json& d) { return d["controller"]["manufacturerInfo"]["datasheetInfo"]["controlLaw"]; }

// ── LM3478, part-form peakCurrentMode ───────────────────────────────────────────────────────────────
// TEST INPUTS: R_T curve 10k/40k/100k -> 1 MHz/300 kHz/120 kHz on FA/SD; currentSense {ISEN, internalGain};
// pins[] = the TAS row's table (AGND agnd, PGND pgnd, DR gate); errorAmplifier gm 0.8 mS, 110 uA source, 140 uA sink,
// outputLevels 2.2 / 0.56 V from AGND and referenceVoltage 1.26 V (the TAS row 1afa4ea); gateDrive.outputLevels
// = LM3478's TAS row (ca7dff9): regulatedCappedBySupply VIN / PGND, level 7.2 V, onLevel high, single output DR with
// pull-up 16 ohm / pull-down 4.5 ohm (SNVS085Y: DR high = min(VIN, 7.2 V)). slopeCompensation = LM3478's printed ramp
// (SNVS085Y: 92 mV per period p.5, K = 40 uA out of ISEN p.14 Eq 5).
json lm3478_part(double internalGain = 1.0, bool withPins = true) {
    json d = ctas_fixture("lm3478.json");
    electrical(d)["oscillator"] = {{"programming", "resistor"}, {"programmingPin", "FA/SD"},
                                   {"frequencyCurve", {{"xData", {10e3, 40e3, 100e3}}, {"yData", {1e6, 300e3, 120e3}}}}};
    electrical(d)["referenceVoltage"] = {{"minimum", 1.2416}, {"nominal", 1.26}, {"maximum", 1.2843}};
    electrical(d)["errorAmplifier"] = {{"type", "transconductance"}, {"transconductance", 0.0008},
                                       {"outputSourceCurrent", 0.00011}, {"outputSinkCurrent", 0.00014},
                                       {"outputLevels", {{"high", {{"referencePin", "AGND"}, {"level", {{"minimum", 1.8}, {"nominal", 2.2}, {"maximum", 2.4}}}}},
                                                         {"low", {{"referencePin", "AGND"}, {"level", {{"minimum", 0.2}, {"nominal", 0.56}, {"maximum", 1.0}}}}}}}};
    electrical(d)["gateDrive"]["outputLevels"] = json::array({{{"kind", "regulatedCappedBySupply"}, {"supplyPin", "VIN"},
        {"referencePin", "PGND"}, {"level", {{"nominal", 7.2}}}, {"onLevel", "high"},
        {"output", {{"kind", "single"}, {"pin", "DR"}, {"pullUpResistance", {{"nominal", 16.0}}},
                    {"pullDownResistance", {{"nominal", 4.5}}}}}}});
    control_law(d) = {{"controlScheme", "peakCurrentMode"}, {"currentSense", {{"pin", "ISEN"}, {"internalGain", internalGain}}}};
    electrical(d)["slopeCompensation"] = {{"source", "internal"},
        {"ramp", {{"kind", "perCycle"}, {"amplitude", 0.092}, {"pinCurrentAmplitude", 40e-6}}}};
    if (withPins)
        d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"] = json::array({
            {{"pin", "1"}, {"name", "ISEN"}, {"function", "currentSense"}}, {{"pin", "2"}, {"name", "COMP"}, {"function", "compensation"}},
            {{"pin", "3"}, {"name", "FB"}, {"function", "feedback"}}, {{"pin", "4"}, {"name", "AGND"}, {"function", "agnd"}},
            {{"pin", "5"}, {"name", "PGND"}, {"function", "pgnd"}}, {{"pin", "6"}, {"name", "DR"}, {"function", "gate"}},
            {{"pin", "7"}, {"name", "FA/SD"}, {"function", "frequencySet"}}, {{"pin", "8"}, {"name", "VIN"}, {"function", "vin"}}});
    return d;
}

// Control stage for LM3478: errP on Ra/Rb from VSUP (the design's error, FB not wired), errM + AGND + PGND on GND,
// R_T 40k on FA/SD, VIN on VSUP, DR on GATE, ISEN through the filter Rf 1 kohm to port CS.
json lm3478_ctl_comps(const json& u1, double ra, double rb) {
    return json::array({comp("U1", u1), comp("Ra", resistor_seed(ra)), comp("Rb", resistor_seed(rb)),
                        comp("RT", resistor_seed(40e3)), comp("Rf", resistor_seed(1e3))});
}
json lm3478_ctl_conns(const std::string& vinPin = "VSUP") {
    return json::array({net("vsup", {{"Ra", "1"}, {"U1", "VIN"}}, vinPin), net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                        net("gnd", {{"Rb", "2"}, {"RT", "2"}, {"U1", "errM"}, {"U1", "AGND"}, {"U1", "PGND"}}, "GND"),
                        net("fa", {{"U1", "FA/SD"}, {"RT", "1"}}), net("gate", {{"U1", "DR"}}, "GATE"),
                        net("isen", {{"U1", "ISEN"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS")});
}
// Low side: VIN -> R2 1 kohm -> Q1 drain (VOUT); Q1 source (port CS) -> shunt(s) -> GND.
json lowside_pwr_comps(const std::vector<double>& shunts) {
    json c = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3))});
    for (size_t i = 0; i < shunts.size(); ++i) c.push_back(comp("Rs" + std::to_string(i + 1), resistor_seed(shunts[i])));
    return c;
}
json lowside_pwr_conns(size_t nShunts) {
    json src = net("src", {{"Q1", "source"}}, "CS"), gnd = net("gnd", {}, "GND");
    for (size_t i = 0; i < nShunts; ++i) {
        src["endpoints"].push_back(json{{"component", "Rs" + std::to_string(i + 1)}, {"pin", "1"}});
        gnd["endpoints"].push_back(json{{"component", "Rs" + std::to_string(i + 1)}, {"pin", "2"}});
    }
    return json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"), src, gnd,
                        net("g", {{"Q1", "gate"}}, "GATE")});
}
json lowside_deck(const json& u1, const std::vector<double>& shunts, double ra = 61.0e3, double rb = 1e3) {
    return deck(12.0, lowside_pwr_comps(shunts), lowside_pwr_conns(shunts.size()), {"VIN", "VOUT", "GND", "GATE", "CS"},
                lm3478_ctl_comps(u1, ra, rb), lm3478_ctl_conns(), {"VSUP", "GND", "GATE", "CS"}, {{"CS", "CS"}});
}
// High side: VIN (or the rail on port AUX) -> shunt Rs -> Q1 drain (port CS); Q1 source (VOUT) -> R2 1 kohm -> GND.
// With `auxRail`, the shunt's far side is a rail fed from VIN through Rx 10 ohm and wired to the controller's VIN pin,
// which is NOT a power-stage input port.
json highside_deck(bool auxRail) {
    json pc = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3)), comp("Rs", resistor_seed(10.0))});
    if (auxRail) pc.push_back(comp("Rx", resistor_seed(10.0)));
    json pn = json::array({net("hs", {{"Rs", "2"}, {"Q1", "drain"}}, "CS"), net("vout", {{"Q1", "source"}, {"R2", "1"}}, "VOUT"),
                           net("gnd", {{"R2", "2"}}, "GND"), net("g", {{"Q1", "gate"}}, "GATE")});
    if (auxRail) {
        pn.push_back(net("vin", {{"Rx", "1"}}, "VIN"));
        pn.push_back(net("aux", {{"Rx", "2"}, {"Rs", "1"}}, "AUX"));
    } else {
        pn.push_back(net("vin", {{"Rs", "1"}}, "VIN"));
    }
    std::vector<std::pair<std::string, std::string>> wires{{"CS", "CS"}};
    std::vector<std::string> ctlPorts{"VSUP", "GND", "GATE", "CS"};
    json cc = lm3478_ctl_comps(lm3478_part(), 61e3, 1e3), cn = lm3478_ctl_conns();
    if (auxRail) {   // U1.VIN on the aux rail (ctl port VAUX), Ra still on VSUP
        cn = json::array({net("vsup", {{"Ra", "1"}}, "VSUP"), net("vaux", {{"U1", "VIN"}}, "VAUX"),
                          net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                          net("gnd", {{"Rb", "2"}, {"RT", "2"}, {"U1", "errM"}, {"U1", "AGND"}, {"U1", "PGND"}}, "GND"),
                          net("fa", {{"U1", "FA/SD"}, {"RT", "1"}}), net("gate", {{"U1", "DR"}}, "GATE"),
                          net("isen", {{"U1", "ISEN"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS")});
        ctlPorts.push_back("VAUX");
        wires.push_back({"AUX", "VAUX"});
    }
    std::vector<std::string> pwrPorts{"VIN", "VOUT", "GND", "GATE", "CS"};
    if (auxRail) pwrPorts.push_back("AUX");
    return deck(12.0, pc, pn, pwrPorts, cc, cn, ctlPorts, wires);
}

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);

Kirchhoff::AssemblyReport assemble(const json& tas, std::string* deckOut = nullptr) {
    Kirchhoff::AssemblyReport report;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, Kirchhoff::AssemblyOptions{}, report);
    if (deckOut) *deckOut = d;
    return report;
}
// By value: callers pass a temporary report.
Kirchhoff::DerivedControllerValues only_derived(const Kirchhoff::AssemblyReport& r) {
    REQUIRE(r.derivedControllerValues.size() == 1);
    return r.derivedControllerValues.front();
}
double run_avg(const std::string& d, const std::string& vec, double t0, double t1) {
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    INFO(d << "\nngspice: " << r.error);
    REQUIRE(r.success);
    const auto v = r.average(vec, t0, t1);
    REQUIRE(v.has_value());
    return *v;
}
template <class E, class F>
E expect_error(F&& f) {
    try { f(); } catch (const E& e) { return e; }
    FAIL("expected the typed exception");
    throw std::logic_error("unreachable");
}
Kirchhoff::AssemblerError assembler_error(const json& tas) {
    return expect_error<Kirchhoff::AssemblerError>([&] { assemble(tas); });
}

}  // namespace

// ---------------------------------------------------------------------------------------------- shunt

TEST_CASE("LM3478 part form, low-side shunt: f_SW from R_T, R_i = internalGain x R_shunt, simulated threshold",
          "[abt2730][lowside][drivelevels]") {
    std::string d1;
    const auto& v = only_derived(assemble(lowside_deck(lm3478_part(1.0), {10.0}), &d1));
    CHECK(v.stage == "ctl");
    CHECK(v.component == "U1");
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(300e3).epsilon(1e-12));   // the test curve at 40 kohm
    REQUIRE(v.timingResistor);
    CHECK(v.timingResistor->component == "RT");
    CHECK(v.shuntPlacement == "lowSide");
    CHECK(v.shuntReferencePin == "PGND");
    CHECK(v.gateDriveLevels == "regulatedCappedBySupply");
    CHECK(v.gateDrivePins == std::vector<std::string>{"VIN", "PGND"});
    CHECK(v.errorAmplifierType.empty());   // FB is not wired: the design drives errP / errM
    REQUIRE(v.shunts.size() == 1);
    CHECK(v.shunts[0].stage == "pwr");
    CHECK(v.shunts[0].component == "Rs1");
    CHECK(*v.shuntResistance == Approx(10.0));
    REQUIRE(v.senseFilterResistors.size() == 1);
    CHECK(v.senseFilterResistors[0].component == "Rf");
    CHECK(*v.currentSenseGain == Approx(10.0));
    // The on-state sense voltage is 12 V x 10 / 1010 = 0.119 V at the ISEN pin (through Rf). An error of
    // 12 x 1k / 62k = 0.194 V is reached at internalGain 1 by the printed slope ramp alone (Alf 2026-12-13; the gate used to
    // stay on for lack of it): 0.092 V per cycle at the comparator plus 40 uA per cycle out of ISEN through Rf + Rs1 = 1010 ohm
    // (0.0404 V). D = (0.1935 - 0.1188) / (0.092 + 0.0404) = 0.564, and the gate averages D times its high level
    // min(V(VIN, PGND), 7.2 V) = 7.2 V (regulatedCappedBySupply): 4.06 V. At internalGain 2 (TEST INPUT) the comparator sees 0.238 V and resets each cycle:
    // the gate averages far below its high level (duty < 0.2).
    const double g1 = run_avg(d1, "v(gate)", 5e-5, 2e-4);
    std::string d2;
    assemble(lowside_deck(lm3478_part(2.0), {10.0}), &d2);
    const double g2 = run_avg(d2, "v(gate)", 5e-5, 2e-4);
    INFO("gate avg: internalGain 1 -> " << g1 << " V, internalGain 2 -> " << g2 << " V");
    const double duty = (12.0 * 1e3 / 62e3 - 12.0 * 10.0 / 1010.0) / (0.092 + 40e-6 * 1010.0);
    CHECK(g1 == Approx(7.2 * duty).epsilon(0.01));
    CHECK(g2 / 7.2 < 0.2);
}

TEST_CASE("LM3478 part form: two parallel shunts combine, both reported", "[abt2730][parallel]") {
    const auto& v = only_derived(assemble(lowside_deck(lm3478_part(), {20.0, 20.0})));
    REQUIRE(v.shunts.size() == 2);
    CHECK(v.shunts[0].value == Approx(20.0));
    CHECK(v.shunts[1].value == Approx(20.0));
    CHECK(*v.shuntResistance == Approx(10.0));
    CHECK(*v.currentSenseGain == Approx(10.0));
}

TEST_CASE("High-side shunt: accepted onto the power stage's input port, refused onto any other rail",
          "[abt2730][highside]") {
    const auto& v = only_derived(assemble(highside_deck(false)));
    CHECK(v.shuntPlacement == "highSide");
    CHECK(v.shuntReferencePin == "VIN");
    CHECK(*v.shuntResistance == Approx(10.0));
    const auto e = assembler_error(highside_deck(true));
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::CurrentSenseShuntNotOnPowerInput);
    CHECK(e.fields() == std::vector<std::string>{"ctl.U1.ISEN", "pwr.Rs"});
}

// ---------------------------------------------------------------------------------------------- sense pair

// A boost front end sensed the way PMP21274 (LM5122) draws it: input rail -> Rs -> L1 -> switch, each pin of the sense pair
// on the shunt through its own filter resistor, and a bias transistor (Qb) pulling an offset out of the negative pin's
// node. The part is the LM3478 record with a pin of function currentSenseNegative added. `swapped`: the pair wired the
// other way round.
json sense_pair_deck(bool swapped) {
    json part = lm3478_part();
    part["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
        json{{"name", "CSN"}, {"function", "currentSenseNegative"}});
    const json inductor{{"magnetic", json::object()},
                        {"inputs", {{"designRequirements", {{"magnetizingInductance", {{"nominal", 10e-6}}},
                                                            {"turnsRatios", json::array()}}}}}};
    const json pc = json::array({comp("Rs", resistor_seed(0.01)), comp("L1", inductor), comp("Q1", mosfet_seed()),
                                 comp("R2", resistor_seed(1e3)), comp("Rfn", resistor_seed(100.0)),
                                 comp("Qb", mosfet_seed()), comp("Rb2", resistor_seed(1e5))});
    const json pn = json::array({net("vin", {{"Rs", "1"}}, "VIN"),
                                 net("nsh", {{"Rs", "2"}, {"L1", "primary_start"}, {"Rfn", "1"}}),
                                 net("sw", {{"L1", "primary_end"}, {"Q1", "drain"}, {"R2", "1"}}, "VOUT"),
                                 net("gnd", {{"Q1", "source"}, {"R2", "2"}, {"Rb2", "2"}, {"Qb", "gate"}}, "GND"),
                                 net("g", {{"Q1", "gate"}}, "GATE"), net("csn", {{"Rfn", "2"}, {"Qb", "drain"}}, "CSN"),
                                 net("qbs", {{"Qb", "source"}, {"Rb2", "1"}})});
    const std::string pos = swapped ? "CSN" : "ISEN", neg = swapped ? "ISEN" : "CSN";
    const json cn = json::array({net("vsup", {{"Ra", "1"}, {"U1", "VIN"}, {"Rf", "2"}}, "VSUP"),
                                 net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                 net("gnd", {{"Rb", "2"}, {"RT", "2"}, {"U1", "errM"}, {"U1", "AGND"}, {"U1", "PGND"}}, "GND"),
                                 net("fa", {{"U1", "FA/SD"}, {"RT", "1"}}), net("gate", {{"U1", "DR"}}, "GATE"),
                                 net("csp", {{"U1", pos}, {"Rf", "1"}}), net("csn", {{"U1", neg}}, "CSN")});
    return deck(12.0, pc, pn, {"VIN", "VOUT", "GND", "GATE", "CSN"}, lm3478_ctl_comps(part, 61e3, 1e3), cn,
                {"VSUP", "GND", "GATE", "CSN"}, {{"CSN", "CSN"}});
}

TEST_CASE("A sense pair reads the shunt between its two pins, also one in series with the inductor",
          "[abt2730][abt3049][sensepair]") {
    const auto& v = only_derived(assemble(sense_pair_deck(false)));
    CHECK(v.currentSensePin == "ISEN");
    CHECK(v.shuntReferencePin == "CSN");
    CHECK(v.shuntPlacement == "highSide");
    REQUIRE(v.shunts.size() == 1);
    CHECK(v.shunts.front().component == "Rs");
    CHECK(*v.shuntResistance == Approx(0.01));
    REQUIRE(v.senseFilterResistors.size() == 2);
    CHECK(v.senseFilterResistors.at(0).component == "Rf");
    CHECK(v.senseFilterResistors.at(1).component == "Rfn");
}

TEST_CASE("A sense pair wired against the current is refused", "[abt2730][abt3049][sensepair]") {
    const auto e = assembler_error(sense_pair_deck(true));
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::CurrentSenseShuntNotFound);
    CHECK(e.fields() == std::vector<std::string>{"U1.ISEN", "U1.CSN"});
}

TEST_CASE("A capacitor's '+' / '-' pins are its terminals 1 / 2", "[abt2730][abt3049][polarpins]") {
    auto with_cap = [](const std::string& p, const std::string& n) {
        json t = highside_deck(false);
        json& b = t["topology"]["stages"][0]["circuit"];
        b["components"].push_back(comp("Cin", capacitor_seed(1e-6)));
        for (auto& c : b["connections"]) {
            if (c.at("name") == "vin") c["endpoints"].push_back(json{{"component", "Cin"}, {"pin", p}});
            if (c.at("name") == "gnd") c["endpoints"].push_back(json{{"component", "Cin"}, {"pin", n}});
        }
        std::string d;
        assemble(t, &d);
        return d;
    };
    CHECK(with_cap("+", "-") == with_cap("1", "2"));
    CHECK(with_cap("+", "-") != with_cap("2", "1"));
}

// ---------------------------------------------------------------------------------------------- short duty

// Guard: the edge-set PWM latch sets once per clock period also when the on-time is shorter than the 5 % clock
// pulse, at a coarse step. The deck is the [lowside] one at internalGain 2 (the reset trips as soon as Q1 conducts,
// so the duty is far below the clock pulse), simulated at maximumTimeStep 2e-8. The four-switch leaf (ABT #3543)
// double-fired here because its clock is a behavioral smooth step that one step can jump; this leaf's clock is a
// PULSE source whose edges ngspice breakpoints, so Arm (set while the clock is low) never meets clk ~ 1 in a step.
// A clock rebuilt without breakpoints would fail this test.
TEST_CASE("LM3478 part form, duty below the clock pulse at a 20 ns step: one gate rise per period",
          "[abt2730][shortduty]") {
    json tas = lowside_deck(lm3478_part(2.0), {10.0});
    tas["simulation"]["analyses"][0]["maximumTimeStep"] = 2e-8;
    std::string d;
    const auto& v = only_derived(assemble(tas, &d));
    REQUIRE(v.switchingFrequency);
    const double f = *v.switchingFrequency;
    const auto t_start = std::chrono::steady_clock::now();
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    INFO(d << "\nngspice: " << r.error);
    REQUIRE(r.success);
    const auto it = r.vectors.find("gate");
    REQUIRE(it != r.vectors.end());
    const std::vector<double>& g = it->second;
    REQUIRE(g.size() == r.time.size());
    const double t0 = 5e-5, t1 = 2e-4, threshold = 3.6;   // half the 7.2 V high level
    int rises = 0;
    double above = 0.0;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i - 1] < t0 || r.time[i] > t1) continue;
        if (g[i - 1] <= threshold && g[i] > threshold) ++rises;
        if (0.5 * (g[i - 1] + g[i]) > threshold) above += r.time[i] - r.time[i - 1];
    }
    const double periods = (t1 - t0) * f;
    const double duty = above / (t1 - t0);
    INFO("f_SW " << f << " Hz, " << periods << " periods, gate rises " << rises << ", duty " << duty << ", "
         << r.time.size() << " points, ngspice " << seconds << " s");
    CHECK(duty < 0.05);                                 // the premise: the on-time is shorter than the clock pulse
    CHECK(duty > 0.0);
    CHECK(std::abs(rises - periods) <= 1.0);
}

// ---------------------------------------------------------------------------------------------- refusals

TEST_CASE("Part-form refusals are typed and name their fields", "[abt2730][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    // No shunt: the sense path ends on a resistor to VIN that carries no switch current.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        t["topology"]["interStageConnections"].erase(4);   // the CS wire: ISEN's filter now ends on a dangling port
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::CurrentSenseShuntNotFound);
        CHECK(e.fields() == std::vector<std::string>{"U1.ISEN"});
    }
    // Shunts on two different net pairs: a second filter resistor Rf2 from ISEN reaches a second switch Q3 with its own
    // shunt Rs9 (port CS2).
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        json& pc = t["topology"]["stages"][0]["circuit"];
        json& cc = t["topology"]["stages"][1]["circuit"];
        pc["ports"].push_back({{"name", "CS2"}});
        cc["ports"].push_back({{"name", "CS2"}});
        pc["components"].push_back(comp("Q3", mosfet_seed()));
        pc["components"].push_back(comp("Rs9", resistor_seed(5.0)));
        pc["connections"].push_back(net("src3", {{"Q3", "source"}, {"Rs9", "1"}}, "CS2"));
        for (auto& c : pc["connections"]) {
            if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "Rs9"}, {"pin", "2"}});
            if (c["name"] == "vout") c["endpoints"].push_back(json{{"component", "Q3"}, {"pin", "drain"}});
            if (c["name"] == "g") c["endpoints"].push_back(json{{"component", "Q3"}, {"pin", "gate"}});
        }
        cc["components"].push_back(comp("Rf2", resistor_seed(1e3)));
        cc["connections"].push_back(net("csf2", {{"Rf2", "2"}}, "CS2"));
        for (auto& c : cc["connections"])
            if (c["name"] == "isen") c["endpoints"].push_back(json{{"component", "Rf2"}, {"pin", "1"}});
        t["topology"]["interStageConnections"].push_back(stage_net("w_CS2", "wire", "", {{"pwr", "CS2"}, {"ctl", "CS2"}}));
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::CurrentSenseShuntAmbiguous);
        CHECK(e.fields() == std::vector<std::string>{"U1.ISEN"});
    }
    // No pins[]: the shunt ends on the net of pin GND, and nothing says GND is the ground.
    {
        const auto e = assembler_error(lowside_deck(lm3478_part(1.0, false), {10.0}));
        CHECK(e.reason() == R::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.pins"});
    }
    // Two power-ground pins on different nets (TEST INPUT: a second pgnd pin PGND2, on the gate net).
    {
        json u1 = lm3478_part();
        u1["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
            {{"pin", "9"}, {"name", "PGND2"}, {"function", "pgnd"}});
        json t = lowside_deck(u1, {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "gate") c["endpoints"].push_back(json{{"component", "U1"}, {"pin", "PGND2"}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::ControllerGroundAmbiguous);
        CHECK(e.fields() == std::vector<std::string>{"U1.PGND", "U1.PGND2"});
    }
    // The brick wires the leaf port isenseP as well as the datasheet pin.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "isen") c["endpoints"].push_back(json{{"component", "U1"}, {"pin", "isenseP"}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::ConflictingPinWiring);
        CHECK(e.fields() == std::vector<std::string>{"U1.isenseP"});
    }
    // No resistor on the programming pin.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "fa") c["endpoints"] = json::array({{{"component", "U1"}, {"pin", "FA/SD"}}, {{"port", "GATE"}}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::ProgrammingComponentNotFound);
        CHECK(e.fields() == std::vector<std::string>{"U1.FA/SD"});
    }
    // The gate pin DR becomes the leaf's gate: wiring the leaf port as well is a conflict.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "gate") c["endpoints"].push_back(json{{"component", "U1"}, {"pin", "gate"}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::ConflictingPinWiring);
        CHECK(e.fields() == std::vector<std::string>{"U1.gate"});
    }
    // A ground pin no modelled function uses (AGND: FB is not wired), on a net other than node 0, is not exposed.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "gnd") {
                json eps = json::array();
                for (const auto& ep : c["endpoints"]) if (ep.value("pin", "") != "AGND") eps.push_back(ep);
                c["endpoints"] = eps;
            }
        t["topology"]["stages"][1]["circuit"]["connections"].push_back(net("ag", {{"U1", "AGND"}}));
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::PinNotExposed);
        CHECK(e.fields() == std::vector<std::string>{"ctl.U1.AGND"});
    }
    // The drive's supply pin VIN (outputLevels[0].supplyPin) is not wired.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        for (auto& c : t["topology"]["stages"][1]["circuit"]["connections"])
            if (c["name"] == "vsup") c["endpoints"] = json::array({{{"component", "Ra"}, {"pin", "1"}}, {{"port", "VSUP"}}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"U1.VIN"});
    }
    // R_T outside the curve (and no equation): CTAS OutOfCurveRange.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        t["topology"]["stages"][1]["circuit"]["components"][3]["data"] = resistor_seed(5e3);
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(t); });
        CHECK(e.reason() == CTAS::CtasConversionReason::OutOfCurveRange);
    }
}

TEST_CASE("The api reports a refusal as a coded envelope with the family's reason", "[abt2730][refusal][api]") {
    auto envelope = [](const json& t) {
        const std::string s = Kirchhoff::api::assemble_ngspice_circuit(t.dump(), R"({"origin":"REQUIREMENTS"})", "", {});
        const std::string prefix = "Exception: ";
        REQUIRE(s.rfind(prefix, 0) == 0);
        return json::parse(s.substr(prefix.size())).at("error");
    };
    const json a = envelope(highside_deck(true));
    CHECK(a.at("code") == "ASSEMBLER_REFUSAL");
    CHECK(a.at("data").at("reason") == "CurrentSenseShuntNotOnPowerInput");
    json t = lowside_deck(lm3478_part(), {10.0});
    t["topology"]["stages"][1]["circuit"]["components"][3]["data"] = resistor_seed(5e3);
    const json c = envelope(t);
    CHECK(c.at("code") == "CONTROLLER_CONVERSION_REFUSAL");
    CHECK(c.at("data").at("reason") == "OutOfCurveRange");
}

// ---------------------------------------------------------------------------------------------- TPS40200

namespace {
// TPS40200 record + the TAS rows' pins[] table (475838b) and gateDrive.outputLevels belowSupply on VDD, swing 6 / 8 /
// 10 V, onLevel low, single output GDRV (TAS ca7dff9, SLUS659G VGDRV; the fixture copy predates both). No drive rails.
json tps40200_part() {
    json d = ctas_fixture("tps40200.json");
    electrical(d)["gateDrive"]["outputLevels"] = json::array({{{"kind", "belowSupply"}, {"supplyPin", "VDD"},
        {"swing", {{"minimum", 6.0}, {"nominal", 8.0}, {"maximum", 10.0}}}, {"onLevel", "low"},
        {"output", {{"kind", "single"}, {"pin", "GDRV"}}}}});
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"] = json::array({
        {{"pin", "1"}, {"name", "RC"}, {"function", "rtct"}}, {{"pin", "2"}, {"name", "SS"}, {"function", "softStart"}},
        {{"pin", "3"}, {"name", "COMP"}, {"function", "compensation"}}, {{"pin", "4"}, {"name", "FB"}, {"function", "feedback"}},
        {{"pin", "5"}, {"name", "GND"}, {"function", "ground"}}, {{"pin", "6"}, {"name", "GDRV"}, {"function", "gate"}},
        {{"pin", "7"}, {"name", "ISNS"}, {"function", "currentSense"}}, {{"pin", "8"}, {"name", "VDD"}, {"function", "vin"}}});
    return d;
}
// ctl: PMP7207's R_T 68.1 kohm (RC to VDD) and C_T 470 pF (RC to GND); VDD on VSUP, GND on GND, GDRV on GATE.
// FB: Ra 200 kohm from VSUP, Rb 10 kohm to GND, Rfb 10 kohm from COMP (a linear inverting stage around the reference).
json tps_ctl_comps(const json& u1) {
    return json::array({comp("U1", u1), comp("R2", resistor_seed(68.1e3)), comp("C3", capacitor_seed(470e-12)),
                        comp("Ra", resistor_seed(200e3)), comp("Rb", resistor_seed(10e3)), comp("Rfb", resistor_seed(10e3))});
}
json tps_ctl_conns() {
    return json::array({net("vsup", {{"U1", "VDD"}, {"R2", "1"}, {"Ra", "1"}}, "VSUP"),
                        net("gnd", {{"U1", "GND"}, {"C3", "2"}, {"Rb", "2"}}, "GND"), net("comp", {{"U1", "COMP"}, {"Rfb", "2"}}),
                        net("rc", {{"U1", "RC"}, {"R2", "2"}, {"C3", "1"}}),
                        net("fb", {{"U1", "FB"}, {"Ra", "2"}, {"Rb", "1"}, {"Rfb", "1"}}), net("gate", {{"U1", "GDRV"}}, "GATE")});
}
// Power stage. linear: a resistive load Rg 10 kohm on GATE (no switch: the loop is not closed through power
// switching), VIN -> R2 1 kohm -> VOUT -> R3 1 kohm -> GND. switching: GATE drives Q1 (drain VOUT, source GND).
json tps_deck(double vin, const json& ctlComps, const json& ctlConns, bool switching = false) {
    json pc, pn;
    if (switching) {
        pc = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3))});
        pn = json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                          net("gnd", {{"Q1", "source"}}, "GND"), net("g", {{"Q1", "gate"}}, "GATE")});
    } else {
        pc = json::array({comp("Rg", resistor_seed(10e3)), comp("R2", resistor_seed(1e3)), comp("R3", resistor_seed(1e3))});
        pn = json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"R3", "1"}}, "VOUT"),
                          net("gnd", {{"R3", "2"}, {"Rg", "2"}}, "GND"), net("g", {{"Rg", "1"}}, "GATE")});
    }
    return deck(vin, pc, pn, {"VIN", "VOUT", "GND", "GATE"}, ctlComps, ctlConns, {"VSUP", "GND", "GATE"}, {});
}
// The ideal inverting stage: FB held at V_ref, COMP = V_ref + Rfb (V_ref / Rb - (Vin - V_ref) / Ra).
double ideal_comp(double vin) { return 0.696 + 10e3 * (0.696 / 10e3 - (vin - 0.696) / 200e3); }
}  // namespace

TEST_CASE("TPS40200: the internal error amplifier holds FB at 0.696 V, and the duty is V(COMP) / (0.1 V(VDD, GND))",
          "[abt2730][erroramp][vmpart][drivelevels]") {
    for (const double vin : {12.0, 24.0}) {
        std::string d;
        const auto& v = only_derived(assemble(tps_deck(vin, tps_ctl_comps(tps40200_part()), tps_ctl_conns()), &d));
        CHECK(*v.switchingFrequency == Approx(1.0 / (0.105 * 68.1e3 * 470e-12)).epsilon(1e-12));   // 297.6 kHz
        CHECK(v.rampKind == "inputFeedForward");
        CHECK(v.feedbackPin == "FB");
        CHECK(v.compensationPin == "COMP");
        CHECK(v.errorAmplifierType == "voltage");
        CHECK(v.amplifierReferencePin == "GND");
        CHECK(*v.errorAmplifierGain == Approx(1e4));
        CHECK(*v.errorAmplifierPole == Approx(300.0));
        CHECK(*v.referenceVoltage == Approx(0.696));
        CHECK(v.gateDriveLevels == "belowSupply");
        CHECK(v.gateDrivePins == std::vector<std::string>{"VDD"});
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        INFO(d << "\nngspice: " << r.error);
        REQUIRE(r.success);
        const double fb = *r.average("v(ctl.fb)", 5e-5, 2e-4), cmp = *r.average("v(ctl.comp)", 5e-5, 2e-4);
        // belowSupply, onLevel low (P-channel): the gate is V(VDD) - 8 V while the scheme is on and V(VDD) when off.
        const double duty = (vin - *r.average("v(gate)", 5e-5, 2e-4)) / 8.0;
        INFO("Vin " << vin << ": FB " << fb << " V, COMP " << cmp << " V (ideal " << ideal_comp(vin) << "), duty " << duty);
        CHECK(fb == Approx(0.696).epsilon(2e-3));
        CHECK(cmp == Approx(ideal_comp(vin)).epsilon(5e-3));
        CHECK(duty == Approx(cmp / (0.1 * vin)).epsilon(0.02));
    }
}

// The capacitors are lowered (CAS) at the converter's switching frequency. A deck that states none and has no pwm
// stimulus switches at its rendered controller's clock, derived from the R_T / C_T in the circuit (Alf 2026-12-08):
// a capacitor in the power stage, lowered before the control stage is rendered, lowers too. With neither a stated
// nor a derived frequency, the lowering is refused with MissingField naming where the frequency is read from.
TEST_CASE("A capacitor is lowered at the controller's derived clock; with no stated or derived frequency, MissingField",
          "[abt2730][lowering][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    auto with_cout = [](json t) {
        json& pwr = t["topology"]["stages"][0]["circuit"];
        pwr["components"].push_back(comp("Cout", capacitor_seed(1e-6)));
        for (auto& c : pwr["connections"]) {
            if (c["name"] == "vout") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "1"}});
            if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "2"}});
        }
        return t;
    };
    const json clocked = with_cout(tps_deck(12.0, tps_ctl_comps(tps40200_part()), tps_ctl_conns()));
    REQUIRE_FALSE(clocked["inputs"]["designRequirements"].contains("switchingFrequency"));
    REQUIRE_FALSE(clocked["simulation"].contains("stimulus"));
    const auto& v = only_derived(assemble(clocked));
    CHECK(*v.switchingFrequency == Approx(1.0 / (0.105 * 68.1e3 * 470e-12)).epsilon(1e-12));   // 297.6 kHz
    // No controller: the control stage holds a resistor only (BOM, not rendered), no pwm stimulus, no stated frequency.
    const json ctlComps = json::array({comp("Ra", resistor_seed(200e3))});
    const json ctlConns = json::array({net("vsup", {{"Ra", "1"}}, "VSUP"), net("gnd", {{"Ra", "2"}}, "GND")});
    const auto e = assembler_error(with_cout(tps_deck(12.0, ctlComps, ctlConns)));
    CHECK(e.reason() == R::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"inputs.designRequirements.switchingFrequency"});
}

TEST_CASE("TPS40200: a switching loop through the amplifier is refused while the record prints no COMP levels",
          "[abt2730][erroramp][refusal]") {
    const auto e = assembler_error(tps_deck(12.0, tps_ctl_comps(tps40200_part()), tps_ctl_conns(), true));
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::ErrorAmplifierOutputUnclamped);
    CHECK(e.fields() == std::vector<std::string>{"ctl.U1.COMP", "manufacturerInfo.datasheetInfo.electrical.errorAmplifier.outputLevels"});
}

TEST_CASE("TPS40200: FB wired with no compensation pin listed, errP wired next to FB, and an unlowered pin are refused",
          "[abt2730][erroramp][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    json u1 = tps40200_part();
    json& pins = u1["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"];
    pins.erase(2);   // COMP
    auto e = assembler_error(tps_deck(12.0, tps_ctl_comps(u1), tps_ctl_conns()));
    CHECK(e.reason() == R::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.pins"});
    json conns = tps_ctl_conns();
    for (auto& c : conns) if (c["name"] == "fb") c["endpoints"].push_back(json{{"component", "U1"}, {"pin", "errP"}});
    e = assembler_error(tps_deck(12.0, tps_ctl_comps(tps40200_part()), conns));
    CHECK(e.reason() == R::ConflictingPinWiring);
    CHECK(e.fields() == std::vector<std::string>{"U1.errP"});
    conns = tps_ctl_conns();
    json comps = tps_ctl_comps(tps40200_part());
    comps.push_back(comp("Css", capacitor_seed(10e-9)));
    conns.push_back(net("ss", {{"U1", "SS"}, {"Css", "1"}}));
    for (auto& c : conns) if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "Css"}, {"pin", "2"}});
    e = assembler_error(tps_deck(12.0, comps, conns));
    CHECK(e.reason() == R::PinNotExposed);
    CHECK(e.fields() == std::vector<std::string>{"ctl.U1.SS"});
}

// ---------------------------------------------------------------------------------------------- LM3478 gm amplifier

namespace {
// LM3478 with FB wired: FB on Ra / Rb 10 kohm from VSUP (a plain divider, no loop), COMP -> Rc -> node x, x the
// divider Rx1 7.5 kohm (from VSUP) / Rx2 1 kohm (to GND): open-circuit V_x0 = 12 x 1k / 8.5k = 1.412 V, Thevenin
// R_x = 7.5k || 1k = 882 ohm, so V(COMP) = V_x0 + I (Rc + R_x) for an amplifier current I into COMP. DR on a load
// resistor Rd 10 kohm (no switch on the gate: a linear test stage), Q1's gate tied to VIN (the sense path still ends
// on its source).
json lm3478_gm_deck(double ra, double rc) {
    const json pc = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3)), comp("Rs1", resistor_seed(10.0)),
                                 comp("Rd", resistor_seed(10e3))});
    const json pn = json::array({net("vin", {{"R2", "1"}, {"Q1", "gate"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                                 net("src", {{"Q1", "source"}, {"Rs1", "1"}}, "CS"), net("gnd", {{"Rs1", "2"}, {"Rd", "2"}}, "GND"),
                                 net("g", {{"Rd", "1"}}, "GATE")});
    const json cc = json::array({comp("U1", lm3478_part()), comp("Ra", resistor_seed(ra)), comp("Rb", resistor_seed(10e3)),
                                 comp("RT", resistor_seed(40e3)), comp("Rf", resistor_seed(1e3)),
                                 comp("Rc", resistor_seed(rc)), comp("Rx1", resistor_seed(7.5e3)),
                                 comp("Rx2", resistor_seed(1e3))});
    const json cn = json::array({net("vsup", {{"Ra", "1"}, {"U1", "VIN"}, {"Rx1", "1"}}, "VSUP"),
                                 net("fb", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "FB"}}),
                                 net("gnd", {{"Rb", "2"}, {"RT", "2"}, {"Rx2", "2"}, {"U1", "AGND"}, {"U1", "PGND"}}, "GND"),
                                 net("x", {{"Rx1", "2"}, {"Rx2", "1"}, {"Rc", "2"}}),
                                 net("comp", {{"U1", "COMP"}, {"Rc", "1"}}), net("fa", {{"U1", "FA/SD"}, {"RT", "1"}}),
                                 net("gate", {{"U1", "DR"}}, "GATE"), net("isen", {{"U1", "ISEN"}, {"Rf", "1"}}),
                                 net("csf", {{"Rf", "2"}}, "CS")});
    return deck(12.0, pc, pn, {"VIN", "VOUT", "GND", "GATE", "CS"}, cc, cn, {"VSUP", "GND", "GATE", "CS"}, {{"CS", "CS"}});
}
}  // namespace

TEST_CASE("LM3478: the transconductance amplifier drives gm (V_ref - V_FB) into COMP, clamped at 110 uA source / "
          "140 uA sink and at the printed 2.2 / 0.56 V COMP levels", "[abt2730][erroramp][gm]") {
    // V_FB = 12 x 10k / (Ra + 10k); I = gm (1.26 - V_FB) limited to +110 / -140 uA; V(COMP) = 1.412 + I (Rc + 882).
    //  linear: Ra 88.2 kohm -> V_FB 1.222 V, I = +30.4 uA (inside both limits), Rc 2 kohm: COMP 1.499 V.
    //  source: Ra 200 kohm -> V_FB 0.571 V, gm asks +551 uA -> +110 uA, Rc 2 kohm: COMP 1.729 V < 2.2 V (limit first).
    //  sink:   Ra 40 kohm  -> V_FB 2.4 V,   gm asks -912 uA -> -140 uA, Rc 2 kohm: COMP 1.008 V > 0.56 V (limit first).
    //  high:   Ra 200 kohm, Rc 50 kohm: +110 uA would need COMP 7.1 V -> COMP stops at 2.2 V, I = (2.2 - V_x) / Rc < 110 uA.
    //  low:    Ra 40 kohm,  Rc 50 kohm: -140 uA would need COMP -5.7 V -> COMP stops at 0.56 V, |I| < 140 uA.
    struct Point { double ra, rc; const char* what; };
    for (const Point& pt : {Point{88.2e3, 2e3, "linear"}, Point{200e3, 2e3, "source"}, Point{40e3, 2e3, "sink"},
                            Point{200e3, 50e3, "high"}, Point{40e3, 50e3, "low"}}) {
        const std::string what = pt.what;
        std::string d;
        const auto v = only_derived(assemble(lm3478_gm_deck(pt.ra, pt.rc), &d));
        CHECK(v.errorAmplifierType == "transconductance");
        CHECK(*v.errorAmplifierTransconductance == Approx(0.8e-3));
        CHECK(*v.errorAmplifierSourceCurrent == Approx(110e-6));
        CHECK(*v.errorAmplifierSinkCurrent == Approx(140e-6));
        CHECK(*v.errorAmplifierOutputHigh == Approx(2.2));
        CHECK(*v.errorAmplifierOutputLow == Approx(0.56));
        CHECK(*v.referenceVoltage == Approx(1.26));
        CHECK(v.feedbackPin == "FB");
        CHECK(v.compensationPin == "COMP");
        CHECK(v.amplifierReferencePin == "AGND");
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        INFO(d << "\nngspice: " << r.error);
        REQUIRE(r.success);
        const double fb = *r.average("v(ctl.fb)", 5e-5, 2e-4), cmp = *r.average("v(ctl.comp)", 5e-5, 2e-4);
        const double vx = *r.average("v(ctl.x)", 5e-5, 2e-4);
        const double i = (cmp - vx) / pt.rc;   // the COMP current, through Rc
        INFO(what << ": FB " << fb << " V, COMP " << cmp << " V, x " << vx << " V, I(COMP) " << i << " A");
        if (what == "linear") {
            CHECK(i == Approx(0.8e-3 * (1.26 - fb)).epsilon(1e-3));
            CHECK(std::abs(i) < 110e-6);
            CHECK(cmp < 2.2);
            CHECK(cmp > 0.56);
        } else if (what == "source") {
            CHECK(i == Approx(110e-6).epsilon(1e-3));
            CHECK(cmp < 2.2);   // the current limit is reached before the level
        } else if (what == "sink") {
            CHECK(i == Approx(-140e-6).epsilon(1e-3));
            CHECK(cmp > 0.56);
        } else if (what == "high") {
            CHECK(cmp == Approx(2.2).epsilon(2e-3));
            CHECK(i > 0.0);
            CHECK(i < 110e-6 * 0.999);   // held by the level, not by the current limit
        } else {
            CHECK(cmp == Approx(0.56).epsilon(2e-3));
            CHECK(i < 0.0);
            CHECK(-i < 140e-6 * 0.999);
        }
    }
}

// ---------------------------------------------------------------------------------------------- ABT #3539

namespace {
// The low-side LM3478 deck with R_T moved to the POWER stage: ctl net "fa" (U1.FA/SD) is exposed on port FA, wired
// to pwr port FA, where RT (40 kohm) runs to the power ground (PMP7207's shape: TPS40200's RC net crosses
// control -> power). `ctlRt`: a second 40 kohm resistor ALSO on FA/SD, in the control stage (to its ground).
json crossstage_rt_deck(bool ctlRt = false) {
    json cc = json::array({comp("U1", lm3478_part()), comp("Ra", resistor_seed(61e3)), comp("Rb", resistor_seed(1e3)),
                           comp("Rf", resistor_seed(1e3))});
    json gndEps = json::array({{{"component", "Rb"}, {"pin", "2"}}, {{"component", "U1"}, {"pin", "errM"}},
                               {{"component", "U1"}, {"pin", "AGND"}}, {{"component", "U1"}, {"pin", "PGND"}}, {{"port", "GND"}}});
    json fa = net("fa", {{"U1", "FA/SD"}}, "FA");
    if (ctlRt) {
        cc.push_back(comp("RT2", resistor_seed(40e3)));
        fa["endpoints"].push_back({{"component", "RT2"}, {"pin", "1"}});
        gndEps.push_back({{"component", "RT2"}, {"pin", "2"}});
    }
    json cn = json::array({net("vsup", {{"Ra", "1"}, {"U1", "VIN"}}, "VSUP"), net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                           json{{"name", "gnd"}, {"endpoints", gndEps}}, fa, net("gate", {{"U1", "DR"}}, "GATE"),
                           net("isen", {{"U1", "ISEN"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS")});
    json pc = lowside_pwr_comps({10.0});
    pc.push_back(comp("RT", resistor_seed(40e3)));
    json pn = lowside_pwr_conns(1);
    for (auto& c : pn) if (c["name"] == "gnd") c["endpoints"].push_back({{"component", "RT"}, {"pin", "2"}});
    pn.push_back(net("fa", {{"RT", "1"}}, "FA"));
    return deck(12.0, pc, pn, {"VIN", "VOUT", "GND", "GATE", "CS", "FA"}, cc, cn, {"VSUP", "GND", "GATE", "CS", "FA"},
                {{"CS", "CS"}, {"FA", "FA"}});
}
// The location of the typed refusal E that f throws, read while it is caught by reference (expect_error returns E by
// value, which slices a Located<E> back to E). {"", ""}: E was thrown unlocated.
template <class E, class F>
std::pair<std::string, std::string> location_of(F&& f) {
    try { f(); } catch (const E& e) {
        if (const auto* at = dynamic_cast<const Kirchhoff::ComponentLocation*>(&e)) return {at->stage(), at->component()};
        return {"", ""};
    }
    FAIL("expected the typed exception");
    return {"", ""};
}
using StageRef = std::pair<std::string, std::string>;
json api_envelope(const json& t, const std::string& fidelity) {
    const std::string s = Kirchhoff::api::assemble_ngspice_circuit(t.dump(), fidelity, "", {}, 25.0);
    const std::string prefix = "Exception: ";
    INFO(s.substr(0, 400));
    REQUIRE(s.rfind(prefix, 0) == 0);
    return json::parse(s.substr(prefix.size())).at("error");
}
}  // namespace

// Ruling 50 of ABT #3049 (CTAS electrical.oscillator.frequencyAccuracy): a clock outside the equation's validRange by less
// than the part's own printed frequency tolerance runs the deck, labelled. The LM3478 part with the LM3481's oscillator
// (SNVS346I: Eq.16 f = 2.2e10 / (RFA + 5740), 100 kHz to 1 MHz, 406 / 475 / 550 kHz at RFA = 40 kohm) and PMP20183's
// RFA = 215 kohm: 99.66 kHz.
TEST_CASE("A clock outside the sheet's range by less than its printed tolerance runs the deck and is labelled",
          "[abt3049][frequencyAccuracy]") {
    using FS = CTAS::FrequencyRangeStatus;
    const double f = 2.2e10 / (215e3 + 5740.0);
    auto part = [](bool accuracy) {
        json u = lm3478_part(1.0);
        json& osc = electrical(u)["oscillator"];
        osc = {{"programming", "resistor"}, {"programmingPin", "FA/SD"},
               {"frequencyEquation", {{"form", "inverseROffset"}, {"k", 2.2e10}, {"r0", 5740.0},
                                      {"validRange", {{"minimum", 100e3}, {"maximum", 1e6}}}}}};
        if (accuracy)
            osc["frequencyAccuracy"] = {{"frequency", {{"minimum", 406e3}, {"nominal", 475e3}, {"maximum", 550e3}}},
                                        {"conditions", {{"timingResistance", 40e3}}}};
        return u;
    };
    auto at = [](const json& u, double rt) {
        json t = lowside_deck(u, {10.0});
        t["topology"]["stages"][1]["circuit"]["components"][3]["data"] = resistor_seed(rt);
        return t;
    };
    std::string d;
    const auto v = only_derived(assemble(at(part(true), 215e3), &d));
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(f).epsilon(1e-12));
    REQUIRE(v.frequencyRangeStatus);
    CHECK(*v.frequencyRangeStatus == FS::OutsideRecommendedRange);
    CHECK(Kirchhoff::to_json(v).at("frequencyRangeStatus") == "OutsideRecommendedRange");
    // 12 V x 1 / 62 = 194 mV against 10 V/A: the deck runs at that clock, one gate rise per period.
    const auto run = Kirchhoff::run_ngspice_in_process(d);
    INFO(d << "\nngspice: " << run.error);
    REQUIRE(run.success);
    // The same label through the JSON api.
    const json api = json::parse(
        Kirchhoff::api::assemble_ngspice_circuit(at(part(true), 215e3).dump(), R"({"origin":"REQUIREMENTS"})", "", {}, 25.0));
    CHECK(api.at("derivedControllerValues").at(0).at("frequencyRangeStatus") == "OutsideRecommendedRange");

    // Inside the range: Within, with or without the field. No R_T clock (a behavioural block): no status.
    for (const bool accuracy : {true, false})
        CHECK(*only_derived(assemble(at(part(accuracy), 40e3))).frequencyRangeStatus == FS::Within);
    // Too far below (300 kohm: 72 kHz), or no printed tolerance: refused, as before.
    for (const json& t : {at(part(true), 300e3), at(part(false), 215e3)}) {
        const json e = api_envelope(t, R"({"origin":"REQUIREMENTS"})");
        CHECK(e.at("code") == "CONTROLLER_CONVERSION_REFUSAL");
        CHECK(e.at("data").at("reason") == "OutOfCurveRange");
    }

    // A second controller without a law, in its own control stage, is left out of the deck, but its clock is read for
    // Cout's ESR: its BOM-only entry carries the label.
    json t = at(part(true), 215e3);
    json u2 = part(true);
    u2["controller"]["manufacturerInfo"]["datasheetInfo"].erase("controlLaw");
    json& stages = t["topology"]["stages"];
    json& pwr = stages[0]["circuit"];
    pwr["components"].push_back(comp("Cout", capacitor_seed(1e-9)));
    for (auto& c : pwr["connections"]) {
        if (c["name"] == "vout") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "1"}});
        if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "2"}});
    }
    stages.push_back(json{{"name", "ctl2"}, {"role", "control"},
                          {"circuit", brick("ctl2", {"GND"}, json::array({comp("U2", u2), comp("RT2", resistor_seed(215e3))}),
                                            json::array({net("fa2", {{"U2", "FA/SD"}, {"RT2", "1"}}),
                                                         net("gnd", {{"U2", "AGND"}, {"U2", "PGND"}, {"RT2", "2"}}, "GND")}))}});
    for (auto& c : t["topology"]["interStageConnections"])
        if (c["name"] == "GND") c["endpoints"].push_back(json{{"stage", "ctl2"}, {"port", "GND"}});
    const auto r = assemble(t);
    REQUIRE(r.bomOnlyControllers.size() == 1);
    CHECK(r.bomOnlyControllers[0].component == "U2");
    REQUIRE(r.bomOnlyControllers[0].frequencyRangeStatus);
    CHECK(*r.bomOnlyControllers[0].frequencyRangeStatus == FS::OutsideRecommendedRange);
    CHECK(Kirchhoff::to_json(r.bomOnlyControllers[0]).at("frequencyRangeStatus") == "OutsideRecommendedRange");
}

TEST_CASE("R_T on the oscillator programming pin is found across an interStageConnections wire",
          "[abt2730][abt3539][crossstage]") {
    std::string d;
    const auto& v = only_derived(assemble(crossstage_rt_deck(), &d));
    REQUIRE(v.timingResistor);
    CHECK(v.timingResistor->stage == "pwr");
    CHECK(v.timingResistor->component == "RT");
    CHECK(v.timingResistor->value == Approx(40e3));
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(300e3).epsilon(1e-12));   // the test curve at 40 kohm, as in-stage
    // A second resistor on the same deck net, in the controller's own stage: no single R_T.
    const auto e = assembler_error(crossstage_rt_deck(true));
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::AmbiguousTimingComponent);
    CHECK(e.fields() == std::vector<std::string>{"U1.FA/SD"});
    // Without the FA wire, the pin's net holds no resistor: ProgrammingComponentNotFound (not a silent default).
    json t = crossstage_rt_deck();
    auto& isc = t["topology"]["interStageConnections"];
    for (size_t i = 0; i < isc.size(); ++i)
        if (isc[i]["name"] == "w_FA") { isc.erase(i); break; }
    const auto n = assembler_error(t);
    CHECK(n.reason() == Kirchhoff::AssemblerErrorReason::ProgrammingComponentNotFound);
}

// Ruling 20 of ABT #3049 (ABT #3539): the controller clock is derived from the circuit's R_T BEFORE a part that needs
// f_SW is lowered, also for a catalogue PWM controller without a control law (BOM-only: its control stage is not
// rendered). Deck: the LM3478 low-side deck with its control law removed, a capacitor Cout in the power stage
// (stage order pwr, ctl: Cout is lowered before the control stage is reached), no stated switchingFrequency, no pwm
// stimulus. The capacitor lowers at the 300 kHz of the R_T curve at 40 kohm; the deck then has no drive, the next
// refusal is NoReferencePeriod naming the BOM-only controller. Without an oscillator: MissingField naming the design
// field and the controller's oscillator. Two controllers at different clocks: AmbiguousSwitchingFrequency.
TEST_CASE("The clock of a controller without a control law is derived before a power-stage capacitor is lowered",
          "[abt3539][lowering][clock]") {
    using R = Kirchhoff::AssemblerErrorReason;
    auto bom_only_lm3478 = [] {
        json u = lm3478_part();
        u["controller"]["manufacturerInfo"]["datasheetInfo"].erase("controlLaw");
        return u;
    };
    auto with_cout = [](json t) {
        json& pwr = t["topology"]["stages"][0]["circuit"];
        pwr["components"].push_back(comp("Cout", capacitor_seed(1e-6)));
        for (auto& c : pwr["connections"]) {
            if (c["name"] == "vout") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "1"}});
            if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "Cout"}, {"pin", "2"}});
        }
        return t;
    };
    const json clocked = with_cout(lowside_deck(bom_only_lm3478(), {0.1}));
    REQUIRE_FALSE(clocked["inputs"]["designRequirements"].contains("switchingFrequency"));
    REQUIRE_FALSE(clocked["simulation"].contains("stimulus"));
    REQUIRE(clocked["topology"]["stages"][0]["name"] == "pwr");
    {
        const auto e = assembler_error(clocked);
        INFO(e.what());
        CHECK(e.reason() == R::NoReferencePeriod);
        CHECK(e.fields() == std::vector<std::string>{"ctl.U1"});
    }
    // The clock read is the controller's own R_T: one outside the curve refuses, located at the controller.
    {
        json t = clocked;
        t["topology"]["stages"][1]["circuit"]["components"][3]["data"] = resistor_seed(5e3);
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(t); });
        CHECK(e.reason() == CTAS::CtasConversionReason::OutOfCurveRange);
    }
    // No oscillator in the record: nothing to derive the clock from.
    {
        json u = bom_only_lm3478();
        electrical(u).erase("oscillator");
        const auto e = assembler_error(with_cout(lowside_deck(u, {0.1})));
        INFO(e.what());
        CHECK(e.reason() == R::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"inputs.designRequirements.switchingFrequency",
                                                     "ctl.U1.manufacturerInfo.datasheetInfo.electrical.oscillator"});
    }
    // A second controller U2 with R_T 100 kohm (120 kHz) beside U1 at 300 kHz: no single frequency.
    {
        json t = clocked;
        json& ctl = t["topology"]["stages"][1]["circuit"];
        ctl["components"].push_back(comp("U2", bom_only_lm3478()));
        ctl["components"].push_back(comp("RT2", resistor_seed(100e3)));
        ctl["connections"].push_back(net("fa2", {{"U2", "FA/SD"}, {"RT2", "1"}}));
        for (auto& c : ctl["connections"])
            if (c["name"] == "gnd") c["endpoints"].push_back(json{{"component", "RT2"}, {"pin", "2"}});
        const auto e = assembler_error(t);
        INFO(e.what());
        CHECK(e.reason() == R::AmbiguousSwitchingFrequency);
        CHECK(e.fields() == std::vector<std::string>{"ctl.U2", "ctl.U1"});   // ascending clock: 120 kHz, 300 kHz
    }
}

TEST_CASE("A family refusal raised while lowering a TAS component names that component and its stage",
          "[abt3539][located][refusal]") {
    Kirchhoff::AssemblyOptions o;
    o.junctionTemperature = 25.0;
    // SAS: Q1 (a pre-sourcing seed) forced to DATASHEET by a per-component override.
    {
        PEAS::Fidelity f(PEAS::Fidelity::Origin::REQUIREMENTS);
        f.componentOrigins["Q1"] = PEAS::Fidelity::Origin::DATASHEET;
        CHECK(location_of<SAS::SasConversionError>([&] {
                  Kirchhoff::tas_to_ngspice(lowside_deck(lm3478_part(), {10.0}), f, o);
              }) == StageRef{"pwr", "Q1"});
        const json a = api_envelope(lowside_deck(lm3478_part(), {10.0}), R"({"origin":"REQUIREMENTS","components":{"Q1":"DATASHEET"}})");
        CHECK(a.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
        CHECK(a.at("data").at("reason") == "MissingField");   // a seed has no datasheet to lower
        CHECK(a.at("data").at("component") == "Q1");
        CHECK(a.at("data").at("stage") == "pwr");
    }
    // RAS: the cross-stage R_T forced to DATASHEET. The refusal names RT in the power stage (the innermost lowering),
    // not the controller whose oscillator reads it.
    {
        PEAS::Fidelity f(PEAS::Fidelity::Origin::REQUIREMENTS);
        f.componentOrigins["RT"] = PEAS::Fidelity::Origin::DATASHEET;
        CHECK(location_of<RAS::RasConversionError>([&] { Kirchhoff::tas_to_ngspice(crossstage_rt_deck(), f, o); }) ==
              StageRef{"pwr", "RT"});
    }
    // CTAS: R_T outside the curve -> OutOfCurveRange, located at the controller.
    {
        json t = lowside_deck(lm3478_part(), {10.0});
        t["topology"]["stages"][1]["circuit"]["components"][3]["data"] = resistor_seed(5e3);
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(t); });
        CHECK(e.reason() == CTAS::CtasConversionReason::OutOfCurveRange);
        CHECK(location_of<CTAS::CtasConversionError>([&] { assemble(t); }) == StageRef{"ctl", "U1"});
        const json c = api_envelope(t, R"({"origin":"REQUIREMENTS"})");
        CHECK(c.at("code") == "CONTROLLER_CONVERSION_REFUSAL");
        CHECK(c.at("data").at("component") == "U1");
        CHECK(c.at("data").at("stage") == "ctl");
    }
    // A refusal not raised while lowering one component carries no location fields.
    {
        const json a = api_envelope(highside_deck(true), R"({"origin":"REQUIREMENTS"})");
        CHECK(a.at("code") == "ASSEMBLER_REFUSAL");
        CHECK_FALSE(a.at("data").contains("component"));
        CHECK_FALSE(a.at("data").contains("stage"));
    }
}

// ABT #3049 (census 2026-12-11, PMP10624 / PMP10698, LM5175 RT/SYNC): a resistor-programmed oscillator reads only the
// resistor on its pin. The two capacitors the vendor also puts there (a sync coupling capacitor and a noise filter) are
// not in the frequency law, so they are not timing components: R_T is still the one resistor, no AmbiguousTimingComponent.
TEST_CASE("A resistor-programmed pin's capacitors are not timing components", "[abt2730][abt3049][rtcaps]") {
    json t = crossstage_rt_deck();
    for (auto& s : t["topology"]["stages"]) {
        if (s["name"] != "ctl") continue;
        auto& c = s["circuit"];
        c["components"].push_back(comp("Csync", capacitor_seed(100e-12)));
        c["components"].push_back(comp("Cflt", capacitor_seed(100e-12)));
        for (auto& n : c["connections"]) {
            if (n["name"] == "fa") {
                n["endpoints"].push_back({{"component", "Csync"}, {"pin", "1"}});
                n["endpoints"].push_back({{"component", "Cflt"}, {"pin", "1"}});
            }
            if (n["name"] == "gnd") {
                n["endpoints"].push_back({{"component", "Csync"}, {"pin", "2"}});
                n["endpoints"].push_back({{"component", "Cflt"}, {"pin", "2"}});
            }
        }
    }
    const auto& v = only_derived(assemble(t));
    REQUIRE(v.timingResistor);
    CHECK(v.timingResistor->component == "RT");
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(300e3).epsilon(1e-12));
}

// ABT #3049 (census 2026-12-11, PMP21278: three Nidec CJS-1201TA slide switches, PEAS 'switch'): a PEAS family the
// assembler has no lowering for is the typed refusal UnsupportedFamily, naming the discriminator and located on the
// component, never an untyped runtime_error.
TEST_CASE("A PEAS family without a lowering is UnsupportedFamily, located on the component", "[abt2730][abt3049][family]") {
    json t = crossstage_rt_deck();
    for (auto& s : t["topology"]["stages"]) {
        if (s["name"] != "ctl") continue;
        auto& c = s["circuit"];
        c["components"].push_back(comp("S2", json{{"switch", {{"manufacturerInfo", {{"name", "Nidec Components"}}}}}}));
        for (auto& n : c["connections"])
            if (n["name"] == "gnd") {
                n["endpoints"].push_back({{"component", "S2"}, {"pin", "1"}});
                n["endpoints"].push_back({{"component", "S2"}, {"pin", "2"}});
            }
    }
    const auto e = assembler_error(t);
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::UnsupportedFamily);
    CHECK(e.fields() == std::vector<std::string>{"switch"});
    CHECK(location_of<Kirchhoff::AssemblerError>([&] { assemble(t); }) == StageRef{"ctl", "S2"});
    const json env = api_envelope(t, R"({"origin":"REQUIREMENTS"})");
    INFO(env.dump());
    CHECK(env.at("code") == "ASSEMBLER_REFUSAL");
    CHECK(env.at("data").at("component") == "S2");
}

// ---------------------------------------------------------------------------------------------- ABT #3049, sync input

// Rulings 35 / 40 (Alf 2026-12-12): a controller whose oscillator programming pin has no R_T takes its clock from the
// controller whose SYNCOUT drives the pin (PMP21112, TIDA-01610: LM25122 U1.SYNCOUT -> U2.SYNCIN/RT), delayed by the
// driving record's electrical.synchronization.phaseShift.
// Deck: the low-side LM3478 deck of [lowside] once per controller. Controller i (U<i+1>) sits in its own control stage
// (ctl, ctl2, ctl3) and switches its own channel Q / R_D 1 kohm / R_s 10 ohm in the one power stage, gate nets gate, gate2,
// gate3. internalGain 2 resets the latch every cycle (as in [shortduty]), so each gate rise is one clock edge.
// TEST INPUT: LM3478 has no sync output; a pin 9 SYNCOUT (function syncOut) and electrical.synchronization are added.
namespace {
json sync_part(std::optional<double> phaseShift, const std::string& role = "") {
    json d = lm3478_part(2.0);
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
        {{"pin", "9"}, {"name", "SYNCOUT"}, {"function", "syncOut"}});   // TEST INPUT
    if (phaseShift) electrical(d)["synchronization"]["phaseShift"] = *phaseShift;
    if (!role.empty()) electrical(d)["synchronization"]["role"] = role;
    return d;
}
enum class Coupling { Direct, Capacitor, Resistor };
struct SyncUnit {
    json part;
    bool rt = false;                                     // R_T 40 kohm (300 kHz) on its FA/SD pin
    std::vector<std::pair<size_t, Coupling>> drivers;    // the units whose SYNCOUT drives its FA/SD pin, and how
};
std::string suffix(size_t i) { return i == 0 ? "" : std::to_string(i + 1); }
json& stage_of(json& t, const std::string& name) {
    for (auto& s : t["topology"]["stages"]) if (s["name"] == name) return s;
    throw std::logic_error("no stage " + name);
}
json& net_of(json& circuit, const std::string& name) {
    for (auto& c : circuit["connections"]) if (c["name"] == name) return c;
    throw std::logic_error("no net " + name);
}
json sync_deck(const std::vector<SyncUnit>& units) {
    json pc = json::array(), pn = json::array(), vin = net("vin", {}, "VIN"), gnd = net("gnd", {}, "GND");
    std::vector<std::string> pwrPorts{"VIN", "VOUT", "GND"};
    std::set<size_t> driving;
    for (const auto& u : units) for (const auto& [d, how] : u.drivers) driving.insert(d);
    std::vector<json> brickOf;
    for (size_t i = 0; i < units.size(); ++i) {
        const std::string n = suffix(i), q = "Q" + std::to_string(i + 1), rd = "RD" + std::to_string(i + 1),
                          rs = "Rs" + std::to_string(i + 1), u = "U" + std::to_string(i + 1);
        pc.push_back(comp(q, mosfet_seed()));
        pc.push_back(comp(rd, resistor_seed(1e3)));
        pc.push_back(comp(rs, resistor_seed(10.0)));
        vin["endpoints"].push_back({{"component", rd}, {"pin", "1"}});
        gnd["endpoints"].push_back({{"component", rs}, {"pin", "2"}});
        pn.push_back(net("drain" + n, {{rd, "2"}, {q, "drain"}}, i == 0 ? "VOUT" : ""));
        pn.push_back(net("src" + n, {{q, "source"}, {rs, "1"}}, "CS" + n));
        pn.push_back(net("g" + n, {{q, "gate"}}, "GATE" + n));
        pwrPorts.push_back("CS" + n);
        pwrPorts.push_back("GATE" + n);

        json cc = json::array({comp(u, units[i].part), comp("Ra", resistor_seed(61e3)), comp("Rb", resistor_seed(1e3)),
                               comp("Rf", resistor_seed(1e3))});
        json fa = net("fa", {{u, "FA/SD"}});
        json cgnd = net("gnd", {{"Rb", "2"}, {u, "errM"}, {u, "AGND"}, {u, "PGND"}}, "GND");
        json cn = json::array({net("vsup", {{"Ra", "1"}, {u, "VIN"}}, "VSUP"),
                               net("err", {{"Ra", "2"}, {"Rb", "1"}, {u, "errP"}}), net("gate", {{u, "DR"}}, "GATE"),
                               net("isen", {{u, "ISEN"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS")});
        std::vector<std::string> ports{"VSUP", "GND", "GATE", "CS"};
        if (units[i].rt) {
            cc.push_back(comp("RT", resistor_seed(40e3)));
            fa["endpoints"].push_back({{"component", "RT"}, {"pin", "1"}});
            cgnd["endpoints"].push_back({{"component", "RT"}, {"pin", "2"}});
        }
        for (const auto& [d, how] : units[i].drivers) {
            const std::string port = "SIN" + std::to_string(d + 1);
            ports.push_back(port);
            if (how == Coupling::Direct) {
                fa["endpoints"].push_back({{"port", port}});
                continue;
            }
            const std::string cpl = "Xs" + std::to_string(d + 1);
            cc.push_back(comp(cpl, how == Coupling::Capacitor ? capacitor_seed(100e-12) : resistor_seed(1e3)));
            fa["endpoints"].push_back({{"component", cpl}, {"pin", "1"}});
            cn.push_back(net("sin" + std::to_string(d + 1), {{cpl, "2"}}, port));
        }
        if (driving.count(i)) {
            cn.push_back(net("sout", {{u, "SYNCOUT"}}, "SOUT"));
            ports.push_back("SOUT");
        }
        cn.push_back(fa);
        cn.push_back(cgnd);
        brickOf.push_back(brick("ctl" + n, ports, cc, cn));
    }
    pn.push_back(vin);
    pn.push_back(gnd);
    json t = deck(12.0, pc, pn, pwrPorts, json::array(), json::array(), {}, {{"CS", "CS"}});
    stage_of(t, "ctl")["circuit"] = brickOf[0];
    json& isc = t["topology"]["interStageConnections"];
    for (size_t i = 1; i < units.size(); ++i) {
        const std::string n = suffix(i), st = "ctl" + n;
        t["topology"]["stages"].push_back(json{{"name", st}, {"role", "control"}, {"circuit", brickOf[i]}});
        for (auto& c : isc) {
            if (c["name"] == "Vin") c["endpoints"].push_back({{"stage", st}, {"port", "VSUP"}});
            if (c["name"] == "GND") c["endpoints"].push_back({{"stage", st}, {"port", "GND"}});
        }
        isc.push_back(stage_net("gate" + n, "wire", "", {{"pwr", "GATE" + n}, {st, "GATE"}}));
        isc.push_back(stage_net("w_CS" + n, "wire", "", {{"pwr", "CS" + n}, {st, "CS"}}));
    }
    for (const size_t d : driving) {
        std::vector<std::pair<std::string, std::string>> eps{{"ctl" + suffix(d), "SOUT"}};
        for (size_t i = 0; i < units.size(); ++i)
            for (const auto& drv : units[i].drivers)
                if (drv.first == d) eps.push_back({"ctl" + suffix(i), "SIN" + std::to_string(d + 1)});
        isc.push_back(stage_net("sync" + std::to_string(d + 1), "wire", "", eps));
    }
    t["simulation"]["analyses"][0]["maximumTimeStep"] = 2e-8;
    return t;
}
// U1 on its own R_T, its SYNCOUT driving U2.
json two_phase_deck(std::optional<double> shift, Coupling how = Coupling::Direct) {
    return sync_deck({{sync_part(shift), true, {}}, {sync_part(180.0), false, {{0, how}}}});
}
json stages_reversed(json t) {
    std::reverse(t["topology"]["stages"].begin(), t["topology"]["stages"].end());
    return t;
}
Kirchhoff::DerivedControllerValues derived_of(const Kirchhoff::AssemblyReport& r, const std::string& component) {
    for (const auto& v : r.derivedControllerValues) if (v.component == component) return v;
    FAIL("no derived values of " << component);
    throw std::logic_error("unreachable");
}
// Rising crossings of 3.6 V (half the 7.2 V high level) after t0.
std::vector<double> gate_rises(const Kirchhoff::NgspiceRunResult& r, const std::string& node, double t0) {
    const auto it = r.vectors.find(node);
    REQUIRE(it != r.vectors.end());
    const std::vector<double>& g = it->second;
    std::vector<double> out;
    for (size_t i = 1; i < r.time.size(); ++i)
        if (r.time[i - 1] >= t0 && g[i - 1] <= 3.6 && g[i] > 3.6)
            out.push_back(r.time[i - 1] + (r.time[i] - r.time[i - 1]) * (3.6 - g[i - 1]) / (g[i] - g[i - 1]));
    return out;
}
// How many degrees each rise of `node` follows the last rise of "gate", {min, max} over the run, at frequency f.
std::pair<double, double> degrees_behind(const Kirchhoff::NgspiceRunResult& r, const std::string& node, double f) {
    const std::vector<double> a = gate_rises(r, "gate", 5e-5), b = gate_rises(r, node, 5e-5 + 1.0 / f);
    REQUIRE(a.size() > 30);
    REQUIRE(b.size() > 30);
    double lo = 1e9, hi = -1e9;
    for (const double t : b) {
        const auto next = std::upper_bound(a.begin(), a.end(), t);
        REQUIRE(next != a.begin());
        const double deg = (t - *(next - 1)) * f * 360.0;
        lo = std::min(lo, deg);
        hi = std::max(hi, deg);
    }
    return {lo, hi};
}
}  // namespace

TEST_CASE("A controller without R_T takes its clock from the sync output that drives its pin, in either stage order",
          "[abt2730][abt3049][sync]") {
    for (const Coupling how : {Coupling::Direct, Coupling::Capacitor, Coupling::Resistor}) {
        for (const bool reversed : {false, true}) {
            INFO("coupling " << static_cast<int>(how) << ", stages reversed " << reversed);
            const json t = two_phase_deck(180.0, how);
            const auto rep = assemble(reversed ? stages_reversed(t) : t);
            REQUIRE(rep.derivedControllerValues.size() == 2);
            const auto u1 = derived_of(rep, "U1"), u2 = derived_of(rep, "U2");
            CHECK_FALSE(u1.synchronizedTo);
            CHECK(u1.timingResistor->component == "RT");
            REQUIRE(u2.synchronizedTo);
            CHECK(u2.synchronizedTo->stage == "ctl");
            CHECK(u2.synchronizedTo->component == "U1");
            CHECK(u2.synchronizedTo->pin == "SYNCOUT");
            CHECK(u2.synchronizedTo->phaseDelay == Approx(180.0));
            CHECK_FALSE(u2.timingResistor);   // the coupling resistor is not R_T (1 kohm is off the curve)
            REQUIRE(u2.switchingFrequency);
            CHECK(*u2.switchingFrequency == *u1.switchingFrequency);
            CHECK(*u2.switchingFrequency == Approx(300e3).epsilon(1e-12));
            CHECK(Kirchhoff::to_json(u2).at("synchronizedTo") ==
                  json{{"stage", "ctl"}, {"component", "U1"}, {"pin", "SYNCOUT"}, {"phaseDelay", 180.0},
                       {"leftOut", how == Coupling::Direct ? json::array() : json::array({"ctl2.Xs1"})}});
            CHECK(Kirchhoff::to_json(u1).at("synchronizedTo").is_null());
        }
    }
}

TEST_CASE("Phase delays add along a chain of sync outputs, modulo one cycle", "[abt2730][abt3049][sync]") {
    // U1 -> U2 -> U3, each output 250 degrees behind its own cycle: U2 at 250, U3 at 500 - 360 = 140.
    const json t = sync_deck({{sync_part(250.0), true, {}},
                              {sync_part(250.0), false, {{0, Coupling::Direct}}},
                              {sync_part(250.0), false, {{1, Coupling::Direct}}}});
    for (const json& d : {t, stages_reversed(t)}) {
        const auto rep = assemble(d);
        CHECK(derived_of(rep, "U2").synchronizedTo->phaseDelay == Approx(250.0));
        CHECK(derived_of(rep, "U3").synchronizedTo->phaseDelay == Approx(140.0));
        CHECK(derived_of(rep, "U3").synchronizedTo->component == "U2");
        CHECK(*derived_of(rep, "U3").switchingFrequency == Approx(300e3).epsilon(1e-12));
    }
}

TEST_CASE("Two phases simulated: the synchronised gate rises phaseShift degrees after the driving one",
          "[abt2730][abt3049][sync][twophase]") {
    // 90 degrees tells a delay from an advance (270); 180 does not. Direct drive, both stage orders at 90 degrees.
    struct Run { double shift; bool reversed; Coupling how; };
    for (const Run& run : {Run{180.0, false, Coupling::Direct}, Run{90.0, false, Coupling::Direct},
                           Run{90.0, true, Coupling::Direct}, Run{90.0, false, Coupling::Capacitor}}) {
        json t = two_phase_deck(run.shift, run.how);
        if (run.how == Coupling::Capacitor) {
            json& c = stage_of(t, "ctl2")["circuit"];
            c["components"].push_back(comp("Cflt", capacitor_seed(100e-12)));
            net_of(c, "fa")["endpoints"].push_back({{"component", "Cflt"}, {"pin", "1"}});
            net_of(c, "gnd")["endpoints"].push_back({{"component", "Cflt"}, {"pin", "2"}});
        }
        std::string d;
        assemble(run.reversed ? stages_reversed(t) : t, &d);
        const auto r = Kirchhoff::run_ngspice_in_process(d);
        INFO("shift " << run.shift << ", coupling " << static_cast<int>(run.how) << "\n" << d << "\nngspice: " << r.error);
        // The pins at both ends of a coupling capacitor are consumed: left in the deck it would hang on a node with no DC
        // path (singular matrix), so it is not instantiated. Nor is the noise capacitor from the pin to ground.
        REQUIRE(r.success);
        const auto [lo, hi] = degrees_behind(r, "gate2", 300e3);
        INFO("gate2 rises " << lo << " .. " << hi << " degrees after gate");
        CHECK(lo == Approx(run.shift).margin(3.0));   // a 20 ns step is 2.2 degrees
        CHECK(hi == Approx(run.shift).margin(3.0));
    }
}

TEST_CASE("Sync input refusals are typed and name the pins", "[abt2730][abt3049][sync][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    using F = std::vector<std::string>;
    auto refuses = [](const json& t, R reason, const F& fields) {
        for (const json& d : {t, stages_reversed(t)}) {
            const auto e = assembler_error(d);
            INFO(e.what());
            CHECK(e.reason() == reason);
            CHECK(e.fields() == fields);
        }
    };
    // Two sync outputs coupled into one pin.
    refuses(sync_deck({{sync_part(180.0), true, {}}, {sync_part(180.0), true, {}},
                       {sync_part(180.0), false, {{0, Coupling::Resistor}, {1, Coupling::Resistor}}}}),
            R::SynchronizationSourceAmbiguous, {"ctl3.U3.FA/SD", "ctl.U1.SYNCOUT", "ctl2.U2.SYNCOUT"});
    // No sync output on the net: no clock is invented.
    refuses(sync_deck({{sync_part(180.0), true, {}}, {sync_part(180.0), false, {}}}),
            R::ProgrammingComponentNotFound, {"U2.FA/SD"});
    {   // The wire is there, but the pin driving it is not a sync output.
        json t = two_phase_deck(180.0);
        for (auto& p : stage_of(t, "ctl")["circuit"]["components"][0]["data"]["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"])
            if (p["name"] == "SYNCOUT") p["function"] = "other";
        for (const json& d : {t, stages_reversed(t)}) {
            const auto e = assembler_error(d);
            // Whichever control stage is rendered first refuses: U1's pin has no model, or U2 has no clock.
            const bool first = d["topology"]["stages"][0]["name"] == "ctl2";
            CHECK(e.reason() == (first ? R::ProgrammingComponentNotFound : R::PinNotExposed));
        }
    }
    // U1 and U2 clock each other. The loop is named from the controller rendered first.
    {
        const json t = sync_deck({{sync_part(180.0), false, {{1, Coupling::Direct}}}, {sync_part(180.0), false, {{0, Coupling::Direct}}}});
        const auto e = assembler_error(t);
        CHECK(e.reason() == R::SynchronizationLoop);
        CHECK(e.fields() == F{"ctl.U1", "ctl2.U2", "ctl.U1"});
        const auto b = assembler_error(stages_reversed(t));
        CHECK(b.reason() == R::SynchronizationLoop);
        CHECK(b.fields() == F{"ctl2.U2", "ctl.U1", "ctl2.U2"});
    }
    // The driving controller has no clock: a BOM-only part whose record states no oscillator.
    {
        json u1 = sync_part(180.0);
        u1["controller"]["manufacturerInfo"]["datasheetInfo"].erase("controlLaw");
        electrical(u1).erase("oscillator");
        refuses(sync_deck({{u1, false, {}}, {sync_part(180.0), false, {{0, Coupling::Direct}}}}),
                R::SynchronizationSourceClockless, {"ctl2.U2.FA/SD", "ctl.U1.SYNCOUT"});
    }
    // R_T on the pin as well: the controller keeps its own clock and the driving pin stays unmodelled.
    refuses(sync_deck({{sync_part(180.0), true, {}}, {sync_part(180.0), true, {{0, Coupling::Capacitor}}}}),
            R::PinNotExposed, {"ctl.U1.SYNCOUT"});
    // The sync net also reaches a net the deck simulates (through Cx, the driven gate): the deck would leave it
    // undriven, so the driving pin is refused.
    {
        json t = two_phase_deck(180.0);
        json& c = stage_of(t, "ctl2")["circuit"];
        c["components"].push_back(comp("Cx", capacitor_seed(1e-9)));
        net_of(c, "fa")["endpoints"].push_back({{"component", "Cx"}, {"pin", "1"}});
        net_of(c, "gate")["endpoints"].push_back({{"component", "Cx"}, {"pin", "2"}});
        refuses(t, R::PinNotExposed, {"ctl.U1.SYNCOUT"});
    }
}

TEST_CASE("A sync output whose record states no phaseShift is refused, located on the driving controller",
          "[abt2730][abt3049][sync][refusal]") {
    const json t = two_phase_deck(std::nullopt);
    for (const json& d : {t, stages_reversed(t)}) {
        const auto e = expect_error<CTAS::CtasConversionError>([&] { assemble(d); });
        CHECK(e.reason() == CTAS::CtasConversionReason::MissingDatasheetField);
        CHECK(e.missing() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.electrical.synchronization.phaseShift"});
        CHECK(location_of<CTAS::CtasConversionError>([&] { assemble(d); }) == StageRef{"ctl", "U1"});
    }
}

TEST_CASE("A sync configuration whose frequency ratio or sync output the record does not state is refused",
          "[abt2730][abt3049][sync][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    using F = std::vector<std::string>;
    auto refuses = [](const json& t, const F& fields) {
        for (const json& d : {t, stages_reversed(t)}) {
            const auto e = assembler_error(d);
            INFO(e.what());
            CHECK(e.reason() == R::SynchronizationFrequencyUnknown);
            CHECK(e.fields() == fields);
        }
    };
    // frequencyMultiplier 2, on either part.
    for (const size_t i : {size_t(0), size_t(1)}) {
        json part = sync_part(180.0);
        electrical(part)["synchronization"]["frequencyMultiplier"] = 2.0;
        refuses(sync_deck({{i == 0 ? part : sync_part(180.0), true, {}}, {i == 1 ? part : sync_part(180.0), false, {{0, Coupling::Direct}}}}),
                {"ctl" + suffix(i) + ".U" + std::to_string(i + 1) + ".electrical.synchronization.frequencyMultiplier"});
    }
    // A modeSelect strap (TEST INPUT: pin 10 OPT, as LM25122's) off ground that the record does not describe, on either
    // part: LM25122 SNVSAF0B Table 1, OPT = VCC halves Slave2's frequency and disables Master2's SYNCOUT.
    auto with_opt = [](json t, size_t i) {
        json& c = stage_of(t, "ctl" + suffix(i))["circuit"];
        c["components"][0]["data"]["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
            {{"pin", "10"}, {"name", "OPT"}, {"function", "modeSelect"}});
        net_of(c, "vsup")["endpoints"].push_back({{"component", "U" + std::to_string(i + 1)}, {"pin", "OPT"}});
        return t;
    };
    {   // On the driving part: rendered first, its off-ground strap is already refused as an unmodelled pin.
        const json t = with_opt(two_phase_deck(180.0), 0);
        const auto a = assembler_error(t);
        CHECK(a.reason() == R::PinNotExposed);
        CHECK(a.fields() == F{"ctl.U1.OPT"});
        const auto b = assembler_error(stages_reversed(t));
        CHECK(b.reason() == R::SynchronizationFrequencyUnknown);
        CHECK(b.fields() == F{"ctl.U1.OPT"});
    }
    refuses(with_opt(two_phase_deck(180.0), 1), {"ctl2.U2.OPT"});
    // A masterSlave part that regulates its own feedback (Table 1, Master1: f_SYNC / 2).
    {
        json t = sync_deck({{sync_part(180.0), true, {}}, {sync_part(180.0, "masterSlave"), false, {{0, Coupling::Direct}}}});
        net_of(stage_of(t, "ctl2")["circuit"], "err")["endpoints"].push_back({{"component", "U2"}, {"pin", "FB"}});
        refuses(t, {"ctl2.U2.FB"});
    }
    // A masterSlave part that is itself synchronised drives a third one (Table 1, Slave1: SYNCOUT disabled).
    refuses(sync_deck({{sync_part(180.0), true, {}},
                       {sync_part(180.0, "masterSlave"), false, {{0, Coupling::Direct}}},
                       {sync_part(180.0), false, {{1, Coupling::Direct}}}}),
            {"ctl2.U2.SYNCOUT"});
}

TEST_CASE("A synchronised slave with its feedback pin tied to its supply is refused: its amplifier is disabled",
          "[abt2730][abt3049][sync][refusal]") {
    // PMP21112 / TIDA-01610 U2: FB = VCC, COMP shared with the master. TEST INPUT: LM3478's FB on its VIN.
    json t = two_phase_deck(180.0);
    json& c = stage_of(t, "ctl2")["circuit"];
    net_of(c, "vsup")["endpoints"].push_back({{"component", "U2"}, {"pin", "FB"}});
    auto drop = [](json& n, const std::string& pin) {
        json eps = json::array();
        for (const auto& ep : n["endpoints"]) if (ep.value("pin", "") != pin) eps.push_back(ep);
        n["endpoints"] = eps;
    };
    drop(net_of(c, "err"), "errP");
    drop(net_of(c, "gnd"), "errM");
    for (const json& d : {t, stages_reversed(t)}) {
        const auto e = assembler_error(d);
        INFO(e.what());
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::SlaveErrorAmplifierNotModelled);
        CHECK(e.fields() == std::vector<std::string>{"ctl2.U2.FB"});
    }
}

// ABT #3049, ruling 49: a record that states electrical.errorAmplifier.disable {pin, aboveVoltage} has its amplifier left
// out of the deck when the circuit ties that pin to a supply above the printed maximum; COMP is then the modulator's input,
// driven by the master. LM25122-Q1 (SNVSAF0B p.6): FB, 2.7 V typ / 3.4 V max, no minimum printed.
namespace {
// TEST INPUT: LM3478 has no slave mode; it is given LM25122-Q1's printed threshold.
json slave_part(double internalGain = 2.0) {
    json d = sync_part(180.0);
    control_law(d)["currentSense"]["internalGain"] = internalGain;
    electrical(d)["errorAmplifier"]["disable"] = {{"pin", "FB"}, {"aboveVoltage", {{"nominal", 2.7}, {"maximum", 3.4}}}};
    return d;
}
void drop_pin(json& n, const std::string& component, const std::string& pin) {
    json eps = json::array();
    for (const auto& ep : n["endpoints"])
        if (ep.value("component", "") != component || ep.value("pin", "") != pin) eps.push_back(ep);
    n["endpoints"] = eps;
}
// The master U1 regulates through its own amplifier: FB on the divider Ra / Rb 10 kohm from the 12 V input (a fixed
// point, no loop), COMP -> Rc to GND. The slave U2: FB on its 12 V supply, COMP on the master's COMP net through a wire.
// Both current-sense pins get a 2.2 nF filter capacitor: with R_f 1 kohm, V(ISEN) rises and decays with 2.2 us inside
// the 3.33 us period, so the on-time depends on V(COMP).
json master_slave_deck(double ra, double rc, const json& slave = slave_part(10.0)) {
    json t = sync_deck({{slave_part(10.0), true, {}}, {slave, false, {{0, Coupling::Direct}}}});
    for (const size_t i : {size_t(0), size_t(1)}) {
        json& c = stage_of(t, "ctl" + suffix(i))["circuit"];
        const std::string u = "U" + std::to_string(i + 1);
        drop_pin(net_of(c, "err"), u, "errP");
        drop_pin(net_of(c, "gnd"), u, "errM");
        net_of(c, i == 0 ? "err" : "vsup")["endpoints"].push_back({{"component", u}, {"pin", "FB"}});
        json cmp = net("comp", {{u, "COMP"}}, "COMP");
        if (i == 0) {
            for (auto& x : c["components"]) {
                if (x["name"] == "Ra") x["data"] = resistor_seed(ra);
                if (x["name"] == "Rb") x["data"] = resistor_seed(10e3);
            }
            c["components"].push_back(comp("Rc", resistor_seed(rc)));
            cmp["endpoints"].push_back({{"component", "Rc"}, {"pin", "1"}});
            net_of(c, "gnd")["endpoints"].push_back({{"component", "Rc"}, {"pin", "2"}});
        }
        c["connections"].push_back(cmp);
        c["ports"].push_back({{"name", "COMP"}});
        c["components"].push_back(comp("Cf", capacitor_seed(2.2e-9)));
        net_of(c, "isen")["endpoints"].push_back({{"component", "Cf"}, {"pin", "1"}});
        net_of(c, "gnd")["endpoints"].push_back({{"component", "Cf"}, {"pin", "2"}});
    }
    t["topology"]["interStageConnections"].push_back(stage_net("comp", "wire", "", {{"ctl", "COMP"}, {"ctl2", "COMP"}}));
    return t;
}
json& slave_disable(json& t) {
    return electrical(stage_of(t, "ctl2")["circuit"]["components"][0]["data"])["errorAmplifier"]["disable"];
}
// The fraction of [5e-5 s, end] a node is above 3.6 V.
double duty_of(const Kirchhoff::NgspiceRunResult& r, const std::string& node) {
    const auto it = r.vectors.find(node);
    REQUIRE(it != r.vectors.end());
    double on = 0.0, all = 0.0;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i - 1] < 5e-5) continue;
        const double dt = r.time[i] - r.time[i - 1];
        all += dt;
        if (0.5 * (it->second[i - 1] + it->second[i]) > 3.6) on += dt;
    }
    return on / all;
}
}  // namespace

TEST_CASE("Two phases simulated with the slave's amplifier switched off: the master alone drives the shared COMP, and both "
          "gates follow it", "[abt2730][abt3049][sync][slaveamp][twophase]") {
    // V_FB = 12 x 10k / (Ra + 10k) = 1.2 V at Ra 90 kohm; I(COMP) = 0.8 mS x (1.26 - 1.2) V = 48 uA; V(COMP) = 48 uA x Rc,
    // inside the printed 0.56 / 2.2 V levels. The slave's FB sits at 12 V: its amplifier, if it were in the deck, would
    // sink 140 uA and pull COMP down to the 0.56 V level.
    std::vector<double> duty;
    for (const double rc : {14.0e3, 16.5e3}) {
        for (const bool reversed : {false, true}) {
            const json t = master_slave_deck(90e3, rc);
            std::string d;
            const auto rep = assemble(reversed ? stages_reversed(t) : t, &d);
            const auto master = derived_of(rep, "U1"), slave = derived_of(rep, "U2");
            CHECK_FALSE(master.errorAmplifierDisabledBy);   // its FB is a divider, not a supply
            CHECK(master.errorAmplifierType == "transconductance");
            CHECK(master.feedbackPin == "FB");
            REQUIRE(slave.errorAmplifierDisabledBy);
            CHECK(slave.errorAmplifierDisabledBy->pin == "FB");
            CHECK(slave.errorAmplifierDisabledBy->voltage == Approx(12.0));
            CHECK(slave.errorAmplifierDisabledBy->threshold == Approx(3.4));
            CHECK(slave.compensationPin == "COMP");
            CHECK(slave.feedbackPin.empty());
            CHECK(slave.errorAmplifierType.empty());
            CHECK_FALSE(slave.errorAmplifierTransconductance);
            REQUIRE(slave.synchronizedTo);
            const json j = Kirchhoff::to_json(slave).at("errorAmplifierDisabledBy");
            CHECK(j.at("pin") == "FB");
            CHECK(Kirchhoff::to_json(master).at("errorAmplifierDisabledBy").is_null());

            const auto r = Kirchhoff::run_ngspice_in_process(d);
            INFO("Rc " << rc << ", reversed " << reversed << "\n" << d << "\nngspice: " << r.error);
            REQUIRE(r.success);
            const double vcomp = *r.average("v(comp)", 5e-5, 2e-4);
            CHECK(vcomp == Approx(48e-6 * rc).epsilon(5e-3));
            const double d1 = duty_of(r, "gate"), d2 = duty_of(r, "gate2");
            INFO("COMP " << vcomp << " V, duty " << d1 << " / " << d2);
            CHECK(d1 > 0.1);
            CHECK(d1 < 0.8);
            CHECK(d2 == Approx(d1).margin(0.02));   // two 20 ns steps of the 3.33 us period are 0.012
            const auto [lo, hi] = degrees_behind(r, "gate2", 300e3);
            CHECK(lo == Approx(180.0).margin(3.0));
            CHECK(hi == Approx(180.0).margin(3.0));
            if (!reversed) duty.push_back(d2);
        }
    }
    CHECK(duty[1] > duty[0] + 0.05);   // a higher shared COMP lengthens the slave's on-time
}

TEST_CASE("A slave's amplifier is left out only above the printed maximum; anything else is ErrorAmplifierDisableUndetermined",
          "[abt2730][abt3049][slaveamp][refusal]") {
    using R = Kirchhoff::AssemblerErrorReason;
    using F = std::vector<std::string>;
    const std::string maxField = "manufacturerInfo.datasheetInfo.electrical.errorAmplifier.disable.aboveVoltage.maximum";
    auto refuses = [](const json& t, R reason, const F& fields) {
        for (const json& d : {t, stages_reversed(t)}) {
            const auto e = assembler_error(d);
            INFO(e.what());
            CHECK(e.reason() == reason);
            CHECK(e.fields() == fields);
        }
    };
    const json base = master_slave_deck(90e3, 14e3);
    {   // No printed maximum: the nominal does not stand in for it.
        json t = base;
        slave_disable(t)["aboveVoltage"].erase("maximum");
        refuses(t, R::ErrorAmplifierDisableUndetermined, {"ctl2.U2.FB", maxField});
    }
    // At the maximum, and below it (TEST INPUT levels: the pin is at the 12 V input).
    for (const double level : {12.0, 15.0}) {
        json t = base;
        slave_disable(t)["aboveVoltage"] = {{"nominal", 2.7}, {"maximum", level}};
        refuses(t, R::ErrorAmplifierDisableUndetermined, {"ctl2.U2.FB"});
    }
    {   // An AC line input: the supply pin has no steady voltage.
        json t = base;
        t["inputs"]["designRequirements"]["inputType"] = "acSinglePhase";
        refuses(t, R::ErrorAmplifierDisableUndetermined, {"ctl2.U2.FB"});
    }
    {   // COMP not wired: nothing gives the modulator its level.
        json t = base;
        drop_pin(net_of(stage_of(t, "ctl2")["circuit"], "comp"), "U2", "COMP");
        refuses(t, R::MissingField, {"U2.COMP"});
    }
    {   // The leaf's error port wired next to FB.
        json t = base;
        net_of(stage_of(t, "ctl2")["circuit"], "err")["endpoints"].push_back({{"component", "U2"}, {"pin", "errP"}});
        refuses(t, R::ConflictingPinWiring, {"U2.errP"});
    }
}

TEST_CASE("A slave's FB on VCC is judged by the printed bias regulator", "[abt2730][abt3049][slaveamp][biasregulator]") {
    using R = Kirchhoff::AssemblerErrorReason;
    // TEST INPUT (round numbers): VCC, pin 10, is regulated from VIN to 7.0 / 7.5 / 8.0 V and is the gate drive's supply
    // pin; FB sits on VCC, as PMP21112 and TIDA-01610 draw their LM25122 slaves.
    auto vcc_deck = [](const json& biasRegulator) {
        json part = slave_part(10.0);
        part["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
            {{"pin", "10"}, {"name", "VCC"}, {"function", "vcc"}});
        electrical(part)["gateDrive"]["outputLevels"][0]["supplyPin"] = "VCC";
        if (!biasRegulator.is_null()) electrical(part)["biasRegulator"] = biasRegulator;
        json t = master_slave_deck(90e3, 14e3, part);
        json& c = stage_of(t, "ctl2")["circuit"];
        drop_pin(net_of(c, "vsup"), "U2", "FB");
        c["components"].push_back(comp("Cvcc", capacitor_seed(1e-6)));
        c["connections"].push_back(net("vcc", {{"U2", "VCC"}, {"U2", "FB"}, {"Cvcc", "1"}}));
        net_of(c, "gnd")["endpoints"].push_back({{"component", "Cvcc"}, {"pin", "2"}});
        return t;
    };
    auto undetermined = [](const json& t) {
        const auto e = assembler_error(t);
        INFO(e.what());
        CHECK(e.reason() == R::ErrorAmplifierDisableUndetermined);
        CHECK(e.fields() == std::vector<std::string>{"ctl2.U2.FB"});
    };
    const json reg = {{"outputPin", "VCC"}, {"inputPin", "VIN"},
                      {"regulationVoltage", {{"minimum", 7.0}, {"nominal", 7.5}, {"maximum", 8.0}}}};
    // Regulated: the pin is above the printed minimum, 7.0 V > 3.4 V. VIN is read by the regulator only, so its own pin
    // is not exposed by this leaf: the refusal after the amplifier decision names VIN, not FB.
    const auto e = assembler_error(vcc_deck(reg));
    CHECK(e.reason() == R::PinNotExposed);
    CHECK(e.fields() == std::vector<std::string>{"ctl2.U2.VIN"});

    undetermined(vcc_deck(nullptr));   // no biasRegulator in the record
    json x = reg;                      // dropout: 12 V is not above a 13 V regulation maximum
    x["regulationVoltage"]["maximum"] = 13.0;
    undetermined(vcc_deck(x));
    x = reg;                           // 12 V - 100 ohm x 50 mA = 7 V is not above 8 V
    x["dropoutResistance"] = 100.0;
    x["currentLimit"] = 0.05;
    undetermined(vcc_deck(x));
    x.erase("currentLimit");           // a dropout resistance with no bound on the current
    undetermined(vcc_deck(x));
    x = reg;                           // a bound the sheet does not print
    x["regulationVoltage"].erase("minimum");
    undetermined(vcc_deck(x));
    x = reg;                           // the regulated level itself is not above the threshold's maximum
    x["regulationVoltage"] = {{"minimum", 3.0}, {"nominal", 3.3}, {"maximum", 3.6}};
    undetermined(vcc_deck(x));
}

// ABT #3049, ruling 43: the TPS40210 prints R_T as a function of f_SW and C_T (SLUS772G Eq.14 p.16, CTAS frequencyEquation
// form polynomialRC). The assembler reads both timing components from the RC pin's net and CTAS solves the law for f_SW.
// Record: deps/CTAS/examples/tps40210-current-mode-boost.json. Deck (TEST INPUT): the low-side deck of the LM3478 cases
// with the TPS40210 in its control stage, R_T to the 12 V input and C_T to GND as the sheet draws them, BP (the gate
// drive's high rail) tied to the 12 V input. VDD, which sets the slope ramp, is on that input too (Alf 2026-12-13).
namespace {
json tps40210_deck(double rt, double ct) {
    const json u1 = psma_file("CTAS/examples/tps40210-current-mode-boost.json");
    const json cc = json::array({comp("U1", u1), comp("Ra", resistor_seed(61e3)), comp("Rb", resistor_seed(1e3)),
                                 comp("RT", resistor_seed(rt)), comp("CT", capacitor_seed(ct)), comp("Rf", resistor_seed(1e3))});
    const json cn = json::array({net("vsup", {{"Ra", "1"}, {"RT", "1"}, {"U1", "BP"}, {"U1", "VDD"}}, "VSUP"),
                                 net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                 net("gnd", {{"Rb", "2"}, {"CT", "2"}, {"U1", "errM"}, {"U1", "GND"}}, "GND"),
                                 net("rc", {{"U1", "RC"}, {"RT", "2"}, {"CT", "1"}}), net("gate", {{"U1", "GDRV"}}, "GATE"),
                                 net("isns", {{"U1", "ISNS"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS")});
    return deck(12.0, lowside_pwr_comps({0.1}), lowside_pwr_conns(1), {"VIN", "VOUT", "GND", "GATE", "CS"},
                cc, cn, {"VSUP", "GND", "GATE", "CS"}, {{"CS", "CS"}});
}
}  // namespace

TEST_CASE("TPS40210: f_SW is the solution of the printed R_T(f_SW, C_T) at the circuit's R_T and C_T",
          "[abt2730][abt3049][polynomialRC]") {
    using Reason = CTAS::CtasConversionReason;
    // The sheet's own design, 8.2.1.2.12 p.31: 600 kHz with 100 pF and 261 kohm.
    const auto v = only_derived(assemble(tps40210_deck(261e3, 100e-12)));
    REQUIRE(v.switchingFrequency);
    CHECK(*v.switchingFrequency == Approx(600e3).epsilon(1e-3));
    REQUIRE(v.timingResistor);
    CHECK(v.timingResistor->component == "RT");
    REQUIRE(v.timingCapacitor);
    CHECK(v.timingCapacitor->component == "CT");
    CHECK(v.timingCapacitor->value == Approx(100e-12));
    // C_T is in the law: 220 pF and 221 kohm (TIDA-01412, "fswitch = 350 kHz") against the printed equation in its units.
    const double f = *only_derived(assemble(tps40210_deck(221e3, 220e-12))).switchingFrequency / 1e3;   // kHz
    CHECK(1.0 / (5.8e-8 * f * 220 + 8e-10 * f * f + 1.4e-7 * f - 1.5e-4 + 1.7e-6 * 220 - 4e-9 * 220 * 220) ==
          Approx(221.0).epsilon(1e-9));   // kohm
    // Typed refusals, located at the controller and coded in the api's envelope.
    const std::vector<std::tuple<double, double, Reason, std::string>> refused{
        {10e3, 100e-12, Reason::OutOfCurveRange, "OutOfCurveRange"},              // 8.5 MHz, above the printed 1 MHz
        {1e9, 200e-12, Reason::NoFrequencySolution, "NoFrequencySolution"}};      // no f > 0 solves the equation
    for (const auto& [rt, ct, reason, name] : refused) {
        const json t = tps40210_deck(rt, ct);
        CHECK(expect_error<CTAS::CtasConversionError>([&] { assemble(t); }).reason() == reason);
        CHECK(location_of<CTAS::CtasConversionError>([&] { assemble(t); }) == StageRef{"ctl", "U1"});
        const json c = api_envelope(t, R"({"origin":"REQUIREMENTS"})");
        CHECK(c.at("code") == "CONTROLLER_CONVERSION_REFUSAL");
        CHECK(c.at("data").at("reason") == name);
    }
}

// ── What the assembler hands CTAS for a peak-current part's slope ramp, an emulated current sense, a record without gate
// levels and a logic mode pin (CTAS 9cf19f5) ─────────────────────────────────────────────────────────────────────────────
namespace {
std::string assemble_with(const json& tas, const Kirchhoff::AssemblyOptions& o, Kirchhoff::AssemblyReport* rep = nullptr) {
    Kirchhoff::AssemblyReport r;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, o, r);
    if (rep) *rep = r;
    return d;
}
Kirchhoff::AssemblerError assembler_error(const json& tas, const Kirchhoff::AssemblyOptions& o) {
    return expect_error<Kirchhoff::AssemblerError>([&] { assemble_with(tas, o); });
}
CTAS::CtasConversionError ctas_error(const json& tas, const Kirchhoff::AssemblyOptions& o = {}) {
    return expect_error<CTAS::CtasConversionError>([&] { assemble_with(tas, o); });
}
Kirchhoff::NgspiceRunResult run(const std::string& d) {
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    INFO(d << "\nngspice: " << r.error);
    REQUIRE(r.success);
    return r;
}
const std::vector<double>& vector_of(const Kirchhoff::NgspiceRunResult& r, const std::string& name) {
    const auto it = r.vectors.find(name);
    std::string names;
    for (const auto& [n, v] : r.vectors) names += n + " ";
    INFO(name << " of " << names);
    REQUIRE(it != r.vectors.end());
    return it->second;
}

// TEST INPUT: the LM3478 with the LM5122's resistor-programmed ramp (SNVS954H p.17 Eq 5: 6e9 V ohm / s) on an added pin 9
// SLOPE; `rs` are resistors from that pin to GND.
json slope_resistor_deck(const std::vector<double>& rs, bool wired = true) {
    json u = lm3478_part();
    u["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back(
        {{"pin", "9"}, {"name", "SLOPE"}, {"function", "slopeCompensation"}});
    electrical(u)["slopeCompensation"] = {{"ramp", {{"kind", "programmedByResistor"}, {"k", 6e9}, {"programmingPin", "SLOPE"}}}};
    json t = lowside_deck(u, {0.1});
    json& c = stage_of(t, "ctl")["circuit"];
    json n = net("slope", {});
    if (wired) n["endpoints"].push_back({{"component", "U1"}, {"pin", "SLOPE"}});
    for (size_t i = 0; i < rs.size(); ++i) {
        const std::string r = "RSL" + std::to_string(i + 1);
        c["components"].push_back(comp(r, resistor_seed(rs[i])));
        n["endpoints"].push_back({{"component", r}, {"pin", "1"}});
        net_of(c, "gnd")["endpoints"].push_back({{"component", r}, {"pin", "2"}});
    }
    if (!n["endpoints"].empty()) c["connections"].push_back(n);
    return t;
}
}  // namespace

TEST_CASE("The resistor on the slope pin programs the ramp the sense signal carries", "[abt2730][slopewiring]") {
    using A = Kirchhoff::AssemblerErrorReason;
    std::string d;
    const auto v = only_derived(assemble(slope_resistor_deck({57.6e3}), &d));
    REQUIRE(v.slopeRamp);
    CHECK(v.slopeRamp->kind == CTAS::SlopeRamp::Kind::ProgrammedByResistor);
    REQUIRE(v.slopeResistor);
    CHECK(v.slopeResistor->stage == "ctl");
    CHECK(v.slopeResistor->component == "RSL1");
    CHECK(v.slopeResistor->value == Approx(57.6e3));
    // 6e9 / 57.6 kohm for one 300 kHz period = 0.3472 V. errP is 12 V / 62 = 0.1935 V and the shunt carries 12 mA x 0.1 ohm:
    // the gate turns off after (0.1935 - 0.0012) / 0.3472 = 0.554 of the period. Without the ramp it would never turn off.
    const double period = 6e9 / 57.6e3 / 300e3;
    const auto r = run(d);
    const auto& ramp = vector_of(r, "xctl.u1__slopep");
    CHECK(*std::max_element(ramp.begin(), ramp.end()) == Approx(period).epsilon(1e-3));
    CHECK(duty_of(r, "gate") == Approx((12.0 / 62.0 - 12e-3 * 0.1) / period).margin(0.02));

    auto refused = [&](const json& t, A reason) {
        const auto e = assembler_error(t);
        INFO(e.what());
        CHECK(e.reason() == reason);
        CHECK(e.fields() == std::vector<std::string>{"U1.SLOPE"});
    };
    refused(slope_resistor_deck({}), A::ProgrammingComponentNotFound);
    refused(slope_resistor_deck({57.6e3, 57.6e3}), A::AmbiguousTimingComponent);
    refused(slope_resistor_deck({57.6e3}, false), A::MissingField);
}

// The TPS40210 ramp is V(VDD, GND) / 20 per period (SLUS772G p.19 Eq 17). VDD sits on a 1:1 divider here (TEST INPUT), apart
// from BP, so the ramp is 0.05 x 6 V and not 0.05 x the 12 V of BP.
TEST_CASE("A pin-set slope ramp follows the voltage between that pin and the controller's ground", "[abt2730][slopewiring]") {
    auto unwired = [] {
        json t = tps40210_deck(261e3, 100e-12);
        json& eps = net_of(stage_of(t, "ctl")["circuit"], "vsup")["endpoints"];
        for (auto it = eps.begin(); it != eps.end();) it = it->value("pin", "") == "VDD" ? eps.erase(it) : it + 1;
        return t;
    };
    json t = unwired();
    json& c = stage_of(t, "ctl")["circuit"];
    c["components"].push_back(comp("Rd1", resistor_seed(1e3)));
    c["components"].push_back(comp("Rd2", resistor_seed(1e3)));
    net_of(c, "vsup")["endpoints"].push_back({{"component", "Rd1"}, {"pin", "1"}});
    net_of(c, "gnd")["endpoints"].push_back({{"component", "Rd2"}, {"pin", "2"}});
    c["connections"].push_back(net("vdd", {{"U1", "VDD"}, {"Rd1", "2"}, {"Rd2", "1"}}));
    for (const auto& [doc, vdd] : std::vector<std::pair<json, double>>{{tps40210_deck(261e3, 100e-12), 12.0}, {t, 6.0}}) {
        INFO("V(VDD) = " << vdd);
        std::string d;
        const auto v = only_derived(assemble(doc, &d));
        REQUIRE(v.slopeRamp);
        CHECK(v.slopeRamp->kind == CTAS::SlopeRamp::Kind::PerCycleFromPin);
        CHECK(v.slopeRamp->pin == "VDD");
        CHECK(v.slopeRamp->gain == Approx(0.05));
        // The comparator's input is gain x V(ISNS) + ramp; the ramp is what is left without V(ISNS).
        const auto r = run(d);
        const auto &sense = vector_of(r, "xctl.u1__sense"), &isns = vector_of(r, "xctl.isns");
        double peak = 0.0;
        for (size_t i = 0; i < sense.size(); ++i) peak = std::max(peak, sense[i] - *v.internalGain * isns[i]);
        CHECK(peak == Approx(0.05 * vdd).epsilon(1e-3));
        CHECK(duty_of(r, "gate") == Approx((12.0 / 62.0 - *v.internalGain * 12e-3 * 0.1) / (0.05 * vdd)).margin(0.02));
    }
    const auto e = assembler_error(unwired());
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"U1.VDD"});
}

// Emulated peak current mode (LM5117 SNVS698F p.15 to p.17). Record: CTAS examples/lm5117-emulated-current-mode-buck.json
// without gateDrive.outputLevels, as CTAS's own test does (the HO / LO pair is another lowering). The emptying switch is
// the RON of TI's open LM5117 model, SNVM960: 10 mohm. TEST INPUTS, the rest: a 48 V open-loop buck at 200.4 kHz (R_T
// 25 kohm), L 100 uH into 5 ohm, the low-side switch held off with a diode across it, its current through Rs 10 mohm
// from CS to CSG / GND, R_RAMP 165 kohm from the switch node and C_RAMP 820 pF to GND (the sheet's example, p.27), V(COMP)
// 2.0 V on errP, the sample's lag 1 ns; a p-channel high-side switch, so that one ground-referred gate output can drive it:
// on at 36 V, off at 48 V.
namespace {
const std::string kRampSwitch = "controlLaw.currentSense#rampDischargeResistance";
json lm5117_deck(bool rampWired = true) {
    json u = psma_file("CTAS/examples/lm5117-emulated-current-mode-buck.json");
    electrical(u)["gateDrive"].erase("outputLevels");
    json diode;
    diode["semiconductor"]["diode"] = json::object();
    diode["inputs"]["designRequirements"] = json{{"deviceType", "diode"}};
    json inductor;
    inductor["magnetic"] = json::object();
    inductor["inputs"]["designRequirements"] = json{{"magnetizingInductance", {{"nominal", 100e-6}}}, {"turnsRatios", json::array()}};
    json q1 = mosfet_seed();
    q1["inputs"]["designRequirements"]["channel"] = "pChannel";
    const json pc = json::array({comp("Q1", q1), comp("Q2", mosfet_seed()), comp("D2", diode), comp("L1", inductor),
                                 comp("Rs", resistor_seed(0.01)), comp("Rl", resistor_seed(5.0)),
                                 comp("Rramp", resistor_seed(165e3)), comp("Cramp", capacitor_seed(820e-12))});
    const json pn = json::array({net("vin", {{"Q1", "source"}}, "VIN"), net("g", {{"Q1", "gate"}}, "GATE"),
                                 net("sw", {{"Q1", "drain"}, {"Q2", "drain"}, {"D2", "cathode"}, {"L1", "primary_start"}, {"Rramp", "1"}}),
                                 net("cs", {{"Q2", "source"}, {"Q2", "gate"}, {"D2", "anode"}, {"Rs", "1"}}, "CS"),
                                 net("vout", {{"L1", "primary_end"}, {"Rl", "1"}}, "VOUT"),
                                 net("ramp", {{"Rramp", "2"}, {"Cramp", "1"}}, "RAMP"),
                                 net("gnd", {{"Rs", "2"}, {"Rl", "2"}, {"Cramp", "2"}}, "GND")});
    const json cc = json::array({comp("U1", u), comp("Ra", resistor_seed(23e3)), comp("Rb", resistor_seed(1e3)),
                                 comp("RT", resistor_seed(25e3)), comp("Rx", resistor_seed(1e6))});
    json ramp = net("ramp", {{"Rx", "1"}}, "RAMP");   // Rx: keeps the net's port in use when U1.RAMP is not wired
    if (rampWired) ramp["endpoints"].push_back({{"component", "U1"}, {"pin", "RAMP"}});
    const json cn = json::array({net("vsup", {{"Ra", "1"}}, "VSUP"), net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                 net("gnd", {{"Rb", "2"}, {"RT", "2"}, {"Rx", "2"}, {"U1", "errM"}, {"U1", "AGND"}, {"U1", "PGND"},
                                             {"U1", "CSG"}}, "GND"),
                                 net("rt", {{"U1", "RT"}, {"RT", "1"}}), net("gate", {{"U1", "gate"}}, "GATE"),
                                 net("cs", {{"U1", "CS"}}, "CS"), ramp});
    json t = deck(48.0, pc, pn, {"VIN", "VOUT", "GND", "GATE", "CS", "RAMP"}, cc, cn, {"VSUP", "GND", "GATE", "CS", "RAMP"},
                  {{"CS", "CS"}, {"RAMP", "RAMP"}});
    t["simulation"]["analyses"][0]["stopTime"] = 1.5e-4;
    t["simulation"]["analyses"][0]["maximumTimeStep"] = 1e-8;
    return t;
}
Kirchhoff::AssemblyOptions lm5117_options() {
    Kirchhoff::AssemblyOptions o;
    o.sampleTimeConstant = 1e-9;
    o.controllers["ctl.U1"] = {36.0, 48.0, {{kRampSwitch, 0.01}}};
    return o;
}
double value_at(const Kirchhoff::NgspiceRunResult& r, const std::vector<double>& v, double t) {
    const size_t i = static_cast<size_t>(std::lower_bound(r.time.begin(), r.time.end(), t) - r.time.begin());
    REQUIRE(i > 0);
    REQUIRE(i < r.time.size());
    return v[i - 1] + (v[i] - v[i - 1]) * (t - r.time[i - 1]) / (r.time[i] - r.time[i - 1]);
}
}  // namespace

TEST_CASE("LM5117 emulated current: the valley on the low-side shunt plus the RAMP capacitor's voltage ends the on-time",
          "[abt2730][emulated]") {
    Kirchhoff::AssemblyReport rep;
    const std::string d = assemble_with(lm5117_deck(), lm5117_options(), &rep);
    const auto v = only_derived(rep);
    CHECK(v.emulatedRampPin == "RAMP");
    CHECK(v.currentSensePin == "CS");
    CHECK(v.shuntReferencePin == "CSG");
    CHECK(v.shuntPlacement == "lowSide");
    CHECK(*v.shuntResistance == Approx(0.01));
    CHECK(*v.switchingFrequency == Approx(5.2e9 / (25e3 + 948.0)));
    REQUIRE(v.slopeRamp);
    CHECK(v.slopeRamp->kind == CTAS::SlopeRamp::Kind::None);
    const auto r = run(d);
    const auto &gate = vector_of(r, "gate"), &cs = vector_of(r, "w_cs"), &ramp = vector_of(r, "w_ramp");
    size_t cycles = 0;
    double on = -1.0;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i] < 1e-4) continue;   // L / R = 20 us: settled
        if (gate[i - 1] >= 42.0 && gate[i] < 42.0) on = r.time[i];
        if (gate[i - 1] < 42.0 && gate[i] >= 42.0 && on > 0.0) {
            const double valley = -value_at(r, cs, on - 30e-9), peak = value_at(r, ramp, r.time[i] - 10e-9);
            INFO("turn-on " << on << " s, on-time " << r.time[i] - on << " s, valley drop " << valley << " V, RAMP " << peak << " V");
            CHECK(valley > 0.01);                                       // above 1 A: the shunt does carry the inductor current
            CHECK(10.0 * valley + peak == Approx(2.0 - 1.2).margin(0.02));   // 0.29 V / us of ramp, some 10 ns steps
            CHECK(std::abs(value_at(r, ramp, on - 30e-9)) < 1e-3);      // emptied before turn-on
            ++cycles;
        }
    }
    CHECK(cycles >= 8);
}

TEST_CASE("LM5117 emulated current: an unwired RAMP pin, no sample lag and no vendor value are refused", "[abt2730][emulated][refusal]") {
    using R = CTAS::CtasConversionReason;
    const auto e = assembler_error(lm5117_deck(false), lm5117_options());
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"U1.RAMP"});
    auto o = lm5117_options();
    o.sampleTimeConstant.reset();
    auto c = ctas_error(lm5117_deck(), o);
    CHECK(c.reason() == R::MissingSimulationSetting);
    CHECK(c.missing() == std::vector<std::string>{"context.sampleTimeConstant"});
    o = lm5117_options();
    o.controllers["ctl.U1"].vendorModelValues.clear();
    c = ctas_error(lm5117_deck(), o);
    CHECK(c.reason() == R::VendorModelValueNotStored);
    CHECK(c.missing() == std::vector<std::string>{kRampSwitch});
}

TEST_CASE("Controller settings: the gate rails of a part whose record states no output levels", "[abt2730][settings]") {
    using R = CTAS::CtasConversionReason;
    json u = lm3478_part();
    electrical(u)["gateDrive"].erase("outputLevels");
    auto vin_unwired = [](json t) {   // without outputLevels nothing in the leaf reads VIN
        json& eps = net_of(stage_of(t, "ctl")["circuit"], "vsup")["endpoints"];
        for (auto it = eps.begin(); it != eps.end();) it = it->value("pin", "") == "VIN" ? eps.erase(it) : it + 1;
        return t;
    };
    const json t = vin_unwired(lowside_deck(u, {0.1}));
    Kirchhoff::AssemblyOptions o;
    o.controllers["ctl.U1"] = {9.5, 0.25, {}};   // TEST INPUT
    const auto r = run(assemble_with(t, o));
    const auto& gate = vector_of(r, "gate");
    CHECK(*std::max_element(gate.begin(), gate.end()) == Approx(9.5).epsilon(1e-3));
    CHECK(*std::min_element(gate.begin() + 1, gate.end()) == Approx(0.25).epsilon(1e-3));
    // Not stated: refused, no default rail. Stated next to outputLevels: refused, the record decides.
    auto c = ctas_error(t);
    CHECK(c.reason() == R::MissingBehavioralField);
    CHECK(c.missing() == std::vector<std::string>{"context.driveHigh"});
    o.controllers["ctl.U1"].driveLow.reset();
    c = ctas_error(t, o);
    CHECK(c.reason() == R::MissingBehavioralField);
    CHECK(c.missing() == std::vector<std::string>{"context.driveLow"});
    o.controllers["ctl.U1"].driveLow = 0.25;
    c = ctas_error(lowside_deck(lm3478_part(), {0.1}), o);
    CHECK(c.reason() == R::DesignValueOnPart);
    CHECK(c.missing() == std::vector<std::string>{"context.driveHigh", "context.driveLow"});
}

TEST_CASE("Controller settings: a controller the deck does not render, and a malformed JSON form, are refused",
          "[abt2730][settings][refusal]") {
    using A = Kirchhoff::AssemblerErrorReason;
    Kirchhoff::AssemblyOptions o;
    o.controllers["ctl.U9"] = {10.0, 0.0, {}};
    const auto e = assembler_error(lowside_deck(lm3478_part(), {0.1}), o);
    CHECK(e.reason() == A::InvalidAssemblyOption);
    CHECK(e.fields() == std::vector<std::string>{"controllers.ctl.U9"});
    const auto ok = Kirchhoff::controller_settings_from_json(
        json::parse(R"({"ctl.U1": {"driveHigh": 60, "driveLow": 0.5, "vendorModelValues": {"k": 0.01}}})"));
    REQUIRE(ok.size() == 1);
    CHECK(ok.at("ctl.U1").driveHigh == 60.0);
    CHECK(ok.at("ctl.U1").driveLow == 0.5);
    CHECK(ok.at("ctl.U1").vendorModelValues == std::map<std::string, double>{{"k", 0.01}});
    for (const auto& [text, field] : std::vector<std::pair<std::string, std::string>>{
             {"[]", "controllers"},
             {R"({"ctl.U1": 5})", "controllers.ctl.U1"},
             {R"({"ctl.U1": {"driveHigh": "x"}})", "controllers.ctl.U1.driveHigh"},
             {R"({"ctl.U1": {"railHigh": 1.0}})", "controllers.ctl.U1.railHigh"},
             {R"({"ctl.U1": {"vendorModelValues": 1.0}})", "controllers.ctl.U1.vendorModelValues"},
             {R"({"ctl.U1": {"vendorModelValues": {"k": "x"}}})", "controllers.ctl.U1.vendorModelValues.k"}}) {
        INFO(text);
        const auto b = expect_error<Kirchhoff::AssemblerError>([&] { Kirchhoff::controller_settings_from_json(json::parse(text)); });
        CHECK(b.reason() == A::InvalidAssemblyOption);
        CHECK(b.fields() == std::vector<std::string>{field});
    }
}

// TEST INPUT: the LM3478 with a logic mode pin 10 MODE, tied to the controller's ground or its VIN. A record with one level
// is not schema-valid; the assembler must not fill the other one in.
TEST_CASE("A mode pin on a level the record does not list is refused", "[abt2730][modepin]") {
    const json low = {{"logicLevel", "low"}, {"lightLoad", "forcedPwm"}}, high = {{"logicLevel", "high"}, {"lightLoad", "autoLightLoad"}};
    auto mode_deck = [](const json& levels, const std::string& onNet) {
        json u = lm3478_part();
        u["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"].push_back({{"pin", "10"}, {"name", "MODE"}, {"function", "modeSelect"}});
        electrical(u)["modePin"] = {{"pin", "MODE"}, {"levels", levels}};
        json t = lowside_deck(u, {0.1});
        net_of(stage_of(t, "ctl")["circuit"], onNet)["endpoints"].push_back({{"component", "U1"}, {"pin", "MODE"}});
        return t;
    };
    for (const auto& [listed, its, other] : std::vector<std::tuple<json, std::string, std::string>>{{low, "gnd", "vsup"}, {high, "vsup", "gnd"}}) {
        INFO(listed.dump());
        CHECK_NOTHROW(assemble(mode_deck(json::array({listed}), its)));
        const auto e = assembler_error(mode_deck(json::array({listed}), other));
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"manufacturerInfo.datasheetInfo.electrical.modePin.levels"});
        CHECK_NOTHROW(assemble(mode_deck(json::array({low, high}), other)));
    }
}
