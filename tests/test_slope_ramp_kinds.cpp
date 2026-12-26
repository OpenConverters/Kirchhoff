// The two CTAS slope ramps that are currents, not a voltage at the comparator, lowered from a deck by the assembler:
//
//   [ruling230]  currentRampByResistor (CTAS b72f3ed, Alf ruling 230): UCC2897A. The resistor on RSLOPE sets the current
//                out of CS that reaches k / R_SLOPE at the end of the onOffTimeR clock's on-time; the assembler reads
//                R_SLOPE (CtasContext::slopeResistance), R_ON / R_OFF (onTimeResistance / offTimeResistance), R_DEL on the
//                active clamp's RDEL (clampDelayProgramming) and the shunt (currentSenseResistance).
//   [ruling235]  pinCurrentPerCycle (CTAS 67733d7, Alf ruling 235): LM5045. A current of fixed size per clock period out of
//                SLOPE, a pin of its own: the assembler wires SLOPE / the analog ground to the leaf's slopeCurrentP /
//                slopeCurrentM and reads no resistor.
//
// Records:
//   UCC2897A: the catalogue row (TAS/data/controllers.ndjson?partNumber=UCC2897A) resolved from KH_TAS_CATALOGUE_DIR, as it
//             is at TAS 53038f4 (the currentRampByResistor ramp, the onOffTimeR oscillator, the activeClamp outputArrangement,
//             controlInput FB 2.5 V / 0.2). Not modified.
//   LM5045:   deps/CTAS/tests/fixtures/lm5045.json with the TEST INPUTS of CTAS tests/test_ctas_ruling235.cpp (its row
//             states none of them yet): the ramp {pinCurrentPerCycle, SLOPE, 100 uA}, controlLaw peakCurrentMode sensing
//             RAMP (internalGain 1), controlInput {COMP, 0, 1}, a fixed 400 kHz oscillator; gate rails 10 V / 0 V.
// Circuits: TEST INPUTS, marked where they are built. The UCC2897A deck carries PMP9720's programming resistors (TIDU539
// netlist, orp census1224: R15 100 kohm on RSLOPE, R19 57.6 kohm on RON, R22 75.0 kohm on ROFF, R14 10.0 kohm on RDEL -- the
// netlist names that pin RTDEL --, R10 1.00 kohm in series with CS).
// Run directly:  ./build/test_slope_ramp_kinds "[slopekinds]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CatalogueResolver.hpp"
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
#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

namespace {

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);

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
                                             {"ratedDrainSourceVoltage", 100.0}, {"role", "mainSwitch"},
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
// source). The controller's gate drives Q1 (port GATE).
json deck(const json& ctlComps, const json& ctlConns, double vin, double stopTime) {
    const json pc = json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3)), comp("Rs", resistor_seed(0.1))});
    const json pn = json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                                 net("src", {{"Q1", "source"}, {"Rs", "1"}}, "CS"), net("gnd", {{"Rs", "2"}}, "GND"),
                                 net("g", {{"Q1", "gate"}}, "GATE")});
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"minimum", vin}, {"nominal", vin}, {"maximum", vin}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "unregulated"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", vin}, {"ambientTemperature", 25.0},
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
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", stopTime}, {"maximumTimeStep", 5e-9}}});
    return tas;
}

Kirchhoff::AssemblyReport assemble(const json& tas, const Kirchhoff::AssemblyOptions& o, std::string* deckOut = nullptr) {
    Kirchhoff::AssemblyReport report;
    const std::string d = Kirchhoff::tas_to_ngspice(tas, kReq, o, report);
    if (deckOut) *deckOut = d;
    return report;
}
Kirchhoff::DerivedControllerValues only_derived(const Kirchhoff::AssemblyReport& r) {
    REQUIRE(r.derivedControllerValues.size() == 1);
    return r.derivedControllerValues.front();
}
template <class E, class F>
E expect_error(F&& f) {
    try { f(); } catch (const E& e) { return e; }
    FAIL("expected the typed exception");
    throw std::logic_error("unreachable");
}
bool names(const std::vector<std::string>& fields, const std::string& f) {
    return std::find(fields.begin(), fields.end(), f) != fields.end();
}
std::string lower(std::string x) {
    for (auto& ch : x) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return x;
}
const std::vector<double>& vec(const Kirchhoff::NgspiceRunResult& r, const std::string& node) {
    const std::string want = lower(node);
    for (const auto& [k, v] : r.vectors)
        if (lower(k) == want || lower(k) == "v(" + want + ")") return v;
    std::string keys;
    for (const auto& [k, v] : r.vectors) keys += k + " ";
    INFO("vectors: " << keys);
    FAIL("no vector " << node);
    throw std::logic_error("unreachable");
}
// The deck's line of the leaf element named `elem` (e.g. "BPinRamp", "GPinRamp"); FAILs unless exactly one.
std::string element_line(const std::string& deck, const std::string& elem) {
    std::vector<std::string> found;
    size_t pos = 0;
    while (pos < deck.size()) {
        const size_t end = deck.find('\n', pos);
        const std::string line = deck.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
        const size_t first = line.find_first_not_of(' ');
        if (first != std::string::npos && line.compare(first, elem.size() + 1, elem + " ") == 0) found.push_back(line.substr(first));
        if (end == std::string::npos) break;
        pos = end + 1;
    }
    INFO(deck);
    REQUIRE(found.size() == 1);
    return found.front();
}
// Least-squares slope of v(t) over the samples with t in [a, b].
double slope(const std::vector<double>& t, const std::vector<double>& v, double a, double b) {
    double n = 0, st = 0, sv = 0, stt = 0, stv = 0;
    for (size_t i = 0; i < t.size(); ++i) {
        if (t[i] < a || t[i] > b) continue;
        n += 1; st += t[i]; sv += v[i]; stt += t[i] * t[i]; stv += t[i] * v[i];
    }
    REQUIRE(n >= 5);
    return (n * stv - st * sv) / (n * stt - st * st);
}

// ── ruling 230: UCC2897A ───────────────────────────────────────────────────────────────────────────────────────────────
const std::string kUcc = "TAS/data/controllers.ndjson?partNumber=UCC2897A";

// TEST INPUT: UCC2897A control stage on a 24 V input. PVDD on the input (gate rails PVDD / PGND; VIN / VDD unwired, the
// leaf has no port for them), GND / PGND
// on the ground, PMP9720's R_ON / R_OFF / R_DEL / R_SLOPE from RON / ROFF / RDEL / RSLOPE to the ground, CS on the shunt
// through PMP9720's R_F 1 kohm, OUT on the power switch's gate, AUX into 1 nF. The modulator's error input (leaf errP /
// errM, the record's controlInput: 0.2 (V - 2.5 V)) on Ra 77.3 kohm / Rb 10 kohm: 2.749 V, a 49.7 mV threshold that the
// ramp across R_F (51.19 mV/us) reaches inside t_ON.
json ucc2897a_deck(double rSlope = 100e3, bool slopeWired = true) {
    json cc = json::array({comp("U1", kUcc), comp("RON", resistor_seed(57.6e3)), comp("ROFF", resistor_seed(75e3)),
                           comp("RDEL", resistor_seed(10e3)), comp("RF", resistor_seed(1e3)), comp("CAUX", capacitor_seed(1e-9)),
                           comp("Ra", resistor_seed(77.3e3)), comp("Rb", resistor_seed(10e3))});
    std::vector<std::pair<std::string, std::string>> gnd{{"U1", "GND"}, {"U1", "PGND"}, {"RON", "2"}, {"ROFF", "2"},
                                                         {"RDEL", "2"}, {"CAUX", "2"}, {"Rb", "2"}, {"U1", "errM"}};
    json cn = json::array({net("vsup", {{"U1", "PVDD"}, {"Ra", "1"}}, "VSUP"),
                           net("ron", {{"U1", "RON"}, {"RON", "1"}}), net("roff", {{"U1", "ROFF"}, {"ROFF", "1"}}),
                           net("rdel", {{"U1", "RDEL"}, {"RDEL", "1"}}),
                           net("csp", {{"U1", "CS"}, {"RF", "1"}}), net("csf", {{"RF", "2"}}, "CS"),
                           net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                           net("out", {{"U1", "OUT"}}, "GATE"), net("aux", {{"U1", "AUX"}, {"CAUX", "1"}})});
    if (slopeWired) {
        cc.push_back(comp("RSLOPE", resistor_seed(rSlope)));
        cn.push_back(net("rslope", {{"U1", "RSLOPE"}, {"RSLOPE", "1"}}));
        gnd.push_back({"RSLOPE", "2"});
    }
    cn.push_back(net("gnd", gnd, "GND"));
    return deck(cc, cn, 24.0, 4e-5);
}
Kirchhoff::AssemblyOptions catalogue_options() {
    Kirchhoff::AssemblyOptions o;
    o.catalogueDir = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << o.catalogueDir << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!o.catalogueDir.empty());
    return o;
}
// PinRamp's A per V of the unit sawtooth: "BU1_PinRamp <n> <n> I=(<gain>)*V(slopeP,0)*...".
double pin_ramp_gain(const std::string& deck) {
    const std::string l = element_line(deck, "BU1_PinRamp");
    const size_t at = l.find("I=(");
    REQUIRE(at != std::string::npos);
    return std::stod(l.substr(at + 3));
}
// Hand values (CTAS test_ctas_ruling230): t_DEL = 11.1 pF x 10 kohm + 15 ns; t_ON = 36.1 pF x 57.6 kohm - t_DEL;
// t_OFF = 15 pF x 75 kohm + 170 ns + t_DEL.
constexpr double kTdel = 11.1e-12 * 10e3 + 15e-9;
constexpr double kTon = 36.1e-12 * 57.6e3 - kTdel;                // 1.95336 us
constexpr double kPeriod = kTon + (15e-12 * 75e3 + 170e-9 + kTdel);   // 3.37436 us

}  // namespace

TEST_CASE("UCC2897A, PMP9720's resistors: R_SLOPE 100 kohm gives the 1.727464471e-4 A/V PinRamp, 100 uA out of CS at t_ON",
          "[slopekinds][ruling230]") {
    // The catalogue row is the one with the ruling-230 ramp.
    json doc;
    doc["topology"]["stages"] = json::array({json{{"name", "s"}, {"circuit", brick("b", {}, json::array({comp("U1", kUcc)}),
                                                                                  json::array())}}});
    const json row = Kirchhoff::resolve_catalogue_uris(doc, catalogue_options().catalogueDir)
                         .at("topology").at("stages").at(0).at("circuit").at("components").at(0).at("data");
    const json& el = row.at("controller").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    REQUIRE(el.at("slopeCompensation").at("ramp").at("kind") == "currentRampByResistor");
    REQUIRE(el.at("oscillator").at("frequencyEquation").at("form") == "onOffTimeR");
    REQUIRE(row.at("controller").at("manufacturerInfo").at("datasheetInfo").at("electrical").at("gateDrive")
                .at("outputArrangement").at("kind") == "activeClamp");

    std::string d;
    const auto v = only_derived(assemble(ucc2897a_deck(), catalogue_options(), &d));
    REQUIRE(v.slopeRamp);
    CHECK(v.slopeRamp->kind == CTAS::SlopeRamp::Kind::CurrentRampByResistor);
    CHECK(v.slopeRamp->pin == "RSLOPE");
    CHECK(v.slopeRamp->k == 10.0);
    REQUIRE(v.slopeResistor);
    CHECK(v.slopeResistor->stage == "ctl");
    CHECK(v.slopeResistor->component == "RSLOPE");
    CHECK(v.slopeResistor->value == Approx(100e3));
    // The report names the kind and its fields.
    const json j = Kirchhoff::to_json(v).at("slopeRamp");
    CHECK(j == json{{"kind", "CurrentRampByResistor"}, {"pin", "RSLOPE"}, {"k", 10.0}, {"reachedAt", "oscillatorOnTime"}});
    // (k / R) (T / t_on) = 1e-4 x 3.37436 / 1.95336 = 1.727464471e-4 A per V of the unit sawtooth: R_SLOPE, R_ON, R_OFF and
    // R_DEL all reached CTAS (each moves T or t_on).
    const double g = pin_ramp_gain(d);
    CHECK(g == Approx(1.727464471e-4).epsilon(1e-9));
    CHECK(g == Approx(10.0 / 100e3 * kPeriod / kTon).epsilon(1e-9));
    // The deck runs in-process; the ramp current out of CS rises at 100 uA / t_ON = 51.19 A/s, 51.2 mV/us across R_F + Rs.
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    INFO("ngspice: " << r.error);
    REQUIRE(r.success);
    const std::vector<double>& gate = vec(r, "gate");
    const std::vector<double>& csp = vec(r, "xctl.csp");
    std::vector<double> rates;
    for (size_t i = 1; i < r.time.size(); ++i) {
        if (r.time[i] < 1e-5 || !(gate[i - 1] <= 12.0 && gate[i] > 12.0)) continue;
        size_t k = i;
        while (k < r.time.size() && gate[k] > 12.0) ++k;
        if (k == r.time.size()) break;
        const double t0 = r.time[i], t1 = r.time[k];
        rates.push_back(slope(r.time, csp, t0 + 0.2 * (t1 - t0), t0 + 0.8 * (t1 - t0)));
    }
    REQUIRE(rates.size() >= 5);
    for (const double s : rates) CHECK(s == Approx(1e-4 / kTon * (1e3 + 0.1)).epsilon(0.02));
}

TEST_CASE("UCC2897A: R_SLOPE is read from the circuit; missing, doubled or two of them is a typed refusal",
          "[slopekinds][ruling230][refusal]") {
    std::string d;
    assemble(ucc2897a_deck(200e3), catalogue_options(), &d);
    CHECK(pin_ramp_gain(d) == Approx(1.727464471e-4 / 2.0).epsilon(1e-9));
    // RSLOPE not wired.
    auto ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(ucc2897a_deck(100e3, false), catalogue_options()); });
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(names(ae.fields(), "U1.RSLOPE"));
    // RSLOPE wired with no resistor to the ground.
    json t = ucc2897a_deck(100e3, false);
    json& cc = t["topology"]["stages"][1]["circuit"];
    cc["connections"].push_back(net("rslope", {{"U1", "RSLOPE"}}));
    ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(t, catalogue_options()); });
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::ProgrammingComponentNotFound);
    CHECK(names(ae.fields(), "U1.RSLOPE"));
    // Two resistors on RSLOPE to the ground.
    json two = ucc2897a_deck();
    json& c2 = two["topology"]["stages"][1]["circuit"];
    c2["components"].push_back(comp("RSLOPE2", resistor_seed(100e3)));
    for (auto& n : c2["connections"]) {
        if (n["name"] == "rslope") n["endpoints"].push_back({{"component", "RSLOPE2"}, {"pin", "1"}});
        if (n["name"] == "gnd") n["endpoints"].push_back({{"component", "RSLOPE2"}, {"pin", "2"}});
    }
    ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(two, catalogue_options()); });
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::AmbiguousTimingComponent);
    CHECK(names(ae.fields(), "U1.RSLOPE"));
}

// ── ruling 235: LM5045 ─────────────────────────────────────────────────────────────────────────────────────────────────
namespace {
json lm5045() {
    const std::string path = std::string(KH_CTAS_DIR) + "/tests/fixtures/lm5045.json";
    INFO("fixture " << path);
    std::ifstream f(path);
    REQUIRE(f.good());
    json d = json::parse(f);
    REQUIRE(d.at("controller").at("manufacturerInfo").at("reference") == "LM5045");
    // TEST INPUTS (CTAS test_ctas_ruling235.cpp): the row states none of these yet.
    json& ds = d["controller"]["manufacturerInfo"]["datasheetInfo"];
    ds["controlLaw"] = {{"controlScheme", "peakCurrentMode"}, {"currentSense", {{"pin", "RAMP"}, {"internalGain", 1.0}}}};
    ds["electrical"]["controlInput"] = {{"pin", "COMP"}, {"offset", {{"nominal", 0.0}}}, {"gain", {{"nominal", 1.0}}}};
    ds["electrical"]["oscillator"] = {{"programming", "fixed"}, {"fixedFrequency", {{"nominal", 400e3}}}};
    ds["electrical"]["slopeCompensation"] = {{"source", "external"},
        {"ramp", {{"kind", "pinCurrentPerCycle"}, {"pin", "SLOPE"}, {"pinCurrentAmplitude", 1e-4}}}};
    return d;
}
// TEST INPUT: LM5045 control stage on a 12 V input. VIN / VCC unwired (its leaf has no supply ports; the gate rails are
// the caller's 10 V / 0 V), AGND / PGND on the ground, RAMP (the sensed pin)
// on the shunt through Rf 1 kohm, the sheet's R_SLOPE 1.67 kohm (SNVS699I Eq 5 example) from SLOPE to the ground, the leaf's
// gate port on the power switch's gate (the row lists no gate / pwmOutput pin), errP / errM on Ra 10 kohm / Rb 1 kohm.
json lm5045_deck(bool slopeWired = true) {
    json cc = json::array({comp("U1", lm5045()), comp("Rf", resistor_seed(1e3)), comp("RSLOPE", resistor_seed(1.67e3)),
                           comp("Ra", resistor_seed(10e3)), comp("Rb", resistor_seed(1e3))});
    std::vector<std::pair<std::string, std::string>> gnd{{"U1", "AGND"}, {"U1", "PGND"}, {"RSLOPE", "2"}, {"Rb", "2"}, {"U1", "errM"}};
    json cn = json::array({net("vsup", {{"Ra", "1"}}, "VSUP"),
                           net("rampp", {{"U1", "RAMP"}, {"Rf", "1"}}), net("csf", {{"Rf", "2"}}, "CS"),
                           net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}), net("gate", {{"U1", "gate"}}, "GATE")});
    std::vector<std::pair<std::string, std::string>> slope{{"RSLOPE", "1"}};
    if (slopeWired) slope.push_back({"U1", "SLOPE"});
    cn.push_back(net("slope", slope));
    cn.push_back(net("gnd", gnd, "GND"));
    return deck(cc, cn, 12.0, 2e-5);
}
Kirchhoff::AssemblyOptions lm5045_options() {
    Kirchhoff::AssemblyOptions o;
    o.controllers["ctl.U1"].driveHigh = 10.0;   // TEST INPUT gate rails, as in CTAS test_ctas_ruling235
    o.controllers["ctl.U1"].driveLow = 0.0;
    return o;
}
}  // namespace

TEST_CASE("LM5045: SLOPE and the analog ground are the leaf's slopeCurrentP / slopeCurrentM; 100 uA x 400 kHz across "
          "R_SLOPE 1.67 kohm rises at 66.8 mV/us",
          "[slopekinds][ruling235]") {
    std::string d;
    const auto v = only_derived(assemble(lm5045_deck(), lm5045_options(), &d));
    REQUIRE(v.slopeRamp);
    CHECK(v.slopeRamp->kind == CTAS::SlopeRamp::Kind::PinCurrentPerCycle);
    CHECK(v.slopeRamp->pin == "SLOPE");
    CHECK_FALSE(v.slopeResistor);   // the ramp reads no resistor
    CHECK(Kirchhoff::to_json(v).at("slopeRamp") ==
          json{{"kind", "PinCurrentPerCycle"}, {"pin", "SLOPE"}, {"pinCurrentAmplitude", 1e-4}});
    // The leaf's 100 uA per V of the unit sawtooth, from slopeCurrentM (the analog ground: the ctl net GND) into
    // slopeCurrentP (SLOPE's net, slope) in the flattened deck.
    CHECK(element_line(d, "GU1_PinRamp") == "GU1_PinRamp GND slope U1__slopeP 0 0.0001");
    // The run: V(SLOPE) = I_SLOPE(t) x 1.67 kohm, a sawtooth rising at 100 uA x 400 kHz x 1.67 kohm = 66.8 mV/us, reset at
    // every clock edge to 0, peak 167 mV.
    const auto r = Kirchhoff::run_ngspice_in_process(d);
    INFO("ngspice: " << r.error);
    REQUIRE(r.success);
    const std::vector<double>& s = vec(r, "xctl.slope");
    const double peak = *std::max_element(s.begin(), s.end());
    CHECK(peak == Approx(1e-4 * 1.67e3).epsilon(0.02));
    // The clock edges: V(SLOPE) falls from above 3/4 of its peak to below 1/4 of it within 50 ns (the unit sawtooth's
    // 2.5 ns fall, over however many time steps ngspice takes there).
    std::vector<double> resets;
    double lastHigh = -1.0;
    for (size_t i = 0; i < r.time.size(); ++i) {
        if (s[i] > 0.75 * peak) lastHigh = r.time[i];
        else if (s[i] < 0.25 * peak && lastHigh >= 0.0 && r.time[i] - lastHigh < 5e-8) {
            resets.push_back(r.time[i]);
            lastHigh = -1.0;
        }
    }
    REQUIRE(resets.size() >= 5);
    for (size_t i = 1; i < resets.size(); ++i) {
        const double t0 = resets[i - 1], t1 = resets[i];
        CHECK(t1 - t0 == Approx(2.5e-6).epsilon(0.01));
        CHECK(slope(r.time, s, t0 + 0.2 * (t1 - t0), t0 + 0.8 * (t1 - t0)) == Approx(66.8e3).epsilon(0.02));
    }
}

TEST_CASE("LM5045: an unwired SLOPE pin is a typed refusal naming it", "[slopekinds][ruling235][refusal]") {
    const auto ae = expect_error<Kirchhoff::AssemblerError>([&] { assemble(lm5045_deck(false), lm5045_options()); });
    CHECK(ae.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(names(ae.fields(), "U1.SLOPE"));
}
