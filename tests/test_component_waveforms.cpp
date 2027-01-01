// component_waveforms — per-component V/I for every non-magnetic power part, from one ngspice run.
//
// The critical invariant this guards: the reconstructed device-current tokens (@<L>.x<stage>.<L><ref>[k])
// and terminal nodes match what the deck actually simulates. So the key test compares the map against
// ground truth — every non-magnetic component the API reports MUST correspond to a real @dev vector in a
// savecurrents run, and the physics of the extracted waveforms must be sane (diode current one-signed,
// cap mean current ~0, switch V_DS peak ~ the blocking voltage).

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "Kirchhoff.hpp"
#include "KirchhoffApi.hpp"
#include "CatalogueResolver.hpp"
#include "NgspiceRunner.hpp"
#include "DatasheetModels.hpp"
#include "SasConverter.hpp"
#include "DimensionJson.hpp"   // PEAS::resolve_dimensional_values (V_F is a dimensionWithTolerance, ruling 231)
#include "TasAssembler.hpp"

#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <string>

using json = nlohmann::json;

namespace {
json spec_for(double vin, double vout, double power, double fsw, double eta = 0.9, int periods = 60) {
    json s;
    s["designRequirements"]["efficiency"] = eta;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.9}, {"nominal", vin}, {"maximum", vin * 1.1}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({ {{"name", "out"}, {"voltage", {{"nominal", vout}}}} });
    s["operatingPoints"] = json::array({ {{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}} });
    s["config"]["tranStopTime"] = periods / fsw;   // short, just enough to settle for a fast test
    return s;
}

// peak/rms/average of a signal side, reading the processed block the API emits.
double proc(const json& comp, const char* side, const char* field) {
    return comp.at(side).at("processed").at(field).get<double>();
}
}  // namespace

TEST_CASE("component_waveforms: buck exposes Q1/D1/Cout with sane physics", "[components][buck]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const std::string out = Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})");
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json j = json::parse(out);
    REQUIRE(j.at("engine") == "ngspice");
    REQUIRE(j.at("referencePeriod").get<double>() == Catch::Approx(1e-5));

    std::map<std::string, json> byRef;
    for (const auto& c : j.at("components")) byRef[c.at("ref").get<std::string>()] = c;

    // the buck power path: main switch, freewheel diode, output cap — all present, each with V and I
    REQUIRE(byRef.count("Q1"));
    REQUIRE(byRef.count("D1"));
    REQUIRE(byRef.count("Cout"));
    for (const char* ref : {"Q1", "D1", "Cout"}) {
        const json& c = byRef.at(ref);
        REQUIRE(c.at("current").at("waveform").at("data").size() == 128);
        REQUIRE(c.contains("voltage"));
        REQUIRE(c.at("voltage").at("waveform").at("data").size() == 128);
    }

    CHECK(byRef.at("Q1").at("kind") == "mosfet");
    CHECK(byRef.at("D1").at("kind") == "diode");
    CHECK(byRef.at("Cout").at("kind") == "capacitor");

    // physics sanity (ideal deck):
    //  * switch V_DS peak reaches ~Vin (the switch blocks the full input when off)
    CHECK(proc(byRef.at("Q1"), "voltage", "peak") == Catch::Approx(48.0).margin(8.0));
    //  * the output cap's mean current is ~0 in steady state (charge balance)
    CHECK(std::abs(proc(byRef.at("Cout"), "current", "average")) < 0.3);
    //  * the switch carries real current (peak > the ~5 A load)
    CHECK(proc(byRef.at("Q1"), "current", "peak") > 3.0);
}

TEST_CASE("realize_tas derives real-conduction semiconductor models from requirements", "[components][realize]") {
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const json real = Kirchhoff::derive_datasheet_models(tas);

    // Q1 gains a manufacturerInfo whose onResistance == the design's maximumOnResistance requirement,
    // and D1 a forwardVoltage == its maximumForwardVoltage — real values, nothing fabricated.
    auto findComp = [](const json& t, const std::string& ref) -> json {
        for (const auto& st : t.at("topology").at("stages"))
            if (st.contains("circuit") && st.at("circuit").is_object())
                for (const auto& c : st.at("circuit").at("components"))
                    if (c.value("name", std::string{}) == ref) return c;
        return json{};
    };
    const json q1 = findComp(real, "Q1");
    const json d1 = findComp(real, "D1");
    const auto& qElec = q1.at("data").at("semiconductor").at("mosfet").at("manufacturerInfo")
                          .at("datasheetInfo").at("electrical");
    CHECK(qElec.at("onResistance").get<double>()
          == Catch::Approx(q1.at("data").at("inputs").at("designRequirements").at("maximumOnResistance").get<double>()));
    // no fabricated parasitics
    CHECK_FALSE(qElec.contains("outputCapacitance"));
    CHECK_FALSE(qElec.contains("bodyDiodeForwardVoltage"));
    CHECK(PEAS::resolve_dimensional_values(d1.at("data").at("semiconductor").at("diode").at("manufacturerInfo")
            .at("datasheetInfo").at("electrical").at("forwardVoltage"), PEAS::DimensionalValues::MAXIMUM)
          == Catch::Approx(d1.at("data").at("inputs").at("designRequirements").at("maximumForwardVoltage").get<double>()));
    // stored as a schema-valid dimensionWithTolerance: the requirement's MAXIMUM bound, nothing else (ruling 231)
    CHECK(d1.at("data").at("semiconductor").at("diode").at("manufacturerInfo").at("datasheetInfo").at("electrical")
              .at("forwardVoltage")
          == json{{"maximum", d1.at("data").at("inputs").at("designRequirements").at("maximumForwardVoltage")}});

    // idempotent: a second pass changes nothing
    CHECK(Kirchhoff::derive_datasheet_models(real) == real);

    // SAS lowers a DATASHEET semiconductor from its curves (cossVsVds + bodyDiodeVf for a MOSFET,
    // forwardVoltageVsCurrent for a diode). A requirements-derived model states single points only, so SAS
    // refuses it with the typed reason, even at a stated junction temperature (Alf 2026-12-08). Whether
    // derive_datasheet_models should synthesise labelled curves is the follow-up question (ABT #3477).
    const PEAS::Fidelity datasheet(PEAS::Fidelity::Origin::DATASHEET);
    const auto refusal = [](const std::function<void()>& f) -> std::optional<SAS::SasErrorReason> {
        try { f(); } catch (const SAS::SasConversionError& e) { return e.reason(); }
        return std::nullopt;
    };
    Kirchhoff::AssemblyOptions at25;
    at25.junctionTemperature = 25.0;
    const auto deckRefusal = refusal([&] { (void)Kirchhoff::tas_to_ngspice(real, datasheet, at25); });
    REQUIRE(deckRefusal.has_value());
    CHECK(*deckRefusal == SAS::SasErrorReason::CossCurveMissing);
    // each derived part on its own: Q1 has no Coss curve, D1 no forward curve
    const auto q1Refusal = refusal([&] {
        (void)SAS::sas_lower(q1.at("data"), datasheet, SAS::SasLoweringRequest::spice_diode_card(25.0, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE), "Q1"); });
    REQUIRE(q1Refusal.has_value());
    CHECK(*q1Refusal == SAS::SasErrorReason::CossCurveMissing);
    const auto d1Refusal = refusal([&] {
        (void)SAS::sas_lower(d1.at("data"), datasheet, SAS::SasLoweringRequest::spice_diode_card(25.0, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE), "D1"); });
    REQUIRE(d1Refusal.has_value());
    CHECK(*d1Refusal == SAS::SasErrorReason::DiodeCurveMissing);
}

TEST_CASE("component_waveforms extracts real (multi-atom) devices via datasheet fidelity", "[components][realize]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    // Bind real TAS catalogue parts into a 48 V -> 12 V, 60 W buck and simulate at DATASHEET fidelity with the
    // junction temperature stated as 25 degC: Q1 = Infineon IPP129N10NF2S (100 V / 12.9 mOhm, part.subType
    // nChannel; SAS lowers it from its own datasheet Ron, Vth, Coss and body-diode curves -> multi-atom switch +
    // Coss + body diode), D1 = Vishay V10PM10-M3/H (100 V / 10 A Schottky, forward curve). This proves the
    // prefix-match handles the real-fidelity multi-atom token path. Every power part must still be present with a
    // 128-pt current. RED until the curve Coss emitter converges (ABT #3480): the run aborts TIMESTEP_TOO_SMALL.
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const auto record = [](const std::string& catalogue, const std::string& pn) {
        const std::string dir = KH_TAS_CATALOGUE_DIR;
        INFO("KH_TAS_CATALOGUE_DIR='" << dir << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
        REQUIRE(!dir.empty());
        json stage;
        stage["name"] = "s";
        stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"connections", json::array()},
            {"components", json::array({json{{"name", "X"}, {"data", "TAS/data/" + catalogue + ".ndjson?partNumber=" + pn}}})}};
        json doc;
        doc["topology"]["stages"] = json::array({stage});
        return Kirchhoff::resolve_catalogue_uris(doc, dir).at("topology").at("stages").at(0).at("circuit")
            .at("components").at(0).at("data");
    };
    const json q1 = record("mosfets", "IPP129N10NF2S");
    const json d1 = record("diodes", "V10PM10-M3/H");
    REQUIRE(q1.at("semiconductor").at("mosfet").at("manufacturerInfo").at("datasheetInfo").at("part").at("subType")
            == "nChannel");
    int bound = 0;
    for (auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (auto& c : st.at("circuit").at("components")) {
                if (c.value("name", std::string{}) == "Q1") { c["data"] = q1; ++bound; }
                if (c.value("name", std::string{}) == "D1") { c["data"] = d1; ++bound; }
            }
    REQUIRE(bound == 2);
    const std::string out = Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"DATASHEET"})", "{}", 25.0);
    // A refusal crosses as the coded envelope "Exception: {"error":{"code":...}}" (ApiError.hpp).
    INFO(out.substr(0, 800));
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json j = json::parse(out);
    REQUIRE(j.at("engine") == "ngspice");
    std::set<std::string> refs;
    for (const auto& c : j.at("components")) {
        REQUIRE(c.at("current").at("waveform").at("data").size() == 128);
        refs.insert(c.at("ref").get<std::string>());
    }
    CHECK(refs.count("Q1"));
    CHECK(refs.count("D1"));
    CHECK(refs.count("Cout"));
}

TEST_CASE("component_waveforms map matches the deck's savecurrents devices", "[components][invariant]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    // LLC is the stress case: switches, body diodes, rectifier diodes, resonant + balancing + snubber
    // caps/resistors. Every non-magnetic component the API reports must be a device the sim actually has.
    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec_for(400, 12, 240, 100000, 0.9, 40)));
    const json j = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})"));
    REQUIRE(j.at("components").size() >= 6);   // Q1,Q2,Dq1,Dq2,D1,D2,Chi,Clo,Cr,Cout,Rbal*,Rsn*,Csn*...

    // Ground truth: run the deck ourselves and collect the @device[...] current vectors present.
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    REQUIRE(deck.find("\n.save @") != std::string::npos);   // the device currents (ruling 177: explicit .save lines)
    Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    REQUIRE(r.success);

    // every reported component carries a 128-pt current, and its kind is a real power part
    for (const auto& c : j.at("components")) {
        REQUIRE(c.at("current").at("waveform").at("data").size() == 128);
        const std::string kind = c.at("kind").get<std::string>();
        CHECK((kind == "mosfet" || kind == "diode" || kind == "capacitor" || kind == "resistor"));
    }

    // at least the two half-bridge switches and the two rectifier diodes must be present by ref
    std::set<std::string> refs;
    for (const auto& c : j.at("components")) refs.insert(c.at("ref").get<std::string>());
    CHECK(refs.count("Q1"));
    CHECK(refs.count("Q2"));
    CHECK(refs.count("D1"));
    CHECK(refs.count("D2"));
    CHECK(refs.count("Cout"));

    // rectifier diode current is one-signed (it only conducts forward) — a real extraction, not noise
    for (const auto& c : j.at("components")) {
        if (c.at("ref") != "D1") continue;
        const auto& data = c.at("current").at("waveform").at("data");
        double mn = 1e30, mx = -1e30;
        for (const auto& v : data) { double x = v.get<double>(); mn = std::min(mn, x); mx = std::max(mx, x); }
        CHECK(mx > 0.5);                 // it conducts
        CHECK(mn > -std::abs(mx) * 0.1); // negligible reverse current (ideal diode)
    }
}

// ABT #3013: DeviceCurrents::NOT_SAVED (AssemblyOptions) leaves the device-current saves out of the deck: the run keeps node
// voltages and source / inductor branch currents only, with the same time points and values, and none of the @dev
// terminal-current vectors (a fraction of the memory on long runs). SAVED, the default, keeps them for the overlays.
TEST_CASE("DeviceCurrents::NOT_SAVED drops only the device-current saves; the run is otherwise identical",
          "[components][lean-saves]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const PEAS::Fidelity fidelity(PEAS::Fidelity::Origin::REQUIREMENTS);
    Kirchhoff::AssemblyOptions lean;
    lean.deviceCurrents = Kirchhoff::DeviceCurrents::NOT_SAVED;
    const std::string saved = Kirchhoff::tas_to_ngspice(tas, fidelity);
    const std::string notSaved = Kirchhoff::tas_to_ngspice(tas, fidelity, lean);
    CHECK(Kirchhoff::tas_to_ngspice(tas, fidelity, Kirchhoff::AssemblyOptions{}) == saved);   // SAVED is the default
    // SAVED writes the device currents as `.save all` + `.save @dev[key]` lines (ruling 177 of ABT #3049; it was
    // `.options savecurrents` before), NOT_SAVED writes none of them
    CHECK(saved.find("savecurrents") == std::string::npos);
    CHECK(notSaved.find("savecurrents") == std::string::npos);
    CHECK(saved.find("\n.save @") != std::string::npos);
    CHECK(notSaved.find("\n.save") == std::string::npos);
    std::string savedWithout;
    {
        std::istringstream in(saved);
        for (std::string l; std::getline(in, l);)
            if (l.rfind(".save ", 0) != 0) savedWithout += l + "\n";
    }
    CHECK(savedWithout == notSaved);   // nothing else in the deck changes

    const Kirchhoff::NgspiceRunResult rs = Kirchhoff::run_ngspice_in_process(saved);
    const Kirchhoff::NgspiceRunResult rn = Kirchhoff::run_ngspice_in_process(notSaved);
    REQUIRE(rs.success);
    REQUIRE(rn.success);
    std::size_t devSaved = 0, devNotSaved = 0;
    for (const auto& [name, v] : rs.vectors) devSaved += name.rfind("@", 0) == 0;
    for (const auto& [name, v] : rn.vectors) devNotSaved += name.rfind("@", 0) == 0;
    INFO(devSaved << " @dev vectors saved, " << devNotSaved << " not saved");
    CHECK(devSaved > 0);
    CHECK(devNotSaved == 0);
    // Same run: identical time base and every vector the lean run keeps (Vout among them) equal to the last bit.
    REQUIRE(rn.time == rs.time);
    REQUIRE(rn.vectors.count("vout") == 1);
    for (const auto& [name, v] : rn.vectors) {
        INFO(name);
        REQUIRE(rs.vectors.count(name) == 1);
        CHECK(rs.vectors.at(name) == v);
    }
}

TEST_CASE("component_waveforms exposes the converter's own rails, not just its parts",
          "[components][rails]") {
    // ABT #905 follow-up. Without these the wizard's converter view can only show the output rail
    // indirectly, as the output capacitor's voltage. The rails are emitted FLAT ({data,time}) because
    // that is the shape ConverterWizardBase.convertConverterWaveforms consumes for them, while
    // components stay nested under {waveform, processed}.
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const json j = json::parse(
        Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})"));

    REQUIRE(j.contains("inputVoltage"));
    REQUIRE(j.at("inputVoltage").at("data").size() == 128);
    REQUIRE(j.at("inputVoltage").at("time").size() == 128);
    REQUIRE(j.contains("outputVoltages"));
    REQUIRE(j.at("outputVoltages").size() == 1);
    REQUIRE(j.at("outputVoltages").at(0).at("data").size() == 128);

    // The rails must carry the actual operating point, not a placeholder.
    double vinSum = 0, voutSum = 0;
    for (const auto& x : j.at("inputVoltage").at("data")) vinSum += x.get<double>();
    for (const auto& x : j.at("outputVoltages").at(0).at("data")) voutSum += x.get<double>();
    const double vinAvg = vinSum / 128.0, voutAvg = voutSum / 128.0;
    INFO("Vin avg = " << vinAvg << ", Vout avg = " << voutAvg);
    CHECK(vinAvg == Catch::Approx(48).margin(2));
    CHECK(voutAvg == Catch::Approx(12).margin(3));

    // "Input Current" must read as the current the converter DRAWS, not SPICE's into-the-plus-terminal
    // source convention — otherwise a working converter plots a negative input current.
    if (j.contains("inputCurrent") && !j.at("inputCurrent").is_null()) {
        double iSum = 0;
        for (const auto& x : j.at("inputCurrent").at("data")) iSum += x.get<double>();
        INFO("Iin avg = " << iSum / 128.0);
        CHECK(iSum / 128.0 > 0.0);
    }

    // Currents come from the synthesized source / load branches when ngspice saved them.
    if (j.contains("outputCurrents") && !j.at("outputCurrents").at(0).is_null()) {
        double iSum = 0;
        for (const auto& x : j.at("outputCurrents").at(0).at("data")) iSum += x.get<double>();
        INFO("Iout avg = " << iSum / 128.0);
        CHECK(std::fabs(iSum / 128.0) == Catch::Approx(5).margin(2));   // 60 W / 12 V
    }
}

// ── Live-schematic signals (ABT #2724) ─────────────────────────────────────────────────────────────
// The schematic block carries every pin's node, every node's voltage and every winding's current. The
// strongest check of the sign conventions the web view relies on (switch drain->source, diode
// anode->cathode, R/C pin 1->2, winding start->end) is Kirchhoff's current law itself: at every node
// whose attached pins ALL have a known current, the currents drawn into those pins must sum to zero at
// every sample. A wrong sign on any device kind breaks it at the first node that device touches.
namespace {
struct KclReport { int closedNodes = 0; std::set<size_t> openSamples; double worst = 0.0; double scale = 0.0; std::string where; };  // worst = |sum| / sum|terms|

KclReport kcl_closure(const json& tas, const json& j) {
    const json& sch = j.at("schematic");
    // per current key: pin -> sign of the device current drawn INTO that pin, and the samples
    std::map<std::string, std::vector<double>> cur;
    std::map<std::string, std::map<std::string, double>> pinSign;
    for (const auto& c : j.at("components")) {
        const std::string ref = c.at("ref"), kind = c.at("kind");
        std::vector<double> d;
        for (const auto& x : c.at("current").at("waveform").at("data")) d.push_back(x.get<double>());
        cur[ref] = d;
        if (kind == "mosfet") pinSign[ref] = {{"drain", 1.0}, {"source", -1.0}};
        else if (kind == "diode") pinSign[ref] = {{"anode", 1.0}, {"cathode", -1.0}};
        else pinSign[ref] = {{"1", 1.0}, {"2", -1.0}};
    }
    for (const auto& w : sch.at("windings")) {
        const std::string key = w.at("ref").get<std::string>() + "#" + w.at("start").get<std::string>();
        std::vector<double> d;
        for (const auto& x : w.at("current")) d.push_back(x.get<double>());
        cur[key] = d;
        pinSign[key] = {{w.at("start").get<std::string>(), 1.0}, {w.at("end").get<std::string>(), -1.0}};
    }
    // node -> the (current key, sign) of every pin on it; a pin with no known current opens the node
    std::map<std::string, std::vector<std::pair<std::string, double>>> at;
    std::set<std::string> open;
    for (const auto& [rp, nodeJ] : sch.at("pins").items()) {
        const std::string node = nodeJ.get<std::string>();
        const std::string ref = rp.substr(0, rp.find('|')), pin = rp.substr(rp.find('|') + 1);
        if (pin == "gate") continue;   // control terminal of an ideal switch: carries no current
        bool found = false;
        for (const auto& [key, signs] : pinSign) {
            if (key != ref && key.rfind(ref + "#", 0) != 0) continue;
            auto s = signs.find(pin);
            if (s == signs.end()) continue;
            at[node].push_back({key, s->second});
            found = true;
        }
        if (!found) open.insert(node);
    }
    // external ports (source, loads) inject currents no pin shows
    for (const auto& ic : tas.at("topology").value("interStageConnections", json::array()))
        if (ic.value("kind", std::string{}) == "externalPort") {
            std::string n = ic.at("name").get<std::string>();
            for (char& ch : n) ch = (char)std::tolower((unsigned char)ch);
            open.insert(n);
        }
    open.insert("0");
    KclReport rep;
    for (const auto& [k, v] : cur) for (double x : v) rep.scale = std::max(rep.scale, std::abs(x));
    for (const auto& [node, terms] : at) {
        if (open.count(node) || terms.size() < 2) continue;
        ++rep.closedNodes;
        for (size_t i = 0; i < 128; ++i) {
            // Residual relative to the current flowing through the node at that instant. ngspice reports a
            // diode's current from its junction law at the converged voltage, so a conducting rectifier
            // closes KCL only to a few percent (4 % measured on the LLC secondary); a wrong sign on any
            // term gives a residual of the order of the whole node current (ratio near 1).
            double sum = 0.0, through = 0.0;
            for (const auto& [key, sign] : terms) { sum += sign * cur.at(key).at(i); through += std::abs(cur.at(key).at(i)); }
            if (through < 0.02 * rep.scale) continue;   // a node idling between edges says nothing
            const double ratio = std::abs(sum) / through;
            if (ratio >= 0.1) rep.openSamples.insert(i);
            if (ratio > rep.worst) {
                rep.worst = ratio;
                rep.where = node + " @sample " + std::to_string(i) + ":";
                for (const auto& [key, sign] : terms) rep.where += " " + key + "=" + std::to_string(sign * cur.at(key).at(i));
            }
        }
    }
    return rep;
}
}  // namespace

TEST_CASE("component_waveforms carries node voltages and winding currents for a live schematic",
          "[components][schematic]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(48, 12, 60, 100000)));
    const json j = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})"));
    REQUIRE(j.contains("schematic"));
    const json& sch = j.at("schematic");
    REQUIRE(sch.at("time").size() == 128);
    REQUIRE(sch.at("pins").contains("Q1|drain"));
    REQUIRE(sch.at("pins").contains("Q1|source"));
    // every node a pin sits on is a vector of the run (an ideal deck saves them all), ground included
    for (const auto& [rp, node] : sch.at("pins").items()) {
        INFO(rp << " -> " << node);
        CHECK(sch.at("nodes").contains(node.get<std::string>()));
    }
    // the input port is the node the high-side switch's drain sits on
    std::string inNode;
    for (const auto& p : sch.at("ports")) if (p.at("direction") == "input" && p.at("node") != "0") inNode = p.at("node");
    CHECK(inNode == sch.at("pins").at("Q1|drain").get<std::string>());
    // the switch node swings between ~0 and ~Vin
    const std::string sw = sch.at("pins").at("Q1|source");
    double mn = 1e30, mx = -1e30;
    for (const auto& x : sch.at("nodes").at(sw)) { mn = std::min(mn, x.get<double>()); mx = std::max(mx, x.get<double>()); }
    CHECK(mx == Catch::Approx(48).margin(4));
    CHECK(mn < 2.0);
    // the inductor's winding current is there, and its mean is the 5 A load current (60 W / 12 V)
    REQUIRE(sch.at("windings").size() == 1);
    double sum = 0;
    for (const auto& x : sch.at("windings").at(0).at("current")) sum += x.get<double>();
    CHECK(std::abs(sum / 128.0) == Catch::Approx(5).margin(1));

    const KclReport k = kcl_closure(tas, j);
    INFO("closed nodes " << k.closedNodes << ", worst residual " << k.worst << " of the node current at " << k.where
         << ", largest current " << k.scale << " A");
    CHECK(k.closedNodes >= 1);
    CHECK(k.worst < 0.1);
}

TEST_CASE("live-schematic signals close KCL on a transformer converter", "[components][schematic]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec_for(400, 12, 240, 100000, 0.9, 40)));
    const json j = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})"));
    const json& sch = j.at("schematic");
    // the transformer reports its primary and secondaries, the resonant inductor its one winding
    INFO("windings: " << sch.at("windings").dump().substr(0, 400));
    CHECK(sch.at("windings").size() >= 3);
    const KclReport k = kcl_closure(tas, j);
    INFO("closed nodes " << k.closedNodes << ", worst residual " << k.worst << " of the node current at " << k.where
         << ", largest current " << k.scale << " A");
    CHECK(k.closedNodes >= 3);
    // A sample that falls on a switching edge catches the currents mid-change, so where the 128 samples fall against the
    // edges decided this check (moving fsw by 0.1 % took the worst residual from 0.0006 to 0.85). At most one sample per
    // edge of the period (two gates, on and off) may be open (Alf 2026-12-25); a wrong sign opens nearly every sample.
    INFO("samples off by 10 % or more: " << k.openSamples.size());
    CHECK(k.openSamples.size() <= 4);
}

// ── ABT #2731 / #2732: the web's default flyback (36/48/60 V -> 12 V, 24 W, 100 kHz, 1.5 kV isolation) ─────────
namespace {
json default_flyback_spec(double periods) {
    json s;
    s["designRequirements"] = {{"efficiency", 0.9}, {"inputType", "dc"},
                               {"inputVoltage", {{"nominal", 48}, {"minimum", 36}, {"maximum", 60}}},
                               {"switchingFrequency", {{"nominal", 100e3}}}, {"isolationVoltage", 1500},
                               {"outputs", json::array({{{"name", "out"}, {"voltage", {{"nominal", 12}}},
                                                         {"regulation", "voltage"}}})}};
    s["operatingPoints"] = json::array({{{"name", "full_load"}, {"inputVoltage", 48}, {"ambientTemperature", 25},
                                         {"outputs", json::array({{{"name", "out"}, {"power", 24}}})}}});
    s["config"]["tranStopTime"] = periods / 100e3;
    return s;
}
json default_flyback_tas(double periods) {
    const json r = json::parse(Kirchhoff::api::process_converter("flyback", default_flyback_spec(periods).dump(), "ngspice"));
    return r.at("tas");
}
}  // namespace

TEST_CASE("component_waveforms settles a DC run itself and refuses one capped short of steady state",
          "[components][steady]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("Kirchhoff built without libngspice");
    const json tas = default_flyback_tas(102);   // the TAS's own stop time no longer bounds the component run
    // Capped at 102 periods (the web's former 100 + 2): the flyback starts near its steady state (ABT #3988), and 1.5 % of
    // the input power still goes into the capacitors.
    const std::string cut = Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})",
                                                                R"({"maxPeriods":102})");
    REQUIRE(cut.rfind("Exception: ", 0) == 0);
    const json err = json::parse(cut.substr(std::string("Exception: ").size())).at("error");
    CHECK(err.at("code") == "NOT_STEADY_STATE");
    CHECK(err.at("data").at("storedFraction").get<double>() > 0.01);
    CHECK(err.at("data").at("storedLimit").get<double>() == Catch::Approx(0.01));
    CHECK(err.at("data").at("simulatedTime").get<double>() == Catch::Approx(102 / 100e3).epsilon(1e-3));

    // Uncapped (default 6000): the run stops at the first steady check, long before the cap. The flyback's
    // Vout reaches 11.98 V within ~350 periods (raw ngspice: 12.12 V at 300, 11.98 V from 350 on).
    const json ok = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})", "{}"));
    REQUIRE(ok.contains("steadyState"));
    const json& st = ok.at("steadyState");
    CHECK(st.at("storedFraction").get<double>() <= 0.01);
    CHECK(st.at("outputDrift").get<double>() <= 0.01);
    const double periods = st.at("simulatedTime").get<double>() * 100e3;
    INFO("stopped after " << periods << " periods");
    CHECK(periods >= 100.0);
    CHECK(periods < 1000.0);
}

TEST_CASE("component_waveforms: a run that ends on a switching edge is judged by its period means", "[components][steady]") {
    // The web's asymmetric half-bridge: settled, but its transformer's current is mid-edge where the period ends, and
    // the value there moved by 7 % of the peak between two periods. The run went to its cap and was refused.
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    const json spec = json::parse(R"({"designRequirements":{"inputType":"dc","efficiency":0.95,
        "inputVoltage":{"minimum":360,"nominal":400,"maximum":440},"switchingFrequency":{"nominal":100000},
        "outputs":[{"name":"out","voltage":{"nominal":12},"regulation":"voltage"}]},
        "operatingPoints":[{"name":"full_load","inputVoltage":400,"outputs":[{"name":"out","power":200}]}],
        "config":{"maximumDutyCycle":0.7,"rectifierType":"centerTapped","operatingDutyCycle":0.3}})");
    const json tas = Kirchhoff::build_ahb_tas(Kirchhoff::design_ahb(spec));
    const std::string raw = Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})", R"({"at":"auto"})");
    INFO(raw.substr(0, 600));
    REQUIRE(raw.rfind("Exception:", 0) != 0);
    const json steady = json::parse(raw).at("steadyState");
    CHECK(steady.at("windingStep").get<double>() < 0.1 * steady.at("windingStepLimit").get<double>());
}

TEST_CASE("component period statistics come from the raw run, not the 128-point grid", "[components][stats]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("Kirchhoff built without libngspice");
    // The former clamp RC across the flyback primary (100 ohm, 140 pF) switched in tau = 14 ns, a fifth of the grid's
    // 78 ns spacing: read off the grid its resistor took 0.42 W (196 % of its 0.24 W rating). Now it is the resistor of the
    // diode clamp, across the clamp capacitor (ABT #4227). The reference here is
    // independent of component_waveforms: ngspice's own INTEG of v^2/R over the same window of the same deck.
    const json tas = default_flyback_tas(1000);   // the reference deck runs past the auto-settled stop
    const json w = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})", "{}"));
    const json* rclmp = nullptr;
    for (const auto& c : w.at("components")) if (c.at("ref") == "Rclmp") rclmp = &c;
    REQUIRE(rclmp != nullptr);
    const double pStats = rclmp->at("periodStats").at("powerMean").get<double>();

    const double t0 = w.at("window").at("start").get<double>(), t1 = w.at("window").at("end").get<double>();
    std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    deck = deck.substr(0, deck.find(".control"));
    // the assembler's names: the clamp sits in stage "inverter" between its internal node clmp and the input rail
    double ohms = 0.0, rating = 0.0;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").contains("components"))
            for (const auto& c : st.at("circuit").at("components"))
                if (c.at("name") == "Rclmp") {
                    const json& dr = c.at("data").at("inputs").at("designRequirements");
                    ohms = dr.at("resistance").at("nominal").get<double>();
                    rating = dr.at("powerRating").get<double>();
                }
    REQUIRE(ohms > 0.0);
    std::ostringstream ctl;
    ctl.precision(15);
    ctl << ".control\nrun\nlet vr = v(xinverter.clmp)-v(vin)\nlet pr = vr*vr/" << ohms << "\n"
        << "meas tran er INTEG pr from=" << t0 << " to=" << t1 << "\n.endc\n.end\n";
    const std::string out = Kirchhoff::run_ngspice_console(deck + ctl.str());
    std::smatch m;
    REQUIRE(std::regex_search(out, m, std::regex(R"(\ber\s*=\s*([-0-9.eE+]+))")));
    const double pRef = std::stod(m[1].str()) / (t1 - t0);
    INFO("periodStats " << pStats << " W, ngspice INTEG " << pRef << " W");
    CHECK(pStats == Catch::Approx(pRef).epsilon(0.02));
    CHECK(pStats < rating);
}

// ABT #4285. ngspice accepts a node voltage once it moves by less than reltol times it, 0.4 V on a 400 V node, and
// @d[id] was the diode current one solve earlier: the web's default LLC booked 40 W to a body diode that takes 0.05 W
// (55 kA at one point), its default boost 35 times the input power to the rectifier. patches/ngspice/0005 reports the
// current of the accepted solution, so what goes in equals what comes out plus what every part takes.
TEST_CASE("the parts' mean powers close the power balance, diodes included", "[components][stats][balance]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("Kirchhoff built without libngspice");
    struct Case { const char* topology; double vin, vout, power, isolation; };
    for (const Case c : {Case{"llc", 400, 12, 240, 3000}, Case{"boost", 12, 48, 60, 0}}) {
        DYNAMIC_SECTION(c.topology) {
            json s;
            s["designRequirements"] = {{"efficiency", 0.9}, {"inputType", "dc"}, {"inputVoltage", {{"nominal", c.vin}}},
                                       {"switchingFrequency", {{"nominal", 100e3}}},
                                       {"outputs", json::array({{{"name", "out"}, {"voltage", {{"nominal", c.vout}}},
                                                                 {"regulation", "voltage"}}})}};
            if (c.isolation > 0) s["designRequirements"]["isolationVoltage"] = c.isolation;
            s["operatingPoints"] = json::array({{{"name", "full_load"}, {"inputVoltage", c.vin}, {"ambientTemperature", 25},
                                                 {"outputs", json::array({{{"name", "out"}, {"power", c.power}}})}}});
            const json tas = json::parse(Kirchhoff::api::process_converter(c.topology, s.dump(), "analytical")).at("tas");
            const json w = json::parse(Kirchhoff::api::component_waveforms(tas.dump(), R"({"origin":"REQUIREMENTS"})"));
            const double pin = w.at("railStats").at("input").at("powerMean").get<double>();
            double pout = 0.0, parts = 0.0, diodes = 0.0;
            for (const auto& o : w.at("railStats").at("outputs")) pout += o.at("powerMean").get<double>();
            for (const auto& p : w.at("components")) {
                const double x = p.at("periodStats").at("powerMean").get<double>();
                parts += x;
                if (p.at("kind") == "diode") diodes += x;
            }
            for (const auto& x : w.at("schematic").at("windings")) parts += x.at("periodStats").at("powerMean").get<double>();
            INFO("Pin " << pin << " W, Pout " << pout << " W, parts " << parts << " W, of which diodes " << diodes << " W");
            REQUIRE(pin > pout);
            CHECK(diodes > 0.0);
            CHECK(std::abs(pin - pout - parts) < 1e-3 * pin);
        }
    }
}

// The efficiency a spec states is margin: the simulated converter still delivers the power asked for, at any of them
// (ABT #2762, #4320: with 0.9 the half bridge asked for 240 W gave 314 W).
TEST_CASE("a stated efficiency does not raise the simulated output (ABT #2762)", "[components][efficiency]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice — skipped"); return; }
    struct Case { const char* topology; double vin, vout, power; };
    const Case c = GENERATE(Case{"buck", 48, 12, 60}, Case{"boost", 12, 48, 60}, Case{"fsbb", 24, 20, 60},
                            Case{"inverting_buck_boost", 24, 12, 24}, Case{"cuk", 48, 12, 60}, Case{"zeta", 48, 12, 60},
                            Case{"weinberg", 48, 12, 60}, Case{"ahb", 400, 12, 240}, Case{"psfb", 400, 12, 600},
                            Case{"pshb", 400, 12, 300}, Case{"dab", 400, 48, 1000}, Case{"llc", 400, 12, 240},
                            Case{"src", 400, 12, 240}, Case{"cllc", 400, 48, 1000}, Case{"clllc", 400, 48, 1000},
                            Case{"isolated_buck", 48, 12, 30}, Case{"isolated_buck_boost", 48, 12, 30});
    auto delivered = [&](double efficiency) {
        json spec = {
            {"designRequirements", {{"efficiency", efficiency}, {"inputType", "dc"}, {"inputVoltage", {{"nominal", c.vin}}},
                                    {"switchingFrequency", {{"nominal", 100000}}},
                                    {"outputs", json::array({{{"name", "out"}, {"voltage", {{"nominal", c.vout}}},
                                                              {"regulation", "voltage"}}})}}},
            {"operatingPoints", json::array({{{"inputVoltage", c.vin}, {"ambientTemperature", 25},
                                              {"outputs", json::array({{{"name", "out"}, {"power", c.power}}})}}})}};
        if (std::string(c.topology).rfind("isolated_", 0) == 0) {   // the measured primary rail and an isolated one like it
            for (json* outputs : {&spec["designRequirements"]["outputs"], &spec["operatingPoints"][0]["outputs"]}) {
                outputs->push_back(outputs->at(0));
                outputs->back()["name"] = "isolated";
            }
        }
        const std::string tas = Kirchhoff::api::design_tas(c.topology, spec.dump());
        INFO(c.topology << " at a stated efficiency of " << efficiency << ": " << tas.substr(0, 200));
        REQUIRE(tas.rfind("Exception:", 0) != 0);
        const std::string out = Kirchhoff::api::component_waveforms(tas, R"({"origin":"REQUIREMENTS"})");
        INFO(out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        return json::parse(out).at("railStats").at("outputs").at(0).at("powerMean").get<double>();
    };
    // The same distance from the target whatever the efficiency (the ratios are rounded to two decimals).
    const double none = delivered(1.0), stated = delivered(0.85);
    INFO(c.topology << ": " << none << " W without a stated efficiency, " << stated << " W at 0.85, asked for " << c.power);
    CHECK(none == Catch::Approx(c.power).epsilon(0.05));
    CHECK(stated == Catch::Approx(none).epsilon(0.03));
}

// The site's default SEPIC: L1 + L2 ring with the coupling capacitor for longer than any run lasts, so the run was refused as
// not steady after 6000 periods. The deck declares its state, so it is solved for the periodic one (ABT #4335).
TEST_CASE("SEPIC: a ring that outlasts the run is solved for its periodic state", "[components][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("libngspice not linked, skipped"); return; }
    const json spec = json::parse(R"KH({"designRequirements": {"efficiency": 0.9, "inputType": "dc", "inputVoltage": {"nominal": 48}, "switchingFrequency": {"nominal": 100000}, "outputs": [{"name": "out", "voltage": {"nominal": 12}, "regulation": "voltage"}]}, "operatingPoints": [{"name": "full_load", "inputVoltage": 48, "ambientTemperature": 25, "outputs": [{"name": "out", "power": 60}]}]})KH");
    const std::string tas = Kirchhoff::api::design_tas("sepic", spec.dump());
    const std::string run = Kirchhoff::api::component_waveforms(tas, R"({"origin":"REQUIREMENTS"})");
    INFO(run.substr(0, 300));
    REQUIRE(run.rfind("Exception", 0) != 0);
    const json w = json::parse(run);
    CHECK(w.at("railStats").at("outputs").at(0).at("powerMean").get<double>() == Catch::Approx(60.0).epsilon(0.02));
    CHECK(w.at("steadyState").at("simulatedTime").get<double>() < 0.005);   // 500 periods; the refused run was 6000
}

// The web's default isolated buck at its highest input: the isolated rail's current alternates between two periods, and
// the run was refused as not steady after 6000 (ABT #4410). Both periods are reported, and the rails are the ones asked for.
TEST_CASE("isolated buck: currents that repeat every second period are reported over two", "[components][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("libngspice not linked, skipped"); return; }
    auto run = [](double inputVoltage) {
        json spec = json::parse(R"KH({"designRequirements": {"inputType": "dc", "inputVoltage": {"minimum": 36, "maximum": 72}, "switchingFrequency": {"nominal": 750000}, "outputs": [{"name": "out", "voltage": {"nominal": 10}, "regulation": "voltage"}, {"name": "out2", "voltage": {"nominal": 10}, "regulation": "voltage"}], "efficiency": 1, "magnetizingInductance": {"nominal": 0.00022507963275248264}, "turnsRatios": [{"nominal": 0.93}]}, "operatingPoints": [{"name": "op", "inputVoltage": 72, "ambientTemperature": 25, "outputs": [{"name": "out", "power": 0.2}, {"name": "out2", "power": 1}]}], "config": {"diodeVoltageDrop": 0.7, "outputCapacitance": [3.9824771007566706e-7, 3.7037037037037036e-7]}})KH");
        spec["operatingPoints"][0]["inputVoltage"] = inputVoltage;
        const std::string tas = Kirchhoff::api::design_tas("isolated_buck", spec.dump());
        const std::string out = Kirchhoff::api::component_waveforms(tas, R"({"origin":"REQUIREMENTS"})");
        INFO(inputVoltage << " V: " << out.substr(0, 300));
        REQUIRE(out.rfind("Exception", 0) != 0);
        return json::parse(out);
    };
    // The rectifier's mean current over the first and the second half of what is reported.
    auto halves = [](const json& w) {
        for (const auto& c : w.at("components")) {
            if (c.at("ref") != "Dsec") continue;
            const auto time = c.at("current").at("waveform").at("time").get<std::vector<double>>();
            const auto data = c.at("current").at("waveform").at("data").get<std::vector<double>>();
            const double middle = 0.5 * (time.front() + time.back());
            std::pair<double, double> charge{0.0, 0.0};
            for (std::size_t k = 1; k < time.size(); ++k)
                (0.5 * (time[k] + time[k - 1]) < middle ? charge.first : charge.second) +=
                    0.5 * (data[k] + data[k - 1]) * (time[k] - time[k - 1]);
            return charge;
        }
        throw std::runtime_error("no Dsec in the run");
    };
    const json high = run(72);
    CHECK(high.at("switchingPeriods") == 2);
    CHECK(high.at("referencePeriod").get<double>() == Catch::Approx(2.0 / 750000));
    const auto [first, second] = halves(high);
    INFO("charge per period: " << first << " C, " << second << " C");
    CHECK(std::abs(first - second) > 0.05 * std::max(first, second));
    CHECK(high.at("railStats").at("outputs").at(0).at("voltage").at("mean").get<double>() == Catch::Approx(10.0).epsilon(0.02));

    const json low = run(36);   // settles period by period, and is reported as before
    CHECK(low.at("switchingPeriods") == 1);
    CHECK(low.at("referencePeriod").get<double>() == Catch::Approx(1.0 / 750000));
}
