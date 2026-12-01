// ABT #2705: the TAS -> ngspice path emits the parts real power reference designs contain.
//
//   [resolver]   catalogue URIs ("TAS/data/<catalogue>.ndjson?partNumber=<pn>") resolved in memory, typed
//                CatalogueUriError reasons (Malformed / UnknownCatalogue / NotFound / Ambiguous)
//   [ras]        varistor (two-point clamping law) and thermistor (R25 + B at the operating point's ambient)
//   [protection] a fuse is its cold resistance; without one it throws (Alf 2026-12-01)
//
// Every fixture is a real catalogue record from the TAS catalogue directory, given at configure time as
// KH_TAS_CATALOGUE_DIR. A missing catalogue directory FAILS these tests; it never skips them.
// Simulations run through Kirchhoff's in-process libngspice only.
//
// Run directly:  ./build/test_abt2705 "[abt2705]"

#include "TasAssembler.hpp"
#include "KirchhoffApi.hpp"
#include "CatalogueResolver.hpp"
#include "RasConverter.hpp"
#include "MasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "DimensionJson.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <sstream>
#include <string>
#include <sys/stat.h>

using nlohmann::json;
using Catch::Approx;

#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

namespace {

std::string catalogue_dir() {
    const std::string d = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << d << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!d.empty());
    struct stat st{};
    REQUIRE(::stat(d.c_str(), &st) == 0);
    REQUIRE(S_ISDIR(st.st_mode));
    return d;
}

std::string uri(const std::string& catalogue, const std::string& pn) {
    return "TAS/data/" + catalogue + ".ndjson?partNumber=" + pn;
}

// A document holding only bricks whose components carry the given data (the resolver reads nothing else).
json doc_with(const std::vector<std::pair<std::string, json>>& comps) {
    json c = json::array();
    for (const auto& [n, d] : comps) c.push_back(json{{"name", n}, {"data", d}});
    json stage;
    stage["name"] = "s";
    stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"components", c}, {"connections", json::array()}};
    json doc;
    doc["topology"]["stages"] = json::array({stage});
    return doc;
}

// The catalogue record a URI names, through the resolver under test.
json record(const std::string& catalogue, const std::string& pn) {
    const json d = Kirchhoff::resolve_catalogue_uris(doc_with({{"X", uri(catalogue, pn)}}), catalogue_dir());
    return d.at("topology").at("stages").at(0).at("circuit").at("components").at(0).at("data");
}

Kirchhoff::CatalogueUriException resolve_failure(const json& doc) {
    try {
        Kirchhoff::resolve_catalogue_uris(doc, catalogue_dir());
    } catch (const Kirchhoff::CatalogueUriException& e) {
        return e;
    }
    FAIL("resolve_catalogue_uris did not throw CatalogueUriException");
    throw std::logic_error("unreachable");
}

std::string num(double v) { std::ostringstream o; o.precision(12); o << v; return o.str(); }

// A single-stage TAS deck on an AC line (LINE / NEUTRAL input, 50 Hz), output Vout into a resistive load
// sized from `vout` and `power`. `comps` and `conns` are the stage brick; its ports are LINE, NEUTRAL, VOUT, GND.
json ac_line_tas(double vrms, double vout, double power, const json& comps, const json& conns,
                 std::optional<double> ambient = std::nullopt) {
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "acSinglePhase";
    dr["inputVoltage"] = json{{"nominal", vrms}};
    dr["lineFrequency"] = json{{"nominal", 50.0}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", vout}}}, {"regulation", "unregulated"}}});
    json op;
    op["inputVoltage"] = vrms;
    if (ambient) op["ambientTemperature"] = *ambient;
    op["outputs"] = json::array({json{{"name", "out"}, {"power", power}}});
    tas["inputs"]["operatingPoints"] = json::array({op});
    json stage;
    stage["name"] = "front";
    stage["role"] = "lineFilter";
    stage["inputPort"] = json{{"port", "LINE"}, {"type", "acLine"}};
    stage["outputPort"] = json{{"port", "VOUT"}, {"type", "dcBus"}};
    json ports = json::array();
    for (const char* p : {"LINE", "NEUTRAL", "VOUT", "GND"}) ports.push_back(json{{"name", p}});
    stage["circuit"] = json{{"name", "front"}, {"ports", ports}, {"components", comps}, {"connections", conns}};
    tas["topology"]["stages"] = json::array({stage});
    auto ext = [](const char* name, const char* port, const char* dir) {
        return json{{"name", name}, {"kind", "externalPort"}, {"direction", dir},
                    {"endpoints", json::array({json{{"stage", "front"}, {"port", port}}})}};
    };
    tas["topology"]["interStageConnections"] = json::array({
        ext("LINE", "LINE", "input"), ext("NEUTRAL", "NEUTRAL", "input"),
        ext("Vout", "VOUT", "output"), ext("GND", "GND", "bidirectional")});
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 0.06}, {"maximumTimeStep", 2e-5}}});
    return tas;
}

json net(const std::string& name, std::vector<std::pair<std::string, std::string>> pins,
         const std::string& port = "") {
    json eps = json::array();
    for (const auto& [c, p] : pins) eps.push_back(json{{"component", c}, {"pin", p}});
    if (!port.empty()) eps.push_back(json{{"port", port}});
    return json{{"name", name}, {"endpoints", eps}};
}

json resistor_seed(double r) {
    json d;
    d["resistor"] = json::object();
    d["inputs"]["designRequirements"]["deviceType"] = "resistor";
    d["inputs"]["designRequirements"]["resistance"] = json{{"nominal", r}};
    return d;
}

double resistor_atom_value(const json& leaf) {
    REQUIRE(leaf.at("components").size() == 1);
    return leaf.at("components").at(0).at("data").at("inputs").at("designRequirements").at("resistance").at("nominal").get<double>();
}

}  // namespace

// ---------------------------------------------------------------------------------------------- resolver

TEST_CASE("Resolver: a URI resolves to the one record stating that part number", "[abt2705][resolver]") {
    const json r = record("magnetics", "744824310");
    REQUIRE(r.contains("magnetic"));
    CHECK(r.at("magnetic").at("manufacturerInfo").at("reference") == "744824310");
}

TEST_CASE("Resolver: manufacturerInfo.reference alone is a match (no datasheetInfo.part.partNumber)",
          "[abt2705][resolver]") {
    const json r = record("magnetics", "7508113417");
    const json& mi = r.at("magnetic").at("manufacturerInfo");
    CHECK(mi.at("reference") == "7508113417");
    // The premise of this case: the record states no part.partNumber, so only the reference can match.
    const json& di = mi.at("datasheetInfo");
    REQUIRE_FALSE((di.contains("part") && di.at("part").contains("partNumber")));
}

TEST_CASE("Resolver: two records for one part number are Ambiguous, never picked", "[abt2705][resolver]") {
    const auto e = resolve_failure(doc_with({{"D1", uri("diodes", "UF4007")}}));
    CHECK(e.reason() == Kirchhoff::CatalogueUriError::Ambiguous);
    REQUIRE(e.failures().size() == 1);
    CHECK(e.failures()[0].matches >= 2);
    CHECK(e.failures()[0].component == "s.D1");
}

TEST_CASE("Resolver: an absent part number is NotFound (exact match only)", "[abt2705][resolver]") {
    // The catalogue holds LM3478 but not the orderable LM3478MM: no prefix / fuzzy matching.
    const auto e = resolve_failure(doc_with({{"U1", uri("controllers", "LM3478MM")}}));
    CHECK(e.reason() == Kirchhoff::CatalogueUriError::NotFound);
}

TEST_CASE("Resolver: malformed URIs and unknown catalogues are typed, and all are reported in one call",
          "[abt2705][resolver]") {
    const auto e = resolve_failure(doc_with({
        {"A", "TAS/data/diodes.ndjson?mpn=UF4007"},              // wrong query key
        {"B", "diodes.ndjson?partNumber=UF4007"},                // no TAS/data/ prefix
        {"C", "TAS/data/../diodes.ndjson?partNumber=UF4007"},    // path characters in the catalogue name
        {"D", uri("noSuchCatalogue", "X1")},
    }));
    REQUIRE(e.failures().size() == 4);
    int malformed = 0, unknown = 0;
    for (const auto& f : e.failures()) {
        if (f.reason == Kirchhoff::CatalogueUriError::Malformed) ++malformed;
        if (f.reason == Kirchhoff::CatalogueUriError::UnknownCatalogue) { ++unknown; CHECK(f.component == "s.D"); }
    }
    CHECK(malformed == 3);
    CHECK(unknown == 1);
}

TEST_CASE("Assembler: a catalogue URI without a catalogue directory throws CatalogueDirectoryRequired",
          "[abt2705][resolver]") {
    const json comps = json::array({json{{"name", "R1"}, {"data", uri("resistors", "CRCW0603100RFKEA")}}});
    const json conns = json::array({net("a", {{"R1", "1"}}, "LINE"), net("b", {{"R1", "2"}}, "VOUT")});
    const json tas = ac_line_tas(230.0, 10.0, 1.0, comps, conns);
    try {
        Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
        FAIL("no throw");
    } catch (const Kirchhoff::AssemblerError& e) {
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::CatalogueDirectoryRequired);
    }
}

// ---------------------------------------------------------------------------------------------- RAS

TEST_CASE("RAS varistor: the clamping law passes through both stated points (real record, in-process ngspice)",
          "[abt2705][ras]") {
    const json rec = record("varistors", "AV14K0805121NIR1");
    const json& e = rec.at("varistor").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    const double v1 = PEAS::resolve_dimensional_values(e.at("varistorVoltage"));
    const double vc = PEAS::resolve_dimensional_values(e.at("clampingVoltage"));
    const double ic = PEAS::resolve_dimensional_values(e.at("clampingCurrent"));
    REQUIRE(vc > v1);

    // Assembled deck: the line through 1 ohm onto the varistor; the varistor is bound -> DATASHEET.
    // Probe the law with a DC line at V_1mA and at V_c: one TAS per point, the varistor between VOUT and GND.
    for (const auto& [v, iExpected] : std::vector<std::pair<double, double>>{{v1, 1e-3}, {vc, ic}}) {
        const json comps = json::array({json{{"name", "RV1"}, {"data", rec}},
                                        json{{"name", "Rs"}, {"data", resistor_seed(1e-3)}}});
        const json conns = json::array({net("line", {{"Rs", "1"}}, "LINE"),
                                        net("vo", {{"Rs", "2"}, {"RV1", "1"}}, "VOUT"),
                                        net("gnd", {{"RV1", "2"}}, "GND"),
                                        net("n", {}, "NEUTRAL")});
        json tas = ac_line_tas(230.0, 10.0, 1.0, comps, conns);
        // A DC line: the deck's AC source is replaced by the probe voltage below.
        std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
        REQUIRE(deck.find("pow(abs(") != std::string::npos);
        const auto vac = deck.find("Vac ");
        REQUIRE(vac != std::string::npos);
        const auto eol = deck.find('\n', vac);
        deck = deck.substr(0, vac) + "Vac LINE 0 DC " + num(v) + "\nRn NEUTRAL 0 1\n" + deck.substr(eol + 1);
        const auto r = Kirchhoff::run_ngspice_in_process(deck);
        INFO(deck << "\nngspice: " << r.error);
        REQUIRE(r.success);
        const auto i = r.average("vac#branch", 0.05, 0.06);
        REQUIRE(i.has_value());
        INFO("V=" << v << " V: |I|=" << std::fabs(*i) << " A, expected " << iExpected << " A (plus the load)");
        // The Rload (Vout 10 V, 1 W -> 100 ohm) shares the node; subtract its v/100 draw.
        CHECK(std::fabs(*i) - v / 100.0 == Approx(iExpected).epsilon(0.01));
    }
}

TEST_CASE("RAS varistor: fewer than two stated points throws MissingField", "[abt2705][ras]") {
    json rec = record("varistors", "AV14K0805121NIR1");
    rec["varistor"]["manufacturerInfo"]["datasheetInfo"]["electrical"].erase("clampingCurrent");
    try {
        RAS::ras_to_cias(rec, PEAS::Fidelity(PEAS::Fidelity::Origin::DATASHEET), "RV1");
        FAIL("no throw");
    } catch (const RAS::RasConversionError& e) {
        CHECK(e.reason() == RAS::RasErrorReason::MissingField);
        REQUIRE(e.fields().size() == 1);
        CHECK(e.fields()[0] == "clampingCurrent");
    }
}

TEST_CASE("RAS thermistor: R25 at 25 degC, the B law elsewhere, and no ambient throws", "[abt2705][ras]") {
    const json rec = record("thermistors", "NTCACAPE3C90066");
    const json& e = rec.at("thermistor").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    const double r25 = PEAS::resolve_dimensional_values(e.at("resistanceAt25C"));
    const double b = e.at("bConstant").get<double>();
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);

    CHECK(resistor_atom_value(RAS::ras_to_cias(rec, ds, "NTC", 25.0)) == Approx(r25));
    const double r85 = r25 * std::exp(b * (1.0 / (85.0 + 273.15) - 1.0 / 298.15));
    CHECK(resistor_atom_value(RAS::ras_to_cias(rec, ds, "NTC", 85.0)) == Approx(r85).epsilon(1e-12));
    CHECK(r85 < r25);   // an NTC

    try {
        RAS::ras_to_cias(rec, ds, "NTC");
        FAIL("no throw");
    } catch (const RAS::RasConversionError& err) {
        CHECK(err.reason() == RAS::RasErrorReason::AmbientRequired);
    }
}

TEST_CASE("RAS thermistor: a PTC away from 25 degC is UnsupportedTechnology", "[abt2705][ras]") {
    const json rec = record("thermistors", "PRG18BB101MB1RB");
    REQUIRE(rec.at("thermistor").at("manufacturerInfo").at("datasheetInfo").at("part").at("technology") == "ptc");
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    CHECK_NOTHROW(RAS::ras_to_cias(rec, ds, "PTC", 25.0));
    try {
        RAS::ras_to_cias(rec, ds, "PTC", 60.0);
        FAIL("no throw");
    } catch (const RAS::RasConversionError& err) {
        CHECK(err.reason() == RAS::RasErrorReason::UnsupportedTechnology);
    }
}

TEST_CASE("Assembler: a bound thermistor takes the operating point's ambient", "[abt2705][ras]") {
    const json rec = record("thermistors", "NTCACAPE3C90066");
    const json comps = json::array({json{{"name", "NTC1"}, {"data", rec}}});
    const json conns = json::array({net("a", {{"NTC1", "1"}}, "LINE"), net("b", {{"NTC1", "2"}}, "VOUT"),
                                    net("n", {}, "NEUTRAL"), net("g", {}, "GND")});
    const PEAS::Fidelity req(PEAS::Fidelity::Origin::REQUIREMENTS);
    const std::string deck85 = Kirchhoff::tas_to_ngspice(ac_line_tas(230.0, 10.0, 1.0, comps, conns, 85.0), req);
    const json& e = rec.at("thermistor").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    const double r85 = PEAS::resolve_dimensional_values(e.at("resistanceAt25C")) *
                       std::exp(e.at("bConstant").get<double>() * (1.0 / (85.0 + 273.15) - 1.0 / 298.15));
    INFO(deck85);
    CHECK(deck85.find("RNTC1 ") != std::string::npos);
    // No ambient on the operating point: the thermistor throws instead of assuming 25 degC.
    try {
        Kirchhoff::tas_to_ngspice(ac_line_tas(230.0, 10.0, 1.0, comps, conns), req);
        FAIL("no throw");
    } catch (const RAS::RasConversionError& err) {
        CHECK(err.reason() == RAS::RasErrorReason::AmbientRequired);
    }
    // The value on the R card is R(85 degC).
    const auto pos = deck85.find("RNTC1 ");
    std::istringstream line(deck85.substr(pos, deck85.find('\n', pos) - pos));
    std::string name, n1, n2, val;
    line >> name >> n1 >> n2 >> val;
    CHECK(std::stod(val) == Approx(r85).epsilon(1e-6));
}

// ---------------------------------------------------------------------------------------------- protection

TEST_CASE("Protection: a fuse is its cold resistance; a fuse without one throws MissingField",
          "[abt2705][protection]") {
    // A real catalogue fuse (none of the 1,378 catalogue fuses states coldResistance today). PMP10035's F1
    // (37213150001) is not in the catalogue, so a Bel Fuse 0683-series fuse stands in.
    const json rec = record("protection", "0683G1600-01");
    REQUIRE(rec.at("protection").at("manufacturerInfo").at("datasheetInfo").at("part").at("family") == "fuse");
    const json& el = rec.at("protection").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    REQUIRE_FALSE(el.contains("coldResistance"));
    auto fuse_tas = [&](const json& fuse) {
        const json comps = json::array({json{{"name", "F1"}, {"data", fuse}}});
        const json conns = json::array({net("a", {{"F1", "1"}}, "LINE"), net("b", {{"F1", "2"}}, "VOUT"),
                                        net("n", {}, "NEUTRAL"), net("g", {}, "GND")});
        return ac_line_tas(230.0, 10.0, 1.0, comps, conns);
    };
    const PEAS::Fidelity req(PEAS::Fidelity::Origin::REQUIREMENTS);
    try {
        Kirchhoff::tas_to_ngspice(fuse_tas(rec), req);
        FAIL("no throw");
    } catch (const Kirchhoff::AssemblerError& e) {
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
        REQUIRE(e.fields().size() == 1);
        CHECK(e.fields()[0] == "fuseElectrical.coldResistance");
    }
    // The same record with a stated cold resistance (the positive path; the data fill is a separate ticket).
    json stated = rec;
    stated["protection"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["coldResistance"] = 0.0123;
    const std::string deck = Kirchhoff::tas_to_ngspice(fuse_tas(stated), req);
    const auto pos = deck.find("RF1 ");
    REQUIRE(pos != std::string::npos);
    std::istringstream line(deck.substr(pos, deck.find('\n', pos) - pos));
    std::string name, n1, n2, val;
    line >> name >> n1 >> n2 >> val;
    CHECK(std::stod(val) == Approx(0.0123));
}

// ---------------------------------------------------------------------------------------------- MAS

namespace {
const json* leaf_atom(const json& leaf, const std::string& name) {
    for (const auto& c : leaf.at("components")) if (c.at("name") == name) return &c.at("data");
    return nullptr;
}
template <class F>
MAS::MasConversionError expect_mas_error(F&& f) {
    try { f(); } catch (const MAS::MasConversionError& e) { return e; }
    FAIL("expected MAS::MasConversionError");
    throw std::logic_error("unreachable");
}
}  // namespace

TEST_CASE("MAS: a catalogue transformer (no designRequirements) takes its configuration from the wired count",
          "[abt2705][mas]") {
    const json rec = record("magnetics", "7508113417");   // PMP10035 T2: "all windings" (2 ratios) + "auxiliary open" (1)
    REQUIRE_FALSE(rec.contains("inputs"));
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);

    const json all = MAS::mas_to_cias(rec, ds, "T2", 2);
    const json& dr2 = leaf_atom(all, "T")->at("inputs").at("designRequirements");
    REQUIRE(dr2.at("turnsRatios").size() == 2);
    CHECK(dr2.at("turnsRatios").at(0).at("nominal").get<double>() == Approx(3.25));
    CHECK(dr2.at("turnsRatios").at(1).at("nominal").get<double>() == Approx(5.571428571428571));
    CHECK(all.at("ports").size() == 6);

    const json aux = MAS::mas_to_cias(rec, ds, "T2", 1);
    CHECK(leaf_atom(aux, "T")->at("inputs").at("designRequirements").at("turnsRatios").size() == 1);
    CHECK(aux.at("ports").size() == 4);

    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "T2", 3); }).reason() == MAS::MasErrorReason::WindingMismatch);
    // Without the wired count, or as an ideal seed, a record with no designRequirements cannot be lowered.
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "T2"); }).reason() == MAS::MasErrorReason::MissingField);
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), "T2", 2); })
              .reason() == MAS::MasErrorReason::MissingField);
}

TEST_CASE("MAS: stated winding resistances are rendered as a series R per winding", "[abt2705][mas]") {
    const json rec = record("magnetics", "7508113417");   // dcResistances 0.135 / 0.014 / 0.08 ohm
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    const json leaf = MAS::mas_to_cias(rec, ds, "T2", 2);
    REQUIRE(leaf.at("components").size() == 4);
    auto r = [&](const char* n) {
        const json* a = leaf_atom(leaf, n);
        REQUIRE(a != nullptr);
        return a->at("inputs").at("designRequirements").at("resistance").at("nominal").get<double>();
    };
    CHECK(r("Rpri") == Approx(0.135));
    CHECK(r("Rsec1") == Approx(0.014));
    CHECK(r("Rsec2") == Approx(0.08));
    // The port primary_start reaches the winding only through Rpri.
    for (const auto& c : leaf.at("connections")) {
        bool exposesPort = false, onWinding = false;
        for (const auto& e : c.at("endpoints")) {
            if (e.contains("port") && e.at("port") == "primary_start") exposesPort = true;
            if (e.contains("component") && e.at("component") == "T" && e.at("pin") == "primary_start") onWinding = true;
        }
        CHECK_FALSE((exposesPort && onWinding));
    }
    // Auxiliary-open configuration: two stated values for its two windings.
    CHECK(MAS::mas_to_cias(rec, ds, "T2", 1).at("components").size() == 3);
    // A count that matches no winding count throws.
    json bad = rec;
    for (auto& e : bad["magnetic"]["manufacturerInfo"]["datasheetInfo"]["electrical"])
        e["dcResistances"] = json::array({json{{"nominal", 0.1}}, json{{"nominal", 0.2}}, json{{"nominal", 0.3}},
                                          json{{"nominal", 0.4}}});
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(bad, ds, "T2", 2); }).reason()
          == MAS::MasErrorReason::DcResistanceCountMismatch);
}

TEST_CASE("MAS: in an assembled deck the winding keeps its L<comp>_pri name next to its resistance",
          "[abt2705][mas]") {
    const json rec = record("magnetics", "7508113417");
    // Rref: a 1 Mohm reference from NEUTRAL to GND; without it the isolated primary loop has no DC path to
    // ground and ngspice reports a singular matrix at node neutral.
    json comps = json::array({json{{"name", "T2"}, {"data", rec}}, json{{"name", "Rl"}, {"data", resistor_seed(10.0)}},
                              json{{"name", "Rref"}, {"data", resistor_seed(1e6)}}});
    json conns = json::array({
        net("p1", {{"T2", "primary_start"}}, "LINE"), net("p2", {{"T2", "primary_end"}, {"Rref", "1"}}, "NEUTRAL"),
        net("rg", {{"Rref", "2"}}, "GND"),
        net("s1", {{"T2", "secondary1_start"}}, "VOUT"), net("g", {{"T2", "secondary1_end"}, {"T2", "secondary2_end"}}, "GND"),
        net("a", {{"T2", "secondary2_start"}, {"Rl", "1"}}), net("ag", {{"Rl", "2"}}, "GND")});
    const std::string deck = Kirchhoff::tas_to_ngspice(ac_line_tas(10.0, 3.0, 1.0, comps, conns),
                                                       PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    INFO(deck);
    CHECK(deck.find("LT2_pri ") != std::string::npos);
    CHECK(deck.find("LT2_sec2 ") != std::string::npos);
    CHECK(deck.find("RT2_Rpri ") != std::string::npos);
    CHECK(deck.find("RT2_Rsec2 ") != std::string::npos);
    const auto r = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    INFO("ngspice: " << r.error);
    REQUIRE(r.success);
}

TEST_CASE("MAS: a common-mode choke with no stated leakage and no provider throws LeakageUnavailable",
          "[abt2705][mas][cmc]") {
    const json rec = record("magnetics", "744824310");
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    // Premise: one commonModeChoke entry, no leakage, two 48-turn windings.
    const json& el = rec.at("magnetic").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    REQUIRE(el.size() == 1);
    REQUIRE(el.at(0).at("subtype") == "commonModeChoke");
    REQUIRE_FALSE(el.at(0).contains("leakageInductance"));
    const auto e = expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "L1", 1); });
    CHECK(e.reason() == MAS::MasErrorReason::LeakageUnavailable);

    json turns = rec;
    turns["magnetic"]["coil"]["functionalDescription"][1]["numberTurns"] = 47;
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(turns, ds, "L1", 1); }).reason() == MAS::MasErrorReason::WindingMismatch);
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "L1", 2); }).reason() == MAS::MasErrorReason::WindingMismatch);
}

namespace {
// The K value of the card "K<comp>_01" in a deck.
double k_card(const std::string& deck, const std::string& comp) {
    const std::string key = "K" + comp + "_01 ";
    const auto pos = deck.find(key);
    REQUIRE(pos != std::string::npos);
    std::istringstream line(deck.substr(pos, deck.find('\n', pos) - pos));
    std::string name, l1, l2;
    double k = 0.0;
    line >> name >> l1 >> l2 >> k;
    return k;
}
// A two-line choke as an AC line filter: LINE -> line 1 -> VOUT, GND -> line 2 -> NEUTRAL (differential current
// opposes in the two windings), into the operating point's resistive load.
json cmc_line_filter_tas(const json& rec, std::optional<double> fsw) {
    json comps = json::array({json{{"name", "L1"}, {"data", rec}}});
    json conns = json::array({
        net("a", {{"L1", "primary_start"}}, "LINE"), net("b", {{"L1", "primary_end"}}, "VOUT"),
        net("c", {{"L1", "secondary1_start"}}, "NEUTRAL"), net("d", {{"L1", "secondary1_end"}}, "GND")});
    json tas = ac_line_tas(10.0, 9.0, 9.0, comps, conns);
    if (fsw) tas["inputs"]["designRequirements"]["switchingFrequency"] = json{{"nominal", *fsw}};
    return tas;
}
struct StubLeakageError : std::runtime_error { using std::runtime_error::runtime_error; };
}  // namespace

TEST_CASE("MAS: a common-mode choke without stated leakage takes it from the caller's provider (stub)",
          "[abt2705][mas][cmc]") {
    const json rec = record("magnetics", "744824310");   // L_cm 10 mH per line, 48/48 turns, Rdc max 0.105 ohm
    const PEAS::Fidelity req(PEAS::Fidelity::Origin::REQUIREMENTS);
    // The stub stands in for MKF: it records what it was asked and returns 90.8 uH (the value PyOpenMagnetics
    // 1.7.43 computes for this record, energy method, winding 1 referred to winding 0).
    json seen;
    double seenHz = 0.0;
    int calls = 0;
    Kirchhoff::AssemblyOptions opt;
    opt.leakageProvider = [&](const json& r, double hz) {
        seen = r; seenHz = hz; ++calls;
        return std::vector<double>{90.8e-6};
    };
    const std::string deck = Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, opt);
    INFO(deck);
    REQUIRE(calls == 1);
    CHECK(seenHz == Approx(100e3));
    CHECK(seen.at("magnetic").at("manufacturerInfo").at("reference") == "744824310");
    CHECK(k_card(deck, "L1") == Approx(std::sqrt(1.0 - 90.8e-6 / 0.01)).epsilon(1e-9));
    // Series-opposed (differential-mode) inductance of the emitted pair: 2*L*(1-k) = 90.9 uH for this k.
    CHECK(2.0 * 0.01 * (1.0 - k_card(deck, "L1")) == Approx(90.8e-6).epsilon(0.01));
    CHECK(deck.find("RL1_Rpri ") != std::string::npos);    // the stated per-line Rdc, on both lines
    CHECK(deck.find("RL1_Rsec1 ") != std::string::npos);
    const auto run = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    INFO("ngspice: " << run.error);
    REQUIRE(run.success);

    // The provider's frequency: designRequirements.switchingFrequency; without it (and no pwm stimulus) the
    // choke cannot be asked about and the assembler throws MissingField.
    try {
        Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, std::nullopt), req, opt);
        FAIL("no throw");
    } catch (const Kirchhoff::AssemblerError& e) {
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
        REQUIRE(e.fields().size() == 1);
        CHECK(e.fields()[0] == "inputs.designRequirements.switchingFrequency");
    }
    // No provider: LeakageUnavailable surfaces through the assembler.
    try {
        Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, Kirchhoff::AssemblyOptions{});
        FAIL("no throw");
    } catch (const MAS::MasConversionError& e) {
        CHECK(e.reason() == MAS::MasErrorReason::LeakageUnavailable);
    }
    // The provider's own exception reaches the caller unchanged.
    Kirchhoff::AssemblyOptions failing;
    failing.leakageProvider = [](const json&, double) -> std::vector<double> { throw StubLeakageError("MKF failed"); };
    CHECK_THROWS_AS(Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, failing), StubLeakageError);
    // A provider answer that cannot be realised is LeakageInvalid: wrong count, or not below L_cm.
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    auto with = [](std::vector<double> v) { return MAS::LeakageOf([v](const json&) { return v; }); };
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "L1", 1, with({1e-6, 1e-6})); }).reason()
          == MAS::MasErrorReason::LeakageInvalid);
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "L1", 1, with({0.01})); }).reason()
          == MAS::MasErrorReason::LeakageInvalid);
}

TEST_CASE("MAS: a stated CMC leakageInductance is the total differential-mode inductance (PLT10HN401100P0)",
          "[abt2705][mas][cmc]") {
    const json rec = record("magnetics", "PLT10HN401100P0");
    // Premise: one commonModeChoke entry stating L_cm = 6 uH and leakageInductance = 6 uH; no coil described.
    const json& el = rec.at("magnetic").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    REQUIRE(el.size() == 1);
    REQUIRE(el.at(0).at("subtype") == "commonModeChoke");
    const double lcm = PEAS::resolve_dimensional_values(el.at(0).at("inductance"));
    const double ldm = PEAS::resolve_dimensional_values(el.at(0).at("leakageInductance"));
    REQUIRE(lcm == Approx(6e-6));
    REQUIRE(ldm == Approx(6e-6));
    REQUIRE_FALSE(rec.at("magnetic").contains("coil"));

    // Each line's leakage is ldm/2 = 3 uH: k = 1 - 3/6 = 0.5. The atom carries the emitter's primary-referred
    // short-circuit value Lp*(1-k^2) = 4.5 uH.
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    const json leaf = MAS::mas_to_cias(rec, ds, "L1", 1);
    const json& dr = leaf_atom(leaf, "T")->at("inputs").at("designRequirements");
    CHECK(dr.at("turnsRatios").at(0).at("nominal").get<double>() == Approx(1.0));
    CHECK(dr.at("leakageInductance").at(0).at("nominal").get<double>() == Approx(4.5e-6));

    // In the emitted deck the series-opposed inductance 2*L*(1-k) is the stated 6 uH, and the deck runs. A
    // provider is never asked when the record states leakage.
    Kirchhoff::AssemblyOptions opt;
    int calls = 0;
    opt.leakageProvider = [&](const json&, double) { ++calls; return std::vector<double>{1e-9}; };
    const std::string deck = Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3),
                                                       PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), opt);
    INFO(deck);
    CHECK(calls == 0);
    const double k = k_card(deck, "L1");
    CHECK(k == Approx(0.5));
    CHECK(2.0 * lcm * (1.0 - k) == Approx(ldm));
    const auto run = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    INFO("ngspice: " << run.error);
    REQUIRE(run.success);

    // A DM inductance of 2*L_cm or more cannot be realised; on a three-line choke the pairwise mapping is undefined.
    json big = rec;
    big["magnetic"]["manufacturerInfo"]["datasheetInfo"]["electrical"][0]["leakageInductance"] = json{{"nominal", 12e-6}};
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(big, ds, "L1", 1); }).reason() == MAS::MasErrorReason::LeakageInvalid);
    CHECK(expect_mas_error([&] { MAS::mas_to_cias(rec, ds, "L1", 2); }).reason()
          == MAS::MasErrorReason::MultiLineLeakageUnmapped);
}

// ─── Decision round 4 item 1: a control stage whose controller cannot be lowered is skipped, BUT REPORTED ───
// The PFC design (the deck tests/test_extract.cpp:723/751 simulate) carries a role:control stage "control" holding
// the PFC controller-IC seed U1 (controller, no behavioral block), plus the "pfcControl" stage with the AAS analog
// law that actually drives the switch. The seed stage is left out of the deck (as before ABT #2705) and U1 must be
// listed in bomOnlyControllers with the typed reason; the law stage is rendered and not listed.
TEST_CASE("Assembler: a skipped control stage reports its controllers in bomOnlyControllers (PFC U1)",
          "[abt2705][bom-only]") {
    const std::string spec = R"KH({"designRequirements":{"inputType":"acSinglePhase","inputVoltage":{"minimum":85,"maximum":265},"switchingFrequency":{"nominal":65000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.95,"lineFrequency":{"nominal":50}},"operatingPoints":[{"name":"full_load","inputVoltage":230,"ambientTemperature":25,"outputs":[{"name":"out","power":500}]}]})KH";
    const std::string tasText = Kirchhoff::api::design_tas("pfc", spec);
    REQUIRE(tasText.rfind("Exception:", 0) != 0);
    const json tas = json::parse(tasText);

    Kirchhoff::AssemblyReport report;
    report.bomOnlyControllers.push_back({"stale", "stale", Kirchhoff::BomOnlyReason::MissingBehavioralModel, {}});
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), Kirchhoff::AssemblyOptions{}, report);
    REQUIRE(report.bomOnlyControllers.size() == 1);   // the stale entry is cleared, U1 is the only one
    const auto& b = report.bomOnlyControllers.front();
    CHECK(b.stage == "control");
    CHECK(b.component == "U1");
    CHECK(b.reason == Kirchhoff::BomOnlyReason::MissingBehavioralModel);
    CHECK(b.missing == std::vector<std::string>{"controller.behavioral"});
    // The deck is the one the two-argument overload emits (the report changes nothing in it).
    CHECK(deck == Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS)));

    // The same list across the API's JSON boundary.
    const std::string api = Kirchhoff::api::assemble_ngspice_circuit(tas.dump(), R"({"origin":"REQUIREMENTS"})", "",
                                                                     Kirchhoff::api::LeakageProviderJson());
    REQUIRE(api.rfind("Exception:", 0) != 0);
    const json j = json::parse(api);
    CHECK(j.at("deck").get<std::string>() == deck);
    REQUIRE(j.at("bomOnlyControllers").size() == 1);
    CHECK(j.at("bomOnlyControllers").at(0) == json{{"stage", "control"}, {"component", "U1"},
                                                   {"reason", "MissingBehavioralModel"},
                                                   {"missing", {"controller.behavioral"}}});
}
