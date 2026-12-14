// ABT #2705: the TAS -> ngspice path emits the parts real power reference designs contain.
//
//   [resolver]   catalogue URIs ("TAS/data/<catalogue>.ndjson?partNumber=<pn>") resolved in memory, typed
//                CatalogueUriError reasons (Malformed / UnknownCatalogue / NotFound / Ambiguous); the optional
//                second key &manufacturer=<exact manufacturerInfo.name> (ABT #3539)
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
#include "SasConverter.hpp"
#include "CtasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "DimensionJson.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <fstream>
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

TEST_CASE("Resolver: a percent-encoded part number is decoded ('=' is written %3D in a URI)", "[abt2705][resolver]") {
    // DFE201612E-1R0M=P2 is one Murata record; the CIAS URI grammar forbids a raw '=' in the value.
    const json r = record("magnetics", "DFE201612E-1R0M%3DP2");
    CHECK(r.at("magnetic").at("manufacturerInfo").at("reference") == "DFE201612E-1R0M=P2");
}

TEST_CASE("Resolver: a '%' not followed by two hex digits is Malformed", "[abt2705][resolver]") {
    const auto e = resolve_failure(doc_with({{"A", uri("magnetics", "DFE201612E-1R0M%3")},
                                             {"B", uri("magnetics", "DFE201612E-1R0M%ZZP2")}}));
    REQUIRE(e.failures().size() == 2);
    for (const auto& f : e.failures()) CHECK(f.reason == Kirchhoff::CatalogueUriError::Malformed);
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

// CIAS component URI, second key (ABT #3539, ruling 22 of ABT #3049): "&manufacturer=<exact manufacturerInfo.name>"
// binds one of several records sharing a part number. UF4007 is stated by Vishay, Taiwan Semiconductor and onsemi.
TEST_CASE("Resolver: &manufacturer= narrows a shared part number to that manufacturer's record (exact name)",
          "[abt2705][abt3539][resolver][manufacturer]") {
    auto maker_of = [](const json& r) {
        return r.at("semiconductor").at("diode").at("manufacturerInfo").at("name").get<std::string>();
    };
    // The premise: without the manufacturer the part number is Ambiguous.
    REQUIRE(resolve_failure(doc_with({{"D1", uri("diodes", "UF4007")}})).reason() ==
            Kirchhoff::CatalogueUriError::Ambiguous);
    CHECK(maker_of(record("diodes", "UF4007&manufacturer=Vishay")) == "Vishay");
    CHECK(maker_of(record("diodes", "UF4007&manufacturer=Taiwan Semiconductor")) == "Taiwan Semiconductor");
    CHECK(maker_of(record("diodes", "UF4007&manufacturer=Vish%61y")) == "Vishay");   // values are percent-decoded
    // Exact name only: no prefix, case or alias matching.
    for (const char* m : {"Vishay Intertechnology", "vishay", "Visha"}) {
        INFO(m);
        const auto e = resolve_failure(doc_with({{"D1", uri("diodes", std::string("UF4007&manufacturer=") + m)}}));
        CHECK(e.reason() == Kirchhoff::CatalogueUriError::NotFound);
    }
}

TEST_CASE("Resolver: a part number + manufacturer pair stated by two records is still Ambiguous",
          "[abt2705][abt3539][resolver][manufacturer]") {
    // TEST INPUT: a catalogue directory whose diodes.ndjson holds the real Vishay UF4007 record twice (the TAS
    // catalogue has no such pair today).
    const json vishay = record("diodes", "UF4007&manufacturer=Vishay");
    char tmpl[] = "/tmp/kh_resolver_XXXXXX";
    REQUIRE(::mkdtemp(tmpl) != nullptr);
    const std::string dir = tmpl, file = dir + "/diodes.ndjson";
    {
        std::ofstream o(file);
        o << vishay.dump() << "\n" << vishay.dump() << "\n";
    }
    auto failure = [&](const std::string& u) {
        try {
            Kirchhoff::resolve_catalogue_uris(doc_with({{"D1", u}}), dir);
        } catch (const Kirchhoff::CatalogueUriException& e) {
            return e;
        }
        FAIL("no throw");
        throw std::logic_error("unreachable");
    };
    const auto e = failure(uri("diodes", "UF4007&manufacturer=Vishay"));
    CHECK(e.reason() == Kirchhoff::CatalogueUriError::Ambiguous);
    CHECK(e.failures()[0].matches == 2);
    CHECK(failure(uri("diodes", "UF4007&manufacturer=onsemi")).reason() == Kirchhoff::CatalogueUriError::NotFound);
    std::remove(file.c_str());
    ::rmdir(dir.c_str());
}

TEST_CASE("Resolver: any key but partNumber then manufacturer is Malformed", "[abt2705][abt3539][resolver][manufacturer]") {
    const auto e = resolve_failure(doc_with({
        {"A", "TAS/data/diodes.ndjson?partNumber=UF4007&maker=Vishay"},                         // unknown key
        {"B", "TAS/data/diodes.ndjson?manufacturer=Vishay&partNumber=UF4007"},                  // keys reversed
        {"C", "TAS/data/diodes.ndjson?partNumber=UF4007&manufacturer=Vishay&manufacturer=onsemi"},   // repeated
        {"D", "TAS/data/diodes.ndjson?partNumber=UF4007&manufacturer="},                        // empty value
        {"E", "TAS/data/diodes.ndjson?partNumber=UF4007&manufacturer=A=B"},                     // raw '=' in a value
        {"F", "TAS/data/diodes.ndjson?partNumber=UF4007&"},                                     // dangling '&'
    }));
    REQUIRE(e.failures().size() == 6);
    for (const auto& f : e.failures()) {
        INFO(f.uri);
        CHECK(f.reason == Kirchhoff::CatalogueUriError::Malformed);
    }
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
    // A real catalogue fuse that states no coldResistance (157 of the 1,383 catalogue fuses, all Bel Fuse, still
    // lack one; 0683G1600-01, the fuse this test used before, now states it). PMP10035's F1 (37213150001) is not in
    // the catalogue, so a Bel Fuse 0685-series fuse stands in.
    const json rec = record("protection", "0685P6000-01");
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

// 744824310's differential-mode impedance curve (TAS/data/magnetics.ndjson, 116 points), read independently in numpy
// with MAS's rule (segment slope d log|Z| / d log f in [0.8, 1.2], longest run in decades, >= 0.5 decade, mean of
// |Z|/(2 pi f) over the run's points): the run is 2070 Hz .. 2.59 MHz, 60 points, 3.097 decades, and the total
// differential-mode inductance is 61.257 uH. With L_cm = 10 mH: k = 1 - (L_dm/2)/L_cm = 0.99693715, and the carried
// primary-referred leakage Lp (1 - k^2) = 61.163 uH. (Alf 2026-12-08: the two cases assert this DM-curve path.)
namespace {
constexpr double kCmc744824310Ldm = 61.257048674e-6;   // [H] mean |Z|/(2 pi f) over the inductive run
constexpr double kCmc744824310Lcm = 0.01;              // [H] inductance.nominal
}  // namespace

TEST_CASE("MAS: a common-mode choke with no stated leakage takes it from its differential-mode impedance curve",
          "[abt2705][mas][cmc]") {
    const json rec = record("magnetics", "744824310");
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    // Premise: one commonModeChoke entry, no stated leakage, a differential-mode impedance curve, two 48-turn windings.
    const json& el = rec.at("magnetic").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    REQUIRE(el.size() == 1);
    REQUIRE(el.at(0).at("subtype") == "commonModeChoke");
    REQUIRE_FALSE(el.at(0).contains("leakageInductance"));
    REQUIRE(el.at(0).contains("differentialModeImpedancePoints"));
    REQUIRE(PEAS::resolve_dimensional_values(el.at(0).at("inductance")) == Approx(kCmc744824310Lcm));
    // No provider: the leakage comes from the curve.
    const MAS::MasLowering low = MAS::mas_lower(rec, ds, "L1", 1);
    REQUIRE(low.leakageSource == std::optional<MAS::LeakageSource>(MAS::LeakageSource::LEAKAGE_FROM_DM_IMPEDANCE));
    REQUIRE(low.dmRegion.has_value());
    CHECK(low.dmRegion->frequencyMin == Approx(2070.0));
    CHECK(low.dmRegion->frequencyMax == Approx(2.59e6));
    CHECK(low.dmRegion->points == 60);
    CHECK(low.dmRegion->inductance == Approx(kCmc744824310Ldm).epsilon(1e-9));
    const double k = 1.0 - 0.5 * kCmc744824310Ldm / kCmc744824310Lcm;
    const json& dr = leaf_atom(low.leaf, "T")->at("inputs").at("designRequirements");
    CHECK(dr.at("leakageInductance").at(0).at("nominal").get<double>()
          == Approx(kCmc744824310Lcm * (1.0 - k * k)).epsilon(1e-9));
    // A provider is never asked when the curve gives the leakage.
    int calls = 0;
    const MAS::MasLowering withProvider = MAS::mas_lower(rec, ds, "L1", 1, [&](const json&) {
        ++calls;
        return std::vector<double>{1e-9};
    });
    CHECK(calls == 0);
    CHECK(withProvider.leakageSource == std::optional<MAS::LeakageSource>(MAS::LeakageSource::LEAKAGE_FROM_DM_IMPEDANCE));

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

TEST_CASE("MAS: a common-mode choke's DM-curve leakage reaches the deck; the caller's provider is not asked",
          "[abt2705][mas][cmc]") {
    const json rec = record("magnetics", "744824310");   // L_cm 10 mH per line, 48/48 turns, Rdc max 0.105 ohm
    const PEAS::Fidelity req(PEAS::Fidelity::Origin::REQUIREMENTS);
    // The stub stands in for MKF: the record's differential-mode impedance curve gives the leakage, so it is
    // never asked.
    int calls = 0;
    Kirchhoff::AssemblyOptions opt;
    opt.leakageProvider = [&](const json&, double) {
        ++calls;
        return std::vector<double>{90.8e-6};
    };
    const double kExpected = 1.0 - 0.5 * kCmc744824310Ldm / kCmc744824310Lcm;   // 0.99693715
    const std::string deck = Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, opt);
    INFO(deck);
    CHECK(calls == 0);
    CHECK(k_card(deck, "L1") == Approx(kExpected).epsilon(1e-9));
    // Series-opposed (differential-mode) inductance of the emitted pair: 2*L*(1-k) = the curve's 61.26 uH.
    CHECK(2.0 * kCmc744824310Lcm * (1.0 - k_card(deck, "L1")) == Approx(kCmc744824310Ldm).epsilon(1e-6));
    CHECK(deck.find("RL1_Rpri ") != std::string::npos);    // the stated per-line Rdc, on both lines
    CHECK(deck.find("RL1_Rsec1 ") != std::string::npos);
    const auto run = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    INFO("ngspice: " << run.error);
    REQUIRE(run.success);

    // The curve needs no switching frequency: without one (and no pwm stimulus) the deck assembles with the same k.
    const std::string noFsw = Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, std::nullopt), req, opt);
    CHECK(calls == 0);
    CHECK(k_card(noFsw, "L1") == Approx(kExpected).epsilon(1e-9));
    // No provider: the same k.
    const std::string noProvider = Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, Kirchhoff::AssemblyOptions{});
    CHECK(k_card(noProvider, "L1") == Approx(kExpected).epsilon(1e-9));
    // A provider that would throw is not asked either.
    Kirchhoff::AssemblyOptions failing;
    failing.leakageProvider = [](const json&, double) -> std::vector<double> { throw StubLeakageError("MKF failed"); };
    CHECK_NOTHROW(Kirchhoff::tas_to_ngspice(cmc_line_filter_tas(rec, 100e3), req, failing));
    // Provider answers that could not be realised (wrong count, not below L_cm) are never read: the curve decides.
    const PEAS::Fidelity ds(PEAS::Fidelity::Origin::DATASHEET);
    auto with = [](std::vector<double> v) { return MAS::LeakageOf([v](const json&) { return v; }); };
    for (const auto& answer : {std::vector<double>{1e-6, 1e-6}, std::vector<double>{0.01}}) {
        const MAS::MasLowering low = MAS::mas_lower(rec, ds, "L1", 1, with(answer));
        CHECK(low.leakageSource == std::optional<MAS::LeakageSource>(MAS::LeakageSource::LEAKAGE_FROM_DM_IMPEDANCE));
        CHECK(leaf_atom(low.leaf, "T")->at("inputs").at("designRequirements").at("leakageInductance").at(0)
                  .at("nominal").get<double>() == Approx(kCmc744824310Lcm * (1.0 - kExpected * kExpected)).epsilon(1e-9));
    }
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
// the PFC controller-IC seed U1 (controller, no control law), plus the "pfcControl" stage with the AAS analog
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

// ════════════════════════════════════════════════════════════════════════════════════════════════════════
// [int]: TasAssembler items that need agent B's SAS / CTAS (SAS::leaf_port_for_pin, record-lowered shunt
// regulator and gate driver, CtasContext from the oscillator programming pin). Records: the CTAS fixtures
// (exact copies of TAS/data/controllers.ndjson rows) and the SAS worked example VO617A-3 (TAS/data holds no
// optocoupler yet). Where a record lacks a field the lowering needs, the test adds it and says so: those are
// TEST INPUTS, not catalogue data.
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
json vo617a3() { return json{{"semiconductor", psma_file("SAS/examples/11_optocoupler_vo617a_3.json")}}; }

json comp(const std::string& name, const json& data) { return json{{"name", name}, {"data", data}}; }

json mosfet_seed() {
    json d;
    d["semiconductor"]["mosfet"] = json::object();
    d["inputs"]["designRequirements"] = json{{"channel", "nChannel"}, {"deviceType", "mosfet"},
                                             {"maximumOnResistance", 0.05}, {"ratedContinuousDrainCurrent", 2.0},
                                             {"ratedDrainSourceVoltage", 60.0}, {"role", "mainSwitch"},
                                             {"onResistance", 0.01}, {"gateThresholdVoltage", 2.5}};
    return d;
}

json brick_stage(const std::string& name, const std::string& role, const std::vector<std::string>& ports,
                 const json& comps, const json& conns) {
    json s;
    s["name"] = name;
    s["role"] = role;
    json p = json::array();
    for (const auto& n : ports) p.push_back(json{{"name", n}});
    s["circuit"] = json{{"name", name + "-brick"}, {"ports", p}, {"components", comps}, {"connections", conns}};
    return s;
}

json stage_net(const std::string& name, const std::string& kind, const std::string& dir,
               const std::vector<std::pair<std::string, std::string>>& eps) {
    json e = json::array();
    for (const auto& [s, p] : eps) e.push_back(json{{"stage", s}, {"port", p}});
    json c{{"name", name}, {"kind", kind}, {"endpoints", e}};
    if (!dir.empty()) c["direction"] = dir;
    return c;
}

// A pwm stimulus (D = 0.5, 0/5 V from ground) on stage.component.pin (the pin must sit on a stage port).
json pwm_on(const std::string& stage, const std::string& component, const std::string& pin, double f = 100e3) {
    return json{{"stage", stage}, {"component", component}, {"signal", pin},
                {"waveform", json{{"type", "pwm"}, {"frequency", f}, {"dutyCycle", 0.5},
                                  {"onLevel", 5.0}, {"offLevel", 0.0}, {"reference", json{{"kind", "ground"}}}}}};
}

// A 12 V DC deck: stage "pwr" (ports VIN, VOUT, GND, GATE) and optionally a role:control stage "ctl"
// (ports VS = Vout, VSUP = Vin, GND, GATE, plus its own). Vout carries the operating point's load (5 V, 1 mW -> 25 kohm).
json dc_deck(const json& pwrComps, const json& pwrConns, const json* ctl = nullptr, const json& stimulus = json()) {
    json tas;
    json& dr = tas["inputs"]["designRequirements"];
    dr["efficiency"] = 0.9;
    dr["inputType"] = "dc";
    dr["inputVoltage"] = json{{"nominal", 12.0}};
    dr["outputs"] = json::array({json{{"name", "out"}, {"voltage", json{{"nominal", 5.0}}}, {"regulation", "unregulated"}}});
    tas["inputs"]["operatingPoints"] = json::array({json{{"name", "op"}, {"inputVoltage", 12.0}, {"ambientTemperature", 25.0},
                                                         {"outputs", json::array({json{{"name", "out"}, {"power", 1e-3}}})}}});
    json stages = json::array({brick_stage("pwr", "switchingCell", {"VIN", "VOUT", "GND", "GATE"}, pwrComps, pwrConns)});
    stages[0]["inputPort"] = json{{"port", "VIN"}, {"type", "dcBus"}};
    stages[0]["outputPort"] = json{{"port", "VOUT"}, {"type", "dcOutput"}};
    json isc = json::array();
    if (ctl) {
        stages.push_back(*ctl);
        isc.push_back(stage_net("Vin", "externalPort", "input", {{"pwr", "VIN"}, {"ctl", "VSUP"}}));
        isc.push_back(stage_net("Vout", "externalPort", "output", {{"pwr", "VOUT"}, {"ctl", "VS"}}));
        isc.push_back(stage_net("GND", "externalPort", "bidirectional", {{"pwr", "GND"}, {"ctl", "GND"}}));
        isc.push_back(stage_net("gate", "wire", "", {{"pwr", "GATE"}, {"ctl", "GATE"}}));
    } else {
        isc.push_back(stage_net("Vin", "externalPort", "input", {{"pwr", "VIN"}}));
        isc.push_back(stage_net("Vout", "externalPort", "output", {{"pwr", "VOUT"}}));
        isc.push_back(stage_net("GND", "externalPort", "bidirectional", {{"pwr", "GND"}}));
    }
    tas["topology"]["stages"] = stages;
    tas["topology"]["interStageConnections"] = isc;
    tas["simulation"]["analyses"] = json::array({json{{"type", "transient"}, {"stopTime", 2e-4}, {"maximumTimeStep", 5e-8}}});
    if (!stimulus.is_null()) tas["simulation"]["stimulus"] = json::array({stimulus});
    return tas;
}

// The switch stage: Q1 pulls VOUT (fed from VIN through R2 = 1 kohm) to GND; its gate is the GATE port.
json switch_comps() { return json::array({comp("Q1", mosfet_seed()), comp("R2", resistor_seed(1e3))}); }
json switch_conns() {
    return json::array({net("vin", {{"R2", "1"}}, "VIN"), net("vout", {{"R2", "2"}, {"Q1", "drain"}}, "VOUT"),
                        net("gnd", {{"Q1", "source"}}, "GND"), net("g", {{"Q1", "gate"}}, "GATE")});
}

double run_avg(const std::string& deck, const std::string& vec, double t0, double t1) {
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(deck << "\nngspice: " << r.error);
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

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);
}  // namespace

TEST_CASE("Assembler [int]: an optocoupler wired by package pins 1..4 maps them through its pinout",
          "[abt2705][int][pinout]") {
    // VO617A-3 pinout: 1 anode, 2 cathode, 3 emitter, 4 collector. LED: a 0/5 V, 10 kHz, D = 0.5 pwm on the GATE port
    // -> R1 1 kohm -> pin 1, pin 2 -> GND; transistor: pin 4 on VOUT (VIN -> R2 10 kohm), pin 3 on GND.
    auto deck_of = [](const json& opto) {
        const json comps = json::array({comp("U3", opto), comp("R1", resistor_seed(1e3)), comp("R2", resistor_seed(10e3))});
        const json conns = json::array({net("vin", {{"R2", "1"}}, "VIN"), net("drv", {{"R1", "1"}}, "GATE"),
                                        net("led", {{"R1", "2"}, {"U3", "1"}}), net("vout", {{"R2", "2"}, {"U3", "4"}}, "VOUT"),
                                        net("gnd", {{"U3", "2"}, {"U3", "3"}}, "GND")});
        // The junction temperature every DATASHEET semiconductor is lowered at, stated as 25 degC.
        Kirchhoff::AssemblyOptions at25;
        at25.junctionTemperature = 25.0;
        return Kirchhoff::tas_to_ngspice(dc_deck(comps, conns, nullptr, pwm_on("pwr", "R1", "1", 10e3)), kReq, at25);
    };
    const std::string deck = deck_of(vo617a3());
    // LED on: (5 - ~1.35) V / 1 kohm = 3.65 mA; CTR >= 1 asks >= 3.65 mA of the collector while R2 supplies <= 1.2 mA,
    // so the transistor saturates. LED off: VOUT = 12 V * 25k / 35k = 8.57 V. Over one period Vout averages
    // ~0.5 * (8.57 V + V_CE(sat)); the 2-3 us switching times are small against the 50 us half period.
    const double vout = run_avg(deck, "v(vout)", 1e-4, 2e-4);
    INFO("Vout = " << vout);
    CHECK(vout > 0.5 * 8.571 * 0.97);
    CHECK(vout < 0.5 * (8.571 + 0.4) * 1.03);
    // The same part without a pinout cannot map '1': SAS's typed PinoutRequired.
    json bare = vo617a3();
    bare["semiconductor"]["optocoupler"]["manufacturerInfo"]["datasheetInfo"]["mechanical"].erase("pinout");
    CHECK(expect_error<SAS::SasConversionError>([&] { deck_of(bare); }).reason() == SAS::SasErrorReason::PinoutRequired);
}

TEST_CASE("Assembler [int]: a control stage with a TL431 is rendered; its PWM controller stays BOM-only and reported",
          "[abt2705][int][controller]") {
    // ctl: VS -> Rk 100 ohm -> TL431 cathode, anode GND, ref on a 10k/10k divider of VS. U1 LM3478 (no control
    // law) has its VIN pin on VS. The TL431 is wired by its leaf ports (decision round 3 item 3). Rk is small enough
    // that the cathode stays above the anode at the clamp current (~6.5 mA): CTAS's shunt law has no cathode
    // compliance, so a larger Rk would drive the cathode negative and the result would depend on node capacitance.
    const json ctlComps = json::array({comp("U4", ctas_fixture("tl431.json")), comp("U1", ctas_fixture("lm3478.json")),
                                       comp("Rk", resistor_seed(100.0)), comp("Rt", resistor_seed(10e3)),
                                       comp("Rb", resistor_seed(10e3))});
    const json ctlConns = json::array({net("vs", {{"Rk", "1"}, {"Rt", "1"}, {"U1", "VIN"}}, "VS"),
                                       net("k", {{"Rk", "2"}, {"U4", "cathode"}}), net("ref", {{"Rt", "2"}, {"Rb", "1"}, {"U4", "ref"}}),
                                       net("gnd", {{"U4", "anode"}, {"Rb", "2"}}, "GND"), net("gate", {}, "GATE"),
                                       net("vsup", {}, "VSUP")});
    const json ctl = brick_stage("ctl", "control", {"VS", "VSUP", "GND", "GATE"}, ctlComps, ctlConns);

    // Under a pwm stimulus: U4 lowered from its record, U1 left out and reported.
    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ngspice(dc_deck(switch_comps(), switch_conns(), &ctl, pwm_on("pwr", "Q1", "gate")), kReq,
                                                       Kirchhoff::AssemblyOptions{}, report);
    INFO(deck);
    // The TL431 shunt atom (CTAS 3a627e8, cathode compliance, decision 5.2a):
    // I_k = min(max(0, (V(ref,anode) - 2.495) / 0.2), max(0, (V(cathode,anode) - 0) / 0.2)) — V_ref and Z_ka from the
    // record; the TL431 record states no adjustableRange minimum, so the cathode floor is 0 V.
    CHECK(deck.find("I=min(max(0,(V(ref,GND)-(2.495))/(0.2)),max(0,(V(k,GND)-(0))/(0.2)))") != std::string::npos);
    REQUIRE(report.bomOnlyControllers.size() == 1);
    CHECK(report.bomOnlyControllers[0].stage == "ctl");
    CHECK(report.bomOnlyControllers[0].component == "U1");
    CHECK(report.bomOnlyControllers[0].reason == Kirchhoff::BomOnlyReason::MissingBehavioralModel);
    // Q1 at D = 0.5. While Q1 is off the TL431 clamps Vout where V(ref) = Vout/2 reaches 2.495 V, so Vout averages
    // about 0.5 * 2 * 2.495 V; without the TL431 it would average 0.5 * 11.5 V.
    const double vout = run_avg(deck, "v(vout)", 1e-4, 2e-4);
    INFO("Vout = " << vout);
    CHECK(vout == Approx(2.495).epsilon(0.02));

    // No stimulus: nothing else drives the gate, so U1 is rendered and CTAS says why it cannot be.
    const auto e = expect_error<CTAS::CtasConversionError>(
        [&] { Kirchhoff::tas_to_ngspice(dc_deck(switch_comps(), switch_conns(), &ctl), kReq); });
    CHECK(e.reason() == CTAS::CtasConversionReason::MissingBehavioralModel);
}

namespace {
// TC4420 record + the four gate-driver fields the catalogue row does not state (TEST INPUTS, as in CTAS's own test):
// V_IH 2.4 V, V_IL 0.8 V, TTL thresholds, 55 ns.
json tc4420_test() {
    json d = ctas_fixture("tc4420.json");
    json& g = d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["gateDrive"];
    g["inputThresholdHigh"] = 2.4;
    g["inputThresholdLow"] = 0.8;
    g["inputLogic"] = "ttl";
    g["propagationDelay"] = 55e-9;
    return d;
}
}  // namespace

TEST_CASE("Assembler [int]: a gate driver needs its vdd and gnd wired; its output follows V(vdd, gnd)",
          "[abt2705][int][gatedriver]") {
    // ctl: U2 in on the stage port IN (a 0/5 V, 100 kHz, D = 0.5 pwm stimulus), out on GATE (Q1), vdd on VSUP
    // (12 V), gnd on GND.
    auto ctl_with = [](bool wireVdd) {
        json vsup = net("vsup", {}, "VSUP");
        if (wireVdd) vsup["endpoints"].push_back(json{{"component", "U2"}, {"pin", "vdd"}});
        const json conns = json::array({vsup, net("in", {{"U2", "in"}}, "IN"), net("gate", {{"U2", "out"}}, "GATE"),
                                        net("gnd", {{"U2", "gnd"}}, "GND"), net("vs", {}, "VS")});
        return brick_stage("ctl", "control", {"VS", "VSUP", "GND", "GATE", "IN"},
                           json::array({comp("U2", tc4420_test())}), conns);
    };
    const json bad = ctl_with(false);
    const auto e = expect_error<Kirchhoff::AssemblerError>(
        [&] { Kirchhoff::tas_to_ngspice(dc_deck(switch_comps(), switch_conns(), &bad, pwm_on("ctl", "U2", "in")), kReq); });
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
    CHECK(e.fields() == std::vector<std::string>{"U2.vdd"});

    const json good = ctl_with(true);
    const std::string deck = Kirchhoff::tas_to_ngspice(dc_deck(switch_comps(), switch_conns(), &good, pwm_on("ctl", "U2", "in")), kReq);
    INFO(deck);
    CHECK(deck.find("BU2_Out GATE GND V=V(VSUP,GND)*V(U2__qd,GND)") != std::string::npos);   // vdd = the VSUP net
    // The driver switches Q1 at D = 0.5 with a 12 V gate: Vout averages 0.5 * 12 V * 25k / (25k + 1k).
    const double vout = run_avg(deck, "v(vout)", 1e-4, 2e-4);
    INFO("Vout = " << vout);
    CHECK(vout == Approx(0.5 * 12.0 * 25e3 / 26e3).epsilon(0.03));
}

namespace {
// LM3478 record in its current-mode PART FORM (Alf 2026-12-03, ABT #2730 decision 1): peakCurrentMode with the current
// sense on the record's ISEN pin, pins[] and the R_T oscillator curve (RFA 15k..195k -> 924.5..103.3 kHz) from LM3478's
// TAS row (ca7dff9). LM3478's row states no controlLaw.currentSense.internalGain, which the CTAS part form requires:
// none is added. The slope ramp is LM3478's own (SNVS085Y: 92 mV per period p.5, K = 40 uA out of ISEN p.14 Eq 5). The drive
// rails 10 / 0 V of the original fixture are the assembly's controller settings (lm3478_rails). controlInput is from TI's own
// unencrypted model SNVMAW9 (LM3478_TRANS.lib line 111: 1.08 V(COMP) - 1.48 - ramp), not from the sheet, which prints neither value.
json lm3478_test() {
    json d = ctas_fixture("lm3478.json");
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["oscillator"] = {{"programming", "resistor"}, {"programmingPin", "FA/SD"}, {"frequencyCurve", {{"xLabel", "RFA [ohm]"}, {"xData", {15000.0, 30000.0, 35000.0, 40000.0, 45000.0, 60000.0, 70000.0, 80000.0, 90000.0, 110000.0, 140000.0, 160000.0, 190000.0, 195000.0}}, {"yLabel", "fSW [Hz]"}, {"yData", {924500.0, 519100.0, 449900.0, 402800.0, 363100.0, 281400.0, 247800.0, 222000.0, 201100.0, 171200.0, 140500.0, 124300.0, 105900.0, 103300.0}}, {"conditions", {{"supplyVoltage", 12}, {"temperature", 25}}}}}};
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["pins"] = json::array({{{"pin", "1"}, {"name", "ISEN"}, {"function", "currentSense"}}, {{"pin", "2"}, {"name", "COMP"}, {"function", "compensation"}}, {{"pin", "3"}, {"name", "FB"}, {"function", "feedback"}}, {{"pin", "4"}, {"name", "AGND"}, {"function", "agnd"}}, {{"pin", "5"}, {"name", "PGND"}, {"function", "pgnd"}}, {{"pin", "6"}, {"name", "DR"}, {"function", "gate"}}, {{"pin", "7"}, {"name", "FA/SD"}, {"function", "frequencySet"}}, {{"pin", "8"}, {"name", "VIN"}, {"function", "vin"}}});
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["controlLaw"] = {{"controlScheme", "peakCurrentMode"}, {"currentSense", {{"pin", "ISEN"}}}};
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["slopeCompensation"] = {{"source", "internal"},
        {"ramp", {{"kind", "perCycle"}, {"amplitude", 0.092}, {"pinCurrentAmplitude", 40e-6}}}};
    d["controller"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["controlInput"] =
        {{"pin", "COMP"}, {"offset", {{"nominal", 1.48 / 1.08}}}, {"gain", {{"nominal", 1.08}}}};
    return d;
}
Kirchhoff::AssemblyOptions lm3478_rails() {
    Kirchhoff::AssemblyOptions o;
    o.controllers["ctl.U1"] = {10.0, 0.0, {}};
    return o;
}
// ctl: U1 errP on a 1/24 divider of VSUP (12 V -> 0.5 V), errM on GND, gate on GATE (Q1), FA/SD -> the given R_Ts -> GND.
json lm3478_ctl(const std::vector<double>& rts) {
    json comps = json::array({comp("U1", lm3478_test()), comp("Ra", resistor_seed(23e3)), comp("Rb", resistor_seed(1e3))});
    json fa = net("fa", {{"U1", "FA/SD"}});
    json gnd = net("gnd", {{"U1", "errM"}, {"Rb", "2"}}, "GND");
    for (size_t i = 0; i < rts.size(); ++i) {
        const std::string n = "RT" + std::to_string(i + 1);
        comps.push_back(comp(n, resistor_seed(rts[i])));
        fa["endpoints"].push_back(json{{"component", n}, {"pin", "1"}});
        gnd["endpoints"].push_back(json{{"component", n}, {"pin", "2"}});
    }
    const json conns = json::array({net("vs", {}, "VS"), net("err", {{"Ra", "2"}, {"Rb", "1"}, {"U1", "errP"}}),
                                    fa, gnd, net("gate", {{"U1", "gate"}}, "GATE"), net("vsup", {{"Ra", "1"}}, "VSUP")});
    return brick_stage("ctl", "control", {"VS", "VSUP", "GND", "GATE"}, comps, conns);
}
}  // namespace

TEST_CASE("Assembler [int]: two resistors on the programming pin are AmbiguousTimingComponent, even at equal values",
          "[abt2705][int][oscillator]") {
    for (const auto& rts : std::vector<std::vector<double>>{{20e3, 10e3}, {40e3, 40e3}}) {
        const json ctl = lm3478_ctl(rts);
        const auto e = expect_error<Kirchhoff::AssemblerError>(
            [&] { Kirchhoff::tas_to_ngspice(dc_deck(switch_comps(), switch_conns(), &ctl), kReq, lm3478_rails()); });
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::AmbiguousTimingComponent);
        CHECK(e.fields() == std::vector<std::string>{"U1.FA/SD"});
    }
}
