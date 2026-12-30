// Per-component fidelity + multi-atom real device models.
//
// Demonstrates the Heaviside librarian round-trip: Kirchhoff emits a TAS of pre-sourcing seeds (ideal);
// the librarian BINDS a real part into one component's data; Kirchhoff re-simulates and that component
// becomes its real equivalent circuit (here a real electrolytic capacitor = C + series ESR), while
// every still-seed component stays ideal. Fidelity is inferred per component from the data.

#include "Flyback.hpp"
#include "Psfb.hpp"
#include "Dab.hpp"
#include "Llc.hpp"
#include "Src.hpp"
#include "TasAssembler.hpp"
#include "CatalogueResolver.hpp"
#include "NgspiceRunner.hpp"
#include "KirchhoffConfig.hpp"   // cfg::is_numerical_aid / mark_numerical_aid (ABT #96)
#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <fstream>
#include <optional>
#include <regex>
#include <string>

using nlohmann::json;

namespace {
json flyback_inputs() {
    return json::parse(R"({
        "designRequirements": { "efficiency": 0.88, "inputType": "dc",
            "inputVoltage": { "minimum": 36, "nominal": 48, "maximum": 60 },
            "switchingFrequency": { "nominal": 100000 }, "isolationVoltage": 1500,
            "outputs": [ { "name": "12V", "voltage": { "nominal": 12 }, "regulation": "voltage" } ] },
        "operatingPoints": [ { "name": "full", "inputVoltage": 48, "ambientTemperature": 25,
            "outputs": [ { "name": "12V", "power": 24 } ] } ]
    })");
}

#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

// A TAS catalogue record (TAS/data/<catalogue>.ndjson?partNumber=<pn>), through Kirchhoff's resolver.
json catalogue_record(const std::string& catalogue, const std::string& pn) {
    const std::string dir = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << dir << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!dir.empty());
    const json comps = json::array({json{{"name", "X"}, {"data", "TAS/data/" + catalogue + ".ndjson?partNumber=" + pn}}});
    json stage;
    stage["name"] = "s";
    stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"components", comps}, {"connections", json::array()}};
    json doc;
    doc["topology"]["stages"] = json::array({stage});
    return Kirchhoff::resolve_catalogue_uris(doc, dir).at("topology").at("stages").at(0).at("circuit")
        .at("components").at(0).at("data");
}

// A real MOSFET record must state its channel (part.subType); SAS lowers it from its own datasheet Ron and Vth.
void require_n_channel(const json& mosfet) {
    REQUIRE(mosfet.at("semiconductor").at("mosfet").at("manufacturerInfo").at("datasheetInfo").at("part").at("subType")
            == "nChannel");
}

// Bind the given real MOSFET record into every switch and the given real diode record into every diode of a TAS.
// Returns {nfet, ndio}.
std::pair<int,int> bind_real_semiconductors(json& tas, const json& realMosfet, const json& realDiode) {
    int nfet = 0, ndio = 0;
    for (auto& st : tas["topology"]["stages"])
        if (st.contains("circuit") && st["circuit"].is_object())
            for (auto& c : st["circuit"]["components"])
                if (c["data"].is_object() && c["data"].contains("semiconductor")) {
                    if (c["data"]["semiconductor"].contains("mosfet")) { c["data"] = realMosfet; ++nfet; }
                    else if (c["data"]["semiconductor"].contains("diode")) { c["data"] = realDiode; ++ndio; }
                }
    return {nfet, ndio};
}

// The assembly options of the real decks: the junction temperature every DATASHEET semiconductor is lowered at,
// stated as 25 degC.
Kirchhoff::AssemblyOptions at_25_degC() {
    Kirchhoff::AssemblyOptions o;
    o.junctionTemperature = 25.0;
    return o;
}

// A real deck run in-process: how it ended (the runner's NgspiceRunStatus, never console text) and, when it
// completed, the average Vout over the deck's own measurement window (its `meas tran vout AVG v(Vout) from= to=`).
struct RealDeckRun { Kirchhoff::NgspiceRunStatus status; std::string error; std::optional<double> vout; };
RealDeckRun run_real_deck(const std::string& deck) {
    std::smatch m;
    REQUIRE(std::regex_search(deck, m, std::regex(R"(meas tran vout AVG v\(Vout\) from=(\S+) to=(\S+))")));
    const double from = std::stod(m[1].str()), to = std::stod(m[2].str());
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck, 600.0);
    RealDeckRun run{r.status, r.error, std::nullopt};
    if (r.success) run.vout = r.average("Vout", from, to);
    return run;
}
}  // namespace

TEST_CASE("A bound real capacitor becomes a C+ESR model; seeds stay ideal", "[real][fidelity]") {
    Kirchhoff::FlybackDesign d = Kirchhoff::design_flyback(flyback_inputs());
    json tas = Kirchhoff::build_flyback_tas(d);

    // The librarian binds a real electrolytic (with ESR) for Cout, retaining the requirements it met.
    json realCap = json::parse(R"({
        "capacitor": { "manufacturerInfo": { "name": "Nichicon", "datasheetInfo": {
            "part": { "partNumber": "UPW1V680MDD", "technology": "aluminum-electrolytic-wet" },
            "electrical": { "capacitance": { "nominal": 6.8e-5 }, "ratedVoltage": 35, "esr": 0.12 },
            "mechanical": { "shape": { "assembly": "THT", "shapeType": "radial" } } } } },
        "inputs": { "designRequirements": { "capacitance": { "nominal": 6.8e-5 }, "ratedVoltage": 24 } }
    })");
    bool bound = false;
    for (auto& st : tas["topology"]["stages"])
        if (st.contains("circuit") && st["circuit"].is_object())
            for (auto& c : st["circuit"]["components"])
                if (c["name"] == "Cout") { c["data"] = realCap; bound = true; }
    REQUIRE(bound);

    PEAS::Fidelity base(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(tas, base);
    INFO(deck);

    // Cout expanded to a multi-atom equivalent circuit: C atom + series ESR resistor atom (0.12 Ohm).
    CHECK(deck.find("CCout_C") != std::string::npos);
    CHECK(std::regex_search(deck, std::regex(R"(RCout_Resr\s+\S+\s+\S+\s+0\.12\b)")));
    // Everything else stayed a pre-sourcing seed -> ideal: the switch is still the ideal SW model,
    // and no spurious ESR appeared on the input cap.
    CHECK(deck.find(".model SW_") != std::string::npos);
    CHECK(deck.find("RCin_Resr") == std::string::npos);

    // And the mixed-fidelity deck still simulates to a sane output.
    const RealDeckRun run = run_real_deck(deck);   // in-process libngspice, over the deck's own meas window
    INFO(Kirchhoff::to_string(run.status) << " " << run.error);
    REQUIRE(run.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(run.vout.has_value());
    const double vout = *run.vout;
    CHECK(vout > 9.0);
    CHECK(vout < 15.0);
}

// Real-fidelity deck: bind REAL catalogue MOSFETs (-> SAS multi-atom leaf: switch + Coss + body diode) and real
// diodes (-> D model + Cj) into every semiconductor of a bridge, lower them at a stated junction temperature of
// 25 degC, then SIMULATE. The point is the thing that failed before: a real-device deck must actually converge and
// produce a sane output. (The numerical snubbers are still present — kept for convergence; this proves real
// parasitics coexist and the deck runs. Stripping them in favour of Coss-only is the separate accuracy refinement.)
// RED until the curve Coss emitter converges (ABT #3480).
TEST_CASE("A real-MOSFET bridge deck (Coss + body diode + real rectifier) converges and is sane",
          "[real][fidelity][realdeck]") {
    json psfb = json::parse(R"({
        "designRequirements": { "efficiency": 1.0,
            "inputVoltage": { "minimum": 380, "nominal": 400, "maximum": 420 },
            "switchingFrequency": { "nominal": 100000 },
            "outputs": [ { "name": "out", "voltage": { "nominal": 12 } } ] },
        "operatingPoints": [ { "inputVoltage": 400, "outputs": [ { "power": 600 } ] } ]
    })");
    json tas = Kirchhoff::build_psfb_tas(Kirchhoff::design_psfb(psfb));

    // Real TAS catalogue parts: Infineon IPW60R024CFD7 (600 V / 24 mOhm / 77 A Si superjunction, scalar Coss
    // 143 pF, Coss-vs-Vds and body-diode curves) and Wolfspeed C3D10065A (650 V / 10 A SiC Schottky, Cj).
    const json realMosfet = catalogue_record("mosfets", "IPW60R024CFD7");
    const json realDiode = catalogue_record("diodes", "C3D10065A");
    require_n_channel(realMosfet);
    auto [nfet, ndio] = bind_real_semiconductors(tas, realMosfet, realDiode);
    REQUIRE(nfet > 0);
    REQUIRE(ndio > 0);

    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS),
                                                       at_25_degC());
    // PSFB's node snubber is 2.2 nF; this part's Coss (143 pF) is SMALLER, so the MAGNITUDE GATE keeps the
    // snubber — stripping it and relying on the device Coss wouldn't converge at the coarse period/200 timestep.
    // The real device Coss is still emitted alongside it. (The DAB below keeps its snubber for the same reason.)
    CHECK(deck.find("Csn") != std::string::npos);  // node snubber KEPT (143 pF Coss < 2.2 nF snubber)
    const bool hasCoss = deck.find("CQ") != std::string::npos || deck.find("Coss") != std::string::npos;
    CHECK(hasCoss);                                // real device Coss emitted alongside
    const RealDeckRun run = run_real_deck(deck);
    INFO("real-deck run: " << Kirchhoff::to_string(run.status) << " " << run.error << " (ABT #3480)");
    REQUIRE(run.status == Kirchhoff::NgspiceRunStatus::COMPLETED);   // converges (snubber kept + Coss)
    REQUIRE(run.vout.has_value());
    const double v = *run.vout;
    INFO("real-deck vout = " << v);
    CHECK(v > 8.0);                                // delivers spec (real Ron/Vf cause some droop; not 0/blown up)
    CHECK(v < 14.0);
}

// DAB real deck: the strip MUST keep the functional Rbias* (DC midpoint bias — Coss can't replace it). With the real
// Infineon IPW60R024CFD7 its scalar Coss (143 pF) is below the energy-sized dV/dt snubber (~0.46 nF), so the
// magnitude gate KEEPS the Csn* caps too (Alf 2026-12-08: the assertion is "snubber kept"). All 8 switches real ->
// Csn kept, Rbias kept, Coss present, and it still converges + delivers. RED until the curve Coss emitter
// converges (ABT #3480).
TEST_CASE("Real-MOSFET DAB keeps its bias resistor and its dV/dt snubber, converges + delivers",
          "[real][fidelity][realdeck]") {
    // 48->12 V @ 24 W (the DAB reference fixture point).
    json dab = json::parse(R"({
        "designRequirements": { "efficiency": 1.0,
            "inputVoltage": { "minimum": 45, "nominal": 48, "maximum": 51 },
            "switchingFrequency": { "nominal": 100000 },
            "outputs": [ { "name": "out", "voltage": { "nominal": 12 } } ] },
        "operatingPoints": [ { "inputVoltage": 48, "outputs": [ { "power": 24 } ] } ]
    })");
    json tas = Kirchhoff::build_dab_tas(Kirchhoff::design_dab(dab));
    // Infineon IPW60R024CFD7 into the 8 switches; Wolfspeed C3D10065A into the topology's anti-parallel diodes.
    const json realMosfet = catalogue_record("mosfets", "IPW60R024CFD7");
    require_n_channel(realMosfet);
    auto [nfet, ndio] = bind_real_semiconductors(tas, realMosfet, catalogue_record("diodes", "C3D10065A"));
    REQUIRE(nfet == 8);                            // DAB = two active full bridges, no rectifier diodes

    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS),
                                                       at_25_degC());
    CHECK(deck.find("Csn") != std::string::npos);  // dV/dt snubber caps KEPT (143 pF Coss < ~0.46 nF snubber)
    CHECK(deck.find("Rbias") != std::string::npos);// FUNCTIONAL midpoint bias resistor KEPT
    const bool hasCoss = deck.find("CQ") != std::string::npos || deck.find("Coss") != std::string::npos;
    CHECK(hasCoss);
    const RealDeckRun run = run_real_deck(deck);
    INFO("DAB real-deck run: " << Kirchhoff::to_string(run.status) << " " << run.error << " (ABT #3480)");
    REQUIRE(run.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(run.vout.has_value());
    const double v = *run.vout;
    INFO("DAB real-deck vout = " << v << " (spec 12)");
    CHECK(v > 9.0);
    CHECK(v < 15.0);
}

// The capacitance that decides whether the numerical dV/dt snubbers go is read as the card reads it: a junction capacitance
// a sheet prints as a maximum only counts like the same one printed as a plain number (ABT #4318: it counted as none, so
// the snubbers stayed).
TEST_CASE("A junction capacitance stated as a maximum replaces the snubbers like a number (ABT #4318)",
          "[real][fidelity][abt4318]") {
    const json dab = json::parse(R"({
        "designRequirements": { "efficiency": 1.0,
            "inputVoltage": { "minimum": 45, "nominal": 48, "maximum": 51 },
            "switchingFrequency": { "nominal": 100000 },
            "outputs": [ { "name": "out", "voltage": { "nominal": 12 } } ] },
        "operatingPoints": [ { "inputVoltage": 48, "outputs": [ { "power": 24 } ] } ]
    })");
    json mosfet = catalogue_record("mosfets", "IPW60R024CFD7");
    mosfet["semiconductor"]["mosfet"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["outputCapacitance"] = 1e-9;
    auto deck_with = [&](const json& junctionCapacitance) {
        json diode = catalogue_record("diodes", "C3D10065A");
        diode["semiconductor"]["diode"]["manufacturerInfo"]["datasheetInfo"]["electrical"]["junctionCapacitance"] = junctionCapacitance;
        json tas = Kirchhoff::build_dab_tas(Kirchhoff::design_dab(dab));
        REQUIRE(bind_real_semiconductors(tas, mosfet, diode).second > 0);
        return Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), at_25_degC());
    };
    CHECK(deck_with(1e-9).find("Csn") == std::string::npos);                       // 1 nF is above the ~0.46 nF snubber
    CHECK(deck_with(json{{"maximum", 1e-9}}).find("Csn") == std::string::npos);
    CHECK(deck_with(json{{"maximum", 1e-10}}).find("Csn") != std::string::npos);   // 100 pF is below it
}

// ABT #96: the real-fidelity snubber strip is driven by an EXPLICIT marker
// (cfg::mark_numerical_aid -> inputs.designRequirements.name == cfg::kNumericalAidName), NOT the refdes
// prefix. The old test stripped ANY component whose refdes started with Csn/Rsn/Csw, silently deleting real,
// sourceable parts that happened to match. These two cases pin the new contract:
//   (1) the predicate keys off the marker, so a REAL part with a Csn*-looking refdes but no marker is kept;
//   (2) every design_*_tas marks EXACTLY the Csn*/Rsn*/Csw* numerical aids and nothing else (no real part,
//       no functional Rbias*/Rdcr*/Rvd*/balancing resistor carries the marker).
TEST_CASE("Numerical-aid predicate keys off the explicit marker, not the refdes (ABT #96)",
          "[real][fidelity][abt96]") {
    using Kirchhoff::cfg::is_numerical_aid;
    using Kirchhoff::cfg::mark_numerical_aid;

    // A real, sourced X7R cap that a librarian might name "Csnap" (starts with "Csn" — the old trap). It has
    // NO marker -> not a numerical aid -> must be KEPT.
    json realCap = json::parse(R"({
        "capacitor": { "manufacturerInfo": { "name": "TDK", "datasheetInfo": {
            "part": { "partNumber": "C3216X7R", "technology": "MLCC Class II" },
            "electrical": { "capacitance": { "nominal": 1e-7 }, "ratedVoltage": 100 } } } },
        "inputs": { "designRequirements": { "capacitance": { "nominal": 1e-7 }, "ratedVoltage": 100 } }
    })");
    CHECK_FALSE(is_numerical_aid(realCap));
    json aid; aid["capacitor"] = json::object();
    aid["inputs"]["designRequirements"]["capacitance"]["nominal"] = 1e-9;
    CHECK_FALSE(is_numerical_aid(aid));       // before marking: not an aid
    mark_numerical_aid(aid);
    CHECK(is_numerical_aid(aid));             // after marking: an aid

    // Every builder that emits a Csn*/Rsn*/Csw* numerical cap/resistor tags it, and ONLY those. Sweep the
    // topologies that carry numerical aids and assert marker <=> refdes-prefix, per stage brick.
    auto llc  = [](const json& s){ return Kirchhoff::build_llc_tas(Kirchhoff::design_llc(s)); };
    auto src  = [](const json& s){ return Kirchhoff::build_src_tas(Kirchhoff::design_src(s)); };
    auto dab  = [](const json& s){ return Kirchhoff::build_dab_tas(Kirchhoff::design_dab(s)); };
    auto psfb = [](const json& s){ return Kirchhoff::build_psfb_tas(Kirchhoff::design_psfb(s)); };

    json isoSpec = json::parse(R"({ "designRequirements": { "efficiency": 1.0,
        "inputVoltage": { "minimum": 360, "nominal": 400, "maximum": 420 },
        "switchingFrequency": { "nominal": 100000 },
        "outputs": [ { "name": "out", "voltage": { "nominal": 48 } } ] },
        "operatingPoints": [ { "inputVoltage": 400, "outputs": [ { "power": 480 } ] } ] })");

    for (auto build : {+llc, +src, +dab, +psfb}) {
        json tas = build(isoSpec);
        int marked = 0, prefixed = 0;
        for (const auto& st : tas["topology"]["stages"]) {
            if (!st.contains("circuit") || !st["circuit"].is_object()) continue;
            for (const auto& c : st["circuit"]["components"]) {
                const std::string n = c["name"].get<std::string>();
                const bool isPrefix = n.rfind("Csn", 0) == 0 || n.rfind("Rsn", 0) == 0 || n.rfind("Csw", 0) == 0;
                const bool isMarked = is_numerical_aid(c["data"]);
                if (isMarked) ++marked;
                if (isPrefix) ++prefixed;
                INFO("component " << n << " marked=" << isMarked << " prefix=" << isPrefix);
                CHECK(isMarked == isPrefix);   // the marker set == the old prefix set, exactly
            }
        }
        INFO("topology marked=" << marked << " prefixed=" << prefixed);
        CHECK(marked > 0);                     // each of these topologies has ≥1 numerical aid
    }
}

// NB: a resonant LLC/SRC real deck is NOT gated here. Once the body-diode strip (which the full-bridge
// floating midpoints REQUIRE to avoid a duplicate-diode singular mesh) removes the half-bridge switch body
// diode, the resonant tank + real rectifier diodes go singular ("timestep too small" at the tank node).
// That conflict is provably not statically resolvable (psfb needs the strip, llc needs it kept), so real-deck
// convergence for llc/src is gated by the real-deck cases in test_requirements.cpp (check_real_deck), not here.
// The DAB case above gates the Rbias-kept mechanism on a bridge; the bridge case gates the body-diode strip +
// magnitude-gated snubber keep.
