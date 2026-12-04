// The CLLC / CLLLC synchronous-rectifier law (Alf 2026-12-05, Session 13 fix C): UCC24612-2's two-level law with
// minimum on-time, off-blanking and re-arm, lowered by CTAS into comparators, latches and one-shots, simulated with
// Kirchhoff's in-process libngspice on a sense signal stated by the test.
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <nlohmann/json.hpp>

#include "CiasCircuitConverter.hpp"
#include "CtasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "SyncRectifierLaw.hpp"

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

// The CTAS behavioral law of the builders, on a 10 mOhm sense resistor, gate rails 5 V / 0 V, SR R_DS(on) 10 mOhm
// (test inputs; the builders' own values): turn-off at 0.9 A (9 mV on the sense), turn-on at ~1e-10 A.
constexpr double kRsense = 0.01, kRon = 0.01;
json law_doc() {
    const Kirchhoff::CurrentSensedSrLaw law =
        Kirchhoff::current_sensed_sr_law(Kirchhoff::ucc24612_2_sync_rectifier(), kRon);
    json doc;
    doc["controller"]["behavioral"] = Kirchhoff::current_sensed_sr_behavioral(law, kRsense, 5.0, 0.0);
    doc["inputs"]["designRequirements"] = json::object();
    return doc;
}

// One diagonal's current (A) as a PWL of (t, i); the deck drives the sense signal i * Rsense across senseP/senseM.
// Started with use-initial-conditions like the CLLC / CLLLC decks: every state starts at 0, so each diagonal's
// off-blanking one-shot fires at t = 0 and the controller is armed from tOFF(min) on. The currents below start at 1 us.
struct Run { std::vector<double> t, gA; };
Run simulate(const std::vector<std::pair<double, double>>& current, double stop) {
    const json leaf = CTAS::ctas_to_cias(law_doc(), PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), "SRLAW");
    const auto circuit = CIAS::CiasCircuit::from_json(leaf);
    for (const auto& p : CIAS::validate_cias_structure(circuit)) FAIL("CIAS structural problem: " + p);
    std::ostringstream deck;
    deck << "* SR law test\n" << CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt(circuit) << "\n";
    deck << "VP senseP 0 PWL(";
    for (size_t k = 0; k < current.size(); ++k)
        deck << (k ? " " : "") << current[k].first << " " << current[k].second * kRsense;
    deck << ")\nVM senseM 0 0\nXSR senseP senseM gA gB SRLAW\nRgA gA 0 1meg\nRgB gB 0 1meg\n";
    deck << ".options reltol=1e-3 abstol=1e-9 vntol=1e-6\n.tran 1e-9 " << stop << " 0 1e-9 uic\n.end\n";
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck.str());
    REQUIRE(r.success);
    Run out;
    out.t = r.time;
    for (const auto& [name, v] : r.vectors)
        if (name == "ga" || name == "v(ga)" || name == "xsr.ga") out.gA = v;
    if (out.gA.empty()) out.gA = r.vectors.at("ga");
    return out;
}
// Times at which gA crosses 2.5 V (rising and falling).
std::vector<std::pair<double, bool>> edges(const Run& r) {
    std::vector<std::pair<double, bool>> e;
    for (size_t k = 1; k < r.t.size(); ++k)
        if ((r.gA[k - 1] < 2.5) != (r.gA[k] < 2.5)) e.push_back({r.t[k], r.gA[k] >= 2.5});
    return e;
}

}  // namespace

TEST_CASE("UCC24612-2 law: the builders' copy of the record equals the TAS catalogue record", "[sr-law]") {
    const std::string dir = KH_TAS_CATALOGUE_DIR;
    if (dir.empty()) FAIL("KH_TAS_CATALOGUE_DIR is not set: the TAS catalogue (TAS/data) is needed to check the record");
    std::ifstream f(dir + "/controllers.ndjson");
    REQUIRE(f.good());
    std::string line;
    int found = 0;
    json record;
    while (std::getline(f, line)) {
        if (line.find(Kirchhoff::kUcc24612_2PartNumber) == std::string::npos) continue;
        const json r = json::parse(line);
        const json& part = r.at("controller").at("manufacturerInfo").at("datasheetInfo").at("part");
        if (part.value("partNumber", "") != Kirchhoff::kUcc24612_2PartNumber) continue;
        record = r; ++found;
    }
    REQUIRE(found == 1);
    const json& sr = record.at("controller").at("manufacturerInfo").at("datasheetInfo").at("electrical").at("syncRectifier");
    CHECK(sr == Kirchhoff::ucc24612_2_sync_rectifier());
}

TEST_CASE("UCC24612-2 law: the V_DS levels map onto the sense signal through R_DS(on) and the body diode", "[sr-law]") {
    const auto law = Kirchhoff::current_sensed_sr_law(Kirchhoff::ucc24612_2_sync_rectifier(), kRon);
    CHECK(law.turnOffCurrent == Catch::Approx(0.9));                         // 9 mV / 10 mOhm
    CHECK(law.turnOnCurrent == Catch::Approx(1.07478e-10).epsilon(1e-4));    // exp((0.24 - 0.8334) / 0.025852)
    CHECK(law.rearmCurrent < 0.0);
    CHECK(law.rearmCurrent > -1e-13);
    CHECK(law.minimumOnTime == Catch::Approx(540e-9));
    CHECK(law.minimumOffTime == Catch::Approx(360e-9));
    json noOn = Kirchhoff::ucc24612_2_sync_rectifier();
    noOn.erase("minimumOnTime");
    try {
        Kirchhoff::current_sensed_sr_law(noOn, kRon);
        FAIL("a record without minimumOnTime was accepted");
    } catch (const Kirchhoff::SrLawException& e) {
        CHECK(e.reason() == Kirchhoff::SrLawError::MissingRecordField);
        CHECK(e.field() == "electrical.syncRectifier.minimumOnTime");
    }
}

TEST_CASE("UCC24612-2 law: tON(min) masks a ringing turn-off right after turn-on", "[sr-law][sr-min-on]") {
    // The diagonal's current rises to 5 A; 150-250 ns after turn-on it rings down to 0.2 A (below the 0.9 A turn-off
    // level); it then conducts at 5 A until it falls through 0.9 A at 3.5 us + 4.1/6 us = 4.18 us.
    const Run r = simulate({{0, 0}, {1e-6, 0}, {1.02e-6, 5}, {1.15e-6, 5}, {1.17e-6, 0.2}, {1.23e-6, 0.2}, {1.25e-6, 5},
                            {3.5e-6, 5}, {4.5e-6, -1}, {7e-6, -1}}, 7e-6);
    const auto e = edges(r);
    std::ostringstream log;
    for (const auto& [t, rising] : e) log << (rising ? " on@" : " off@") << t;
    INFO("edges:" << log.str());
    REQUIRE(e.size() >= 2);
    CHECK(e[0].second);                       // first edge: turn-on
    CHECK(e[0].first > 1.0e-6);               //   as soon as the body diode conducts
    CHECK(e[0].first < 1.05e-6);
    CHECK_FALSE(e[1].second);                 // second edge: turn-off ...
    CHECK(e[1].first > 4.15e-6);              //   at the 0.9 A crossing (3.5 us + 4.1/6 us), not in the ring
    CHECK(e[1].first < 4.25e-6);
    CHECK(e.size() == 2);                     // and nothing else: the reversed half-cycle is not this diagonal's
}

TEST_CASE("UCC24612-2 law: after a turn-off the gate re-arms only once conduction has ended and tOFF(min) passed",
          "[sr-law][sr-rearm]") {
    // Conducts 5 A from 1 us, falls through 0.9 A at ~2.53 us (turn-off), dips to 0.5 A and comes back to 3 A while
    // still conducting forward (body diode): no re-arm, so no turn-on. The current then ends (0 A at 4 us, -0.5 A after)
    // and conduction starts again at 4.1 us: the gate may turn on only 360 ns after the conduction ended (~4.36 us).
    const Run r = simulate({{0, 0}, {1e-6, 0}, {1.02e-6, 5}, {2e-6, 5}, {2.6e-6, 0.5}, {2.8e-6, 0.5}, {3.2e-6, 3},
                            {3.5e-6, 3}, {3.99e-6, 0}, {4.01e-6, -0.5}, {4.08e-6, -0.5}, {4.1e-6, 5}, {6e-6, 5}}, 6e-6);
    const auto e = edges(r);
    std::ostringstream log;
    for (const auto& [t, rising] : e) log << (rising ? " on@" : " off@") << t;
    INFO("edges:" << log.str());
    REQUIRE(e.size() >= 3);
    CHECK(e[0].second);
    CHECK_FALSE(e[1].second);
    CHECK(e[1].first > 2.45e-6);
    CHECK(e[1].first < 2.6e-6);
    CHECK(e[2].second);                       // the next turn-on ...
    CHECK(e[2].first > 4.3e-6);               //   not at the 3.2 us return to 3 A, not at 4.1 us: after tOFF(min)
    CHECK(e[2].first < 4.45e-6);
    CHECK(e.size() == 3);
}
