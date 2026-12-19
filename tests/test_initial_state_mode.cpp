// AssemblyOptions::initialStateMode (Alf 2026-12-19, ruling 165): how a deck that states initial conditions starts.
//
// SKIP_OPERATING_POINT is the TAS realisation (.ic + uic): no operating point, every node no condition names starts at
// 0 V. OPERATING_POINT_HELD keeps the .ic lines and drops uic: ngspice solves the operating point with those nodes held,
// so a capacitor-free node a diode feeds from a held output starts at that output's voltage (less the diode's drop), not
// at 0 V with the full output voltage forward across the diode (TI PMP9382 at 2 V: DVout into the LM3478 supply node,
// a blow-up at t = 19 ps).
//
// Run directly:  ./build/test_initial_state_mode

#include "Kirchhoff.hpp"
#include "TasAssembler.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

using nlohmann::json;
using Catch::Approx;
using Kirchhoff::InitialStateMode;

namespace {

json comp(const std::string& name, const json& data) { return json{{"name", name}, {"data", data}}; }

// A requirements buck (12 V -> 5 V, 1 W, 200 kHz) whose output filter also carries Dor (anode on the output) feeding a
// net "orx" that only a resistor Ror loads: no capacitor on it, like PMP9382's diode-OR supply node. The output is held
// at 5 V by an initial condition.
json buck_with_or_node() {
    json spec;
    spec["designRequirements"]["efficiency"] = 1.0;
    spec["designRequirements"]["inputVoltage"]["nominal"] = 12.0;
    spec["designRequirements"]["switchingFrequency"]["nominal"] = 200e3;
    spec["designRequirements"]["outputs"] = json::array({json{{"name", "out"}, {"voltage", {{"nominal", 5.0}}}}});
    spec["operatingPoints"] = json::array({json{{"inputVoltage", 12.0}, {"outputs", json::array({json{{"power", 1.0}}})}}});
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec));
    for (auto& st : tas["topology"]["stages"]) {
        if (st.at("name") != "filter") continue;
        json& c = st["circuit"];
        json diode;
        diode["semiconductor"]["diode"] = json::object();
        diode["inputs"]["designRequirements"] = {{"deviceType", "diode"}, {"maximumForwardVoltage", 0.6},
                                                 {"ratedForwardCurrent", 1.0}, {"ratedReverseVoltage", 15.0}};
        json resistor;
        resistor["resistor"] = json::object();
        resistor["inputs"]["designRequirements"] = {{"deviceType", "resistor"}, {"resistance", {{"nominal", 1e3}}}};
        c["components"].push_back(comp("Dor", diode));
        c["components"].push_back(comp("Ror", resistor));
        for (auto& n : c["connections"]) {
            if (n.at("name") == "out") n["endpoints"].push_back({{"component", "Dor"}, {"pin", "anode"}});
            if (n.at("name") == "ret") n["endpoints"].push_back({{"component", "Ror"}, {"pin", "2"}});
        }
        c["connections"].push_back({{"name", "orx"}, {"endpoints", json::array({json{{"component", "Dor"}, {"pin", "cathode"}},
                                                                                 json{{"component", "Ror"}, {"pin", "1"}}})}});
    }
    tas["simulation"]["initialConditions"] = json::array({json{{"node", "Vout"}, {"voltage", 5.0}}});
    tas["simulation"]["analyses"][0]["stopTime"] = 2e-5;
    return tas;
}

std::string assemble(const json& tas, InitialStateMode mode, Kirchhoff::AssemblyReport* report = nullptr) {
    Kirchhoff::AssemblyOptions o;
    o.initialStateMode = mode;
    Kirchhoff::AssemblyReport local;
    return Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), o, report ? *report : local);
}

std::string tran_line(const std::string& deck) {
    const size_t at = deck.find("\n.tran ");
    REQUIRE(at != std::string::npos);
    return deck.substr(at + 1, deck.find('\n', at + 1) - at - 1);
}

// The first sample of the run's vector whose name ends with `suffix` (case-insensitive).
double first_sample(const Kirchhoff::NgspiceRunResult& r, const std::string& suffix) {
    auto lower = [](std::string s) { std::transform(s.begin(), s.end(), s.begin(), ::tolower); return s; };
    for (const auto& [name, v] : r.vectors) {
        const std::string n = lower(name);
        if (n.size() >= suffix.size() && n.compare(n.size() - suffix.size(), suffix.size(), suffix) == 0 && !v.empty())
            return v.front();
    }
    FAIL("no vector ending in " << suffix);
    return 0.0;
}

Kirchhoff::AssemblerError assembler_error(const json& tas, InitialStateMode mode) {
    try {
        assemble(tas, mode);
    } catch (const Kirchhoff::AssemblerError& e) {
        return e;
    }
    FAIL("no AssemblerError");
    throw std::logic_error("unreachable");
}

}  // namespace

TEST_CASE("initialStateMode: OPERATING_POINT_HELD states the .ic lines without uic and reports the mode",
          "[initial-state][assembler]") {
    const json tas = buck_with_or_node();
    Kirchhoff::AssemblyReport skip, held;
    const std::string skipDeck = assemble(tas, InitialStateMode::SKIP_OPERATING_POINT, &skip);
    const std::string heldDeck = assemble(tas, InitialStateMode::OPERATING_POINT_HELD, &held);
    CHECK(tran_line(skipDeck).find(" uic") != std::string::npos);
    CHECK(tran_line(heldDeck).find(" uic") == std::string::npos);
    CHECK(heldDeck.find(".ic v(Vout)=5\n") != std::string::npos);
    CHECK(skipDeck.find(".ic v(Vout)=5\n") != std::string::npos);
    REQUIRE(skip.initialStateMode.has_value());
    REQUIRE(held.initialStateMode.has_value());
    CHECK(*skip.initialStateMode == InitialStateMode::SKIP_OPERATING_POINT);
    CHECK(*held.initialStateMode == InitialStateMode::OPERATING_POINT_HELD);
    // The default is today's deck, byte for byte.
    CHECK(Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), Kirchhoff::AssemblyOptions{})
          == skipDeck);
    // A deck without initial conditions reports no mode.
    json plain = tas;
    plain["simulation"].erase("initialConditions");
    Kirchhoff::AssemblyReport none;
    assemble(plain, InitialStateMode::SKIP_OPERATING_POINT, &none);
    CHECK_FALSE(none.initialStateMode.has_value());
}

TEST_CASE("initialStateMode: OPERATING_POINT_HELD without conditions to hold, or with a winding current, is refused",
          "[initial-state][assembler]") {
    json plain = buck_with_or_node();
    plain["simulation"].erase("initialConditions");
    const auto e = assembler_error(plain, InitialStateMode::OPERATING_POINT_HELD);
    CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::InvalidAssemblyOption);
    CHECK(e.fields() == std::vector<std::string>{"initialStateMode"});

    json withCurrent = buck_with_or_node();
    withCurrent["simulation"]["initialConditions"].push_back(
        json{{"stage", "switchingCell"}, {"component", "L1"}, {"current", 0.2}});
    const auto c = assembler_error(withCurrent, InitialStateMode::OPERATING_POINT_HELD);
    CHECK(c.reason() == Kirchhoff::AssemblerErrorReason::InvalidAssemblyOption);
    CHECK(c.fields() == std::vector<std::string>{"simulation.initialConditions[1].current"});
}

TEST_CASE("initialStateMode: under OPERATING_POINT_HELD a capacitor-free node fed from the held output starts charged",
          "[initial-state][ngspice]") {
    const json tas = buck_with_or_node();
    const auto skip = Kirchhoff::run_ngspice_in_process(assemble(tas, InitialStateMode::SKIP_OPERATING_POINT), 120.0);
    const auto held = Kirchhoff::run_ngspice_in_process(assemble(tas, InitialStateMode::OPERATING_POINT_HELD), 120.0);
    INFO(Kirchhoff::to_string(skip.status) << " / " << Kirchhoff::to_string(held.status) << " " << held.error);
    REQUIRE(held.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(skip.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    // The held operating point starts the output at its stated 5 V and the OR node one diode drop below it.
    CHECK(first_sample(held, "vout") == Approx(5.0).margin(1e-3));
    CHECK(first_sample(held, "xfilter.orx") > 3.5);
    CHECK(first_sample(held, "xfilter.orx") < 5.0);
    // Under uic the OR node starts at 0 V with the full 5 V forward across Dor: the first solution at t = 0 is nowhere
    // near that state (seen: Vout 0 V, the OR node -34.7 V), the inconsistency that stopped PMP9382 at 2 V.
    CHECK(std::abs(first_sample(skip, "xfilter.orx") - first_sample(held, "xfilter.orx")) > 1.0);
}
