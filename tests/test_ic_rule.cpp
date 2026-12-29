// The assembler's .ic rule (Alf 2026-12-06, with the KLU matrix solver): an ngspice deck states a node voltage as
// `.ic` only on a node that owns a diagonal MNA matrix entry. KLU cannot create that entry for an `.ic` (ngspice
// cktic.c: "KLU mode cannot create a new element"), and the run aborts at load. A dropped node is reported through
// AssemblyReport::droppedInitialConditions with a typed reason.
#include "TasAssembler.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "Cllc.hpp"
#include "Flyback.hpp"
#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <set>
#include <string>

using json = nlohmann::json;

namespace {

const PEAS::Fidelity kReq(PEAS::Fidelity::Origin::REQUIREMENTS);

json cllc_tas() {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", 360.0}, {"nominal", 400.0}, {"maximum", 440.0}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 100000.0;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 48.0}}}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", 400.0}, {"outputs", json::array({{{"power", 480.0}}})}}});
    return Kirchhoff::build_cllc_tas(Kirchhoff::design_cllc(s));
}

bool states_ic(const std::string& deck, const std::string& node) {
    return deck.find("\n.ic v(" + node + ")=") != std::string::npos;
}

}  // namespace

// The ideal CLLC deck: pri_top (Lr1 to the transformer primary) and sec_p (the secondary to Lr2) are reached only
// through inductors, so they own no diagonal entry; every other .ic node touches a switch, a diode, a resistor or a
// capacitor. The two dropped nodes are exactly the two KLU refused at load (Session 23b).
TEST_CASE("Assembler .ic rule: an inductor-only node's .ic is dropped and reported, every other node keeps its .ic",
          "[ic][klu][cllc]") {
    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ngspice(cllc_tas(), kReq, Kirchhoff::AssemblyOptions{}, report);

    for (const char* kept : {"Vin", "Vout", "XcllcCell.node_a", "XcllcCell.c1_mid", "XcllcCell.node_b",
                             "XcllcCell.l2_mid", "XcllcCell.node_d", "senseP", "senseM"})
        CHECK(states_ic(deck, kept));
    CHECK_FALSE(states_ic(deck, "XcllcCell.pri_top"));
    CHECK_FALSE(states_ic(deck, "XcllcCell.sec_p"));

    REQUIRE(report.droppedInitialConditions.size() == 2);
    std::set<std::string> dropped;
    for (const auto& d : report.droppedInitialConditions) {
        dropped.insert(d.node);
        CHECK(d.reason == Kirchhoff::InitialConditionDropReason::NoMatrixDiagonal);
        CHECK(d.field.rfind("simulation.initialConditions[", 0) == 0);
    }
    CHECK(dropped == std::set<std::string>{"XcllcCell.pri_top", "XcllcCell.sec_p"});
    CHECK(std::string(Kirchhoff::to_string(Kirchhoff::InitialConditionDropReason::NoMatrixDiagonal)) == "NoMatrixDiagonal");
}

// The LTspice dialect has no KLU: it states every .ic and reports nothing dropped.
TEST_CASE("Assembler .ic rule: the LTspice dialect keeps every .ic", "[ic][klu][cllc][ltspice]") {
    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ltspice(cllc_tas(), kReq, Kirchhoff::AssemblyOptions{}, report);
    CHECK(states_ic(deck, "XcllcCell.pri_top"));
    CHECK(states_ic(deck, "XcllcCell.sec_p"));
    CHECK(report.droppedInitialConditions.empty());
}

// The deck the rule produces loads and runs under KLU (with pri_top's .ic stated, KLU aborts it at load).
TEST_CASE("Assembler .ic rule: the CLLC deck runs to the end under KLU", "[ic][klu][cllc][sim]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const std::string deck = Kirchhoff::tas_to_ngspice(cllc_tas(), kReq);
    REQUIRE(deck.find(std::string(" ") + Kirchhoff::kNgspiceMatrixSolverOption) != std::string::npos);
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(r.error);
    CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
}

// A winding's start current cannot be stated inside a real part's subcircuit: left out and reported, the node voltages
// stay (ABT #3988). The ideal deck of the same document states it.
TEST_CASE("A start current of a magnetic lowered to a subcircuit is reported, not refused", "[ic][subcircuit]") {
    const json s = json::parse(R"({"designRequirements": {"efficiency": 0.9, "inputVoltage": {"minimum": 45, "nominal": 48, "maximum": 50},
        "switchingFrequency": {"nominal": 100000}, "outputs": [{"name": "out", "voltage": {"nominal": 12}, "regulation": "voltage"}]},
        "operatingPoints": [{"inputVoltage": 48, "ambientTemperature": 25, "outputs": [{"power": 24}]}]})");
    json tas = Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(s));
    Kirchhoff::AssemblyReport ideal, real;
    Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), Kirchhoff::AssemblyOptions{}, ideal);
    CHECK(ideal.droppedInitialConditions.empty());
    for (auto& st : tas["topology"]["stages"]) {
        if (!st.contains("circuit") || !st["circuit"].contains("components")) continue;
        for (auto& c : st["circuit"]["components"])
            if (c.at("name") == "T1")
                c["data"]["outputs"]["spiceSubcircuit"] = {{"reference", "FLYT"},
                    {"text", ".subckt FLYT P1+ P1- P2+ P2-\nL1 P1+ P1- 200u\nL2 P2+ P2- 12.5u\nK1 L1 L2 0.999\n.ends FLYT\n"}};
    }
    Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::MKF_MODEL), Kirchhoff::AssemblyOptions{}, real);
    REQUIRE(real.droppedInitialConditions.size() == 1);
    const auto& d = real.droppedInitialConditions.front();
    CHECK(d.reason == Kirchhoff::InitialConditionDropReason::WindingInSubcircuit);
    REQUIRE(d.winding.has_value());
    CHECK(d.winding->component == "T1");
    CHECK(d.winding->index == 0);
}
