// DeviceCurrents::SAVED writes explicit `.save @dev[key]` lines instead of `.options savecurrents` (ruling 177 of
// ABT #3049). ngspice's savecurrents asks every m-device for id, is, ig and ib whatever its model; a VDMOS has no ib
// (vdmos.c), and the unpatched in-process libngspice then dies in sh_ExecutePerLoop with SIGSEGV. The explicit lines
// name only what each device's ngspice ask table offers, under the same vector names savecurrents gave, so the
// device currents are saved with or without Kirchhoff's ngspice patch 0004.
//
// Revert checks: case 3 crashes this binary when the assembler writes savecurrents again AND the bundled ngspice has
// no patch 0004; cases 1, 2 and 4 fail on the old emission (no .save lines / savecurrents present).

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "Kirchhoff.hpp"
#include "NgspiceRunner.hpp"
#include "TasAssembler.hpp"

#include <set>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

std::set<std::string> device_vectors(const Kirchhoff::NgspiceRunResult& r) {
    std::set<std::string> out;
    for (const auto& [name, v] : r.vectors)
        if (name.rfind("@", 0) == 0) out.insert(name);
    return out;
}

// The deck with every `.save` line removed and `savecurrents` added to its .options card: what Kirchhoff wrote before.
std::string with_savecurrents(const std::string& deck) {
    std::istringstream in(deck);
    std::string out;
    for (std::string l; std::getline(in, l);) {
        if (l.rfind(".save ", 0) == 0) continue;
        if (l.rfind(".options ", 0) == 0) l = ".options savecurrents" + l.substr(8);
        out += l + "\n";
    }
    return out;
}

// Every device kind savecurrents serves except the m-devices without ib, in nested subcircuits (a device inside x2
// inside x1 is `r.x1.x2.r1`), a top-level device and a subcircuit defined but never instantiated (no saves).
const char* kMixedDeck =
    "* device_current_saves: every device kind\n"
    ".subckt inner a b\n"
    "Rin a m 10\n"
    "Lin m b 1u\n"
    "Din b 0 DMOD\n"
    ".ends inner\n"
    ".subckt outer p q g\n"
    "X2 p q inner\n"
    "Cout q 0 1n\n"
    "M1 q g 0 0 NM1\n"
    "Q1 q g 0 QN\n"
    "J1 q g 0 JN\n"
    "Bsrc q 0 I=v(q)*1e-3\n"
    "Gvc q 0 g 0 1e-4\n"
    "Vsense q qs 0\n"
    "Fcc qs 0 Vsense 0.5\n"
    "S1 qs 0 g 0 SWM\n"
    "W1 qs 0 Vsense CSWM\n"
    "Ibias q 0 1m\n"
    ".model NM1 NMOS(level=1 vto=1 kp=1e-3)\n"
    ".model QN NPN(bf=100)\n"
    ".model JN NJF(vto=-2)\n"
    ".model SWM SW(vt=1 ron=1 roff=1e6)\n"
    ".model CSWM CSW(it=1m ron=1 roff=1e6)\n"
    ".ends outer\n"
    ".subckt unused a\n"
    "Runused a 0 1\n"
    ".ends unused\n"
    ".model DMOD D(is=1e-14)\n"
    "V1 in 0 PULSE(0 5 0 1u 1u 4u 10u)\n"
    "Vg g 0 PULSE(0 5 0 1u 1u 4u 10u)\n"
    "R1 in n1 100\n"
    "X1 n1 n2 g outer\n"
    "Rload n2 0 1k\n"
    ".tran 10n 20u\n"
    ".end\n";

} // namespace

TEST_CASE("device_current_saves names each device's currents as savecurrents does, only those it has",
          "[device-current-saves]") {
    const auto v = Kirchhoff::device_current_saves(kMixedDeck);
    const std::vector<std::string> expected = {
        "@r1[i]",
        "@r.x1.x2.rin[i]", "@l.x1.x2.lin[i]", "@d.x1.x2.din[id]",
        "@c.x1.cout[i]",
        "@m.x1.m1[id]", "@m.x1.m1[is]", "@m.x1.m1[ig]", "@m.x1.m1[ib]",
        "@q.x1.q1[ic]", "@q.x1.q1[ie]", "@q.x1.q1[ib]", "@q.x1.q1[is]",
        "@j.x1.j1[id]", "@j.x1.j1[is]", "@j.x1.j1[ig]", "@j.x1.j1[igd]",
        "@b.x1.bsrc[i]", "@g.x1.gvc[i]", "@f.x1.fcc[i]", "@s.x1.s1[i]", "@w.x1.w1[i]", "@i.x1.ibias[current]",
        "@rload[i]"};
    CHECK(v == expected);

    // a VDMOS: id, is, ig (no ib); BSIM3 / BSIM4: id only; the model card may sit at top level or in the subcircuit
    const std::string fets =
        "* fets\n"
        ".subckt sw d g s\n"
        "Mv d g s VD\n"
        ".model VD VDMOS(vto=2 kp=10)\n"
        ".ends sw\n"
        "X1 a g 0 sw\n"
        "Mb3 a g 0 0 B3\n"
        "Mb4 a g 0 0 B4\n"
        ".model B3 NMOS(level=8)\n"
        ".model B4 PMOS level = 14\n";
    CHECK(Kirchhoff::device_current_saves(fets) ==
          std::vector<std::string>{"@m.x1.mv[id]", "@m.x1.mv[is]", "@m.x1.mv[ig]", "@mb3[id]", "@mb4[id]"});

    // a MOS level whose ask table is not mapped, an m-device without its model card, a .include: refused by enum
    auto reason = [](const std::string& deck) {
        try { Kirchhoff::device_current_saves(deck); }
        catch (const Kirchhoff::AssemblerError& e) { return static_cast<int>(e.reason()); }
        return -1;
    };
    const int unknown = static_cast<int>(Kirchhoff::AssemblerErrorReason::DeviceCurrentsUnknown);
    CHECK(reason("* t\nM1 a g 0 0 H\n.model H NMOS(level=68)\n") == unknown);
    CHECK(reason("* t\nM1 a g 0 0 NOWHERE\n") == unknown);
    CHECK(reason("* t\n.include models.lib\nR1 a 0 1\n") == unknown);
}

TEST_CASE("the explicit saves give the vectors savecurrents gave on a deck of every device kind",
          "[device-current-saves][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    std::string deck = kMixedDeck;
    std::string saves = ".save all\n";
    for (const auto& v : Kirchhoff::device_current_saves(deck)) saves += ".save " + v + "\n";
    std::string old = deck;
    deck.insert(deck.find(".tran"), saves);
    old.insert(old.find(".tran"), ".options savecurrents\n");
    const auto rn = Kirchhoff::run_ngspice_in_process(deck);
    const auto ro = Kirchhoff::run_ngspice_in_process(old);
    INFO(rn.error << " | " << ro.error);
    REQUIRE(rn.success);
    REQUIRE(ro.success);
    CHECK(device_vectors(rn) == device_vectors(ro));
    CHECK(device_vectors(rn).size() == 24);
    // and every other vector (node voltages, branch currents) too: `.save all` keeps what savecurrents' did
    std::set<std::string> an, ao;
    for (const auto& [k, v] : rn.vectors) an.insert(k);
    for (const auto& [k, v] : ro.vectors) ao.insert(k);
    CHECK(an == ao);
    CHECK(rn.time == ro.time);
}

TEST_CASE("an assembled buck saves the same device currents as with savecurrents, and nothing else changes",
          "[device-current-saves][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    json spec;
    spec["designRequirements"]["efficiency"] = 0.9;
    spec["designRequirements"]["inputVoltage"] = {{"minimum", 43.2}, {"nominal", 48.0}, {"maximum", 52.8}};
    spec["designRequirements"]["switchingFrequency"]["nominal"] = 100000.0;
    spec["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 12.0}}}}});
    spec["operatingPoints"] = json::array({{{"inputVoltage", 48.0}, {"outputs", json::array({{{"power", 60.0}}})}}});
    spec["config"]["tranStopTime"] = 40.0 / 100000.0;
    const json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec));
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    CHECK(deck.find("savecurrents") == std::string::npos);
    REQUIRE(deck.find("\n.save all\n") != std::string::npos);
    const auto rn = Kirchhoff::run_ngspice_in_process(deck);
    const auto ro = Kirchhoff::run_ngspice_in_process(with_savecurrents(deck));
    INFO(rn.error << " | " << ro.error);
    REQUIRE(rn.success);
    REQUIRE(ro.success);
    CHECK(!device_vectors(rn).empty());
    CHECK(device_vectors(rn) == device_vectors(ro));
    REQUIRE(rn.time == ro.time);
    for (const auto& [name, v] : ro.vectors) {
        INFO(name);
        REQUIRE(rn.vectors.count(name) == 1);
        CHECK(rn.vectors.at(name) == v);   // the same run, to the last bit
    }
}

TEST_CASE("a VDMOS whose source is not ground: its id, is, ig come back and the run completes",
          "[device-current-saves][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    // the deck that killed unpatched libngspice under savecurrents (scratchpad dg171/mini15.cir): Rs lifts the
    // source, so @rs[i] is saved after the VDMOS's own currents
    const std::string body =
        "* vdmos low-side switch, source through Rs\n"
        "V1 d 0 DC 5\n"
        "Vg g 0 PULSE(0 10 1u 1u 1u 5u 20u)\n"
        "R1 d dd 10\n"
        "M1 dd g s MX\n"
        "Rs s 0 0.1\n"
        ".model MX VDMOS(vto=1.5 kp=100)\n";
    const auto v = Kirchhoff::device_current_saves(body);
    CHECK(v == std::vector<std::string>{"@r1[i]", "@m1[id]", "@m1[is]", "@m1[ig]", "@rs[i]"});
    std::string deck = body + ".save all\n";
    for (const auto& s : v) deck += ".save " + s + "\n";
    deck += ".tran 10n 20u\n.end\n";
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(r.error);
    REQUIRE(r.success);
    REQUIRE(!r.time.empty());
    for (const char* n : {"@m1[id]", "@m1[is]", "@m1[ig]", "@rs[i]"}) {
        INFO(n);
        REQUIRE(r.vectors.count(n) == 1);
        CHECK(r.vectors.at(n).size() == r.time.size());
    }
    CHECK(r.vectors.count("@m1[ib]") == 0);
    // on-state (4-6 us): the channel current is R1's current; id + is + ig = 0 (VDMOS @m[id] is the channel only)
    const auto& t = r.time;
    const auto& id = r.vectors.at("@m1[id]");
    const auto& is = r.vectors.at("@m1[is]");
    const auto& ig = r.vectors.at("@m1[ig]");
    const auto& ir1 = r.vectors.at("@r1[i]");
    int checked = 0;
    for (size_t k = 0; k < t.size(); ++k) {
        if (t[k] < 4e-6 || t[k] > 6e-6) continue;
        CHECK(id[k] == Catch::Approx(ir1[k]).epsilon(5e-3));
        CHECK(id[k] + is[k] + ig[k] == Catch::Approx(0.0).margin(1e-9));
        CHECK(id[k] > 0.4);
        ++checked;
    }
    CHECK(checked > 0);
}
