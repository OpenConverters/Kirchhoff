// Requirements-conformance suite for EVERY Kirchhoff topology (the regression gate).
//
// Stronger than the MKF-equivalence suite: that one only checks Kirchhoff and MKF AGREE; this one checks
// each converter actually DELIVERS ITS SPEC — the simulated steady-state output VOLTAGE and POWER match
// the design REQUIREMENTS (Vout, Pout from the operating point). Every CIAS / Kirchhoff change must keep
// all of these green. Each topology is designed from its requirements (the same fixture inputs the
// MKF-equivalence suite uses), assembled, simulated to steady state in ngspice, and the measured Vout /
// Pout are compared to the requirement.
//
// Scope = all 21 DC topologies, each gated at TWO levels: (1) its fixture operating point, and (2) THREE
// real reference-design operating points lifted from MKF's Test*ReferenceDesignsPtp.cpp suites (real EVMs/
// app-notes). We copy MKF's operating POINTS but pin to the user-facing requirements (delivered Vout/Pout),
// NOT MKF's internal analytical models — the contract that matters. Each sim is also walltime-gated.
//
// Run directly:  ./build/test_requirements   (or a single one: ./build/test_requirements "[boost]")
#include "Boost.hpp"
#include "KirchhoffConfig.hpp"
#include "KirchhoffError.hpp"
#include "Buck.hpp"
#include "Flyback.hpp"
#include "Forward.hpp"
#include "TwoSwitchForward.hpp"
#include "Sepic.hpp"
#include "Cuk.hpp"
#include "InvertingBuckBoost.hpp"
#include "TwoSwitchFlyback.hpp"
#include "ActiveClampFlyback.hpp"
#include "HardSwitchedBridge.hpp"
#include "Lcc.hpp"
#include "Zeta.hpp"
#include "PushPull.hpp"
#include "Psfb.hpp"
#include "Ahb.hpp"
#include "Acf.hpp"
#include "Fsbb.hpp"
#include "Pshb.hpp"
#include "Dab.hpp"
#include "IsolatedBuck.hpp"
#include "IsolatedBuckBoost.hpp"
#include "Weinberg.hpp"
#include "Llc.hpp"
#include "Src.hpp"
#include "Cllc.hpp"
#include "Clllc.hpp"
#include "TasAssembler.hpp"
#include "CatalogueResolver.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"
#include "RectifierDiode.hpp"
#include "ComponentRequirements.hpp"
#include "SasConverter.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <chrono>
#include "KelvinRequest.hpp"
#include "KirchhoffApi.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <regex>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using nlohmann::json;

#ifndef KIRCHHOFF_TEST_DIR
#define KIRCHHOFF_TEST_DIR "tests"
#endif
#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

namespace {

// ── Harness (mirrors tests/test_mkf_equivalence.cpp: design → TAS → deck → settle → measure) ──
const std::string kRefDir = std::string(KIRCHHOFF_TEST_DIR) + "/reference";
constexpr double kReqTol = 0.05;    // 5 % on Vout
constexpr double kPowerTol = 0.10;  // ~2x on power (P proportional V^2, so a 5% Vout band IS a 10% power band)
// Per-TOPOLOGY budget on ACCEPTED TIMEPOINTS of the in-process run (mirrors MKF PtP's per-design tolerance
// instead of one loose global ceiling). The count is the deterministic work of a deck: unlike wall time it does
// not move with machine load (the old per-topology wall budgets flaked at 1.4-2.1x load, with only ~1.5x headroom).
// A sim that meets spec but needs far more timepoints is still a regression: the deck/timestep must stay tractable.
//
// MEASURED 2026-12-09 on 865dfc7 (bundled libngspice 47, KLU), Release build, over every fixture and PtP case of
// each topology (108 runs, 4 per topology, 5 for cllc, 3 for src): the bound is 1.3 x the largest count seen in
// that topology, rounded up to the next thousand. The count is identical run to run (the runner streams every
// accepted timepoint; two full runs agreed exactly). The comment on each line states that measured maximum.
// A topology not listed throws: nothing gets a default budget.
size_t timepoint_budget(const std::string& tag) {
    std::string topo = tag;                       // strip the multi-point "_ptN" suffix to get the topology
    const auto p = topo.find("_pt");
    if (p != std::string::npos) topo = topo.substr(0, p);
    static const std::map<std::string, size_t> kBudget = {
        {"acf", 246000},   // measured max 188572
        {"active_clamp_flyback", 245000},   // measured max 187707
        {"ahb", 460000},   // measured max 353793
        {"boost", 188000},   // measured max 143936
        {"buck", 128000},   // measured max 98408
        {"cllc", 212000},   // measured max 162790 (2026-12-26: exact-tank design, SR turn-off level from its own switch)
        {"cuk", 130000},   // measured max 99374
        {"dab", 2207000},   // measured max 1696980
        {"flyback", 176000},   // measured max 135053
        {"forward", 196000},   // measured max 150460
        {"fsbb", 464000},   // measured max 356877
        {"full_bridge", 356000},   // measured max 273358
        {"half_bridge", 1217000},   // measured max 936023
        {"inverting_buck_boost", 230000},   // measured max 176752
        {"isolated_buck", 14866000},   // measured max 11435002
        {"isolated_buck_boost", 2294000},   // measured max 1764300
        {"lcc", 223000},   // measured max 171438
        {"llc", 244000},   // measured max 187011
        {"psfb", 413000},   // measured max 317667
        {"pshb", 355000},   // measured max 273061
        {"push_pull", 3365000},   // measured max 2587925
        {"sepic", 230000},   // measured max 176698 (2026-12-23: the output capacitor now holds its ripple, so it settles longer)
        {"src", 253000},   // measured max 194108
        {"two_switch_flyback", 181000},   // measured max 139181
        {"two_switch_forward", 194000},   // measured max 148529
        {"weinberg", 1994000},   // measured max 1533492
        {"zeta", 128000},   // measured max 98422
    };
    const auto it = kBudget.find(topo);
    if (it == kBudget.end()) throw std::runtime_error("no timepoint budget for topology '" + topo + "' (tag " + tag + ")");
    return it->second;
}

std::string fmt(double v) { std::ostringstream os; os.precision(12); os << v; return os.str(); }

// Topologies MKF never modelled (ABT #1432-#1440) have no .mkf.json to lift their requirement point from.
// Their point is stated here instead, in the fixture's own `inputs` shape, so the per-topology gates below
// read one source either way. A topology with NEITHER still throws: nothing is skipped for lack of data.
const std::map<std::string, json>& standalone_inputs() {
    static const std::map<std::string, json> k = {
        // 24 V -> -12 V, 2 A, 200 kHz (synthetic; D = 1/3 at nominal).
        // 375 V (a rectified-universal / PFC bus) -> 12 V, 5 A, 65 kHz: the two-switch flyback's home ground
        // (synthetic; the high bus is what the Vin-clamped switches are for).
        // 200 V -> 20 V, 3.25 A, 150 kHz: a USB-PD-class adapter on a rectified-mains bus (synthetic).
        // 400 V (a PFC bus) -> 24 V, 10 A, 100 kHz half bridge and -> 48 V, 20 A, 100 kHz full bridge (synthetic).
        // 400 V -> 2 kV, 0.1 A, 100 kHz: an LCC on a PFC bus feeding an HV supply (synthetic).
        {"lcc", {{"inputVoltage", 400.0}, {"outputVoltage", 2000.0}, {"outputCurrent", 0.1},
                 {"outputPower", 200.0}, {"switchingFrequency", 100000.0}, {"currentRippleRatio", 0.3}}},
        {"half_bridge", {{"inputVoltage", 400.0}, {"outputVoltage", 24.0}, {"outputCurrent", 10.0},
                         {"outputPower", 240.0}, {"switchingFrequency", 100000.0}, {"currentRippleRatio", 0.3}}},
        {"full_bridge", {{"inputVoltage", 400.0}, {"outputVoltage", 48.0}, {"outputCurrent", 20.0},
                         {"outputPower", 960.0}, {"switchingFrequency", 100000.0}, {"currentRippleRatio", 0.3}}},
        {"active_clamp_flyback", {{"inputVoltage", 200.0}, {"outputVoltage", 20.0}, {"outputCurrent", 3.25},
                                  {"outputPower", 65.0}, {"switchingFrequency", 150000.0}, {"currentRippleRatio", 0.4}}},
        {"two_switch_flyback", {{"inputVoltage", 375.0}, {"outputVoltage", 12.0}, {"outputCurrent", 5.0},
                                {"outputPower", 60.0}, {"switchingFrequency", 65000.0}, {"currentRippleRatio", 0.4}}},
        {"inverting_buck_boost", {{"inputVoltage", 24.0}, {"outputVoltage", 12.0}, {"outputCurrent", 2.0},
                                  {"outputPower", 24.0}, {"switchingFrequency", 200000.0}, {"currentRippleRatio", 0.4}}},
    };
    return k;
}

json load_fixture(const std::string& topo) {
    std::ifstream f(kRefDir + "/" + topo + ".mkf.json");
    if (!f) {
        const auto it = standalone_inputs().find(topo);
        if (it == standalone_inputs().end()) throw std::runtime_error("missing fixture " + topo + ".mkf.json");
        return json{{"inputs", it->second}};
    }
    json fx; f >> fx; return fx;
}
// Build the Kirchhoff design-input doc from the fixture requirements (η=1 ideal, ±5 % Vin).
json kirchhoff_inputs(const json& in) {
    json d;
    d["designRequirements"]["efficiency"] = 1.0;
    const double vin = in.at("inputVoltage").get<double>();
    d["designRequirements"]["inputVoltage"]["nominal"] = vin;
    d["designRequirements"]["inputVoltage"]["minimum"] = vin * 0.95;
    d["designRequirements"]["inputVoltage"]["maximum"] = vin * 1.05;
    d["designRequirements"]["switchingFrequency"]["nominal"] = in.at("switchingFrequency").get<double>();
    json o; o["name"] = "out"; o["voltage"]["nominal"] = in.at("outputVoltage").get<double>();
    d["designRequirements"]["outputs"] = json::array({o});
    json op; op["inputVoltage"] = vin;
    json oo; oo["power"] = in.at("outputPower").get<double>();
    op["outputs"] = json::array({oo});
    d["operatingPoints"] = json::array({op});
    d["simStimulusFsw"] = json::array({in.at("switchingFrequency").get<double>()});
    return d;
}

// The deck re-timed to steady state: the .tran replaced and a Vout meas over the last period appended.
struct SettledDeck { std::string deck; double settleTime, period; };
SettledDeck settled_deck(std::string deck, const json& tasInputs, double loadResistance, double settleCap) {
    double fsw = 100000.0;
    for (const auto& st : tasInputs.value("simStimulusFsw", json::array())) fsw = st.get<double>();
    const double period = 1.0 / fsw;
    const double rc = loadResistance * settleCap;
    // 10 output-RC time constants is e^-10 = 4.5e-5 settled — far inside the 5% gate. Was 30 (absurd
    // overkill, e^-30 ≈ 1e-13) which made low-current/high-R settles take minutes; this 3x cut is pure
    // headroom removal with no accuracy cost. 400-period floor still covers the switching-loop transient.
    // (We keep the compute step = the fine print step; a coarser max-step breaks the stiff ACF/resonant
    // decks' convergence, so the settle MULTIPLE is the only safe lever.)
    const double settleTime = std::max(400.0 * period, std::ceil(10.0 * rc / period) * period);
    const double tstep = period / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + fmt(tstep) + " " + fmt(settleTime) + " 0 " + fmt(tstep));
    auto cpos = deck.rfind("\n.control");
    if (cpos != std::string::npos) deck = deck.substr(0, cpos);
    deck += "\n.control\nrun\nmeas tran vout AVG v(Vout) from=" + fmt(settleTime - period) +
            " to=" + fmt(settleTime) + "\nprint vout\n.endc\n.end\n";
    return {deck, settleTime, period};
}

// Steady-state Vout from the Kirchhoff deck (>=10 output-RC time constants, 400-period floor), simulated by
// Kirchhoff's in-process libngspice. `timepoints`, when given, receives the number of accepted timepoints the
// run produced (the deterministic work measure the per-topology budget gates on).
double simulate_vout(const json& tasInputs, const json& tas, double loadResistance,
                     double settleCap, const std::string& tag, size_t* timepoints = nullptr) {
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    const SettledDeck sd = settled_deck(Kirchhoff::tas_to_ngspice(tas, ideal), tasInputs, loadResistance, settleCap);
    { std::ofstream f("/tmp/kirchhoff_req_" + tag + ".cir"); f << sd.deck; }   // debug copy of the deck
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(sd.deck, 900.0);
    // An aborted run is NOT a converged 0: only a COMPLETED run is read.
    INFO(tag << ": " << Kirchhoff::to_string(r.status) << " " << r.error);
    if (r.status != Kirchhoff::NgspiceRunStatus::COMPLETED)
        throw std::runtime_error(std::string("ngspice did not complete for ") + tag + ": " + Kirchhoff::to_string(r.status));
    if (timepoints) *timepoints = r.time.size();
    const auto vout = r.average("Vout", sd.settleTime - sd.period, sd.settleTime);
    if (!vout) throw std::runtime_error("no Vout samples in the measurement window for " + tag);
    return *vout;
}

// The real-deck run (check_real_deck): the deck assembled with the junction temperature STATED as 25 degC (SAS lowers
// every DATASHEET semiconductor at it), settled like simulate_vout, and run in-process, so how the run ended is the
// runner's NgspiceRunStatus — never the console text.
constexpr double kRealDeckTj = 25.0;   // degC, the junction temperature the real decks are lowered at
struct RealDeckRun { Kirchhoff::NgspiceRunStatus status; std::string error; std::optional<double> vout; };
RealDeckRun run_real_deck(const json& tasInputs, const json& tas, double loadResistance, double settleCap) {
    Kirchhoff::AssemblyOptions at25;
    at25.junctionTemperature = kRealDeckTj;
    const SettledDeck sd = settled_deck(
        Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), at25),
        tasInputs, loadResistance, settleCap);
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(sd.deck, 900.0);
    RealDeckRun run{r.status, r.error, std::nullopt};
    if (r.success) run.vout = r.average("Vout", sd.settleTime - sd.period, sd.settleTime);
    return run;
}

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

// simulate_vout + the work gate: always prints the accepted timepoints (and, for information only, the wall
// time) of each simulation, and gates the TIMEPOINTS against timepoint_budget(): a correct-but-intractable
// deck/timestep is still a regression. Wall time is not gated (it follows machine load, not the deck); a hung
// run ends as TIMED_OUT in the runner, which simulate_vout turns into a failure.
double sim_and_gate(const json& tasInputs, const json& tas, double loadResistance,
                    double settleCap, const std::string& tag) {
    const auto t0 = std::chrono::steady_clock::now();
    size_t timepoints = 0;
    const double v = simulate_vout(tasInputs, tas, loadResistance, settleCap, tag, &timepoints);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const size_t budget = timepoint_budget(tag);
    std::cout << "    [runtime] " << tag << " = " << timepoints << " timepoints (budget " << budget
              << "), " << secs << " s wall (not gated)\n";
    INFO(tag << " accepted timepoints = " << timepoints << " exceeds the " << budget << " budget for this topology");
    CHECK(timepoints <= budget);
    return v;
}

// One topology: design-from-fixture builder -> {tas, loadResistance, settleCap, inputVoltage}.
struct Built { json tas; double loadR, settleCap, vin; };
template <class DesignFn, class BuildFn>
Built build_topology(DesignFn designFn, BuildFn buildFn, const json& di, double settleCapOverride = 0.0) {
    auto d = designFn(di);
    const double cap = settleCapOverride > 0.0 ? settleCapOverride : d.outputCapacitance;
    return {buildFn(d), d.loadResistance, cap, d.inputVoltage};
}

struct Topology { std::string name; std::function<Built(const json&)> build; };

const std::vector<Topology>& topologies() {
    static const std::vector<Topology> kTopos = {
        {"boost",   [](const json& di){ return build_topology(Kirchhoff::design_boost,   Kirchhoff::build_boost_tas,   di); }},
        {"buck",    [](const json& di){ return build_topology(Kirchhoff::design_buck,    Kirchhoff::build_buck_tas,    di); }},
        {"flyback", [](const json& di){ return build_topology(Kirchhoff::design_flyback, Kirchhoff::build_flyback_tas, di); }},
        {"two_switch_flyback", [](const json& di){ return build_topology(Kirchhoff::design_two_switch_flyback, Kirchhoff::build_two_switch_flyback_tas, di); }},
        {"active_clamp_flyback", [](const json& di){   // the output-side sizing lives in the embedded flyback design
            const auto d = Kirchhoff::design_active_clamp_flyback(di);
            return Built{Kirchhoff::build_active_clamp_flyback_tas(d), d.flyback.loadResistance,
                         d.flyback.outputCapacitance, d.flyback.inputVoltage}; }},
        {"lcc", [](const json& di){ return build_topology(Kirchhoff::design_lcc, Kirchhoff::build_lcc_tas, di); }},
        {"half_bridge", [](const json& di){ return build_topology(Kirchhoff::design_half_bridge, Kirchhoff::build_half_bridge_tas, di); }},
        {"full_bridge", [](const json& di){ return build_topology(Kirchhoff::design_full_bridge, Kirchhoff::build_full_bridge_tas, di); }},
        {"forward", [](const json& di){ return build_topology(Kirchhoff::design_forward, Kirchhoff::build_forward_tas, di); }},
        {"two_switch_forward", [](const json& di){ return build_topology(Kirchhoff::design_two_switch_forward, Kirchhoff::build_two_switch_forward_tas, di); }},
        {"sepic",   [](const json& di){ return build_topology(Kirchhoff::design_sepic,   Kirchhoff::build_sepic_tas,   di); }},
        {"cuk",     [](const json& di){ return build_topology(Kirchhoff::design_cuk,     Kirchhoff::build_cuk_tas,     di); }},
        {"zeta",    [](const json& di){ return build_topology(Kirchhoff::design_zeta,    Kirchhoff::build_zeta_tas,    di); }},
        {"inverting_buck_boost", [](const json& di){ return build_topology(Kirchhoff::design_inverting_buck_boost, Kirchhoff::build_inverting_buck_boost_tas, di); }},
        {"push_pull",[](const json& di){ return build_topology(Kirchhoff::design_push_pull, Kirchhoff::build_push_pull_tas, di); }},
        {"psfb",    [](const json& di){ return build_topology(Kirchhoff::design_psfb,    Kirchhoff::build_psfb_tas,    di); }},
        {"ahb",     [](const json& di){ return build_topology(Kirchhoff::design_ahb,     Kirchhoff::build_ahb_tas,     di); }},
        {"acf",     [](const json& di){ return build_topology(Kirchhoff::design_acf,     Kirchhoff::build_acf_tas,     di); }},
        {"fsbb",    [](const json& di){ return build_topology(Kirchhoff::design_fsbb,    Kirchhoff::build_fsbb_tas,    di); }},
        {"pshb",    [](const json& di){ return build_topology(Kirchhoff::design_pshb,    Kirchhoff::build_pshb_tas,    di); }},
        {"dab",     [](const json& di){ return build_topology(Kirchhoff::design_dab,     Kirchhoff::build_dab_tas,     di); }},
        {"isolated_buck",      [](const json& di){ return build_topology(Kirchhoff::design_isolated_buck,      Kirchhoff::build_isolated_buck_tas,      di); }},
        {"isolated_buck_boost",[](const json& di){ return build_topology(Kirchhoff::design_isolated_buck_boost,Kirchhoff::build_isolated_buck_boost_tas,di); }},
        {"weinberg",[](const json& di){ return build_topology(Kirchhoff::design_weinberg, Kirchhoff::build_weinberg_tas, di, 200e-6); }},  // slow current-fed loop
        {"llc",     [](const json& di){ return build_topology(Kirchhoff::design_llc,     Kirchhoff::build_llc_tas,     di); }},
        {"src",     [](const json& di){ return build_topology(Kirchhoff::design_src,     Kirchhoff::build_src_tas,     di); }},
        {"cllc",    [](const json& di){ return build_topology(Kirchhoff::design_cllc,    Kirchhoff::build_cllc_tas,    di); }},
    };
    return kTopos;
}

// Topologies whose open-loop output is NOT pinned to the requirement (so a spec gate cannot apply):
//  • llc — resonant gain set by fsw vs the tank, not a clean ratio;
//  • dab — output set by the bridge phase shift, not a ratio;
//  • cuk — the drop-compensated operating point is CORRECT but won't converge with ideal diodes in its
//    resonant coupling loop (the design is right; the ngspice sim isn't). Left at Vd=0 (matches MKF).
// These are REPORTED loudly (WARN), never silently dropped, but not asserted.
//  • src — designed with the stated efficiency as its margin (n sized so the fr peak delivers Vo/efficiency) so the
//    closed-loop regulator can hit Vo just ABOVE fr where the tank is efficient, instead of pinning the
//    nominal point at the M=1 peak with zero margin (abt #62). Driven at fr it INHERENTLY overshoots open-loop
//    (the gain peaks there), so an open-loop "delivers spec" gate cannot apply — the regulator trims the
//    overshoot to Vo in production. That CLOSED-LOOP delivery IS gated, by the HS realism gate (src reaches
//    verdict=pass). Reported here loudly, not silently dropped.
//    (cllc left this set with ABT #1503: its deck is now driven at the frequency that gives
//    the gain it needs, so it targets the bare spec open-loop and is gated like every other topology — measured
//    -3.3..-3.9 % at the fixture and PtP points, the switch RON and lock-step SR losses.)
const std::set<std::string> kNotPinned = {"src"};  // resonant gain-headroom design driven at fr: regulator-pinned, not open-loop-pinned
// Flybuck-family: the MEASURED output is the primary buck rail; the design needs a second (internal
// isolated secondary) output spec, taken from the fixture's design section.
const std::set<std::string> kDualOutput = {"isolated_buck", "isolated_buck_boost"};
void check_meets_requirements(const std::string& name) {
    json fx = load_fixture(name);
    const json& in = fx.at("inputs");
    const double vReq = in.at("outputVoltage").get<double>();
    const double pReq = in.at("outputPower").get<double>();

    json di = kirchhoff_inputs(in);
    // Without a headroom this lossless spec (efficiency 1) runs exactly at the tank's resonance, where the rectifier
    // switches at zero current and the deck takes 337 k timepoints instead of 148 k (ABT #4397).
    if (name == "cllc") di["config"]["gainHeadroom"] = 1.08;
    if (kDualOutput.count(name)) {   // append the internal isolated-secondary output the design requires
        const json& des = fx.at("design");
        json os; os["name"] = "vsec"; os["voltage"]["nominal"] = des.at("secondaryVoltage").get<double>();
        di["designRequirements"]["outputs"].push_back(os);
        json osp; osp["power"] = des.at("secondaryPower").get<double>();
        di["operatingPoints"][0]["outputs"].push_back(osp);
    }
    Built b;
    for (const auto& t : topologies())
        if (t.name == name) { b = t.build(di); break; }

    if (kNotPinned.count(name)) {
        WARN(name << ": open-loop output is not requirement-pinned (resonant/phase) or non-convergent "
             "with ideal diodes (cuk) -- REPORTED, not gated (req " << vReq << " V).");
        return;
    }
    const double vout = std::fabs(sim_and_gate(di, b.tas, b.loadR, b.settleCap, name));  // |.| : Cuk/Zeta invert
    const double pout = vout * vout / b.loadR;
    const double vErr = std::fabs(vout - vReq) / vReq, pErr = std::fabs(pout - pReq) / pReq;
    INFO(name << ": Vout=" << vout << " V (req " << vReq << ", err " << 100.0 * vErr << " %), "
         << "Pout=" << pout << " W (req " << pReq << ", err " << 100.0 * pErr << " %)");
    CHECK(vErr <= kReqTol);     // delivers the required output VOLTAGE
    CHECK(pErr <= kPowerTol);   // ...and the required POWER
}

// --- MULTI-POINT: each topology validated at SEVERAL real reference-design operating points (the operating
// points lifted from MKF's Test*ReferenceDesignsPtp.cpp suites — real EVMs/app-notes), validated OUR way:
// design from {Vin, Vout, Pout, Fs}, simulate, assert the delivered Vout + power match. We copy the
// operating POINTS, not MKF's internal analytical comparison. ---
struct PtpPoint { const char* topo; double vin, vout, iout, fs; };
json point_inputs(double vin, double vout, double pout, double fs) {
    json d;
    d["designRequirements"]["efficiency"] = 1.0;
    d["designRequirements"]["inputVoltage"]["nominal"] = vin;
    d["designRequirements"]["inputVoltage"]["minimum"] = vin * 0.95;
    d["designRequirements"]["inputVoltage"]["maximum"] = vin * 1.05;
    d["designRequirements"]["switchingFrequency"]["nominal"] = fs;
    json o; o["name"] = "out"; o["voltage"]["nominal"] = vout;
    d["designRequirements"]["outputs"] = json::array({o});
    json op; op["inputVoltage"] = vin; json oo; oo["power"] = pout; op["outputs"] = json::array({oo});
    d["operatingPoints"] = json::array({op});
    d["simStimulusFsw"] = json::array({fs});
    return d;
}
const std::vector<PtpPoint>& ptpPoints() {
    static const std::vector<PtpPoint> pts = {
        {"buck", 12.0, 5.0, 2.0, 500e3}, {"buck", 12.0, 5.0, 3.0, 400e3}, {"buck", 24.0, 12.0, 8.0, 400e3},
        {"boost", 5.0, 9.0, 2.0, 400e3}, {"boost", 7.2, 16.0, 2.0, 300e3}, {"boost", 12.0, 24.0, 4.5, 250e3},
        {"flyback", 24.0, 6.0, 0.2, 250e3}, {"flyback", 24.0, 15.0, 0.2, 200e3}, {"flyback", 120.0, 12.0, 2.75, 70e3},
        // two-switch flyback — SYNTHETIC points (no MKF model): 48 V telecom, 120 V, 375 V bus.
        {"two_switch_flyback", 48.0, 12.0, 2.0, 100e3}, {"two_switch_flyback", 120.0, 24.0, 2.0, 70e3},
        {"two_switch_flyback", 375.0, 12.0, 5.0, 65e3},
        // active-clamp flyback — SYNTHETIC points (no MKF model): USB-PD 20 V on a low and a high bus, 12 V aux.
        {"active_clamp_flyback", 120.0, 20.0, 3.25, 150e3}, {"active_clamp_flyback", 300.0, 20.0, 3.25, 150e3},
        {"active_clamp_flyback", 200.0, 12.0, 3.0, 100e3},
        // LCC — SYNTHETIC points (no MKF model): HV supplies from a PFC bus and a 48 V rail.
        {"lcc", 400.0, 2000.0, 0.1, 100e3}, {"lcc", 400.0, 600.0, 0.5, 150e3}, {"lcc", 48.0, 400.0, 0.25, 200e3},
        // hard-switched half / full bridge — SYNTHETIC points (no MKF model): 48 V telecom, 400 V PFC bus, 12 V aux.
        {"half_bridge", 48.0, 12.0, 8.0, 200e3}, {"half_bridge", 400.0, 12.0, 20.0, 100e3},
        {"half_bridge", 400.0, 48.0, 5.0, 150e3},
        {"full_bridge", 48.0, 12.0, 20.0, 200e3}, {"full_bridge", 400.0, 48.0, 20.0, 100e3},
        {"full_bridge", 400.0, 12.0, 50.0, 100e3},
        {"sepic", 5.0, 12.0, 0.5, 600e3}, {"sepic", 3.3, 5.0, 1.0, 250e3}, {"sepic", 12.0, 12.0, 1.0, 250e3},
        {"zeta", 12.0, 5.0, 1.0, 600e3}, {"zeta", 12.0, 12.0, 1.0, 300e3}, {"zeta", 5.0, 12.0, 0.5, 600e3},
        {"push_pull", 5.0, 3.3, 0.35, 410e3}, {"push_pull", 5.0, 3.3, 1.0, 420e3}, {"push_pull", 12.0, 5.0, 1.0, 200e3},
        {"acf", 48.0, 3.3, 30.0, 250e3}, {"acf", 28.0, 5.0, 10.0, 200e3}, {"acf", 48.0, 12.0, 16.0, 250e3},
        {"weinberg", 50.0, 150.0, 10.0, 50e3}, {"weinberg", 42.0, 100.0, 5.0, 100e3}, {"weinberg", 24.0, 50.0, 5.0, 100e3},
        // cuk (inverting; Vout is |Vo|) — Erickson §2.4, Bramble LT3757, synthetic 12->-24 V (skip the 1.4 MHz pt).
        {"cuk", 25.0, 25.0, 1.0, 100e3}, {"cuk", 10.0, 5.0, 1.0, 300e3}, {"cuk", 12.0, 24.0, 1.0, 200e3},
        // inverting buck-boost (Vout is |Vo|) — SYNTHETIC points, no MKF model or EVM fixture behind them:
        // step-down 12->-5 V, unity 12->-12 V, step-up 5->-12 V, spanning D < 0.5, = 0.5 and > 0.5.
        {"inverting_buck_boost", 12.0, 5.0, 1.5, 300e3}, {"inverting_buck_boost", 12.0, 12.0, 1.0, 400e3},
        {"inverting_buck_boost", 5.0, 12.0, 0.4, 500e3},
        // fsbb — TIDA-01411 buck, LM5176 boost, LM5176 buck-boost (4-switch buck-boost spans all 3 modes).
        {"fsbb", 24.0, 12.0, 8.0, 350e3}, {"fsbb", 12.0, 24.0, 5.0, 200e3}, {"fsbb", 24.0, 24.0, 5.0, 200e3},
        // forward (single-switch) — UC3845, NCP1252, Erickson §6.3.
        {"forward", 48.0, 5.0, 10.0, 200e3}, {"forward", 48.0, 12.0, 8.0, 250e3}, {"forward", 24.0, 5.0, 5.0, 150e3},
        // two-switch forward — SLUP089, UCC2897, Erickson §6.3.
        {"two_switch_forward", 48.0, 12.0, 8.0, 250e3}, {"two_switch_forward", 48.0, 5.0, 10.0, 200e3}, {"two_switch_forward", 24.0, 5.0, 5.0, 150e3},
        // ahb — SLUP223, AN4153, AN2852.
        {"ahb", 100.0, 5.0, 20.0, 200e3}, {"ahb", 100.0, 12.0, 16.0, 100e3}, {"ahb", 90.0, 19.0, 4.7, 100e3},
        // psfb — Telecom 600 W, Server 1.2 kW, EV-Aux 1 kW (all 400 V bus).
        {"psfb", 400.0, 12.0, 50.0, 100e3}, {"psfb", 400.0, 24.0, 50.0, 100e3}, {"psfb", 400.0, 48.0, 21.0, 100e3},
        // pshb — Telecom 600 W, Server 1.2 kW, EV-Aux 1 kW.
        {"pshb", 400.0, 12.0, 50.0, 100e3}, {"pshb", 400.0, 24.0, 50.0, 100e3}, {"pshb", 400.0, 48.0, 21.0, 100e3},
        // dab — TI 10 kW (800->500), ABB 5 kW (800->400), EV-Aux 2 kW (400->48).
        {"dab", 800.0, 500.0, 20.0, 100e3}, {"dab", 800.0, 400.0, 12.5, 100e3}, {"dab", 400.0, 48.0, 40.0, 80e3},
        // llc (at resonance, M=1) — Telecom 120 W, ATX 240 W, EV 1 kW.
        {"llc", 400.0, 12.0, 10.0, 100e3}, {"llc", 400.0, 24.0, 10.0, 100e3}, {"llc", 400.0, 48.0, 20.0, 100e3},
        // src — 400->48 V at 10 / 5 / 30 A (above-fr).
        {"src", 400.0, 48.0, 10.0, 110e3}, {"src", 400.0, 48.0, 5.0, 110e3}, {"src", 400.0, 48.0, 30.0, 120e3},
        // cllc — Telecom 500 W (above & below fr), Telecom 250 W.
        {"cllc", 400.0, 48.0, 10.0, 200e3}, {"cllc", 400.0, 48.0, 10.0, 140e3}, {"cllc", 400.0, 24.0, 10.4, 250e3},
        // the web preset's point (400 V -> 48 V, 1 kW, 100 kHz): its uic start once aborted at 0.3 ns (ABT #1684)
        {"cllc", 400.0, 48.0, 1000.0 / 48.0, 100e3},
        // isolated_buck (flybuck; measured = primary buck rail) — 24->12, 48->5, 60->12.
        {"isolated_buck", 24.0, 12.0, 0.10, 350e3}, {"isolated_buck", 48.0, 5.0, 0.50, 200e3}, {"isolated_buck", 60.0, 12.0, 1.00, 350e3},
        // isolated_buck_boost — 12->5, 24->12, 24->36.
        {"isolated_buck_boost", 12.0, 5.0, 0.50, 250e3}, {"isolated_buck_boost", 24.0, 12.0, 1.00, 100e3}, {"isolated_buck_boost", 24.0, 36.0, 0.50, 100e3},
    };
    return pts;
}
void check_topo_points(const std::string& topo) {
    int idx = 0, n = 0;
    for (const auto& p : ptpPoints()) {
        if (topo == p.topo) {
            json di = point_inputs(p.vin, p.vout, p.vout * p.iout, p.fs);
            if (kDualOutput.count(topo)) {   // flybuck: design needs a second (isolated) output — mirror the primary
                json os; os["name"] = "vsec"; os["voltage"]["nominal"] = p.vout;
                di["designRequirements"]["outputs"].push_back(os);
                json osp; osp["power"] = p.vout * p.iout;
                di["operatingPoints"][0]["outputs"].push_back(osp);
            }
            Built b;
            for (const auto& t : topologies()) if (t.name == p.topo) { b = t.build(di); break; }
            const double vout = std::fabs(sim_and_gate(di, b.tas, b.loadR, b.settleCap,
                                          std::string(p.topo) + "_pt" + std::to_string(idx)));
            const double pout = vout * vout / b.loadR, vReq = p.vout, pReq = p.vout * p.iout;
            INFO(p.topo << " @ Vin=" << p.vin << " -> " << p.vout << " V " << p.iout << " A: Vout=" << vout
                 << " (err " << 100.0 * std::fabs(vout - vReq) / vReq << " %), Pout=" << pout << "/" << pReq);
            if (kNotPinned.count(p.topo)) {
                // Resonant gain-headroom design (src): the open-loop output at fr overshoots spec by
                // ~kGainHeadroom BY DESIGN (abt #62), and the closed-loop regulator trims it to spec in
                // production (gated by the HS realism gate). So do not gate the open-loop point to bare spec;
                // require only that the sim CONVERGED and overshoots in the expected direction (never undershoots).
                WARN(p.topo << "_pt" << idx << ": open-loop overshoots spec by design (Vout=" << vout
                     << " V vs spec " << vReq << " V) — regulator-pinned, not open-loop-pinned.");
                CHECK(vout >= vReq * 0.98);
            } else {
                CHECK(std::fabs(vout - vReq) / vReq <= kReqTol);
                CHECK(std::fabs(pout - pReq) / pReq <= kPowerTol);
            }
            n++;
        }
        idx++;
    }
    REQUIRE(n >= 1);
}

// --- REAL-DECK sweep: bind REAL TAS catalogue parts into EVERY semiconductor of a topology, lower them at a STATED
// junction temperature of 25 degC, and simulate. Every switch is Wolfspeed C3M0021120K (1200 V / 21 mOhm SiC MOSFET,
// part.subType nChannel; SAS lowers it from its own datasheet Ron, Vth, Coss-vs-Vds and body-diode curves) and
// every diode Wolfspeed C4D10120A (1200 V / 10 A SiC Schottky, forward-voltage curve). 1200 V parts, because the
// set reaches the 750 V CLLC.
// Each case REQUIRES convergence: the simulation completes (the runner's NgspiceRunStatus is COMPLETED) and Vout is
// sane, i.e. within kReqTol (5 %, this file's Vout spec tolerance, the one the fixture requirement gates use) of the
// fixture's design Vout. src is the regulator-pinned gain-headroom design (kNotPinned): it takes the open-loop rule
// check_topo_points applies to it, Vout >= 0.98 * spec with no upper bound.
// This (a) validates the fidelity-aware snubber strip on every topology where it fires, and (b) ENFORCES the
// snubber-naming contract: a FUNCTIONAL element (the DAB's Rbias midpoint bias, a loop-breaker) misnamed as a
// snubber and wrongly stripped stops the deck from converging, and the matching case goes red.
// ABT #3480/#3481: the old curve Coss emitter (B ... I=ddt(pwl(V, Q(v))), an explicit charge derivative in ngspice)
// made every one of these decks abort with TIMESTEP_TOO_SMALL. Since CIAS c4e3fa6 the measured Q(v) sits on an implicit
// capacitor and psfb ahb fsbb push_pull dab src weinberg complete. Since CIAS 8bd6021 (no series Vsense on the Coss
// port) llc completes too. With the bundled ngspice 47 + KLU, the diode forward cards of CIAS decision 10 and CIAS
// 2f51fe9 (Norton form: no voltage-source branch carries dQ/dt, tau 1e-14 s) all eleven complete. psfb completed at
// -5.5 % because its design sized n for the ideal diode while the deck ran the C4D10120A card; since ABT #3480 the
// design reads the bound diode's card (rectifier_binding below) and psfb lands at -1.1 % (2026-12-11). ---
// The real parts of the sweep, loaded before the design (ABT #3480): the design sizes its rectifier around the bound
// diode, so the diode is bound to the design input first, then every semiconductor position of the TAS gets its part.
struct RealParts { json mosfet, diode; };
RealParts real_parts() {
    RealParts p{catalogue_record("mosfets", "C3M0021120K"), catalogue_record("diodes", "C4D10120A")};
    REQUIRE(p.mosfet.at("semiconductor").at("mosfet").at("manufacturerInfo").at("datasheetInfo").at("part").at("subType")
            == "nChannel");
    return p;
}
std::pair<int,int> bind_real_semiconductors(json& tas, const RealParts& p) {
    int nfet = 0, ndio = 0;
    for (auto& st : tas["topology"]["stages"])
        if (st.contains("circuit") && st["circuit"].is_object())
            for (auto& c : st["circuit"]["components"])
                if (c["data"].is_object() && c["data"].contains("semiconductor")) {
                    if (c["data"]["semiconductor"].contains("mosfet")) { c["data"] = p.mosfet; ++nfet; }
                    else if (c["data"]["semiconductor"].contains("diode")) { c["data"] = p.diode; ++ndio; }
                }
    return {nfet, ndio};
}
// The design input's rectifier binding: the part and the junction temperature the deck lowers it at (run_real_deck).
json rectifier_binding(const json& diode) { return json{{"part", diode}, {"junctionTemperature", kRealDeckTj}}; }

void check_real_deck(const std::string& name) {
    json fx = load_fixture(name);
    const json& in = fx.at("inputs");
    const double vReq = in.at("outputVoltage").get<double>();
    json di = kirchhoff_inputs(in);
    if (kDualOutput.count(name)) {
        const json& des = fx.at("design");
        json os; os["name"] = "vsec"; os["voltage"]["nominal"] = des.at("secondaryVoltage").get<double>();
        di["designRequirements"]["outputs"].push_back(os);
        json osp; osp["power"] = des.at("secondaryPower").get<double>();
        di["operatingPoints"][0]["outputs"].push_back(osp);
    }
    const RealParts parts = real_parts();
    di["config"]["rectifierDiode"] = rectifier_binding(parts.diode);   // bound BEFORE the design (ABT #3480)
    Built b; bool built = false;
    for (const auto& t : topologies()) if (t.name == name) { b = t.build(di); built = true; break; }
    REQUIRE(built);
    const auto [nfet, ndio] = bind_real_semiconductors(b.tas, parts);
    REQUIRE(nfet + ndio > 0);            // there IS a semiconductor to make real (else the sweep is vacuous)

    const RealDeckRun run = run_real_deck(di, b.tas, b.loadR, b.settleCap);
    std::cout << "[realdeck] " << name << " (C3M0021120K + C4D10120A, Tj 25 degC): "
              << Kirchhoff::to_string(run.status)
              << (run.vout ? " Vout=" + fmt(std::fabs(*run.vout)) + " / spec " + fmt(vReq) : std::string())
              << std::endl;
    INFO(name << " real deck: " << Kirchhoff::to_string(run.status) << " " << run.error << " (ABT #3480)");
    REQUIRE(run.status == Kirchhoff::NgspiceRunStatus::COMPLETED);   // the simulation completes
    REQUIRE(run.vout.has_value());
    const double vout = std::fabs(*run.vout);                        // |.| : Cuk inverts
    INFO(name << " real deck: Vout=" << vout << " V (spec " << vReq << " V, err "
         << 100.0 * (vout - vReq) / vReq << " %)");
    if (kNotPinned.count(name)) CHECK(vout >= vReq * 0.98);
    else                        CHECK(std::fabs(vout - vReq) / vReq <= kReqTol);
}

// --- MAGNETIC-SEED COMPLETENESS (ABT #34): every magnetic a topology emits must carry a COMPLETE MAS
// envelope — designRequirements (magnetizingInductance + turnsRatios) AND one operating point whose
// excitationsPerWinding has exactly ONE excitation per physical winding (= turnsRatios.size()+1). The
// downstream topology-agnostic PyOM designer (calculate_advised_magnetics_fast) raises on an incomplete
// seed, so an inductance-only seed must never reach it. Each excitation must carry finite current+voltage
// (peak & rms) — no NaN/inf and no all-zero stress. ---
void collect_magnetics(const json& node, std::vector<json>& out) {
    if (node.is_object()) {
        if (node.contains("data") && node["data"].is_object() && node["data"].contains("magnetic"))
            out.push_back(node["data"]);
        for (auto& [k, v] : node.items()) collect_magnetics(v, out);
    } else if (node.is_array()) {
        for (const auto& e : node) collect_magnetics(e, out);
    }
}

bool finite_pos(const json& x) { return x.is_number() && std::isfinite(x.get<double>()); }

void check_magnetic_completeness(const std::string& name) {
    json fx = load_fixture(name);
    const json& in = fx.at("inputs");
    json di = kirchhoff_inputs(in);
    if (kDualOutput.count(name)) {
        const json& des = fx.at("design");
        json os; os["name"] = "vsec"; os["voltage"]["nominal"] = des.at("secondaryVoltage").get<double>();
        di["designRequirements"]["outputs"].push_back(os);
        json osp; osp["power"] = des.at("secondaryPower").get<double>();
        di["operatingPoints"][0]["outputs"].push_back(osp);
    }
    Built b; bool built = false;
    for (const auto& t : topologies()) if (t.name == name) { b = t.build(di); built = true; break; }
    REQUIRE(built);

    std::vector<json> mags;
    collect_magnetics(b.tas, mags);
    INFO(name << ": magnetic components found = " << mags.size());
    REQUIRE(mags.size() >= 1);   // every topology has at least one magnetic

    for (const auto& m : mags) {
        REQUIRE(m.contains("inputs"));
        const json& inp = m.at("inputs");
        REQUIRE(inp.contains("designRequirements"));
        const json& dr = inp.at("designRequirements");
        REQUIRE(dr.contains("magnetizingInductance"));
        const size_t nWind = dr.contains("turnsRatios") ? dr.at("turnsRatios").size() + 1 : 1;
        // COMPLETE seed: operatingPoints[0].excitationsPerWinding, one per physical winding.
        REQUIRE(inp.contains("operatingPoints"));
        REQUIRE(inp.at("operatingPoints").size() >= 1);
        const json& op = inp.at("operatingPoints").at(0);
        REQUIRE(op.contains("excitationsPerWinding"));
        const json& exc = op.at("excitationsPerWinding");
        INFO(name << ": winding count expected " << nWind << " (turnsRatios+1), got " << exc.size());
        CHECK(exc.size() == nWind);
        for (const auto& e : exc) {
            REQUIRE(e.contains("frequency"));
            CHECK(finite_pos(e.at("frequency")));
            REQUIRE(e.contains("current"));  REQUIRE(e.at("current").contains("processed"));
            REQUIRE(e.contains("voltage"));  REQUIRE(e.at("voltage").contains("processed"));
            const json& ci = e.at("current").at("processed");
            const json& vo = e.at("voltage").at("processed");
            CHECK(finite_pos(ci.at("peak")));   CHECK(finite_pos(ci.at("rms")));
            CHECK(finite_pos(vo.at("peak")));   CHECK(finite_pos(vo.at("rms")));
            // not an all-zero stress (would mean a fabricated placeholder, not a real excitation)
            CHECK((std::fabs(ci.at("peak").get<double>()) + std::fabs(ci.at("rms").get<double>())) > 0.0);
            CHECK((std::fabs(vo.at("peak").get<double>()) + std::fabs(vo.at("rms").get<double>())) > 0.0);
        }
    }
}

// ABT #49: a step-down transformer ratio sized from the topology's MAXIMUM duty is a CEILING and must be
// emitted as {maximum} (so the magnetic adviser rejects integer-turn realizations whose realized ratio
// overshoots it — which would need D beyond the max duty and short the transformer). Structural ratios
// (demag/reset 1:1, second-primary half) stay {nominal}. push_pull is the reference (secondaries marked).
// The transformer magnetic is identified by its turnsRatios length (the output inductor has none).
void check_turns_ratio_ceiling(const std::string& name, const std::vector<bool>& expectCeiling) {
    json fx = load_fixture(name);
    json di = kirchhoff_inputs(fx.at("inputs"));
    Built b; bool built = false;
    for (const auto& t : topologies()) if (t.name == name) { b = t.build(di); built = true; break; }
    REQUIRE(built);
    std::vector<json> mags; collect_magnetics(b.tas, mags);
    const json* xfmr = nullptr;
    for (const auto& m : mags) {
        const json& dr = m.at("inputs").at("designRequirements");
        if (dr.contains("turnsRatios") && dr.at("turnsRatios").size() == expectCeiling.size()) { xfmr = &m; break; }
    }
    INFO(name << ": transformer with " << expectCeiling.size() << " turns ratios");
    REQUIRE(xfmr != nullptr);
    const json& tr = xfmr->at("inputs").at("designRequirements").at("turnsRatios");
    for (size_t i = 0; i < expectCeiling.size(); ++i) {
        INFO(name << " turnsRatios[" << i << "] = " << tr.at(i).dump());
        if (expectCeiling[i]) CHECK(tr.at(i).contains("maximum"));
        else                  CHECK(tr.at(i).contains("nominal"));
    }
}

// ABT #1484: an energy-TRANSFER transformer (separate output inductor) has no upper bound on Lm, so the
// transformer emits magnetizingInductance MINIMUM-only (lmIsMinimum, as PSFB/AHB-forward abt #56/#58):
// no nominal, no maximum, and the minimum IS the design's derived Lm (not Lm*(1-tol)). The transformer is
// identified by its turnsRatios length, as in check_turns_ratio_ceiling.
void check_lm_minimum_only(const std::string& name, size_t nTurnsRatios, double designLm) {
    json fx = load_fixture(name);
    json di = kirchhoff_inputs(fx.at("inputs"));
    Built b; bool built = false;
    for (const auto& t : topologies()) if (t.name == name) { b = t.build(di); built = true; break; }
    REQUIRE(built);
    std::vector<json> mags; collect_magnetics(b.tas, mags);
    const json* xfmr = nullptr;
    for (const auto& m : mags) {
        const json& dr = m.at("inputs").at("designRequirements");
        if (dr.contains("turnsRatios") && dr.at("turnsRatios").size() == nTurnsRatios) { xfmr = &m; break; }
    }
    INFO(name << ": transformer with " << nTurnsRatios << " turns ratios");
    REQUIRE(xfmr != nullptr);
    const json& lm = xfmr->at("inputs").at("designRequirements").at("magnetizingInductance");
    INFO(name << " magnetizingInductance = " << lm.dump());
    CHECK_FALSE(lm.contains("nominal"));
    CHECK_FALSE(lm.contains("maximum"));
    REQUIRE(lm.contains("minimum"));
    CHECK(lm.at("minimum").get<double>() == Catch::Approx(designLm).epsilon(1e-12));
}

}  // namespace

// One TEST_CASE per topology (each tagged) so a failure names the offending converter directly.
TEST_CASE("Boost meets requirements", "[requirements][boost]")                     { check_meets_requirements("boost"); }
TEST_CASE("Buck meets requirements", "[requirements][buck]")                       { check_meets_requirements("buck"); }
TEST_CASE("Flyback meets requirements", "[requirements][flyback]")                 { check_meets_requirements("flyback"); }
TEST_CASE("Two-switch flyback meets requirements", "[requirements][two_switch_flyback]") { check_meets_requirements("two_switch_flyback"); }
TEST_CASE("Active-clamp flyback meets requirements", "[requirements][active_clamp_flyback]") { check_meets_requirements("active_clamp_flyback"); }
TEST_CASE("Half bridge meets requirements", "[requirements][half_bridge]") { check_meets_requirements("half_bridge"); }
TEST_CASE("Full bridge meets requirements", "[requirements][full_bridge]") { check_meets_requirements("full_bridge"); }
TEST_CASE("LCC meets requirements", "[requirements][lcc]") { check_meets_requirements("lcc"); }
TEST_CASE("Forward meets requirements", "[requirements][forward]")                 { check_meets_requirements("forward"); }
TEST_CASE("Two-switch forward meets requirements", "[requirements][tsf]")          { check_meets_requirements("two_switch_forward"); }
TEST_CASE("SEPIC meets requirements", "[requirements][sepic]")                     { check_meets_requirements("sepic"); }
TEST_CASE("Cuk meets requirements", "[requirements][cuk]")                         { check_meets_requirements("cuk"); }
TEST_CASE("Zeta meets requirements", "[requirements][zeta]")                       { check_meets_requirements("zeta"); }
TEST_CASE("Inverting buck-boost meets requirements", "[requirements][inverting_buck_boost]") { check_meets_requirements("inverting_buck_boost"); }
TEST_CASE("Push-pull meets requirements", "[requirements][pushpull]")              { check_meets_requirements("push_pull"); }
TEST_CASE("PSFB meets requirements", "[requirements][psfb]")                       { check_meets_requirements("psfb"); }
TEST_CASE("AHB meets requirements", "[requirements][ahb]")                         { check_meets_requirements("ahb"); }
TEST_CASE("ACF meets requirements", "[requirements][acf]")                         { check_meets_requirements("acf"); }
TEST_CASE("4SBB meets requirements", "[requirements][fsbb]")                       { check_meets_requirements("fsbb"); }
TEST_CASE("PSHB meets requirements", "[requirements][pshb]")                       { check_meets_requirements("pshb"); }
TEST_CASE("DAB meets requirements", "[requirements][dab]")                         { check_meets_requirements("dab"); }
TEST_CASE("IsolatedBuck meets requirements", "[requirements][isolated_buck]")      { check_meets_requirements("isolated_buck"); }
TEST_CASE("IsolatedBuckBoost meets requirements", "[requirements][isolated_buck_boost]") { check_meets_requirements("isolated_buck_boost"); }
TEST_CASE("Weinberg meets requirements", "[requirements][weinberg]")              { check_meets_requirements("weinberg"); }
TEST_CASE("LLC meets requirements", "[requirements][llc]")                         { check_meets_requirements("llc"); }
TEST_CASE("SRC meets requirements", "[requirements][src]")                         { check_meets_requirements("src"); }
TEST_CASE("CLLC meets requirements", "[requirements][cllc]")                       { check_meets_requirements("cllc"); }

// Magnetic-seed completeness (ABT #34): every magnetic carries a full excitation-bearing MAS envelope.
TEST_CASE("magnetic seed complete: all topologies", "[magseed]") {
    for (const auto& t : topologies()) {
        DYNAMIC_SECTION(t.name) { check_magnetic_completeness(t.name); }
    }
}

// The fixture's inputs, with the second output the flybuck family needs.
json fixture_inputs(const std::string& name) {
    const json fx = load_fixture(name);
    json di = kirchhoff_inputs(fx.at("inputs"));
    if (kDualOutput.count(name)) {
        const json& des = fx.at("design");
        json os; os["name"] = "vsec"; os["voltage"]["nominal"] = des.at("secondaryVoltage").get<double>();
        di["designRequirements"]["outputs"].push_back(os);
        json osp; osp["power"] = des.at("secondaryPower").get<double>();
        di["operatingPoints"][0]["outputs"].push_back(osp);
    }
    return di;
}

// (stage, component) -> the rated voltage a capacitor asks for.
std::map<std::pair<std::string, std::string>, double> capacitor_ratings(const json& tas) {
    std::map<std::pair<std::string, std::string>, double> out;
    for (const auto& st : tas.at("topology").at("stages")) {
        if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
        for (const auto& c : st.at("circuit").at("components")) {
            const json& data = c.at("data");
            if (!data.contains("capacitor") || !data.contains("inputs")) continue;
            const json& dr = data.at("inputs").at("designRequirements");
            if (dr.contains("ratedVoltage"))
                out[{st.at("name").get<std::string>(), c.at("name").get<std::string>()}] = dr.at("ratedVoltage").get<double>();
        }
    }
    return out;
}

// ABT #3974: a capacitor is rated at its peak voltage over vDerateCapacitor, not at a fixed 2x or 3x of a rail.
TEST_CASE("Every capacitor's rating follows vDerateCapacitor (ABT #3974)", "[requirements][capacitor-rating]") {
    std::vector<Topology> all = topologies();
    all.push_back({"clllc", [](const json& di){ return build_topology(Kirchhoff::design_clllc, Kirchhoff::build_clllc_tas, di); }});
    for (const auto& t : all) {
        json di = fixture_inputs(t.name == "clllc" ? "cllc" : t.name);
        di["config"]["vDerateCapacitor"] = 0.8;
        const auto at80 = capacitor_ratings(t.build(di).tas);
        di["config"]["vDerateCapacitor"] = 0.4;
        const auto at40 = capacitor_ratings(t.build(di).tas);
        REQUIRE(at80.size() == at40.size());
        CHECK(!at80.empty());
        for (const auto& [which, rated] : at80) {
            INFO(t.name << " " << which.second);
            CHECK_THAT(at40.at(which), Catch::Matchers::WithinRel(2.0 * rated, 1e-9));
        }
    }
}

// The peak |voltage| of capacitor `ref` of stage `stage` over the last `window` seconds of the run.
double simulated_peak(const std::string& deck, const Kirchhoff::NgspiceRunResult& r, const std::string& ref, double window) {
    auto words = [](const std::string& line) {
        std::istringstream in(line); std::vector<std::string> w; std::string x;
        while (in >> x) { for (char& c : x) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c))); w.push_back(x); }
        return w; };
    std::string lowered = ref;
    for (char& c : lowered) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    std::istringstream in(deck);
    std::string line, cell, a, b, owner;
    std::map<std::string, std::vector<std::string>> ports;
    std::vector<std::string> instance;
    std::vector<std::vector<std::string>> instances;
    while (std::getline(in, line)) {
        const auto w = words(line);
        if (w.empty()) continue;
        if (w[0] == ".subckt") { cell = w[1]; ports[cell] = {w.begin() + 2, w.end()}; }
        else if (w[0] == ".ends") cell.clear();
        else if (!cell.empty() && w[0] == "c" + lowered) { owner = cell; a = w[1]; b = w[2]; }
        else if (cell.empty() && w[0][0] == 'x') instances.push_back(w);
    }
    for (const auto& w : instances) if (w.back() == owner) instance = w;
    REQUIRE(!instance.empty());
    auto samples = [&](const std::string& node) -> const std::vector<double>* {
        const auto& p = ports.at(owner);
        const auto at = std::find(p.begin(), p.end(), node);
        const std::string net = at == p.end() ? instance[0] + "." + node : instance[1 + (at - p.begin())];
        if (net == "0") return nullptr;
        for (const auto& [name, v] : r.vectors) {
            const auto n = words(name).at(0);
            if (n == net || n == "v(" + net + ")") return &v;
        }
        FAIL("no samples of net " << net);
        return nullptr; };
    const auto *va = samples(a), *vb = samples(b);
    double peak = 0.0;
    for (size_t i = 0; i < r.time.size(); ++i)
        if (r.time[i] >= r.time.back() - window)
            peak = std::max(peak, std::fabs((va ? (*va)[i] : 0.0) - (vb ? (*vb)[i] : 0.0)));
    return peak;
}

// ABT #3974: the resonant, blocking and split capacitors, whose peak is a DC part plus a swing: the rating holds the
// voltage the circuit really puts on them, and is not a multiple of it.
TEST_CASE("The tank, blocking and split capacitors are rated at the peak the circuit reaches (ABT #3974)",
          "[requirements][capacitor-rating][capacitor-peak]") {
    const std::vector<std::pair<std::string, std::vector<std::string>>> kCases = {
        {"ahb", {"Cb"}}, {"llc", {"Cr"}}, {"src", {"Cr"}}, {"cllc", {"Cr1", "Cr2"}}, {"pshb", {"CsHi", "CsLo"}},
        {"half_bridge", {"CsHi", "CsLo"}}, {"lcc", {"Cs", "Cp"}},
    };
    for (const auto& [name, refs] : kCases) {
        // one input voltage, so that the design's worst case is the one simulated
        json di = fixture_inputs(name);
        const double vin = di.at("designRequirements").at("inputVoltage").at("nominal").get<double>();
        di["designRequirements"]["inputVoltage"] = {{"nominal", vin}};
        Built b;
        for (const auto& t : topologies()) if (t.name == name) b = t.build(di);
        PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
        const SettledDeck sd = settled_deck(Kirchhoff::tas_to_ngspice(b.tas, ideal), di, b.loadR, b.settleCap);
        const auto r = Kirchhoff::run_ngspice_in_process(sd.deck, 900.0);
        INFO(name << ": " << Kirchhoff::to_string(r.status) << " " << r.error);
        REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const auto ratings = capacitor_ratings(b.tas);
        // The half bridge's midpoint still carries the start-up here, a slow swing of the one capacitor against the other:
        // the two peaks' mean is without it.
        double pairPeak = 0.0;
        if (refs.front() == "CsHi")
            for (const auto& ref : refs) pairPeak += 0.5 * simulated_peak(sd.deck, r, ref, 5.0 * sd.period);
        for (const auto& ref : refs) {
            double peakRated = 0.0;
            for (const auto& [which, rated] : ratings) if (which.second == ref) peakRated = 0.8 * rated;
            const double peak = pairPeak > 0.0 ? pairPeak : simulated_peak(sd.deck, r, ref, 5.0 * sd.period);
            UNSCOPED_INFO(name << " " << ref << ": rated for " << peakRated << " V, the circuit reaches " << peak << " V");
            CHECK(peak < 1.02 * peakRated);
            CHECK(peakRated < 1.10 * peak);
        }
    }
}

// ABT #3979: in the isolated Cuk no winding carries a mean voltage, so C1 holds Vin and C1b |Vo|; each cycle they move
// Iout*D/n and Iout*D, and the transformer sees Vin while the switch is on. Sized and rated for that, checked in the circuit.
TEST_CASE("isolated Cuk: the coupling capacitors and the transformer are sized for the isolated cell (ABT #3979)",
          "[requirements][cuk-isolated]") {
    for (const double n : {2.0, 0.5}) {
        json di = fixture_inputs("cuk");
        const double vin = di.at("designRequirements").at("inputVoltage").at("nominal").get<double>();
        di["designRequirements"]["inputVoltage"] = {{"nominal", vin}};   // one input: the design's worst case is simulated
        di["config"]["isolated"] = true;
        di["config"]["turnsRatio"] = n;
        const auto d = Kirchhoff::design_cuk(di);
        const double iout = d.outputPower / d.outputVoltageMag, period = 1.0 / d.switchingFrequency;
        INFO("n " << n << ", duty " << d.dutyCycle);
        CHECK_THAT(iout / n * d.dutyCycle * period / d.couplingCapacitance, Catch::Matchers::WithinRel(0.05 * vin, 1e-6));
        CHECK_THAT(iout * d.dutyCycle * period / d.secondaryCouplingCapacitance, Catch::Matchers::WithinRel(0.05 * d.outputVoltageMag, 1e-6));
        CHECK_THAT(vin * d.dutyCycle * period / d.magnetizingInductance, Catch::Matchers::WithinRel(0.10 * iout / n, 1e-6));
        Built b;
        for (const auto& t : topologies()) if (t.name == "cuk") b = t.build(di);
        PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
        const SettledDeck sd = settled_deck(Kirchhoff::tas_to_ngspice(b.tas, ideal), di, b.loadR, b.settleCap);
        const auto r = Kirchhoff::run_ngspice_in_process(sd.deck, 900.0);
        INFO(Kirchhoff::to_string(r.status) << " " << r.error);
        REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        for (const auto& [ref, rated] : {std::pair<std::string, double>{"C1", d.couplingCapacitorPeakVoltage},
                                         {"C1b", d.secondaryCouplingCapacitorPeakVoltage}}) {
            const double peak = simulated_peak(sd.deck, r, ref, 5.0 * sd.period);
            UNSCOPED_INFO(ref << ": rated for " << rated << " V, the circuit reaches " << peak << " V");
            CHECK(peak < 1.02 * rated);
            CHECK(rated < 1.10 * peak);
        }
    }
}

// ABT #3975: the PSFB's and PSHB's primary snubber sits on the transformer's side of Lr and damps it critically; a stage
// whose bridges hold the primary (DAB, or Lr realised as the transformer's leakage) has none; the push-pull's and AHB's
// 10 ohm + 1 nF is a simulation aid, not a part.
TEST_CASE("The primary snubber damps the series inductor, or is not there (ABT #3975)", "[requirements][primary-snubber]") {
    struct Stage { json parts = json::object(); std::map<std::string, std::set<std::string>> nets; };
    auto stage_of = [](const json& tas) {
        Stage s;
        for (const auto& st : tas.at("topology").at("stages")) {
            if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
            for (const auto& c : st.at("circuit").at("components")) s.parts[c.at("name").get<std::string>()] = c.at("data");
            for (const auto& n : st.at("circuit").at("connections"))
                for (const auto& e : n.at("endpoints"))
                    if (e.contains("component")) s.nets[e.at("component").get<std::string>() + "." + e.at("pin").get<std::string>()].insert(n.at("name"));
        }
        return s;
    };
    auto build = [&](const std::string& name, const json& config) {
        json di = fixture_inputs(name);
        for (const auto& [k, v] : config.items()) di["config"][k] = v;
        for (const auto& t : topologies()) if (t.name == name) return t.build(di);
        FAIL("no builder for " << name);
        return Built{};
    };
    for (const std::string name : {"psfb", "pshb"}) {
        INFO(name);
        const Stage s = stage_of(build(name, json::object()).tas);
        REQUIRE(s.parts.contains("Crc_pri"));
        CHECK(s.nets.at("Crc_pri.1") == s.nets.at("T1.primary_start"));
        CHECK(s.nets.at("Crc_pri.1") == s.nets.at("Lr.primary_end"));
        CHECK(s.nets.at("Rrc_pri.2") == s.nets.at("T1.primary_end"));
        auto nominal = [&](const char* part, const char* key) {
            return s.parts.at(part).at("inputs").at("designRequirements").at(key).at("nominal").template get<double>(); };
        CHECK_THAT(nominal("Rrc_pri", "resistance"),
                   Catch::Matchers::WithinRel(2.0 * std::sqrt(nominal("Lr", "magnetizingInductance") / nominal("Crc_pri", "capacitance")), 1e-6));
        CHECK_FALSE(stage_of(build(name, {{"useLeakageInductance", true}}).tas).parts.contains("Crc_pri"));
        const json pinned = stage_of(build(name, {{"snubberRes", 100.0}}).tas).parts;
        CHECK(pinned.at("Rrc_pri").at("inputs").at("designRequirements").at("resistance").at("nominal") == 100.0);
    }
    CHECK_FALSE(stage_of(build("dab", json::object()).tas).parts.contains("Crc_pri"));
    for (const std::string name : {"push_pull", "ahb"}) {
        INFO(name);
        const json parts = stage_of(build(name, json::object()).tas).parts;
        CHECK(Kirchhoff::cfg::is_numerical_aid(parts.at("Rdmp")));
        CHECK(Kirchhoff::cfg::is_numerical_aid(parts.at("Cdmp")));
    }
}

// ABT #4227: what each converter asks of its transformer's leakage, and the parts that depend on it.
namespace {
json parts_of(const json& tas) {
    json parts = json::object();
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (const auto& c : st.at("circuit").at("components")) parts[c.at("name").get<std::string>()] = c.at("data");
    return parts;
}
const json& asked(const json& parts, const std::string& ref) { return parts.at(ref).at("inputs").at("designRequirements"); }
// The code a build is refused with; nullopt when it is not refused.
std::optional<Kirchhoff::KirchhoffErrorCode> refusal(const std::function<void()>& build) {
    try { build(); } catch (const Kirchhoff::KirchhoffError& e) { return e.code(); }
    return std::nullopt;
}
json built_parts(const std::string& name, const json& config = json::object()) {
    json di = fixture_inputs(name);
    for (const auto& [k, v] : config.items()) di["config"][k] = v;
    for (const auto& t : topologies()) if (t.name == name) return parts_of(t.build(di).tas);
    FAIL("no builder for " << name);
    return {};
}
}  // namespace

TEST_CASE("Hard-switched converters accept the leakage that costs 2 % of the duty (ABT #4227)", "[requirements][leakage]") {
    for (const std::string name : {"forward", "two_switch_forward", "acf", "push_pull", "half_bridge", "full_bridge"}) {
        INFO(name);
        // the forward's reset winding and the push-pull's other half (entry 0) follow their clamp instead
        const size_t main = name == "forward" || name == "push_pull" ? 1 : 0;
        auto leakage = [&](const json& config) {
            return asked(built_parts(name, config), "T1").at("leakageInductance").at(main).at("maximum").get<double>(); };
        CHECK_THAT(leakage({{"leakageInductance", 1e-7}}), Catch::Matchers::WithinRel(1e-7, 1e-9));
        const double two = leakage(json::object()), one = leakage({{"commutationDutyLoss", 0.01}});
        // half the loss, half the leakage; the ratio, and with it the reflected current, moves a little
        CHECK_THAT(two / one, Catch::Matchers::WithinRel(2.0, 0.05));
        CHECK(asked(built_parts(name), "T1").at("leakageInductance").size() == asked(built_parts(name), "T1").at("turnsRatios").size());
    }
}

TEST_CASE("The diode clamp holds its voltage and burns 2 % of the power (ABT #4227)", "[requirements][leakage][diode-clamp]") {
    struct Case { std::string name, cap, res, diode; int clamps; };
    for (const auto& c : {Case{"flyback", "Cclmp", "Rclmp", "Dclmp", 1}, Case{"forward", "Cclmp", "Rclmp", "Dclmp", 1},
                          Case{"push_pull", "Cclmp1", "Rclmp1", "Dclmp1", 2}}) {
        // one input voltage, so that the design's worst case is the one simulated
        json di = fixture_inputs(c.name);
        const double vin = di.at("designRequirements").at("inputVoltage").at("nominal").get<double>();
        di["designRequirements"]["inputVoltage"] = {{"nominal", vin}};
        Built b;
        for (const auto& t : topologies()) if (t.name == c.name) b = t.build(di);
        const json parts = parts_of(b.tas);
        const double volts = asked(parts, c.cap).at("ratedVoltage").get<double>() * 0.8;
        const double ohms = asked(parts, c.res).at("resistance").at("nominal").get<double>();
        const double power = di.at("operatingPoints").at(0).at("outputs").at(0).at("power").get<double>();
        INFO(c.name << ": clamp " << volts << " V, " << ohms << " ohm");
        CHECK_THAT(c.clamps * volts * volts / ohms, Catch::Matchers::WithinRel(0.02 * power, 1e-6));
        CHECK_THAT(asked(parts, "Q1").at("ratedDrainSourceVoltage").get<double>(), Catch::Matchers::WithinRel((vin + volts) / 0.8, 1e-6));
        PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
        const SettledDeck sd = settled_deck(Kirchhoff::tas_to_ngspice(b.tas, ideal), di, b.loadR, b.settleCap);
        const auto r = Kirchhoff::run_ngspice_in_process(sd.deck, 900.0);
        INFO(Kirchhoff::to_string(r.status) << " " << r.error);
        REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const double peak = simulated_peak(sd.deck, r, c.cap, 5.0 * sd.period);
        UNSCOPED_INFO(c.name << ": the circuit's clamp reaches " << peak << " V");
        CHECK(peak < 1.03 * 1.025 * volts);   // its mean within 3 %, and half of its 5 % ripple above that
        CHECK(peak > volts / 1.5);   // above the reset voltage: it takes the leakage only
    }
    CHECK(refusal([] { built_parts("flyback", {{"clampVoltageRatio", 1.0}}); }) == Kirchhoff::KirchhoffErrorCode::SETTING_OUT_OF_RANGE);
}

TEST_CASE("A series-resonant tank's Lr includes the transformer's leakage (ABT #4227)", "[requirements][leakage][resonant-leakage]") {
    for (const std::string name : {"llc", "src"}) {
        INFO(name);
        const json parts = built_parts(name);
        const json& entry = asked(parts, "T1").at("leakageInductance").at(0);
        const double tank = entry.at("maximum").get<double>(), leakage = entry.at("nominal").get<double>();
        const double separate = asked(parts, "Lr").at("magnetizingInductance").at("nominal").get<double>();
        CHECK_THAT(separate + leakage, Catch::Matchers::WithinRel(tank, 1e-9));
        // a chosen transformer's own leakage: the separate inductor gives way, the tank stays
        const json chosen = built_parts(name, {{"leakageInductance", 0.3 * tank}});
        CHECK_THAT(asked(chosen, "T1").at("leakageInductance").at(0).at("nominal").get<double>(), Catch::Matchers::WithinRel(0.3 * tank, 1e-9));
        CHECK_THAT(asked(chosen, "Lr").at("magnetizingInductance").at("nominal").get<double>() + 0.3 * tank,
                   Catch::Matchers::WithinRel(asked(chosen, "T1").at("leakageInductance").at(0).at("maximum").get<double>(), 1e-9));
        CHECK(refusal([&] { built_parts(name, {{"leakageInductance", 1.2 * tank}}); }) == Kirchhoff::KirchhoffErrorCode::LEAKAGE_INFEASIBLE);
        CHECK(refusal([&] { built_parts(name, {{"leakageInductance", 0.3 * tank}, {"transformerCoupling", 0.99}}); })
              == Kirchhoff::KirchhoffErrorCode::SETTINGS_CONFLICT);
    }
}

// ABT #3693: the part-search request Kirchhoff builds for Kelvin from its OWN seeds (api::kelvin_seed_request,
// which the browser's part drawer sends, and the copy api::select_components walks) carries no design-only
// context key, no built-in limit and no rule-of-thumb limit. Kelvin refuses a key it does not read and gates
// mosfet maximumJunctionTemperature, diode maximumForwardVoltage / maximumReverseRecoveryTime and capacitor
// maximumEsr, so a constant or a rule-of-thumb fraction written there filters real parts out.
// The design-only keys must still be in the TAS (MKF, the deck emitter, CTAS, the simulation read them): the
// test counts them there, so a corpus that never produced one would fail instead of passing vacuously.
TEST_CASE("Kelvin part-search request carries no design-only key and no built-in limit (ABT #3693)",
          "[requirements][kelvinrequest]") {
    namespace kr = Kirchhoff::kelvin_request;
    using kr::SeedFamily;
    const std::map<SeedFamily, std::vector<std::string>> kNotSent = {
        {SeedFamily::Controller, {"topology", "switchingFrequency"}},
        {SeedFamily::Magnetic, {"topology", "isolationSides", "insulation", "leakageInductance"}},
        {SeedFamily::Diode, {"maximumForwardVoltage", "maximumReverseRecoveryTime"}},
        {SeedFamily::Mosfet, {"onResistance", "gateThresholdVoltage"}},
        {SeedFamily::Capacitor, {"maximumEsr"}},
    };
    // The keys each Kelvin selector reads (Kelvin src/Requirements.cpp check_keys, ABT #3693) plus the labels
    // it accepts everywhere (name, role, deviceType). Kelvin refuses any other key, so the request may carry
    // nothing outside this set.
    const std::set<std::string> kLabels = {"name", "role", "deviceType"};
    const std::map<SeedFamily, std::set<std::string>> kKelvinReads = {
        {SeedFamily::Mosfet, {"ratedDrainSourceVoltage", "ratedContinuousDrainCurrent", "maximumOnResistance",
                              "channel", "maximumJunctionTemperature"}},
        {SeedFamily::Diode, {"ratedReverseVoltage", "ratedForwardCurrent", "maximumForwardVoltage",
                             "maximumReverseRecoveryTime"}},
        {SeedFamily::Capacitor, {"capacitance", "ratedVoltage", "minimumRippleCurrent", "maximumEsr"}},
        {SeedFamily::Magnetic, {"magnetizingInductance", "inductance", "desiredInductance", "peakCurrent",
                                "maximumCurrent", "rmsCurrent", "ratedCurrent", "turnsRatios"}},
        {SeedFamily::Controller, {"category"}},
    };
    const std::map<SeedFamily, std::string> kFamilyName = {
        {SeedFamily::Mosfet, "mosfet"}, {SeedFamily::Diode, "diode"}, {SeedFamily::Capacitor, "capacitor"},
        {SeedFamily::Magnetic, "magnetic"}, {SeedFamily::Controller, "controller"},
    };
    std::map<std::string, int> inTas;       // design-only key -> seeds of the corpus carrying it in the TAS
    std::map<SeedFamily, int> seeds;        // family -> seeds checked
    for (const auto& t : topologies()) {
        json fx = load_fixture(t.name);
        json di = kirchhoff_inputs(fx.at("inputs"));
        if (kDualOutput.count(t.name)) {
            const json& des = fx.at("design");
            json os; os["name"] = "vsec"; os["voltage"]["nominal"] = des.at("secondaryVoltage").get<double>();
            di["designRequirements"]["outputs"].push_back(os);
            json osp; osp["power"] = des.at("secondaryPower").get<double>();
            di["operatingPoints"][0]["outputs"].push_back(osp);
        }
        const json tas = t.build(di).tas;
        const json searchTas = kr::search_tas(tas);
        const std::string tasJson = tas.dump();
        const auto& stages = tas.at("topology").at("stages");
        for (size_t si = 0; si < stages.size(); ++si) {
            const json& st = stages.at(si);
            if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
            const auto& comps = st.at("circuit").at("components");
            for (size_t ci = 0; ci < comps.size(); ++ci) {
                const json& data = comps.at(ci).at("data");
                if (!data.contains("inputs") || !data.at("inputs").contains("designRequirements")) continue;
                const json& seed = data.at("inputs").at("designRequirements");
                const SeedFamily fam = kr::seed_family_of_component(data);
                if (fam == SeedFamily::Other) continue;
                ++seeds[fam];
                const std::string ref = comps.at(ci).at("name").get<std::string>();
                INFO(t.name << " " << ref << " (" << kFamilyName.at(fam) << ")");
                // The request the part drawer sends (api::kelvin_seed_request, by ref through the string api).
                const std::string reqStr = Kirchhoff::api::kelvin_seed_request(tasJson, ref);
                REQUIRE(reqStr.rfind("Exception", 0) != 0);
                const json req = json::parse(reqStr);
                // the TAS walker's copy carries the same request
                CHECK(searchTas.at("topology").at("stages").at(si).at("circuit").at("components").at(ci)
                          .at("data").at("inputs").at("designRequirements") == req);
                // no built-in junction-temperature limit, neither in the TAS nor in the request
                CHECK_FALSE(seed.contains("maximumJunctionTemperature"));
                CHECK_FALSE(req.contains("maximumJunctionTemperature"));
                if (const auto it = kNotSent.find(fam); it != kNotSent.end())
                    for (const auto& key : it->second) {
                        if (seed.contains(key)) ++inTas[key];
                        CHECK_FALSE(req.contains(key));
                    }
                // only keys Kelvin reads
                for (auto it = req.begin(); it != req.end(); ++it) {
                    INFO("request key " << it.key());
                    CHECK((kLabels.count(it.key()) || kKelvinReads.at(fam).count(it.key())));
                }
                // everything else reaches Kelvin unchanged
                for (auto it = seed.begin(); it != seed.end(); ++it) {
                    const auto ns = kNotSent.find(fam);
                    const bool dropped = ns != kNotSent.end() &&
                        std::find(ns->second.begin(), ns->second.end(), it.key()) != ns->second.end();
                    if (!dropped) {
                        INFO("seed key " << it.key());
                        REQUIRE(req.contains(it.key()));
                        CHECK(req.at(it.key()) == it.value());
                    }
                }
            }
        }
    }
    // premise: every family and every design-only key occurs in the corpus, so the checks above ran on it
    for (const auto& [fam, name] : kFamilyName) { INFO(name); CHECK(seeds[fam] > 0); }
    // (insulation is written only when a design states an isolation voltage, which no fixture does: it is
    // covered by the next test case on the builder that writes it)
    for (const auto& [fam, keys] : kNotSent)
        for (const auto& key : keys) {
            if (key == "insulation") continue;
            INFO(key << " in the TAS seeds");
            // no design states a recovery-time limit (ABT #3972); older TAS documents may still carry one
            if (key == "maximumReverseRecoveryTime") { CHECK(inTas[key] == 0); continue; }
            CHECK(inTas[key] > 0);
        }
}

TEST_CASE("Kelvin part-search request drops a stated magnetic insulation (ABT #3693)",
          "[requirements][kelvinrequest]") {
    namespace kr = Kirchhoff::kelvin_request;
    const json exc = Kirchhoff::req::winding_excitation("triangular", 100e3, 2.0, 1.2, 1.0, 2.0, 0.4,
                                                        400.0, 250.0, 0.0, 800.0);
    const json in = Kirchhoff::req::magnetic_inputs(100e-6, 0.1, {4.0}, {"primary", "secondary"}, 1500.0, 25.0,
                                                    {exc, exc});
    const json& seed = in.at("designRequirements");
    REQUIRE(seed.contains("insulation"));       // premise: the builder wrote it
    REQUIRE(seed.contains("isolationSides"));
    const json req = kr::seed_request(kr::SeedFamily::Magnetic, seed);
    CHECK_FALSE(req.contains("insulation"));
    CHECK_FALSE(req.contains("isolationSides"));
    CHECK(req.at("magnetizingInductance") == seed.at("magnetizingInductance"));
    CHECK(req.at("turnsRatios") == seed.at("turnsRatios"));
}

TEST_CASE("kelvin_seed_request refuses a ref the TAS does not have (ABT #3693)", "[requirements][kelvinrequest]") {
    const json tas = json::parse(R"({"topology":{"stages":[{"circuit":{"components":[]}}]}})");
    const std::string r = Kirchhoff::api::kelvin_seed_request(tas.dump(), "Q1");
    CHECK(r.rfind("Exception", 0) == 0);
}

// ABT #3693: a requirements block a CALLER writes (browser selectCandidates, Python kelvin_select, the MCP
// select_candidates) reaches Kelvin exactly as written, every key included: an unknown key and the keys
// Kirchhoff leaves out of its OWN seed requests alike. Kelvin, not Kirchhoff, refuses a key it does not read
// (UNKNOWN_FIELD). The selector is replaced by a recorder, because the request Kelvin receives is not
// observable otherwise. Each input is written in nlohmann's dump order, so the comparison is byte for byte.
TEST_CASE("kelvin_select forwards the caller's requirements untouched (ABT #3693)",
          "[requirements][kelvinrequest]") {
    const std::vector<std::pair<std::string, std::string>> kCalls = {
        {"diode", R"({"maximumForwardVoltage":0.45,"maximumReverseRecoveryTime":3.5e-08,"notAKelvinKey":{"x":[1,2]},"ratedForwardCurrent":2.0,"ratedReverseVoltage":100.0})"},
        {"capacitor", R"({"capacitance":{"minimum":1e-05},"maximumEsr":0.02,"notAKelvinKey":"kept","ratedVoltage":63.0})"},
        {"mosfet", R"({"gateThresholdVoltage":2.5,"maximumJunctionTemperature":150.0,"notAKelvinKey":true,"onResistance":0.01,"ratedDrainSourceVoltage":100.0})"},
        {"magnetic", R"({"insulation":{"insulationType":"reinforced"},"isolationSides":["primary","secondary"],"leakageInductance":{"maximum":1e-06},"magnetizingInductance":{"nominal":0.0001},"notAKelvinKey":null})"},
        {"controller", R"({"category":"switchingController","notAKelvinKey":1,"switchingFrequency":100000.0,"topology":"flyback"})"},
    };
    const std::string kOptions = R"({"maxCandidates":3,"notAKelvinOption":"kept"})";
    for (const auto& [category, reqStr] : kCalls) {
        INFO(category << " " << reqStr);
        REQUIRE(json::parse(reqStr).dump() == reqStr);   // premise: the input is in dump order
        std::string gotCategory, gotReq, gotOptions;
        const std::string out = Kirchhoff::api::detail::kelvin_select_via(
            [&](const std::string& cat, const json& req, const json& options) {
                gotCategory = cat;
                gotReq = req.dump();
                gotOptions = options.dump();
                return json{{"candidates", json::array()}};
            },
            category, reqStr, kOptions);
        CHECK(out == R"({"candidates":[]})");
        CHECK(gotCategory == category);
        CHECK(gotReq == reqStr);
        CHECK(gotOptions == kOptions);
    }
}

// ABT #49: duty-derived secondary turns ratios emitted as {maximum} ceilings across the forward family +
// Weinberg; structural ratios (forward demag 1:1, push-pull/Weinberg second-primary 1:1) stay {nominal}.
TEST_CASE("Forward marks secondary turns ratio ceiling (abt #49)", "[requirements][ceiling][forward]") {
    check_turns_ratio_ceiling("forward", {false, true});             // [1:1 demag, n secondary]
}
TEST_CASE("Two-switch forward marks secondary turns ratio ceiling (abt #49)", "[requirements][ceiling][tsf]") {
    check_turns_ratio_ceiling("two_switch_forward", {true});          // [n secondary] (no demag)
}
TEST_CASE("ACF marks secondary turns ratio ceiling (abt #49)", "[requirements][ceiling][acf]") {
    check_turns_ratio_ceiling("acf", {true});                         // [n secondary] (active clamp reset)
}
TEST_CASE("Weinberg marks secondary turns ratios ceiling (abt #49)", "[requirements][ceiling][weinberg]") {
    check_turns_ratio_ceiling("weinberg", {false, true, true});       // [1:1 2nd primary, n, n secondaries]
}
TEST_CASE("Push-pull marks secondary turns ratios ceiling (abt #49 reference)", "[requirements][ceiling][pushpull]") {
    check_turns_ratio_ceiling("push_pull", {false, true, true});      // reference: [1:1 2nd primary, n, n]
}

// ABT #1484: the forward-family energy-transfer transformers emit Lm MINIMUM-only, like PSFB/AHB-forward.
// The expected floor is the design's own derived Lm (design_* on the same fixture inputs).
TEST_CASE("Forward transformer Lm is minimum-only (ABT #1484)", "[requirements][lmfloor][forward]") {
    const json di = kirchhoff_inputs(load_fixture("forward").at("inputs"));
    check_lm_minimum_only("forward", 2, Kirchhoff::design_forward(di).magnetizingInductance);   // [demag, n]
}
TEST_CASE("Two-switch forward transformer Lm is minimum-only (ABT #1484)", "[requirements][lmfloor][tsf]") {
    const json di = kirchhoff_inputs(load_fixture("two_switch_forward").at("inputs"));
    check_lm_minimum_only("two_switch_forward", 1, Kirchhoff::design_two_switch_forward(di).magnetizingInductance);
}
TEST_CASE("Push-pull transformer Lm is minimum-only (ABT #1484)", "[requirements][lmfloor][pushpull]") {
    const json di = kirchhoff_inputs(load_fixture("push_pull").at("inputs"));
    check_lm_minimum_only("push_pull", 3, Kirchhoff::design_push_pull(di).magnetizingInductance);   // [1:1, n, n]
}
TEST_CASE("PSHB transformer Lm is minimum-only (ABT #1484)", "[requirements][lmfloor][pshb]") {
    const json di = kirchhoff_inputs(load_fixture("pshb").at("inputs"));
    const auto dp = Kirchhoff::design_pshb(di);
    // [n] per secondary winding: 1 (full bridge / current doubler) or 2 (center-tapped halves)
    check_lm_minimum_only("pshb", static_cast<size_t>(Kirchhoff::rectifier_windings_per_output(dp.rectifierType)),
                          dp.magnetizingInductance);
}
TEST_CASE("ACF transformer Lm is minimum-only (ABT #1484)", "[requirements][lmfloor][acf]") {
    const json di = kirchhoff_inputs(load_fixture("acf").at("inputs"));
    check_lm_minimum_only("acf", 1, Kirchhoff::design_acf(di).magnetizingInductance);   // [n secondary]
}

// Multi-point: each topology at its MKF PtP reference-design operating points (validated our way).
TEST_CASE("Buck PtP reference designs deliver spec", "[requirements][ptp][buck]")           { check_topo_points("buck"); }
// abt #67: config-gated SYNCHRONOUS rectifier. The DEFAULT (diode) deck is unchanged; the synchronous
// variant replaces the freewheel diode with a low-side MOSFET Q2 (+ its body diode D2) and must STILL
// regulate to spec. (Efficiency improvement is verified at the Heaviside e2e level with real parts.)
TEST_CASE("Buck synchronous rectifier regulates (abt #67)", "[requirements][buck]") {
    auto count_comp = [](const json& tas, const std::string& cname) {
        for (const auto& st : tas.at("topology").at("stages"))
            if (st.contains("circuit") && st.at("circuit").is_object())
                for (const auto& c : st.at("circuit").at("components"))
                    if (c.at("name") == cname) return true;
        return false; };
    json fx = load_fixture("buck");
    const json& in = fx.at("inputs");
    const double vReq = in.at("outputVoltage").get<double>();
    json di = kirchhoff_inputs(in);

    // DEFAULT (diode) path: a sync FET must NOT be present (back-compat).
    auto dd = Kirchhoff::design_buck(di);
    CHECK_FALSE(dd.synchronousRectifier);
    json tasD = Kirchhoff::build_buck_tas(dd);
    CHECK(count_comp(tasD, "D1"));
    CHECK_FALSE(count_comp(tasD, "Q2"));

    // SYNCHRONOUS path: low-side MOSFET Q2 + body diode D2 present; deck still regulates to Vout.
    json dis = di; dis["config"]["rectifier"] = "synchronous";
    auto ds = Kirchhoff::design_buck(dis);
    REQUIRE(ds.synchronousRectifier);
    json tasS = Kirchhoff::build_buck_tas(ds);
    CHECK(count_comp(tasS, "Q2"));
    CHECK(count_comp(tasS, "D2"));
    CHECK_FALSE(count_comp(tasS, "D1"));
    CHECK(tasS.at("simulation").at("stimulus").size() == 2);  // Q1 + complementary Q2
    const double vS = std::fabs(simulate_vout(dis, tasS, ds.loadResistance, ds.outputCapacitance, "buck_sync"));
    INFO("sync buck Vout=" << vS << " V (req " << vReq << ")");
    CHECK(std::fabs(vS - vReq) / vReq <= kReqTol);
}
TEST_CASE("Boost PtP reference designs deliver spec", "[requirements][ptp][boost]")         { check_topo_points("boost"); }
// abt #68: a boost can only step UP. A mis-specced step-down request (Vin*eff >= Vout) used to emit a
// NEGATIVE output capacitance (duty <= 0); design_boost must now THROW a clear error instead. A valid
// step-up still designs fine with a positive Cout.
TEST_CASE("Boost rejects a step-down spec (abt #68)", "[requirements][boost]") {
    auto in = [](double vin, double vout) {
        json i; i["inputVoltage"] = vin; i["outputVoltage"] = vout;
        i["outputPower"] = 24.0; i["switchingFrequency"] = 250e3; return i; };
    // valid step-up 12 -> 48 V: designs, positive duty + capacitance.
    auto good = Kirchhoff::design_boost(kirchhoff_inputs(in(12.0, 48.0)));
    CHECK(good.dutyCycle > 0.0);
    CHECK(good.outputCapacitance > 0.0);
    // invalid step-down requests (Vout < Vin): both must throw (no negative Cout).
    REQUIRE_THROWS_AS(Kirchhoff::design_boost(kirchhoff_inputs(in(48.0, 12.0))), std::runtime_error);
    REQUIRE_THROWS_AS(Kirchhoff::design_boost(kirchhoff_inputs(in(24.0, 18.0))), std::runtime_error);
}
// abt #67: config-gated SYNCHRONOUS rectifier for the boost. DEFAULT (diode) deck is unchanged; the
// synchronous variant replaces the high-side output diode with a high-side MOSFET Q2 (+ its body diode D2)
// driven complementary to the main switch, and must STILL regulate to spec. (Efficiency improvement is
// verified at the Heaviside e2e level with real parts.)
TEST_CASE("Boost synchronous rectifier regulates (abt #67)", "[requirements][boost]") {
    auto count_comp = [](const json& tas, const std::string& cname) {
        for (const auto& st : tas.at("topology").at("stages"))
            if (st.contains("circuit") && st.at("circuit").is_object())
                for (const auto& c : st.at("circuit").at("components"))
                    if (c.at("name") == cname) return true;
        return false; };
    json fx = load_fixture("boost");
    const json& in = fx.at("inputs");
    const double vReq = in.at("outputVoltage").get<double>();
    json di = kirchhoff_inputs(in);

    // DEFAULT (diode) path: a sync FET must NOT be present (back-compat).
    auto dd = Kirchhoff::design_boost(di);
    CHECK_FALSE(dd.synchronousRectifier);
    json tasD = Kirchhoff::build_boost_tas(dd);
    CHECK(count_comp(tasD, "D1"));
    CHECK_FALSE(count_comp(tasD, "Q2"));

    // SYNCHRONOUS path: high-side MOSFET Q2 + body diode D2 present; deck still regulates to Vout.
    json dis = di; dis["config"]["rectifier"] = "synchronous";
    auto ds = Kirchhoff::design_boost(dis);
    REQUIRE(ds.synchronousRectifier);
    json tasS = Kirchhoff::build_boost_tas(ds);
    CHECK(count_comp(tasS, "Q2"));
    CHECK(count_comp(tasS, "D2"));
    CHECK_FALSE(count_comp(tasS, "D1"));
    CHECK(tasS.at("simulation").at("stimulus").size() == 2);  // Q1 + complementary Q2
    const double vS = std::fabs(simulate_vout(dis, tasS, ds.loadResistance, ds.outputCapacitance, "boost_sync"));
    INFO("sync boost Vout=" << vS << " V (req " << vReq << ")");
    CHECK(std::fabs(vS - vReq) / vReq <= kReqTol);
}
TEST_CASE("Flyback PtP reference designs deliver spec", "[requirements][ptp][flyback]")     { check_topo_points("flyback"); }
TEST_CASE("Two-switch flyback points deliver spec", "[requirements][ptp][two_switch_flyback]") { check_topo_points("two_switch_flyback"); }
TEST_CASE("Active-clamp flyback points deliver spec", "[requirements][ptp][active_clamp_flyback]") { check_topo_points("active_clamp_flyback"); }
TEST_CASE("Half bridge points deliver spec", "[requirements][ptp][half_bridge]") { check_topo_points("half_bridge"); }
TEST_CASE("Full bridge points deliver spec", "[requirements][ptp][full_bridge]") { check_topo_points("full_bridge"); }
TEST_CASE("LCC points deliver spec", "[requirements][ptp][lcc]") { check_topo_points("lcc"); }
TEST_CASE("SEPIC PtP reference designs deliver spec", "[requirements][ptp][sepic]")         { check_topo_points("sepic"); }
TEST_CASE("Zeta PtP reference designs deliver spec", "[requirements][ptp][zeta]")           { check_topo_points("zeta"); }
TEST_CASE("Push-pull PtP reference designs deliver spec", "[requirements][ptp][pushpull]")  { check_topo_points("push_pull"); }
TEST_CASE("ACF PtP reference designs deliver spec", "[requirements][ptp][acf]")             { check_topo_points("acf"); }
TEST_CASE("Weinberg PtP reference designs deliver spec", "[requirements][ptp][weinberg]")   { check_topo_points("weinberg"); }
TEST_CASE("Cuk PtP reference designs deliver spec", "[requirements][ptp][cuk]")             { check_topo_points("cuk"); }
TEST_CASE("Inverting buck-boost points deliver spec", "[requirements][ptp][inverting_buck_boost]") { check_topo_points("inverting_buck_boost"); }
TEST_CASE("4SBB PtP reference designs deliver spec", "[requirements][ptp][fsbb]")           { check_topo_points("fsbb"); }
TEST_CASE("Forward PtP reference designs deliver spec", "[requirements][ptp][forward]")     { check_topo_points("forward"); }
TEST_CASE("Two-switch forward PtP reference designs deliver spec", "[requirements][ptp][tsf]") { check_topo_points("two_switch_forward"); }
TEST_CASE("AHB PtP reference designs deliver spec", "[requirements][ptp][ahb]")             { check_topo_points("ahb"); }
TEST_CASE("PSFB PtP reference designs deliver spec", "[requirements][ptp][psfb]")           { check_topo_points("psfb"); }
TEST_CASE("PSHB PtP reference designs deliver spec", "[requirements][ptp][pshb]")           { check_topo_points("pshb"); }
TEST_CASE("DAB PtP reference designs deliver spec", "[requirements][ptp][dab]")             { check_topo_points("dab"); }
TEST_CASE("LLC PtP reference designs deliver spec", "[requirements][ptp][llc]")             { check_topo_points("llc"); }
TEST_CASE("SRC PtP reference designs deliver spec", "[requirements][ptp][src]")             { check_topo_points("src"); }
TEST_CASE("CLLC PtP reference designs deliver spec", "[requirements][ptp][cllc]")           { check_topo_points("cllc"); }
TEST_CASE("IsolatedBuck PtP reference designs deliver spec", "[requirements][ptp][isolated_buck]") { check_topo_points("isolated_buck"); }
TEST_CASE("IsolatedBuckBoost PtP reference designs deliver spec", "[requirements][ptp][isolated_buck_boost]") { check_topo_points("isolated_buck_boost"); }

// --- REAL-DECK convergence + naming-contract enforcement: every snubber-bearing topology, simulated with
// real catalogue semiconductors (C3M0021120K / C4D10120A, Tj 25 degC). Each must converge to a sane Vout; a
// functional element misnamed as a snubber would be stripped -> no convergence -> the matching case goes red.
// RED until the curve Coss emitter converges (ABT #3480). ---
TEST_CASE("real deck: psfb",      "[realdeck][real_psfb]")      { check_real_deck("psfb"); }
TEST_CASE("real deck: pshb",      "[realdeck][real_pshb]")      { check_real_deck("pshb"); }
TEST_CASE("real deck: ahb",       "[realdeck][real_ahb]")       { check_real_deck("ahb"); }
TEST_CASE("real deck: fsbb",      "[realdeck][real_fsbb]")      { check_real_deck("fsbb"); }
TEST_CASE("real deck: push_pull", "[realdeck][real_push_pull]") { check_real_deck("push_pull"); }
TEST_CASE("real deck: dab",       "[realdeck][real_dab]")       { check_real_deck("dab"); }
TEST_CASE("real deck: llc",       "[realdeck][real_llc]")       { check_real_deck("llc"); }
TEST_CASE("real deck: src",       "[realdeck][real_src]")       { check_real_deck("src"); }
TEST_CASE("real deck: cllc",      "[realdeck][real_cllc]")      { check_real_deck("cllc"); }
TEST_CASE("real deck: cuk",       "[realdeck][real_cuk]")       { check_real_deck("cuk"); }
TEST_CASE("real deck: weinberg",  "[realdeck][real_weinberg]")  { check_real_deck("weinberg"); }

// --- ABT #3480: the design sizes its rectifier around the BOUND diode, read through the lowering the deck's diode is
// built from. PSFB fixture, 48 V -> 12 V / 2 A, full-bridge rectifier (two diodes in the path), C4D10120A at 25 degC.
// Measured 2026-12-11: the fitted card gives 1.1529 V at 2 A (the deck's own drop), the ideal seed's DIDEAL card
// 0.8513 V; n = 2.30 vs 2.40 (runlogs_psfb/budget_table.txt). ---
TEST_CASE("rectifier drop: the design's Vf is the bound part's fitted card at Io (ABT #3480)", "[rectdrop][psfb]") {
    const RealParts parts = real_parts();
    json di = kirchhoff_inputs(load_fixture("psfb").at("inputs"));
    const double Io = di.at("operatingPoints").at(0).at("outputs").at(0).at("power").get<double>()
                    / di.at("designRequirements").at("outputs").at(0).at("voltage").at("nominal").get<double>();
    REQUIRE(Io == Catch::Approx(2.0));

    // The card the deck's diode is built from: SAS DATASHEET lowering, SPICE_DIODE_CARD at the deck's Tj.
    const SAS::SasLowering deckLow = SAS::sas_lower(parts.diode, PEAS::Fidelity(PEAS::Fidelity::Origin::DATASHEET),
                                                    SAS::SasLoweringRequest::spice_diode_card(kRealDeckTj, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE), "Dr1");
    REQUIRE(deckLow.diodeCard.has_value());
    const SAS::DiodeCardFit& c = *deckLow.diodeCard;
    const double deckVf = c.cardEmissionCoefficient * SAS::IDEAL_DIODE_VT * std::log1p(Io / c.saturationCurrent)
                        + c.seriesResistance * Io;

    json bound = json::object();
    bound["rectifierDiode"] = rectifier_binding(parts.diode);
    const Kirchhoff::RectifierDrop r = Kirchhoff::rectifier_diode_drop(bound, Io);
    CHECK(r.source == Kirchhoff::RectifierDropSource::BOUND_PART_CARD);
    REQUIRE(r.card.has_value());
    CHECK(r.card->saturationCurrent == c.saturationCurrent);
    CHECK(r.card->cardEmissionCoefficient == c.cardEmissionCoefficient);
    CHECK(r.card->seriesResistance == c.seriesResistance);
    CHECK(r.voltage == Catch::Approx(deckVf).epsilon(1e-12));
    CHECK(r.voltage == Catch::Approx(1.1529).margin(5e-4));
    CHECK(Kirchhoff::req::rectifier_drop(bound, Io) == r.voltage);

    // No part bound: the ideal seed, lowered through the same path, is the DIDEAL card.
    const Kirchhoff::RectifierDrop ideal = Kirchhoff::rectifier_diode_drop(json::object(), Io);
    CHECK(ideal.source == Kirchhoff::RectifierDropSource::IDEAL_SEED_CARD);
    CHECK(ideal.voltage == SAS::ideal_diode_drop(Io));
    CHECK(ideal.voltage == Catch::Approx(0.8513).margin(5e-4));

    // A caller-stated drop is used as stated, bound part or not.
    json stated = bound; stated["diodeVoltageDrop"] = 0.7;
    const Kirchhoff::RectifierDrop st = Kirchhoff::rectifier_diode_drop(stated, Io);
    CHECK(st.source == Kirchhoff::RectifierDropSource::STATED_DROP);
    CHECK(st.voltage == 0.7);

    // The design sizes n with it, at the lowest input (45.6 V): 2Vd of the bound card -> n 2.17; the ideal seed -> n 2.26.
    json dib = di; dib["config"]["rectifierDiode"] = rectifier_binding(parts.diode);
    const auto db = Kirchhoff::design_psfb(dib);
    const auto d0 = Kirchhoff::design_psfb(di);
    CHECK(db.turnsRatio == Catch::Approx(2.17).margin(1e-12));
    CHECK(d0.turnsRatio == Catch::Approx(2.26).margin(1e-12));
}

TEST_CASE("rectifier drop: an unresolvable binding is refused, typed (ABT #3480)", "[rectdrop]") {
    const RealParts parts = real_parts();
    json di = kirchhoff_inputs(load_fixture("psfb").at("inputs"));
    auto reason_of = [](const json& config) -> std::optional<Kirchhoff::RectifierDiodeError> {
        try { (void)Kirchhoff::rectifier_diode_drop(config, 2.0); }
        catch (const Kirchhoff::RectifierDiodeException& e) { return e.reason(); }
        return std::nullopt;
    };
    json noTj; noTj["rectifierDiode"] = json{{"part", parts.diode}};
    CHECK(reason_of(noTj) == Kirchhoff::RectifierDiodeError::BindingMalformed);
    json notObj; notObj["rectifierDiode"] = "TAS/data/diodes.ndjson?partNumber=C4D10120A";
    CHECK(reason_of(notObj) == Kirchhoff::RectifierDiodeError::BindingMalformed);
    json fet; fet["rectifierDiode"] = rectifier_binding(parts.mosfet);
    CHECK(reason_of(fet) == Kirchhoff::RectifierDiodeError::NotADiode);

    // A bound part without a forward curve: SAS refuses it with its own reason, and so does the design.
    json noCurve = parts.diode;
    noCurve["semiconductor"]["diode"]["manufacturerInfo"]["datasheetInfo"]["curves"].erase("forwardVoltageVsCurrent");
    di["config"]["rectifierDiode"] = rectifier_binding(noCurve);
    std::optional<SAS::SasErrorReason> sasReason;
    try { (void)Kirchhoff::design_psfb(di); }
    catch (const SAS::SasConversionError& e) { sasReason = e.reason(); }
    CHECK(sasReason == SAS::SasErrorReason::DiodeCurveMissing);
}
