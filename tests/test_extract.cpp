// Integration-surface test — Kirchhoff::extract_operating_point / topology_waveforms.
//
// These are the topology-AGNOSTIC replacements for MKF's per-topology simulate_and_extract trio. They
// operate purely on the assembled TAS document, so one test drives them across an isolated resonant
// topology (LLC: transformer + resonant inductor as separate magnetics), a simple isolated topology
// (flyback), and a non-isolated one (buck). We assert:
//   * topology_waveforms(tas) returns every magnetic with a populated MAS::Inputs and exactly one `isMain`.
//   * extract_operating_point(tas, ANALYTICAL) returns the main magnetic's per-winding excitations.
//   * extract_operating_point(tas, NGSPICE) runs the deck and returns real per-winding currents
//     (skipped — surfaced, not silently passed — when built without libngspice).

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "Kirchhoff.hpp"
#include "ConverterAnalytical.hpp"
#include "KirchhoffApi.hpp"
#include "KirchhoffError.hpp"
#include "NgspiceRunner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

json spec_for(double vin, double vout, double power, double fsw, double eta = 1.0) {
    json s;
    s["designRequirements"]["efficiency"] = eta;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.9}, {"nominal", vin}, {"maximum", vin * 1.1}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({ {{"name", "out"}, {"voltage", {{"nominal", vout}}}} });
    s["operatingPoints"] = json::array({ {{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}} });
    return s;
}

// RMS of the current-side processed data — used to assert a winding actually carries current after
// extraction. NB: MAS getters return std::optional BY VALUE — never bind a reference to *getter()
// (it dangles: the temporary optional dies at the end of the full expression).
double current_rms(const MAS::OperatingPointExcitation& exc) {
    auto cur = exc.get_current();
    if (!cur) return 0.0;
    auto proc = cur->get_processed();
    if (!proc) return 0.0;
    auto rms = proc->get_rms();
    return rms ? *rms : 0.0;
}

void check_topology_waveforms(const json& tas, size_t expectedMagnetics) {
    auto mags = Kirchhoff::topology_waveforms(tas);
    REQUIRE(mags.size() == expectedMagnetics);
    size_t mains = 0;
    for (const auto& m : mags) {
        CHECK_FALSE(m.name.empty());
        // every magnetic carries a MAS::Inputs with at least one operating point and one winding
        REQUIRE(m.inputs.get_operating_points().size() >= 1);
        REQUIRE(m.inputs.get_operating_points().at(0).get_excitations_per_winding().size() >= 1);
        if (m.isMain) ++mains;
    }
    CHECK(mains == 1);   // exactly one main magnetic
}

void check_analytical(const json& tas) {
    MAS::OperatingPoint op = Kirchhoff::extract_operating_point(tas, Kirchhoff::ExtractEngine::ANALYTICAL);
    const auto& excs = op.get_excitations_per_winding();
    REQUIRE(excs.size() >= 1);
    // the main magnetic's primary carries current
    CHECK(current_rms(excs.front()) > 0.0);
    for (const auto& e : excs) {
        REQUIRE(e.get_current().has_value());
        CHECK(e.get_frequency() > 0.0);
    }
}

// Number of time-domain samples on a winding's current waveform (0 if none). The analytical TAS carries
// processed-only excitations (no waveform); the NGSPICE extract resamples the simulated branch onto a
// 128-point grid — so a populated waveform PROVES the sim actually replaced the value (not a fallback).
size_t current_waveform_points(const MAS::OperatingPointExcitation& exc) {
    auto cur = exc.get_current();
    if (!cur) return 0;
    auto wf = cur->get_waveform();
    if (!wf) return 0;
    return wf->get_data().size();
}

void check_ngspice(const json& tas) {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — NGSPICE extract skipped");
        return;
    }
    MAS::OperatingPoint op = Kirchhoff::extract_operating_point(tas, Kirchhoff::ExtractEngine::NGSPICE);
    const auto& excs = op.get_excitations_per_winding();
    REQUIRE(excs.size() >= 1);
    // Non-vacuousness is guaranteed by the extract itself: it THROWS if any winding fails to match a
    // simulated inductor branch, so a successful return means every winding was rebuilt from the sim.
    // Each therefore carries a real 128-sample simulated current waveform.
    for (size_t w = 0; w < excs.size(); ++w) {
        CHECK(current_rms(excs[w]) > 0.0);
        CHECK(current_waveform_points(excs[w]) == 128);   // sim populated the waveform
        // ABT #3: the winding VOLTAGE is now reconstructed from the simulated node difference too — the
        // extract throws if either terminal node is unresolvable, so a return means every winding carries a
        // real 128-sample simulated voltage (not the analytical one riding through).
        auto vol = excs[w].get_voltage();
        REQUIRE(vol);
        auto vwf = vol->get_waveform();
        REQUIRE(vwf);
        CHECK(vwf->get_data().size() == 128);
    }
}

}  // namespace

TEST_CASE("extract: LLC (transformer + resonant inductor)", "[extract][llc]") {
    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec_for(400, 12, 120, 100000)));
    auto mags = Kirchhoff::topology_waveforms(tas);
    // LLC carries at least the main transformer; resonant Lr may be a separate magnetic.
    REQUIRE(mags.size() >= 1);
    check_topology_waveforms(tas, mags.size());
    check_analytical(tas);
    check_ngspice(tas);
}

TEST_CASE("extract: flyback (single coupled inductor)", "[extract][flyback]") {
    json tas = Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(spec_for(48, 12, 30, 100000)));
    auto mags = Kirchhoff::topology_waveforms(tas);
    REQUIRE(mags.size() >= 1);
    check_topology_waveforms(tas, mags.size());
    check_analytical(tas);
    check_ngspice(tas);
}

TEST_CASE("extract: buck (non-isolated inductor)", "[extract][buck]") {
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(24, 12, 60, 100000)));
    auto mags = Kirchhoff::topology_waveforms(tas);
    REQUIRE(mags.size() >= 1);
    check_topology_waveforms(tas, mags.size());
    check_analytical(tas);
    check_ngspice(tas);
}

TEST_CASE("extract: bad TAS throws (no silent fallback)", "[extract][errors]") {
    json empty = json::object();
    CHECK_THROWS(Kirchhoff::topology_waveforms(empty));
    CHECK_THROWS(Kirchhoff::extract_operating_point(empty, Kirchhoff::ExtractEngine::ANALYTICAL));
    CHECK_THROWS(Kirchhoff::main_magnetic_inputs(empty));
    // named magnetic that doesn't exist
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec_for(24, 12, 60, 100000)));
    CHECK_THROWS(Kirchhoff::extract_operating_point(tas, Kirchhoff::ExtractEngine::ANALYTICAL, "no_such_magnetic"));
}

TEST_CASE("api: full analytical waveforms captured out-of-band", "[extract][api][waveforms]") {
    // The named excitations_processed(op, component) variant captures the FULL operating point per
    // magnetic, exposed via api::design_tas_full / api::process_converter. LLC is the acid test: its
    // labels are `custom`, so WITHOUT this capture no time-domain data exists anywhere for it
    // analytically. (What the TAS itself embeds is asserted further down.)
    const std::string spec = spec_for(400, 12, 120, 100000).dump();
    const std::string out = Kirchhoff::api::design_tas_full("llc", spec);
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json j = json::parse(out);
    REQUIRE(j.contains("tas"));
    REQUIRE(j.contains("analyticalWaveforms"));
    REQUIRE(j.at("analyticalWaveforms").contains("T1"));

    const json& op = j.at("analyticalWaveforms").at("T1");
    const auto& excs = op.at("excitationsPerWinding");
    REQUIRE(excs.size() == 3);   // LLC: primary + 2 center-tapped secondary halves
    for (const auto& e : excs) {
        // full waveform arrays present — the whole point of the capture
        REQUIRE(e.at("current").contains("waveform"));
        const auto& wf = e.at("current").at("waveform");
        REQUIRE(wf.at("data").size() >= 3);
        REQUIRE(wf.at("data").size() == wf.at("time").size());
    }

    // The TAS's OWN baked excitations. This block used to assert they carried NO waveform ("the TAS
    // stays stripped"), which was true when this test was written (96482b9, 2026-07-02) but was
    // superseded three weeks later by 332619c: emit_processed now serializes the sampled waveform
    // whenever the solver produced one, because MKF reconstructs a STANDARD-label waveform from
    // `processed` alone but a CUSTOM one cannot be — calculate_advised_magnetics_fast rejects the seed
    // with "Waveform must have at least 2 data points". Every one of the 24 topologies emits samples
    // now, so the old assertion was simply stale (it only ever FAILED here because LLC is the topology
    // this test builds). What still matters, and is what this asserts, is that whatever the TAS carries
    // is USABLE by MKF: stats always present, and any embedded waveform a real ≥2-point signal with
    // matching data/time — never a stub. The FULL operating point (harmonics, conditions) still lives
    // out-of-band in analyticalWaveforms, which the block above proves.
    std::function<void(const json&)> checkUsable = [&](const json& node) {
        if (node.is_object()) {
            if (node.contains("excitationsPerWinding"))
                for (const auto& e : node.at("excitationsPerWinding"))
                    for (const char* side : {"current", "voltage"}) {
                        if (!e.contains(side)) continue;
                        CHECK(e.at(side).contains("processed"));
                        if (!e.at(side).contains("waveform")) continue;
                        const auto& wf = e.at(side).at("waveform");
                        CHECK(wf.at("data").size() >= 2);
                        if (wf.contains("time")) CHECK(wf.at("data").size() == wf.at("time").size());
                    }
            for (const auto& [k, v] : node.items()) checkUsable(v);
        } else if (node.is_array()) {
            for (const auto& v : node) checkUsable(v);
        }
    };
    checkUsable(j.at("tas"));

    // a second build must not leak the first build's captures (registry cleared per build)
    const json j2 = json::parse(Kirchhoff::api::design_tas_full("buck", spec_for(24, 12, 60, 100000).dump()));
    REQUIRE(j2.at("analyticalWaveforms").contains("L1"));
    CHECK_FALSE(j2.at("analyticalWaveforms").contains("T1"));
}

TEST_CASE("api: weinberg captures both magnetics into the registry", "[extract][api][waveforms][weinberg]") {
    // Regression (ABT #4): Weinberg used to bake its TAS via the UNNAMED excitations_processed overload,
    // so it registered NOTHING — the only topology absent from analyticalWaveforms, forcing the wizard onto
    // its synthesis fallback. The 6-winding solver op is now sliced into a 2-winding L1 op + 4-winding T1
    // op, each captured under its TAS component name with full waveforms + harmonics.
    const std::string out = Kirchhoff::api::design_tas_full("weinberg", spec_for(48, 12, 60, 100000).dump());
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json j = json::parse(out);
    REQUIRE(j.at("analyticalWaveforms").contains("L1"));
    REQUIRE(j.at("analyticalWaveforms").contains("T1"));
    CHECK(j.at("analyticalWaveforms").at("L1").at("excitationsPerWinding").size() == 2);
    CHECK(j.at("analyticalWaveforms").at("T1").at("excitationsPerWinding").size() == 4);
    for (const char* mag : {"L1", "T1"}) {
        const json& op = j.at("analyticalWaveforms").at(mag);
        for (const auto& e : op.at("excitationsPerWinding")) {
            REQUIRE(e.at("current").contains("waveform"));    // full waveform arrays (the point of the capture)
            REQUIRE(e.at("current").contains("harmonics"));   // and harmonics, like the other 23 topologies
            REQUIRE(e.at("voltage").contains("harmonics"));
        }
    }
}

TEST_CASE("api: captured operating points carry a sane ambient temperature", "[extract][api][waveforms]") {
    // Regression (ABT #5): the analytical solvers build only excitations, so the registry op's
    // conditions.ambientTemperature was uninitialized (denormal garbage). It is now stamped at capture time.
    for (const char* topo : {"buck", "llc", "weinberg"}) {
        const json j = json::parse(Kirchhoff::api::design_tas_full(topo, spec_for(48, 12, 60, 100000).dump()));
        for (const auto& [name, op] : j.at("analyticalWaveforms").items()) {
            REQUIRE(op.contains("conditions"));
            REQUIRE(op.at("conditions").contains("ambientTemperature"));
            const double amb = op.at("conditions").at("ambientTemperature").get<double>();
            INFO(topo << " / " << name << " ambient=" << amb);
            CHECK(amb == Catch::Approx(25.0));   // the documented emitted default, not garbage
        }
    }
}

TEST_CASE("api: spec ambient temperature threads to registry + magnetic conditions", "[extract][api][ambient]") {
    // Broader ABT #5: a non-default operatingPoints[0].ambientTemperature must flow to BOTH the captured
    // registry ops (PyOM/HS) AND every magnetic's TAS operating-point conditions (what MKF's adviser designs
    // the core against) — not the hardcoded 25 C the builders stamp. Threaded centrally in build_tas_for.
    for (const char* topo : {"buck", "llc", "weinberg"}) {
        json spec = spec_for(48, 12, 60, 100000);
        spec["operatingPoints"][0]["ambientTemperature"] = 85.0;
        const json j = json::parse(Kirchhoff::api::process_converter(topo, spec.dump(), "analytical"));
        // registry
        for (const auto& [name, op] : j.at("analyticalWaveforms").items()) {
            INFO(topo << " registry/" << name);
            CHECK(op.at("conditions").at("ambientTemperature").get<double>() == Catch::Approx(85.0));
        }
        // every magnetic's TAS operating-point conditions
        size_t magsChecked = 0;
        for (const auto& st : j.at("tas").at("topology").at("stages")) {
            if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
            for (const auto& c : st.at("circuit").at("components")) {
                if (!c.contains("data") || !c.at("data").contains("magnetic")) continue;
                for (const auto& op : c.at("data").at("inputs").at("operatingPoints")) {
                    INFO(topo << " magnetic " << c.value("name", std::string{}));
                    CHECK(op.at("conditions").at("ambientTemperature").get<double>() == Catch::Approx(85.0));
                    ++magsChecked;
                }
            }
        }
        CHECK(magsChecked >= 1);
    }
}

TEST_CASE("api: ngspice extract reconstructs winding voltage across topologies", "[extract][api][ngspice][voltage]") {
    // ABT #3 de-risk: the winding-voltage reconstruction THROWS if a winding terminal node can't be
    // resolved to a sim vector, so it must be exercised broadly — not just on buck/llc/flyback — to prove
    // the pin convention (primary_/secondary<i>_{start,end}) holds for every topology whose main magnetic
    // the wizard extracts. Runs the real process_converter(ngspice) path per topology.
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — ngspice voltage extract skipped");
        return;
    }
    // (vin, vout): boost steps up; everyone else here steps down. Power 60 W, 100 kHz.
    // psfb converges now that its ideal deck opts into the rshunt DC-reference aid (its full-bridge secondary
    // floats when all four rectifier diodes are reverse-biased) — see build_psfb_tas / TasAssembler.
    const std::vector<std::pair<std::string, std::pair<double, double>>> topos = {
        {"buck", {48, 12}}, {"boost", {12, 48}}, {"fsbb", {24, 12}}, {"flyback", {48, 12}},
        {"forward", {48, 12}}, {"two_switch_forward", {48, 12}}, {"acf", {48, 12}},
        {"push_pull", {48, 12}}, {"ahb", {48, 12}}, {"psfb", {400, 24}}, {"pshb", {400, 24}},
        {"dab", {48, 12}}, {"llc", {400, 12}}, {"src", {400, 12}}, {"inverting_buck_boost", {24, 12}},
    };
    for (const auto& [topo, vv] : topos) {
        const std::string out = Kirchhoff::api::process_converter(
            topo, spec_for(vv.first, vv.second, 60, 100000).dump(), "ngspice");
        INFO("topology=" << topo << " out=" << out.substr(0, 240));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        const json j = json::parse(out);
        const auto& excs = j.at("operatingPoint").at("excitationsPerWinding");
        REQUIRE(excs.size() >= 1);
        for (const auto& e : excs) {
            REQUIRE(e.at("current").at("waveform").at("data").size() == 128);
            REQUIRE(e.at("voltage").at("waveform").at("data").size() == 128);   // simulated V, not analytical
        }
    }
}

TEST_CASE("extract: main_magnetic_inputs = the adviser's MAS::Inputs", "[extract][legacy]") {
    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec_for(400, 12, 120, 100000)));

    // main_magnetic_inputs = the transformer (3-winding) MAS::Inputs the adviser designs around.
    MAS::Inputs main = Kirchhoff::main_magnetic_inputs(tas);
    REQUIRE(main.get_operating_points().size() >= 1);
    CHECK(main.get_operating_points().at(0).get_excitations_per_winding().size() == 3);
    // In HS the non-main components (Lr, caps) are already in the TAS — reachable via topology_waveforms
    // and a direct cap walk — so there is no separate extra_components_inputs to test.
    auto mags = Kirchhoff::topology_waveforms(tas);
    bool lr = false;
    for (const auto& m : mags) if (m.name == "Lr") lr = true;
    CHECK(lr);
}



TEST_CASE("the deck's transient never stops inside a gate edge", "[extract][tran][isolatedbuck]") {
    // The isolated-buck wizard default asks for 52 switching periods at 750 kHz. That stop time falls on
    // the rising gate edge at every period start, and the browser's ngspice (45.2 WASM) never returned on
    // it. The assembler moves the stop 1 ns past the transition; the averaging window follows it.
    const double fsw = 750000.0, period = 1.0 / fsw, requested = 52.0 / fsw;
    json spec = json::parse(R"({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},
        "switchingFrequency":{"nominal":750000},"outputs":[{"name":"out","voltage":{"nominal":10},"regulation":"voltage"},
        {"name":"out2","voltage":{"nominal":10},"regulation":"voltage"}],"efficiency":0.9},
        "operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,
        "outputs":[{"name":"out","power":0.2},{"name":"out2","power":1}]}],"config":{"rippleRatio":0.4}})");
    spec["config"]["tranStopTime"] = requested;
    const std::string tas = Kirchhoff::api::design_tas("isolated_buck", spec.dump());
    REQUIRE(tas.rfind("Exception", 0) != 0);
    const std::string deck = Kirchhoff::api::generate_ngspice_circuit(tas, R"({"origin":"REQUIREMENTS"})");
    INFO(deck);
    const auto tranPos = deck.find("\n.tran ");
    REQUIRE(tranPos != std::string::npos);
    double tstep = 0, tstop = 0;
    REQUIRE(std::sscanf(deck.c_str() + tranPos + 7, "%lf %lf", &tstep, &tstop) == 2);
    // Moved just past the edge at the requested time: [requested + 1 ns, requested + 2 ns].
    CHECK(tstop > requested + 1e-9 - 1e-15);
    CHECK(tstop < requested + 2e-9 + 1e-15);
    CHECK(std::fmod(tstop, period) > 1e-9);
    // The averaging window ends at the same, moved stop time (same printed token as the .tran stop).
    std::istringstream tranLine(deck.substr(tranPos + 7));
    std::string stepToken, stopToken;
    tranLine >> stepToken >> stopToken;
    CHECK(deck.find("to=" + stopToken + "\n") != std::string::npos);
    // A stop time between periods is rounded UP to a whole number of switching periods (ABT #1525: the extraction
    // reads the last period before the stop and orients it against the analytical cycle, which starts at a period
    // boundary), and then kept clear of that period's gate edge like any other: 52.5 periods -> 53, + 1..2 ns.
    spec["config"]["tranStopTime"] = 52.5 / fsw;
    const std::string deck2 = Kirchhoff::api::generate_ngspice_circuit(
        Kirchhoff::api::design_tas("isolated_buck", spec.dump()), R"({"origin":"REQUIREMENTS"})");
    const auto p2 = deck2.find("\n.tran ");
    REQUIRE(std::sscanf(deck2.c_str() + p2 + 7, "%lf %lf", &tstep, &tstop) == 2);
    CHECK(tstop > 53.0 / fsw + 1e-9 - 1e-14);   // 1e-14: the deck prints 10 significant digits
    CHECK(tstop < 53.0 / fsw + 2e-9 + 1e-14);
}


TEST_CASE("initial conditions reach a net inside a stage's subcircuit", "[extract][initial-conditions]") {
    // The single-secondary isolated buck's isolated rail is internal to the flybuck cell; its precharge
    // is declared as "<stage>.<net>" and must land on X<stage>.<net> in the deck.
    const std::string tas = Kirchhoff::api::design_tas("isolated_buck",
        R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},"switchingFrequency":{"nominal":750000},"outputs":[{"name":"out","voltage":{"nominal":10},"regulation":"voltage"},{"name":"out2","voltage":{"nominal":10},"regulation":"voltage"}],"efficiency":0.9},"operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,"outputs":[{"name":"out","power":0.2},{"name":"out2","power":1}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.00006933333333333333}})KH");
    const std::string deck = Kirchhoff::api::generate_ngspice_circuit(tas, R"({"origin":"REQUIREMENTS"})");
    INFO(deck.substr(deck.find(".ic"), 200));
    CHECK(deck.find(".ic v(XflybuckCell.vout_sec)=10") != std::string::npos);
    CHECK(deck.find(".ic v(Vout)=10") != std::string::npos);
}


TEST_CASE("extract(NGSPICE): an AC-input operating point is read at the line peak, not the zero crossing",
          "[extract][ac-input]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — AC-input extract skipped");
        return;
    }
    // The web Vienna wizard's spec, forced to stop after exactly two 50 Hz cycles: phase A's zero crossing.
    // Reading the last switching period there returned a phase-A current of microamps against ~23 A
    // analytical (both are the peak-of-line operating point).
    const std::string spec = R"KH({"designRequirements":{"inputType":"acThreePhase","inputVoltage":{"minimum":207.84609690826528,"nominal":230.94010767585033,"maximum":254.03411844343535},"switchingFrequency":{"nominal":20000},"outputs":[{"name":"out","voltage":{"nominal":800},"regulation":"voltage"}],"efficiency":0.97,"lineFrequency":{"nominal":50}},"operatingPoints":[{"name":"full_load","inputVoltage":230.94010767585033,"ambientTemperature":40,"outputs":[{"name":"out","power":10000}]}],"config":{"rippleRatio":0.25,"samplingStrategy":"peakOfLineOnly","phaseCount":1,"tranStopTime":0.04}})KH";
    const std::string ana = Kirchhoff::api::process_converter("vienna", spec, "analytical");
    const std::string sim = Kirchhoff::api::process_converter("vienna", spec, "ngspice");
    INFO(sim.substr(0, 300));
    REQUIRE(ana.rfind("Exception:", 0) != 0);
    REQUIRE(sim.rfind("Exception:", 0) != 0);
    auto peak_of = [](const std::string& out) {
        const json j = json::parse(out);
        const json& op = j.contains("operatingPoint") ? j.at("operatingPoint") : j.at("inputs").at("operatingPoints").at(0);
        double m = 0.0;
        for (double v : op.at("excitationsPerWinding").at(0).at("current").at("waveform").at("data").get<std::vector<double>>())
            m = std::max(m, std::abs(v));
        return m;
    };
    const double analytical = peak_of(ana), simulated = peak_of(sim);
    INFO("analytical peak=" << analytical << " simulated peak=" << simulated);
    CHECK(simulated == Catch::Approx(analytical).epsilon(0.25));
}


// ─── Steady state before extraction ─────────────────────────────────────────────────────────────────────
// The web's Simulated button sends a short settle window (the wizard's "steady-state periods": 50 for the
// forward, 5 for Weinberg). From a cold start those decks were still in start-up when the run ended, and
// the extracted operating point carried several times the design currents (two-switch forward 7.1 A peak
// against 3.1 A; Weinberg 10.8 A against 5.2 A) — the advisers then found no core, silently. The
// extraction must now verify steady state, extending the run until it holds; these are the web wizards'
// own specs, verbatim.
namespace {
double peak_abs(const json& signal) {
    double m = 0.0;
    for (double v : signal.at("waveform").at("data").get<std::vector<double>>()) m = std::max(m, std::abs(v));
    return m;
}
double primary_peak(const std::string& topo, const std::string& spec, const std::string& engine) {
    const std::string out = Kirchhoff::api::process_converter(topo, spec, engine);
    INFO("topology=" << topo << " engine=" << engine << " out=" << out.substr(0, 300));
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json j = json::parse(out);
    const json& op = j.contains("operatingPoint") ? j.at("operatingPoint") : j.at("inputs").at("operatingPoints").at(0);
    return peak_abs(op.at("excitationsPerWinding").at(0).at("current"));
}
// rms / mean of one winding's current or voltage over the extracted period.
double rms_of(const json& signal) {
    const auto d = signal.at("waveform").at("data").get<std::vector<double>>();
    double a = 0.0; for (double v : d) a += v * v;
    return std::sqrt(a / d.size());
}
double mean_of(const json& signal) {
    const auto d = signal.at("waveform").at("data").get<std::vector<double>>();
    double a = 0.0; for (double v : d) a += v;
    return a / d.size();
}
// Correlation of two one-period signals sampled on their own grids (the analytical one is resampled onto the
// simulated one's time points).
double correlation(const json& sim, const json& ref) {
    const auto sd = sim.at("waveform").at("data").get<std::vector<double>>();
    const auto st = sim.at("waveform").at("time").get<std::vector<double>>();
    const auto rd = ref.at("waveform").at("data").get<std::vector<double>>();
    const auto rt = ref.at("waveform").at("time").get<std::vector<double>>();
    double dot = 0.0, ns = 0.0, nr = 0.0;
    for (size_t k = 0; k < sd.size(); ++k) {
        const size_t j = static_cast<size_t>(std::upper_bound(rt.begin(), rt.end(), st[k]) - rt.begin());
        const double rv = (j == 0) ? rd.front() : (j >= rt.size()) ? rd.back()
                        : rd[j - 1] + (st[k] - rt[j - 1]) / (rt[j] - rt[j - 1]) * (rd[j] - rd[j - 1]);
        dot += sd[k] * rv; ns += sd[k] * sd[k]; nr += rv * rv;
    }
    return dot / std::sqrt(ns * nr);
}
}  // namespace

TEST_CASE("extract(NGSPICE): a run that ends inside start-up is extended to steady state",
          "[extract][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    const std::vector<std::pair<std::string, std::string>> cases = {
        {"two_switch_forward", R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},"switchingFrequency":{"nominal":200000},"outputs":[{"name":"out","voltage":{"nominal":12},"regulation":"voltage"}],"efficiency":0.92},"operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,"outputs":[{"name":"out","power":36}]}],"config":{"rippleRatio":0.3,"tranStopTime":0.00026}})KH"},
        {"weinberg",           R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":20,"maximum":30},"switchingFrequency":{"nominal":200000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.9,"turnsRatios":[{"nominal":1},{"nominal":0.5}]},"operatingPoints":[{"name":"full_load","inputVoltage":25,"ambientTemperature":25,"outputs":[{"name":"out","power":96}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.000035}})KH"},
    };
    for (const auto& [topo, spec] : cases) {
        if (topo == "weinberg") {
            // Alf 2026-10-30: a design that cannot run at an end of its own input range throws (ABT #2171). The web
            // Weinberg spec's range is 20-30 V with turns ratios [1, 0.5]: at 25 V, its nominal, the operating point needs D = 0.480,
            // the buck regime, which the classic Weinberg model does not cover. Both engines refuse the spec, so the
            // steady-state extension is no longer exercised on this deck.
            for (const char* engine : {"analytical", "ngspice"}) {
                const std::string out = Kirchhoff::api::process_converter(topo, spec, engine);
                INFO("topology=" << topo << " engine=" << engine << " out=" << out.substr(0, 300));
                REQUIRE(out.rfind("Exception:", 0) == 0);
                CHECK_THAT(out, Catch::Matchers::ContainsSubstring("needs D = 0.480000 < 0.5"));
            }
            continue;
        }
        const double analytical = primary_peak(topo, spec, "analytical");
        const double simulated  = primary_peak(topo, spec, "ngspice");
        INFO("topology=" << topo << " analytical peak=" << analytical << " simulated peak=" << simulated);
        CHECK(simulated == Catch::Approx(analytical).epsilon(0.15));
    }
}

TEST_CASE("extract(NGSPICE): a slow deck started cold comes back at its steady state, not in its start-up",
          "[extract][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    // The web isolated-buck default WITHOUT its initial conditions: its output LC (240 uH, 100 uF,
    // Q ~ 300) rings for ~0.3 s from a cold start, far beyond any bounded run. It used to come back as a
    // 3.1 A primary peak against 0.14 A analytical, and was then refused (STEADY_STATE_NOT_REACHED). At the duty without the
    // stated efficiency (ABT #2762) the steady-state solve closes: it must give the point the precharged deck gives.
    // The capacitors and the coupling are the ones the circuit was written with (Alf 2026-12-23): today's design has
    // smaller capacitors and a 0.999 coupling, and settles.
    json tas = json::parse(Kirchhoff::api::design_tas("isolated_buck", R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},"switchingFrequency":{"nominal":750000},"outputs":[{"name":"out","voltage":{"nominal":10},"regulation":"voltage"},{"name":"out2","voltage":{"nominal":10},"regulation":"voltage"}],"efficiency":0.9},"operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,"outputs":[{"name":"out","power":0.2},{"name":"out2","power":1}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.00006933333333333333,"outputCapacitance":[0.0001,0.0001],"couplingCoefficient":0.9999}})KH"));
    REQUIRE(tas.at("simulation").contains("initialConditions"));
    const auto peaks = [](const json& deck) {
        const std::string out = Kirchhoff::api::extract_operating_point(deck.dump(), "ngspice", "");
        INFO(out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        const json excs = json::parse(out).at("excitationsPerWinding");
        REQUIRE(excs.size() == 2);
        return std::make_pair(peak_abs(excs.at(0).at("current")), peak_abs(excs.at(1).at("current")));
    };
    const auto [primary, secondary] = peaks(tas);
    tas["simulation"].erase("initialConditions");
    const auto [coldPrimary, coldSecondary] = peaks(tas);
    INFO("precharged " << primary << " / " << secondary << " A, cold " << coldPrimary << " / " << coldSecondary << " A");
    CHECK(coldPrimary == Catch::Approx(primary).epsilon(0.03));
    CHECK(coldSecondary == Catch::Approx(secondary).epsilon(0.03));
    CHECK(coldPrimary < 0.3);   // the start-up transient's was 3.1 A
}

TEST_CASE("extract(NGSPICE): a deck that does not settle within the run's budget is refused", "[extract][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    // The isolated buck of the test above, started cold, with 10 mF output capacitors (Alf 2026-12-31): its rails are
    // still charging at the longest run the extractor allows, so it must be refused, not reported.
    json tas = json::parse(Kirchhoff::api::design_tas("isolated_buck", R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},"switchingFrequency":{"nominal":750000},"outputs":[{"name":"out","voltage":{"nominal":10},"regulation":"voltage"},{"name":"out2","voltage":{"nominal":10},"regulation":"voltage"}],"efficiency":0.9},"operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,"outputs":[{"name":"out","power":0.2},{"name":"out2","power":1}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.00006933333333333333,"outputCapacitance":[0.01,0.01],"couplingCoefficient":0.9999}})KH"));
    REQUIRE(tas.at("simulation").contains("initialConditions"));
    tas["simulation"].erase("initialConditions");
    const std::string out = Kirchhoff::api::extract_operating_point(tas.dump(), "ngspice", "");
    INFO(out.substr(0, 300));
    REQUIRE(out.rfind("Exception:", 0) == 0);
    // Decided on the code and its fields, never on the message (STEADY_STATE_NOT_REACHED).
    const json err = json::parse(out.substr(std::string("Exception: ").size())).at("error");
    CHECK(err.at("code") == "STEADY_STATE_NOT_REACHED");
    CHECK(err.at("codeNumber") == static_cast<int>(Kirchhoff::KirchhoffErrorCode::STEADY_STATE_NOT_REACHED));
    const json& data = err.at("data");
    CHECK(data.at("windingChange").get<double>() > data.at("windingChangeLimit").get<double>());
    CHECK(data.at("simulatedTime").get<double>() > 0.0);
    CHECK(data.contains("winding"));
}

TEST_CASE("extract(NGSPICE): the isolated buck reaches its own periodic steady state", "[extract][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    // The web isolated-buck default. Its output LC (240 uH, 100 uF, Q ~ 300) rings for ~0.3 s from any
    // start that is not the deck's exact equilibrium, and the deck, driven at
    // the duty D = Vpri/Vin (the stated efficiency does not change it, ABT #2762), settles near the 10 V design point. The extractor must
    // solve for the deck's periodic steady state (shooting on the declared initial conditions) and extract
    // that period: the secondary then carries exactly the isolated rail's load current on average (charge
    // balance holds only in steady state), and each winding correlates with its analytical current.
    const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":36,"maximum":72},"switchingFrequency":{"nominal":750000},"outputs":[{"name":"out","voltage":{"nominal":10},"regulation":"voltage"},{"name":"out2","voltage":{"nominal":10},"regulation":"voltage"}],"efficiency":0.9},"operatingPoints":[{"name":"full_load","inputVoltage":54,"ambientTemperature":25,"outputs":[{"name":"out","power":0.2},{"name":"out2","power":1}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.00006933333333333333}})KH";
    const std::string a1 = Kirchhoff::api::process_converter("isolated_buck", spec, "ngspice");
    INFO(a1.substr(0, 300));
    REQUIRE(a1.rfind("Exception:", 0) != 0);
    const json op = json::parse(a1).at("operatingPoint");
    const auto& excs = op.at("excitationsPerWinding");
    REQUIRE(excs.size() == 2);
    const double pk0 = peak_abs(excs.at(0).at("current")), pk1 = peak_abs(excs.at(1).at("current"));
    INFO("primary peak=" << pk0 << " secondary peak=" << pk1);
    // The start-up transient came back as a 3.1 A primary peak; the settled deck carries tenths of an amp.
    CHECK(pk0 < 0.3);
    CHECK(pk1 < 0.3);
    CHECK(pk1 > 0.05);   // the isolated rail is loaded (1 W at ~10 V)
    // Charge balance on the isolated rail: the diode's average current is the load's, V/R with R = 100 ohm.
    // MAS excitation convention (2026-12-13): a flyback-type output's current is positive into its dotted
    // terminal, so its average is +I_out (as the analytical isolated buck's, [convention]).
    const json j = json::parse(a1);
    const double iSecMean = mean_of(excs.at(1).at("current"));
    INFO("secondary mean current=" << iSecMean);
    CHECK(iSecMean > 0.095);
    CHECK(iSecMean < 0.115);   // 1 W on a rail that the deck puts near its 10 V: ~0.1 A
    const json& ana = j.at("analyticalWaveforms").at("T1").at("excitationsPerWinding");
    CHECK(correlation(excs.at(0).at("current"), ana.at(0).at("current")) > 0.8);
    CHECK(correlation(excs.at(1).at("current"), ana.at(1).at("current")) > 0.8);
}


TEST_CASE("extract(NGSPICE): the DAB reaches its own periodic steady state", "[extract][steady-state]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    // The web DAB default. A DAB is a current source into its output capacitor (tau = R*C = 16 ms here) and
    // its magnetizing / Lr DC offsets decay over tens of ms; from a cold start the web's 52-period window
    // extracted a primary current of ~10 A at the cycle start. Precharged and refined, it settles on the
    // deck's own equilibrium (~393 V; the snubbers and dead times make it ~20 % below the lossless
    // analytical 4 A peak, reported separately), and a second extraction agrees with the first.
    const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"nominal":400,"tolerance":0.1},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.97,"magnetizingInductance":{"nominal":0.001},"turnsRatios":[{"nominal":1}]},"operatingPoints":[{"name":"full_load","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":1000}]}],"config":{"dabPhaseShiftDeg":30,"tranStopTime":0.00052}})KH";
    const double analytical = primary_peak("dab", spec, "analytical");
    const double s1 = primary_peak("dab", spec, "ngspice");
    INFO("analytical peak=" << analytical << " simulated peak=" << s1);
    CHECK(s1 > 0.6 * analytical);
    CHECK(s1 < 1.2 * analytical);
}



namespace {
// A synthetic run sampled 64 times per period of a 100 kHz operating frequency over 640 periods: the windows then
// hold kSteadyStateWindowPeriods periods each and end 320 and 160 periods before the end of the run.
struct SyntheticRun {
    double period = 1.0 / 100e3;
    std::vector<double> time;
    explicit SyntheticRun(int periods = 640) {
        for (int i = 0; i <= periods * 64; ++i) time.push_back(i * period / 64);
    }
    std::vector<double> signal(const std::function<double(double)>& f) const {
        std::vector<double> x;
        for (double t : time) x.push_back(f(t));
        return x;
    }
    double mismatch(const std::vector<double>& x) const {
        return Kirchhoff::steady_state_mismatch(time, {&x}, period).mismatch;
    }
};
}  // namespace

TEST_CASE("steady_state_mismatch: a settled run with a stationary component off the operating period passes",
          "[extract][steady-state]") {
    const SyntheticRun run;
    const double w = 2.0 * M_PI / run.period;
    // Periodic at the operating period: nothing changes.
    CHECK(run.mismatch(run.signal([&](double t) { return std::sin(w * t) + 0.3 * std::sin(3.0 * w * t + 0.2); })) < 1e-9);
    // The settled CLLLC I-know default at 380 V carries a ~6 kHz beat on its secondary current, the same amplitude
    // from 2 ms to 60 ms. A 12 % beat at 6.65 kHz: single periods taken mid-run and at the end differ by 14 %
    // (the single-period comparison refused this as unsettled at any run length); the folded windows agree.
    const auto beat = run.signal([&](double t) { return std::sin(w * t) * (1.0 + 0.12 * std::sin(2.0 * M_PI * 6.65e3 * t)); });
    CHECK(run.mismatch(beat) < 0.01);
}

TEST_CASE("steady_state_mismatch: a run that is still moving is refused", "[extract][steady-state]") {
    const SyntheticRun run;
    const double w = 2.0 * M_PI / run.period;
    constexpr double kTolerance = 0.05;   // extract_operating_point's kSteadyTolerance
    // The amplitude still drifting towards its final value (an output capacitor still charging).
    CHECK(run.mismatch(run.signal([&](double t) { return (1.0 - 0.3 * std::exp(-t / 3e-3)) * std::sin(w * t); })) > kTolerance);
    // A ring slower than the window (ABT #1525: an output capacitor ringing against the tank at ~0.5 kHz).
    CHECK(run.mismatch(run.signal([&](double t) {
              return std::sin(w * t) + 0.15 * std::exp(-t / 20e-3) * std::sin(2.0 * M_PI * 500.0 * t);
          })) > kTolerance);
    // A ring faster than the window that is still decaying: its synchronous average is gone, its rms is not steady.
    CHECK(run.mismatch(run.signal([&](double t) {
              return std::sin(w * t) + 0.5 * std::exp(-t / 2e-3) * std::sin(2.0 * M_PI * 6.2e3 * t);
          })) > kTolerance);
    // A run too short for two windows cannot be judged.
    const SyntheticRun tooShort(1);
    const auto x = tooShort.signal([&](double t) { return std::sin(w * t); });
    CHECK_THROWS_WITH(Kirchhoff::steady_state_mismatch(tooShort.time, {&x}, tooShort.period),
                      Catch::Matchers::ContainsSubstring("spans less than two comparison periods"));
}

TEST_CASE("extract(NGSPICE): the CLLLC I-know default at 380 V reaches its steady state below resonance",
          "[extract][steady-state][clllc]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — steady-state extract skipped");
        return;
    }
    // The web's CLLLC "I know the design I want" default (Lm 350 uH, n 8.5, Lr1 50 uH, Cr1 33 nF, 90-150 kHz band,
    // nominal 120 kHz) evaluated at 380 V: the engine solves 103.8 kHz, below the 123.9 kHz tank resonance. The run
    // settles within ~2 ms (its output holds to +-3 mV over 60 ms) with a stationary ~6 kHz beat on the secondary
    // current; it was refused as "did not reach steady state within 0.032 s (winding 1 still changes by 5.49 %)".
    const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":380,"maximum":420},"switchingFrequency":{"nominal":120000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.95,"magnetizingInductance":{"nominal":0.00035},"turnsRatios":[{"nominal":8.5}]},"operatingPoints":[{"name":"full_load","inputVoltage":380,"ambientTemperature":25,"outputs":[{"name":"out","power":240}]}],"config":{"resonantBandMin":90000,"resonantBandMax":150000,"primarySeriesInductance":5e-05,"primaryResonantCapacitance":3.3e-08}})KH";
    const std::string analytical = Kirchhoff::api::process_converter("clllc", spec, "analytical");
    REQUIRE(analytical.rfind("Exception:", 0) != 0);
    const double fsw = json::parse(analytical).at("diagnostics").at("switchingFrequency").get<double>();
    CHECK(fsw == Catch::Approx(103.8e3).epsilon(0.002));
    const std::string out = Kirchhoff::api::process_converter("clllc", spec, "ngspice");
    INFO(out.substr(0, 400));
    REQUIRE(out.rfind("Exception:", 0) != 0);
    const json result = json::parse(out);
    const json& excs = result.at("operatingPoint").at("excitationsPerWinding");
    REQUIRE(excs.size() == 2);
    // Extracted at the operating frequency the deck ran at, not the nominal 120 kHz.
    for (const auto& e : excs) CHECK(e.at("frequency").get<double>() == Catch::Approx(fsw).epsilon(1e-9));
}

TEST_CASE("extract(NGSPICE): the AHB's simulated transformer matches its analytical one, winding by winding", "[extract][steady-state][ahb]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — AHB extract skipped");
        return;
    }
    // 400 V -> 12 V, 200 W, both forward rectifiers. Three defects made the simulated T1 disagree with the
    // analytical one: the deck wired T1's primary the other way round (+(Vin−Vcb) while Q1 conducts is the
    // analytical orientation; the deck gave −Vcb), the full-bridge variant needed a steady-state solve that
    // started the blocking cap from −V(cb_mid) because the uic deck never stated V(Vin), and a switching
    // commutation spike sampled onto one grid point read as a 41–100 A peak. Every winding's rms and peak
    // must now agree with the analytical transformer, and every simulated signal must correlate positively
    // with its analytical counterpart.
    for (const std::string rect : {"centerTapped", "fullBridge"}) {
        const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"nominal":400,"tolerance":0.1},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":12},"regulation":"voltage"}],"efficiency":0.95},"operatingPoints":[{"name":"full_load","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":200}]}],"config":{"rectifierType":")KH" + rect + R"KH("}})KH";
        const std::string out = Kirchhoff::api::process_converter("ahb", spec, "ngspice");
        INFO("rectifier=" << rect << " out=" << out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        const json j = json::parse(out);
        const json& sim = j.at("operatingPoint").at("excitationsPerWinding");
        const json& ana = j.at("analyticalWaveforms").at("T1").at("excitationsPerWinding");
        REQUIRE(sim.size() == ana.size());
        REQUIRE(sim.size() == (rect == "centerTapped" ? 3u : 2u));
        for (size_t w = 0; w < sim.size(); ++w) {
            for (const char* q : {"current", "voltage"}) {
                const double rs = rms_of(sim[w].at(q)), ra = rms_of(ana[w].at(q));
                const double ps = peak_abs(sim[w].at(q)), pa = peak_abs(ana[w].at(q));
                const double c = correlation(sim[w].at(q), ana[w].at(q));
                INFO("winding " << w << " " << q << ": rms sim=" << rs << " ana=" << ra << " peak sim=" << ps
                     << " ana=" << pa << " corr=" << c);
                CHECK(std::abs(rs - ra) <= 0.10 * ra);
                CHECK(std::abs(ps - pa) <= 0.10 * pa);
                CHECK(c > 0.9);
            }
        }
    }
}

TEST_CASE("TasAssembler: a uic deck states its DC source levels in .ic", "[initial-conditions]") {
    // Under uic ngspice computes no operating point and starts every capacitor from the .ic values of its two
    // nodes, counting an unstated node as 0 V — a DC source node included. The AHB's blocking cap runs from
    // Vin to cb_mid; without v(Vin) it started at −V(cb_mid) and the steady-state solve converged on a
    // spurious state.
    const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"nominal":400,"tolerance":0.1},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":12},"regulation":"voltage"}],"efficiency":0.95},"operatingPoints":[{"name":"full_load","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":200}]}],"config":{"rectifierType":"fullBridge"}})KH";
    const json tas = json::parse(Kirchhoff::api::process_converter("ahb", spec, "analytical")).at("tas");
    REQUIRE(tas.at("simulation").contains("initialConditions"));
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    INFO(deck.substr(deck.find(".ic"), 300));
    CHECK(deck.find(".ic v(Vin)=400") != std::string::npos);
    CHECK(deck.find(".ic v(XahbCell.cb_mid)=") != std::string::npos);
    CHECK(deck.find(" uic") != std::string::npos);
}

// ─── Web wizard inputs that the steady-state work broke (2026-09-25) ─────────────────────────────────
// Each is the spec the web wizard sends (the PFC one without the phase count the wizard used to send on
// every variant; Kirchhoff rejects numberOfPhases outside interleavedBoost). Four-Switch Buck-Boost and PFC were rejected with "cannot orient
// the simulated voltage" (a zero-shift correlation of 0.18 / -0.05: a phase offset in one case, a whole-
// line-cycle reference in the other). CLLLC "I know the design" declares only a rail precharge; shooting it
// stranded the SR at t = 0 ("Timestep too small" natively, a run the browser engine never returned from).
TEST_CASE("extract(NGSPICE): the web wizards' simulated operating points extract", "[extract][web-wizards]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — web-wizard extract skipped");
        return;
    }
    const std::vector<std::pair<std::string, std::string>> cases = {
        {"fsbb", R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":9,"maximum":18},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":12},"regulation":"voltage"}],"efficiency":0.92},"operatingPoints":[{"name":"full_load","inputVoltage":13.5,"ambientTemperature":25,"outputs":[{"name":"out","power":24}]}],"config":{"rippleRatio":0.4,"tranStopTime":0.00052}})KH"},
        {"pfc", R"KH({"designRequirements":{"inputType":"acSinglePhase","inputVoltage":{"minimum":85,"maximum":265},"switchingFrequency":{"nominal":65000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.95,"lineFrequency":{"nominal":50}},"operatingPoints":[{"name":"full_load","inputVoltage":175,"ambientTemperature":25,"outputs":[{"name":"out","power":300}]}],"config":{"rippleRatio":0.3,"topologyVariant":"boost"}})KH"},
        {"clllc", R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":380,"maximum":420},"switchingFrequency":{"nominal":120000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.95,"magnetizingInductance":{"nominal":0.0005},"turnsRatios":[{"nominal":8}]},"operatingPoints":[{"name":"full_load","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":240}]}],"config":{"resonantBandMin":90000,"resonantBandMax":150000,"tranStopTime":0.0004333333333333333}})KH"},
    };
    for (const auto& [topology, spec] : cases) {
        INFO(topology);
        const std::string out = Kirchhoff::api::process_converter(topology, spec, "ngspice");
        INFO(out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
    }
}

// ─── PFC simulated winding: voltage and current in ONE convention (2026-10-28) ───────────────────────
// The PFC's analytical excitation is one whole line cycle at the line frequency (fd07d98), so the NGSPICE
// extraction resamples the last line cycle into 128 bins of ~10 switching periods each. A bin average of
// the volt-second-balanced inductor voltage is only the slow L·di/dt of the line envelope (a few volts),
// with no switching shape left to correlate against the analytical 16384-point waveform: the voltage's
// correlation was noise (-0.26 natively, -0.09 in the browser, which threw "cannot orient the simulated
// voltage" on every PFC Simulated run). Its sign must follow the current's: both are measured on the same
// terminal pair in the passive convention. Checked through the physics both share: the running integral of
// the winding voltage is L times the current's change, so the two correlate positively.
TEST_CASE("extract(NGSPICE): PFC winding voltage and current share one convention", "[extract][web-wizards][pfc]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("libngspice not linked — PFC orientation skipped");
        return;
    }
    // The web PFC wizard's default design, as the web runtime sends it (before and after it forwarded the
    // ripple ratio and the diode drop to the keys Kirchhoff reads).
    const std::vector<std::string> specs = {
        R"KH({"designRequirements":{"inputType":"acSinglePhase","inputVoltage":{"minimum":85,"maximum":265},"switchingFrequency":{"nominal":65000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.95,"lineFrequency":{"nominal":50}},"operatingPoints":[{"name":"full_load","inputVoltage":175,"ambientTemperature":25,"outputs":[{"name":"out","power":300}]}],"config":{"rippleRatio":0.3,"topologyVariant":"boost"}})KH",
        R"KH({"designRequirements":{"inputType":"acSinglePhase","inputVoltage":{"minimum":85,"maximum":265},"switchingFrequency":{"nominal":65000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.95,"lineFrequency":{"nominal":50}},"operatingPoints":[{"name":"full_load","inputVoltage":175,"ambientTemperature":25,"outputs":[{"name":"out","power":300}]}],"config":{"currentRippleFraction":0.3,"diodeVoltageDrop":0.6,"topologyVariant":"boost"}})KH",
    };
    for (const auto& spec : specs) {
        INFO(spec);
        const std::string out = Kirchhoff::api::process_converter("pfc", spec, "ngspice");
        INFO(out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        const json j = json::parse(out);
        const double L = j.at("inputs").at("designRequirements").at("magnetizingInductance").at("nominal").get<double>();
        REQUIRE(L > 0);
        const json& ex = j.at("operatingPoint").at("excitationsPerWinding").at(0);
        const std::vector<double> i = ex.at("current").at("waveform").at("data").get<std::vector<double>>();
        const std::vector<double> v = ex.at("voltage").at("waveform").at("data").get<std::vector<double>>();
        const std::vector<double> t = ex.at("voltage").at("waveform").at("time").get<std::vector<double>>();
        REQUIRE(i.size() == v.size());
        REQUIRE(t.size() == v.size());
        REQUIRE(v.size() > 8);
        // flux(t) = ∫v dt and L·(i(t) − i(0)), both mean-removed, must point the same way.
        std::vector<double> flux(v.size(), 0.0), li(v.size(), 0.0);
        for (size_t k = 1; k < v.size(); ++k) {
            flux[k] = flux[k - 1] + 0.5 * (v[k] + v[k - 1]) * (t[k] - t[k - 1]);
            li[k] = L * (i[k] - i[0]);
        }
        double mf = 0.0, ml = 0.0;
        for (size_t k = 0; k < v.size(); ++k) { mf += flux[k]; ml += li[k]; }
        mf /= v.size(); ml /= v.size();
        double dot = 0.0, nf = 0.0, nl = 0.0;
        for (size_t k = 0; k < v.size(); ++k) {
            dot += (flux[k] - mf) * (li[k] - ml);
            nf += (flux[k] - mf) * (flux[k] - mf);
            nl += (li[k] - ml) * (li[k] - ml);
        }
        REQUIRE(nf > 0);
        REQUIRE(nl > 0);
        const double corr = dot / std::sqrt(nf * nl);
        INFO("correlation of the voltage's flux with L*di: " << corr);
        CHECK(corr > 0.5);
    }
}

TEST_CASE("PFC honours a pinned inductance (the web wizard's \"I know the design\")", "[extract][web-wizards][pfc][pinned-inductance]") {
    // The web PFC wizard's default design with its "I know the design" inductance (250 uH), sent as
    // designRequirements.magnetizingInductance like every other topology's pinned inductance. The PFC used to
    // size its own boost inductor from the conduction mode regardless (1.9 mH here).
    const std::string base = R"KH({"designRequirements":{"inputType":"acSinglePhase","inputVoltage":{"minimum":85,"maximum":265},"switchingFrequency":{"nominal":65000},"outputs":[{"name":"out","voltage":{"nominal":400},"regulation":"voltage"}],"efficiency":0.95,"lineFrequency":{"nominal":50}PIN},"operatingPoints":[{"name":"full_load","inputVoltage":175,"ambientTemperature":25,"outputs":[{"name":"out","power":300}]}],"config":{"currentRippleFraction":0.3,"diodeVoltageDrop":0.6,"topologyVariant":"boost"}})KH";
    auto spec = [&](const std::string& pin) {
        std::string s = base;
        return s.replace(s.find("PIN"), 3, pin);
    };
    auto inductanceOf = [](const std::string& out) {
        INFO(out.substr(0, 300));
        REQUIRE(out.rfind("Exception:", 0) != 0);
        return json::parse(out).at("inputs").at("designRequirements").at("magnetizingInductance").at("nominal").get<double>();
    };
    const double sized = inductanceOf(Kirchhoff::api::process_converter("pfc", spec(""), "analytical"));
    const double pinned = inductanceOf(Kirchhoff::api::process_converter(
        "pfc", spec(R"KH(,"magnetizingInductance":{"nominal":250e-6})KH"), "analytical"));
    INFO("sized " << sized << " H, pinned " << pinned << " H");
    CHECK(sized > 1e-3);   // the unpinned CCM sizing (premise: the pin really changes the design)
    CHECK(pinned == Catch::Approx(250e-6).epsilon(1e-12));
    // A non-positive pin is refused, not replaced by the sized value.
    const std::string bad = Kirchhoff::api::process_converter(
        "pfc", spec(R"KH(,"magnetizingInductance":{"nominal":0})KH"), "analytical");
    CHECK(bad.rfind("Exception:", 0) == 0);
}

// The wizards' run: a few periods of simulation asked for, the engine extends it until the converter repeats itself.
namespace {
json dc_dc_spec(double vin) {
    json s;
    s["designRequirements"]["efficiency"] = 0.9;
    s["designRequirements"]["inputVoltage"] = {{"minimum", 9.0}, {"nominal", 12.5}, {"maximum", 16.0}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 250e3;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 12.0}}}, {"regulation", "voltage"}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", json::array({{{"power", 12.0}}})}}});
    s["config"] = {{"tranStopTime", 7.0 / 250e3}};
    return s;
}
}  // namespace

TEST_CASE("SEPIC: the simulation reaches steady state at every input voltage", "[extract][sepic]") {
    for (const char* rectifier : {"diode", "synchronous"})
        for (double vin : {9.0, 12.5, 16.0}) {
            INFO(rectifier << " Vin " << vin);
            json s = dc_dc_spec(vin);
            s["config"]["rectifier"] = rectifier;
            const std::string out = Kirchhoff::api::process_converter("sepic", s.dump(), "ngspice");
            INFO(out.substr(0, 400));
            REQUIRE(out.rfind("Exception", 0) != 0);
        }
}

// ABT #3988: a run started in the converter's own steady state stays there. Every inductor winding's average over a cycle
// stays within the extractor's own steady-state tolerance (5 % of the largest current) of its middle; from rest it swings
// by over 100 %. Not here: the coupled inductors, whose windings trade a resonant current through their leakage.
TEST_CASE("SEPIC, Cuk and Zeta start in their steady state", "[extract][start-state]") {
    const std::vector<std::pair<std::string, json>> cases = {
        {"cuk", json::object()}, {"cuk", {{"rectifier", "synchronous"}}},
        {"cuk", {{"isolated", true}, {"turnsRatio", 2.0}}}, {"cuk", {{"isolated", true}, {"turnsRatio", 0.5}}},
        {"cuk", {{"rectifier", "synchronous"}, {"powerFlowDirection", "reverse"}}},
        {"zeta", json::object()}, {"zeta", {{"rectifier", "synchronous"}}},
        {"sepic", json::object()}, {"sepic", {{"rectifier", "synchronous"}}}};
    const double period = 1.0 / 250e3;
    constexpr int kCycles = 100;
    for (const auto& [name, config] : cases)
        for (double vin : {9.0, 16.0}) {
            INFO(name << " " << config.dump() << " Vin " << vin);
            json s = dc_dc_spec(vin);
            s["config"].update(config);
            s["config"]["tranStopTime"] = kCycles * period;
            s["config"]["tranMaxTimeStep"] = period / 400.0;
            const json tas = name == "cuk"    ? Kirchhoff::build_cuk_tas(Kirchhoff::design_cuk(s))
                             : name == "zeta" ? Kirchhoff::build_zeta_tas(Kirchhoff::design_zeta(s))
                                              : Kirchhoff::build_sepic_tas(Kirchhoff::design_sepic(s));
            const auto run = Kirchhoff::run_ngspice_in_process(
                Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS)), 300.0);
            INFO(run.error);
            REQUIRE(run.success);
            double largest = 0.0, moved = 0.0;
            size_t windings = 0;
            for (const auto& [vector, samples] : run.vectors) {
                if (vector.find("#branch") == std::string::npos || vector.rfind("l.", 0) != 0) continue;
                ++windings;
                double low = std::numeric_limits<double>::max(), high = std::numeric_limits<double>::lowest();
                for (int k = 1; k + 1 < kCycles; ++k) {
                    const auto mean = run.average(vector, k * period, (k + 1) * period);
                    REQUIRE(mean.has_value());
                    low = std::min(low, *mean);
                    high = std::max(high, *mean);
                }
                largest = std::max({largest, std::fabs(low), std::fabs(high)});
                moved = std::max(moved, 0.5 * (high - low));
            }
            CHECK(windings >= 2);
            CHECK(moved <= 0.05 * largest);
        }
}

// ABT #4240: with the power reversed, |Vo| is the source and the Vin rail is delivered. Each part is sized for the side it
// is on then: L1 carries the delivered current, L2 the source's, and the output capacitor holds the Vin rail.
TEST_CASE("Reverse Cuk: delivers the Vin rail, every part sized for its side", "[extract][cuk-reverse]") {
    const double vo = 12.0, power = 12.0, period = 1.0 / 250e3;
    constexpr int kCycles = 100;
    for (double vin : {9.0, 12.5, 16.0}) {
        INFO("Vin " << vin);
        json s = dc_dc_spec(vin);
        s["config"].update({{"rectifier", "synchronous"}, {"powerFlowDirection", "reverse"},
                            {"tranStopTime", kCycles * period}, {"tranMaxTimeStep", period / 400.0}});
        const auto d = Kirchhoff::design_cuk(s);
        const json tas = Kirchhoff::build_cuk_tas(d);
        const auto run = Kirchhoff::run_ngspice_in_process(
            Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS)), 300.0);
        INFO(run.error);
        REQUIRE(run.success);
        // The stated efficiency does not raise the rail (ABT #2762).
        const auto delivered = run.average("vin", (kCycles - 10) * period, kCycles * period);
        REQUIRE(delivered.has_value());
        CHECK_THAT(*delivered, Catch::Matchers::WithinRel(vin, 0.01));
        // The rail stays within its 1 % ripple.
        const auto& rail = run.vectors.at("vin");
        double low = std::numeric_limits<double>::max(), high = std::numeric_limits<double>::lowest();
        for (size_t i = 0; i < rail.size(); ++i)
            if (run.time[i] > (kCycles - 1) * period) { low = std::min(low, rail[i]); high = std::max(high, rail[i]); }
        CHECK(high - low < 0.011 * *delivered);

        // The largest ripple over the input range is the one asked for: 0.4 of L1's own mean current, 0.3 of L2's,
        // which is the source's: it carries the stated efficiency's margin (0.9, ABT #2762).
        const auto ripple = [&](double v, double inductance, double current) {
            const double D = v / (vo + v);
            return std::pair{vo * D * period / inductance / current, v * (1.0 - D) * period / inductance / current}; };
        const double D16 = 16.0 / (vo + 16.0);
        CHECK_THAT(ripple(16.0, d.inductanceL1, power / 16.0).second, Catch::Matchers::WithinRel(0.4, 1e-6));
        CHECK_THAT(ripple(16.0, d.inductanceL2, power / 16.0 * D16 / (1.0 - D16) / 0.9).first, Catch::Matchers::WithinRel(0.3, 1e-6));

        const json* cell = nullptr;
        for (const auto& stage : tas.at("topology").at("stages"))
            if (stage.at("name") == "cukCell") cell = &stage.at("circuit");
        REQUIRE(cell);
        std::map<std::string, json> parts;
        for (const auto& c : cell->at("components")) parts[c.at("name")] = c.at("data");
        // Q1 is the rectifier here and has the body diode that carries the current through the dead time.
        REQUIRE(parts.count("DQ1") == 1);
        const auto& current = parts.at("L1").at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").at(0)
                                  .at("current").at("processed");
        CHECK_THAT(current.at("offset").get<double>(), Catch::Matchers::WithinRel(power / vin, 0.01));
        bool filterOnVin = false;
        for (const auto& c : tas.at("topology").at("interStageConnections"))
            if (c.at("name") == "Vin")
                for (const auto& e : c.at("endpoints")) filterOnVin |= e.at("stage") == "filter";
        CHECK(filterOnVin);
    }
}

TEST_CASE("SEPIC, Cuk, Zeta: the coupled inductor is designed and simulated", "[extract][coupled]") {
    for (const char* topology : {"sepic", "cuk", "zeta"})
        for (const char* engine : {"analytical", "ngspice"}) {
            INFO(topology << " " << engine);
            json s = dc_dc_spec(12.5);
            s["config"]["coupledInductor"] = true;
            const std::string out = Kirchhoff::api::process_converter(topology, s.dump(), engine);
            INFO(out.substr(0, 400));
            REQUIRE(out.rfind("Exception", 0) != 0);
            const json r = json::parse(out);
            CHECK(r.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").size() == 2);
        }
}

TEST_CASE("Two designs built one after the other: the second one's duty is the one read", "[extract][coupled]") {
    json s = dc_dc_spec(9.0);
    s["config"]["coupledInductor"] = true;
    Kirchhoff::build_sepic_tas(Kirchhoff::design_sepic(s));
    s["operatingPoints"][0]["inputVoltage"] = 16.0;
    const auto second = Kirchhoff::design_sepic(s);
    Kirchhoff::build_sepic_tas(second);
    const auto declared = Kirchhoff::analytical::declared_model_duty("L12");
    REQUIRE(declared.has_value());
    CHECK(declared->dutyCycle == second.dutyCycle);
    Kirchhoff::analytical::clear_captured_operating_points();
}
