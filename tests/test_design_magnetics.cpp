// api::design_magnetics: every magnetic of a design as complete MAS Inputs, from one stated engine; the topology on every
// magnetic (ABT #1468, #2054); the current doubler of the phase-shifted bridges against its own simulation.
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "KirchhoffApi.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <string>
#include <vector>

using nlohmann::json;
using Catch::Approx;

namespace {
json spec(double vin, double vout, double power, double fsw, const char* rectifier = nullptr) {
    json s;
    s["designRequirements"] = {{"efficiency", 0.95}, {"inputType", "dc"},
        {"inputVoltage", {{"minimum", 0.95 * vin}, {"nominal", vin}, {"maximum", 1.05 * vin}}},
        {"switchingFrequency", {{"nominal", fsw}}},
        {"outputs", json::array({{{"name", "out"}, {"voltage", {{"nominal", vout}}}, {"regulation", "voltage"}}})}};
    s["operatingPoints"] = json::array({{{"name", "op"}, {"inputVoltage", vin}, {"ambientTemperature", 40},
        {"outputs", json::array({{{"name", "out"}, {"power", power}}})}}});
    if (rectifier) s["config"]["rectifierType"] = rectifier;
    return s;
}
json call(const std::string& topology, const json& s, const std::string& engine) {
    const std::string r = Kirchhoff::api::design_magnetics(topology, s.dump(), engine);
    INFO(r.substr(0, 400));
    REQUIRE(r.rfind("Exception: ", 0) != 0);
    return json::parse(r);
}
std::string error_code(const std::string& r) {
    REQUIRE(r.rfind("Exception: ", 0) == 0);
    return json::parse(r.substr(11)).at("error").at("code");
}
bool has_null(const json& j) {
    if (j.is_null()) return true;
    if (j.is_structured()) for (const auto& v : j) if (has_null(v)) return true;
    return false;
}
const json& magnetic(const json& out, const std::string& name) {
    for (const auto& m : out.at("magnetics")) if (m.at("name") == name) return m;
    throw std::runtime_error("no magnetic " + name);
}
const json& current(const json& m, size_t winding) {
    return m.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").at(winding).at("current").at("processed");
}
}  // namespace

TEST_CASE("design_magnetics: every magnetic is complete, null-free and states the topology", "[design-magnetics]") {
    const json out = call("llc", spec(400, 12, 500, 100e3, "centerTapped"), "ngspice");
    CHECK(out.at("engine") == "ngspice");
    REQUIRE(out.at("magnetics").size() == 2);   // Lr and T1
    int mains = 0;
    for (const auto& m : out.at("magnetics")) {
        CHECK(m.at("inputs").at("designRequirements").at("topology") == "llcResonantConverter");
        CHECK_FALSE(has_null(m.at("inputs")));
        CHECK(m.at("waveformSamples").get<int>() == 128);
        CHECK(m.at("analyticalCurrentRms").size() ==
              m.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").size());
        mains += m.at("isMain").get<bool>();
    }
    CHECK(mains == 1);
}

TEST_CASE("design_magnetics: an engine without a waveform is refused, not replaced", "[design-magnetics]") {
    const std::string s = spec(400, 12, 500, 100e3, "centerTapped").dump();
    CHECK(error_code(Kirchhoff::api::design_magnetics("llc", s, "analytical")) == "WAVEFORM_MISSING");   // Lr has none
    CHECK(call("buck", spec(48, 12, 120, 200e3), "analytical").at("magnetics").at(0).at("waveformSamples") == 128);
}

TEST_CASE("design_magnetics: an infeasible or malformed spec is DESIGN_REFUSED", "[design-magnetics]") {
    CHECK(error_code(Kirchhoff::api::design_magnetics("buck", spec(6, 12, 10, 200e3).dump(), "analytical")) == "DESIGN_REFUSED");
    CHECK(error_code(Kirchhoff::api::design_magnetics("buck", "{", "analytical")) == "DESIGN_REFUSED");
}

TEST_CASE("design_magnetics: a more specific code is kept", "[design-magnetics]") {
    json s = spec(48, 12, 120, 200e3);
    s["config"]["inductorRippleRatio"] = "a third";
    CHECK(error_code(Kirchhoff::api::design_magnetics("buck", s.dump(), "analytical")) == "SETTING_WRONG_TYPE");
}

TEST_CASE("design_magnetics: a choke has the analytical engine only", "[design-magnetics]") {
    const json s = {{"operatingVoltage", 230}, {"operatingCurrent", 5}, {"lineFrequency", 50}, {"ambientTemperature", 40},
                    {"parasiticCap_pF", 50}, {"dvdt_V_ns", 20},
                    {"minimumImpedance", json::array({{{"frequency", 150000}, {"impedance", 1000}}})}};
    const json out = call("cmc", s, "analytical");
    REQUIRE(out.at("magnetics").size() == 1);
    CHECK(out.at("magnetics").at(0).at("inputs").at("designRequirements").at("topology") == "commonModeChoke");
    CHECK(error_code(Kirchhoff::api::design_magnetics("cmc", s.dump(), "ngspice")) == "UNCLASSIFIED");
}

// Each inductor of a current doubler carries half the load and is fed once per period. The full-wave sizing this replaced
// claimed 11 A peak to peak where the simulation has 49 A (400 V to 12 V, 500 W).
TEST_CASE("current doubler: the modelled inductor and winding currents are the simulated ones", "[design-magnetics][current-doubler]") {
    const auto [topology, vout, power] = GENERATE(table<const char*, double, double>(
        {{"psfb", 12.0, 500.0}, {"psfb", 48.0, 1000.0}, {"pshb", 12.0, 500.0}}));
    CAPTURE(topology, vout, power);
    const json s = spec(400, vout, power, 100e3, "currentDoubler");
    const json sim = call(topology, s, "ngspice");
    const json model = json::parse(Kirchhoff::api::design_tas_full(topology, s.dump()));
    const double half = 0.5 * power / vout;
    for (const char* name : {"Lout", "Lo2"}) {
        CAPTURE(name);
        const json& m = magnetic(sim, name);
        const double ripple = current(m, 0).at("peakToPeak").get<double>();
        CHECK(current(m, 0).at("offset").get<double>() == Approx(half).epsilon(0.10));
        CHECK(ripple == Approx(0.3 * half).epsilon(0.20));   // the design's ripple ratio, of its own current
        CHECK(m.at("analyticalCurrentRms").at(0).get<double>() == Approx(current(m, 0).at("rms").get<double>()).epsilon(0.10));
    }
    const json& t1 = magnetic(sim, "T1");
    CHECK(model.at("analyticalWaveforms").contains("T1"));
    for (size_t w = 0; w < 2; ++w)
        CHECK(t1.at("analyticalCurrentRms").at(w).get<double>() == Approx(current(t1, w).at("rms").get<double>()).epsilon(0.15));
}

// Lr is in series with the transformer's primary. Its own shortcut formula left out the freewheel current and gave an RMS
// 16 to 34 % below the simulation (ABT #4268).
TEST_CASE("phase-shifted bridges: the series inductor carries the primary current", "[design-magnetics][series-inductor]") {
    const auto [topology, rectifier] = GENERATE(table<const char*, const char*>(
        {{"psfb", "fullBridge"}, {"psfb", "centerTapped"}, {"psfb", "currentDoubler"}, {"pshb", "fullBridge"}}));
    CAPTURE(topology, rectifier);
    const json sim = call(topology, spec(400, 12, 1000, 100e3, rectifier), "ngspice");
    const json &lr = magnetic(sim, "Lr"), &t1 = magnetic(sim, "T1");
    CHECK(current(lr, 0).at("rms").get<double>() == Approx(current(t1, 0).at("rms").get<double>()).epsilon(0.02));   // premise
    const double modelled = lr.at("analyticalCurrentRms").at(0).get<double>();
    CHECK(modelled == Approx(t1.at("analyticalCurrentRms").at(0).get<double>()).epsilon(0.002));   // resampled
    CHECK(modelled == Approx(current(lr, 0).at("rms").get<double>()).epsilon(0.15));
    // its analytical waveform is one balanced period
    const json model = json::parse(Kirchhoff::api::design_tas_full(topology, spec(400, 12, 1000, 100e3, rectifier).dump()));
    const json& voltage = model.at("analyticalWaveforms").at("Lr").at("excitationsPerWinding").at(0).at("voltage").at("processed");
    CHECK(voltage.at("offset").get<double>() == Approx(0.0).margin(0.01 * voltage.at("peakToPeak").get<double>()));
}

// A full-wave rectifier feeds the output inductor twice per switching period, a current doubler feeds each once (ABT #4264).
TEST_CASE("phase-shifted bridges: the output inductor's frequency is that of its ripple", "[design-magnetics][output-inductor]") {
    const auto topology = GENERATE("psfb", "pshb");
    const auto [rectifier, factor] = GENERATE(table<const char*, double>(
        {{"fullBridge", 2.0}, {"centerTapped", 2.0}, {"currentDoubler", 1.0}}));
    CAPTURE(topology, rectifier);
    const json lout = magnetic(call(topology, spec(400, 12, 1000, 100e3, rectifier), "ngspice"), "Lout");
    const json& excitation = lout.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").at(0);
    CHECK(excitation.at("frequency").get<double>() == Approx(factor * 100e3));
    // one ripple cycle in the simulated window: the current crosses its mean once up and once down
    const auto data = excitation.at("current").at("waveform").at("data").get<std::vector<double>>();
    double mean = 0.0;
    for (double x : data) mean += x / data.size();
    int crossings = 0;
    for (size_t k = 0; k < data.size(); ++k) crossings += (data[k] > mean) != (data[(k + 1) % data.size()] > mean);
    CHECK(crossings == 2);
}

// The LLC tank is tuned to the requested switching frequency unless the caller states a band or a resonance (ABT #4267).
TEST_CASE("LLC: the requested switching frequency tunes the tank", "[design-magnetics][llc-frequency]") {
    const double requested = GENERATE(70e3, 247e3);
    CAPTURE(requested);
    json s = spec(400, 24, 500, requested, "fullBridge");
    auto frequency = [&] { return magnetic(call("llc", s, "ngspice"), "T1").at("inputs").at("operatingPoints").at(0)
                                      .at("excitationsPerWinding").at(0).at("frequency").get<double>(); };
    CHECK(frequency() == Approx(requested).epsilon(0.05));
    s["config"]["resonantBandMin"] = 80e3;      // a stated band keeps deciding
    s["config"]["resonantBandMax"] = 200e3;
    CHECK(frequency() == Approx(std::sqrt(80e3 * 200e3)).epsilon(0.05));
}

// With a fixed 0.2 us step (four per on-time) the bus collapsed to 291 V while the converter drew three times its current (ABT #4212).
TEST_CASE("PFC: a low-power, high-frequency design holds its bus in simulation", "[design-magnetics][pfc-time-step]") {
    json s = spec(230, 390, 245.2, 195.3e3);
    s["designRequirements"]["inputType"] = "acSinglePhase";
    s["designRequirements"]["lineFrequency"] = {{"nominal", 50}};
    const json m = magnetic(call("pfc", s, "ngspice"), "L");
    const double simulated = current(m, 0).at("rms").get<double>();
    CHECK(simulated == Approx(245.2 / 0.95 / 230).epsilon(0.05));   // power balance: P / (efficiency * line voltage)
    CHECK(m.at("analyticalCurrentRms").at(0).get<double>() == Approx(simulated).epsilon(0.05));
}

// Phase A's inductor carried the excitations of all three phases, which MKF reads as three windings.
TEST_CASE("Vienna: each phase inductor has the one excitation of its one winding", "[design-magnetics][vienna-phase]") {
    json s = spec(230, 800, 10000, 50e3);
    s["designRequirements"]["inputType"] = "acThreePhase";
    s["designRequirements"]["lineFrequency"] = {{"nominal", 50}};
    const json out = call("vienna", s, "analytical");
    for (const char* name : {"La", "Lb", "Lc"}) {
        CAPTURE(name);
        CHECK(magnetic(out, name).at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").size() == 1);
    }
}
