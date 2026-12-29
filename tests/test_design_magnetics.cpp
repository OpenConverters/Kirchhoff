// api::design_magnetics: every magnetic of a design as complete MAS Inputs, from one stated engine; the topology on every
// magnetic (ABT #1468, #2054); the current doubler of the phase-shifted bridges against its own simulation.
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "KirchhoffApi.hpp"

#include <nlohmann/json.hpp>
#include <string>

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
