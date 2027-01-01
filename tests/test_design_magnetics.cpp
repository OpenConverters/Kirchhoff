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

// The asymmetric half bridge's current doubler had no waveform model: its transformer's secondary came out reversed and both
// inductors were modelled with the whole load current (ABT #4287).
TEST_CASE("AHB current doubler: the inductors share the load and the winding delivers it", "[design-magnetics][ahb-doubler]") {
    const auto [vin, vout, power, fsw] = GENERATE(table<double, double, double, double>({{390, 12, 360, 100e3}, {400, 24, 240, 200e3}}));
    CAPTURE(vin, vout);
    const json s = spec(vin, vout, power, fsw, "currentDoubler");
    const json sim = call("ahb", s, "ngspice");
    double shared = 0.0;
    for (const char* name : {"Lout", "Lo2"}) {
        CAPTURE(name);
        const json& m = magnetic(sim, name);
        shared += current(m, 0).at("offset").get<double>();
        CHECK(m.at("analyticalCurrentRms").at(0).get<double>() == Approx(current(m, 0).at("rms").get<double>()).epsilon(0.10));
    }
    CHECK(shared == Approx(power / vout).epsilon(0.10));
    const json& t1 = magnetic(sim, "T1");
    const json& e = t1.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding");
    std::vector<double> transferred;
    for (size_t w = 0; w < 2; ++w) {
        const auto v = e.at(w).at("voltage").at("waveform").at("data").get<std::vector<double>>();
        const auto i = e.at(w).at("current").at("waveform").at("data").get<std::vector<double>>();
        REQUIRE(v.size() == i.size());
        double p = 0.0;
        for (size_t k = 0; k < v.size(); ++k) p += v[k] * i[k] / v.size();
        transferred.push_back(p);
        CHECK(t1.at("analyticalCurrentRms").at(w).get<double>() == Approx(current(t1, w).at("rms").get<double>()).epsilon(0.15));
    }
    CHECK(transferred[0] > 0.9 * power);                                   // into the primary's dot
    CHECK(transferred[1] == Approx(transferred[0]).epsilon(0.02));         // and out of the secondary's
}

// The secondary's snubber had the primary's capacitance, 400 times too much at 20 times the turns (ABT #4311).
TEST_CASE("Push-pull: a step-up design simulates with its modelled currents", "[design-magnetics][push-pull-snubber]") {
    const json t1 = magnetic(call("push_pull", spec(22, 340, 1000, 20e3), "ngspice"), "T1");
    for (size_t w = 0; w < 4; ++w) {
        CAPTURE(w);
        CHECK(current(t1, w).at("rms").get<double>() == Approx(t1.at("analyticalCurrentRms").at(w).get<double>()).epsilon(0.15));
    }
}

// 0.0068 rounded to 0.01 (ABT #4288).
TEST_CASE("SRC: a step-up turns ratio keeps its precision", "[design-magnetics][src-ratio]") {
    const json t1 = magnetic(call("src", spec(20, 350, 300, 95e3), "ngspice"), "T1");
    const double ratio = t1.at("inputs").at("designRequirements").at("turnsRatios").at(0).at("nominal").get<double>();
    CHECK(std::abs(ratio * 100.0 - std::round(ratio * 100.0)) > 1e-6);   // more than two decimals
    CHECK(current(t1, 0).at("rms").get<double>() == Approx(t1.at("analyticalCurrentRms").at(0).get<double>()).epsilon(0.10));
}

// A nominal input near the output had its far lowest input evaluated as a transition-band point and refused (ABT #4290).
TEST_CASE("FSBB: a wide input range around the output is designed", "[design-magnetics][fsbb-range]") {
    json s = spec(36, 38, 100, 200e3);
    s["designRequirements"]["inputVoltage"] = {{"minimum", 9.5}, {"nominal", 36}, {"maximum", 50}};
    const json l = magnetic(call("fsbb", s, "ngspice"), "L");
    CHECK(l.at("analyticalCurrentRms").at(0).get<double>() == Approx(current(l, 0).at("rms").get<double>()).epsilon(0.10));
}

// Two ordinary designs whose steady-state solve crawled past its iteration limit and was refused (ABT #4289).
TEST_CASE("Active-clamp flyback: the steady state is found", "[design-magnetics][acf-flyback-solve]") {
    const auto [low, vin, high, vout, power, fsw] = GENERATE(table<double, double, double, double, double, double>(
        {{190.3, 278.6, 366.9, 28, 86.39, 130.5e3}, {166.0, 200.4, 234.8, 21, 45.67, 136.8e3}}));
    CAPTURE(vin);
    json s = spec(vin, vout, power, fsw);
    s["designRequirements"]["inputVoltage"] = {{"minimum", low}, {"nominal", vin}, {"maximum", high}};
    CHECK(call("active_clamp_flyback", s, "analytical").at("magnetics").size() >= 1);
}

// The two causes of a simulated current far from the model's in light converters (ABT #4312): a Cuk snubber that burned more
// than the load, and an isolated buck-boost whose turns ratio and modelled duty left out the rectifier drops.
TEST_CASE("Cuk and isolated buck-boost: a light converter simulates with its modelled currents", "[design-magnetics][light-load]") {
    const json cuk = call("cuk", spec(5, 60, 1.2, 285e3), "ngspice");
    CHECK(current(magnetic(cuk, "L1"), 0).at("rms").get<double>() ==
          Approx(magnetic(cuk, "L1").at("analyticalCurrentRms").at(0).get<double>()).epsilon(0.10));
    json s = spec(12, 4.8, 0.375, 440e3);
    s["designRequirements"]["outputs"].push_back({{"name", "iso"}, {"voltage", {{"nominal", 15}}}, {"regulation", "voltage"}});
    s["operatingPoints"][0]["outputs"].push_back({{"name", "iso"}, {"power", 3.75}});
    const json t1 = magnetic(call("isolated_buck_boost", s, "ngspice"), "T1");
    for (size_t w = 0; w < 2; ++w) {
        CAPTURE(w);
        CHECK(current(t1, w).at("rms").get<double>() == Approx(t1.at("analyticalCurrentRms").at(w).get<double>()).epsilon(0.15));
    }
}

// A 15 V / 15 V fly-buck of 13.5 W, 348 kHz: the isolated rail's current starts near zero and swings up through the leakage,
// pushed by the body diode in the dead time. Without the rectifier in the turns ratio the rail sat 0.8 V low (ABT #4312).
TEST_CASE("Isolated buck: the rail's current swings through the leakage as simulated", "[design-magnetics][rail-swing]") {
    json s = spec(53.59, 15, 1.231, 348e3);
    s["designRequirements"]["outputs"].push_back({{"name", "iso"}, {"voltage", {{"nominal", 15}}}, {"regulation", "voltage"}});
    s["operatingPoints"][0]["outputs"].push_back({{"name", "iso"}, {"power", 12.31}});
    const json t1 = magnetic(call("isolated_buck", s, "ngspice"), "T1");
    for (size_t w = 0; w < 2; ++w) {
        CAPTURE(w);
        CHECK(current(t1, w).at("rms").get<double>() == Approx(t1.at("analyticalCurrentRms").at(w).get<double>()).epsilon(0.10));
    }
    // The stated 95 % efficiency does not raise the rails (ABT #2762).
    CHECK(current(t1, 1).at("average").get<double>() == Approx(12.31 / 15.0).epsilon(0.02));
}

// A SEPIC whose L1 current repeats within the settling tolerance while its flux still gained 1 % of the peak voltage per period.
TEST_CASE("SEPIC: the simulated inductor voltage averages to zero", "[design-magnetics][volt-second]") {
    const json s = json::parse(R"({"designRequirements": {"efficiency": 0.95, "inputType": "dc", "inputVoltage": {"maximum": 48.02, "minimum": 36.82, "nominal": 42.42}, "outputs": [{"name": "out", "regulation": "voltage", "voltage": {"nominal": 24.0}}], "switchingFrequency": {"nominal": 261600.0}}, "operatingPoints": [{"ambientTemperature": 69.3, "inputVoltage": 42.42, "name": "nominal input, full load", "outputs": [{"name": "out", "power": 3.567}]}]})");
    const json l1 = magnetic(call("sepic", s, "ngspice"), "L1");
    const json v = l1.at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").at(0).at("voltage").at("processed");
    CHECK(std::abs(v.at("average").get<double>()) < 0.005 * v.at("peak").get<double>());
}

// Only the flyback and the active clamp flyback read it: every other converter dropped the stated isolation without a word.
TEST_CASE("Every isolated converter passes the stated isolation on to its transformer", "[design-magnetics][insulation]") {
    struct Case { const char* topology; double lowest, nominal, highest, output, power; };
    const std::vector<Case> cases = {
        {"acf", 36, 48, 60, 12, 100}, {"ahb", 370, 390, 410, 12, 360}, {"cllc", 380, 400, 420, 400, 3000},
        {"clllc", 380, 400, 420, 400, 3000}, {"dab", 380, 400, 420, 48, 1000}, {"forward", 36, 48, 60, 12, 100},
        {"half_bridge", 380, 400, 420, 12, 300}, {"full_bridge", 380, 400, 420, 48, 1000}, {"lcc", 380, 400, 420, 48, 500},
        {"llc", 380, 400, 420, 48, 500}, {"psfb", 380, 400, 420, 48, 1000}, {"pshb", 380, 400, 420, 48, 1000},
        {"push_pull", 36, 48, 60, 12, 100}, {"src", 380, 400, 420, 48, 500}, {"two_switch_forward", 380, 400, 420, 12, 200},
        {"weinberg", 42, 48, 54, 48, 200}, {"flyback", 36, 48, 60, 12, 30}, {"active_clamp_flyback", 300, 325, 350, 20, 60},
        {"isolated_buck", 36, 48, 60, 12, 10}, {"isolated_buck_boost", 18, 24, 30, 12, 10}};
    for (const auto& c : cases) {
        INFO(c.topology);
        json spec;
        spec["designRequirements"] = {{"efficiency", 0.95}, {"inputType", "dc"}, {"switchingFrequency", {{"nominal", 100e3}}},
            {"inputVoltage", {{"minimum", c.lowest}, {"nominal", c.nominal}, {"maximum", c.highest}}}};
        json required = json::array(), delivered = json::array();
        const std::string name = c.topology;
        if (name == "isolated_buck" || name == "isolated_buck_boost") {   // the regulated primary rail comes first
            required.push_back({{"name", "primary"}, {"voltage", {{"nominal", 12.0}}}, {"regulation", "voltage"}});
            delivered.push_back({{"name", "primary"}, {"power", 5.0}});
        }
        required.push_back({{"name", "out"}, {"voltage", {{"nominal", c.output}}}, {"regulation", "voltage"}});
        delivered.push_back({{"name", "out"}, {"power", c.power}});
        spec["designRequirements"]["outputs"] = required;
        spec["operatingPoints"] = json::array({{{"name", "full load"}, {"inputVoltage", c.nominal}, {"ambientTemperature", 25.0},
                                                {"outputs", delivered}}});
        const auto requirements = [&](const json& s) {
            const std::string answer = Kirchhoff::api::design_magnetic_inputs(c.topology, s.dump());
            INFO(answer.substr(0, 300));
            REQUIRE(answer.rfind("Exception", 0) != 0);
            return json::parse(answer).at("designRequirements"); };
        CHECK_FALSE(requirements(spec).contains("insulation"));
        json stated = spec;
        stated["designRequirements"]["isolationVoltage"] = 3000.0;
        const json reinforced = requirements(stated);
        REQUIRE(reinforced.contains("insulation"));
        CHECK(reinforced.at("insulation").at("insulationType") == "reinforced");
        CHECK(reinforced.at("insulation").at("mainSupplyVoltage").at("nominal").get<double>() > 0.0);
        json basic = spec;
        basic["config"]["insulationType"] = "basic";
        const json simple = requirements(basic);
        REQUIRE(simple.contains("insulation"));
        CHECK(simple.at("insulation").at("insulationType") == "basic");
        stated["designRequirements"]["isolationVoltage"] = -1.0;
        CHECK(Kirchhoff::api::design_magnetic_inputs(c.topology, stated.dump()).rfind("Exception", 0) == 0);
    }
}

// A phase-shifted bridge started without current kept the direct current of its first pulse in the transformer for the
// whole run, and the two inductors of its current doubler shared 87 A as 47.3 A and 39.6 A.
TEST_CASE("phase-shifted full bridge: the inductors of a current doubler share the load", "[design-magnetics][start-current]") {
    const json s = json::parse(R"SPEC({"config": {"rectifierType": "currentDoubler"}, "designRequirements": {"efficiency": 0.95, "inputType": "dc", "inputVoltage": {"maximum": 418.6, "minimum": 255.6, "nominal": 337.1}, "isolationVoltage": 3500, "outputs": [{"name": "out", "regulation": "voltage", "voltage": {"nominal": 14}}], "switchingFrequency": {"nominal": 122000.0}}, "operatingPoints": [{"ambientTemperature": 60.0, "inputVoltage": 337.1, "name": "nominal input, full load", "outputs": [{"name": "out", "power": 1220.0}]}]})SPEC");
    const json out = call("psfb", s, "ngspice");
    const double first = current(magnetic(out, "Lout"), 0).at("offset").get<double>();
    const double second = current(magnetic(out, "Lo2"), 0).at("offset").get<double>();
    CHECK(first == Approx(second).epsilon(0.04));
}

// While the bridge freewheels, a high output current keeps the transformer's current up: the diodes' resistance as the
// primary sees it falls with that current. Benchmark design psfb-001: 225 A, 15:1. A fixed 5 mOhm per diode gave
// 11.7 A against 13.1 A simulated (ABT #4386).
TEST_CASE("phase-shifted full bridge: the freewheel current of a high-current output", "[design-magnetics][freewheel-current]") {
    const json s = json::parse(R"SPEC({"config": {"rectifierType": "fullBridge"}, "designRequirements": {"efficiency": 0.95, "inputType": "dc", "inputVoltage": {"maximum": 641.6, "minimum": 375.0, "nominal": 508.3}, "isolationVoltage": 3500, "outputs": [{"name": "out", "regulation": "voltage", "voltage": {"nominal": 14}}], "switchingFrequency": {"nominal": 118900.0}}, "operatingPoints": [{"ambientTemperature": 53.63, "inputVoltage": 508.3, "name": "nominal input, full load", "outputs": [{"name": "out", "power": 3151.0}]}]})SPEC");
    const json out = call("psfb", s, "ngspice");
    const json& t1 = magnetic(out, "T1");
    for (size_t w = 0; w < 2; ++w)
        CHECK(t1.at("analyticalCurrentRms").at(w).get<double>() == Approx(current(t1, w).at("rms").get<double>()).epsilon(0.05));
}

// A few volts in and tens of amperes: the switch asked for has well under 1 mOhm. Simulated with 10 mOhm, it took a fifth of
// the input, and the inductor carried 46.4 A instead of 55.4 A. Benchmark design boost-002 (ABT #4387) at an
// efficiency of 1, which adds no margin to the model's input current.
TEST_CASE("low-voltage boost: the switch is simulated with the resistance asked of it", "[design-magnetics][switch-resistance]") {
    const json s = json::parse(R"SPEC({"designRequirements": {"efficiency": 1.0, "inputType": "dc", "inputVoltage": {"maximum": 2.704, "minimum": 2.022, "nominal": 2.363}, "outputs": [{"name": "out", "regulation": "voltage", "voltage": {"nominal": 8.0}}], "switchingFrequency": {"nominal": 265300.0}}, "operatingPoints": [{"ambientTemperature": 43.84, "inputVoltage": 2.363, "name": "nominal input, full load", "outputs": [{"name": "out", "power": 117.5}]}]})SPEC");
    const json out = call("boost", s, "ngspice");
    const json& l1 = magnetic(out, "L1");
    CHECK(l1.at("analyticalCurrentRms").at(0).get<double>() == Approx(current(l1, 0).at("rms").get<double>()).epsilon(0.05));
}
