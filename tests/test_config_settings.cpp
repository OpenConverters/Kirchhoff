// tasInputs["config"]: a name Kirchhoff does not have and a value of the wrong type are refused; a name the chosen
// converter does not read is reported (ABT #3971). They used to be ignored without a word.
#include "Buck.hpp"
#include "ConfigSettings.hpp"
#include "KirchhoffApi.hpp"
#include "KirchhoffError.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>

using nlohmann::json;

namespace {
json spec(double vin, double vout, double power, const json& config) {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.95}, {"nominal", vin}, {"maximum", vin * 1.05}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 100e3;
    s["designRequirements"]["outputs"] =
        json::array({{{"name", "out"}, {"voltage", {{"nominal", vout}}}, {"regulation", "voltage"}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}}});
    s["config"] = config;
    return s;
}
json api_error(const std::string& result) {
    const std::string prefix = "Exception: ";
    INFO(result.substr(0, 300));
    REQUIRE(result.rfind(prefix, 0) == 0);
    return json::parse(result.substr(prefix.size())).at("error");
}
std::set<std::string> unused(const std::string& topology, const json& s) {
    const std::string result = Kirchhoff::api::unused_settings(topology, s.dump());
    INFO(result.substr(0, 300));
    REQUIRE(result.rfind("Exception:", 0) != 0);
    return json::parse(result).get<std::set<std::string>>();
}
}  // namespace

TEST_CASE("config: an unknown name is refused with its code and the closest name", "[config]") {
    const json s = spec(48, 12, 60, {{"rippelRatio", 0.3}});
    const json e = api_error(Kirchhoff::api::process_converter("buck", s.dump(), "analytical"));
    CHECK(e.at("code") == "UNKNOWN_SETTING");
    CHECK(e.at("data").at("setting") == "rippelRatio");
    CHECK(Kirchhoff::cfg::closest_setting("rippelRatio") == "rippleRatio");
    try {
        Kirchhoff::design_buck(s);
        FAIL("design_buck took an unknown setting");
    } catch (const Kirchhoff::KirchhoffError& x) {
        CHECK(x.code() == Kirchhoff::KirchhoffErrorCode::UNKNOWN_SETTING);
        CHECK(x.setting() == "rippelRatio");
    }
}

TEST_CASE("config: a value of the wrong type is refused, read or not", "[config]") {
    // rippleRatio is read by the buck, qualityFactor is not
    for (const json& config : {json{{"rippleRatio", "0.3"}}, json{{"qualityFactor", "0.3"}}, json{{"rectifier", 1}},
                               json{{"useLeakageInductance", 1}}, json{{"maximumSwitchCurrent", "9"}}, json{{"rippleRatio", nullptr}}}) {
        const json e = api_error(Kirchhoff::api::process_converter("buck", spec(48, 12, 60, config).dump(), "analytical"));
        CHECK(e.at("code") == "SETTING_WRONG_TYPE");
        CHECK(e.at("data").at("setting") == config.begin().key());
    }
}

TEST_CASE("config: a rectifier word other than diode or synchronous is refused", "[config]") {
    const json converters = {{"buck", 12.0}, {"boost", 96.0}, {"sepic", 12.0}, {"zeta", 12.0}, {"cuk", -12.0},
                             {"inverting_buck_boost", -12.0}};
    for (const auto& c : converters.items()) {
        INFO(c.key());
        const double vout = c.value().get<double>();
        CHECK(Kirchhoff::api::design_tas(c.key(), spec(48, vout, 60, {{"rectifier", "sync"}}).dump()).rfind("Exception:", 0) == 0);
        for (const char* word : {"diode", "synchronous"})
            CHECK(Kirchhoff::api::design_tas(c.key(), spec(48, vout, 60, {{"rectifier", word}}).dump()).rfind("Exception:", 0) != 0);
    }
}

TEST_CASE("config: the settings a design does not read are reported, and the design is made", "[config]") {
    // One ripple figure under both names, as Heaviside sends it to every converter.
    const json ripple = {{"rippleRatio", 0.3}, {"inductorRippleRatio", 0.3}};
    CHECK(unused("buck", spec(48, 12, 60, ripple)) == std::set<std::string>{"inductorRippleRatio"});
    CHECK(unused("flyback", spec(48, 12, 60, ripple)) == std::set<std::string>{"rippleRatio"});
    CHECK(unused("buck", spec(48, 12, 60, {{"qualityFactor", 0.4}, {"tranStopTime", 1e-3}})) == std::set<std::string>{"qualityFactor"});
    CHECK(unused("llc", spec(400, 12, 120, {{"qualityFactor", 0.4}, {"tranStopTime", 1e-3}})).empty());
    CHECK(unused("buck", spec(48, 12, 60, json::object())).empty());
    CHECK(unused("buck", spec(48, 12, 60, {{"nodeShuntRes", 1e9}, {"tranIterLimit", 50}})).empty());   // the real deck's

    const std::string result = Kirchhoff::api::process_converter("buck", spec(48, 12, 60, ripple).dump(), "analytical");
    REQUIRE(result.rfind("Exception:", 0) != 0);
    CHECK(json::parse(result).at("diagnostics").at("unusedSettings") == json::array({"inductorRippleRatio"}));
    const std::string full = Kirchhoff::api::design_tas_full("buck", spec(48, 12, 60, ripple).dump());
    REQUIRE(full.rfind("Exception:", 0) != 0);
    CHECK(json::parse(full).at("unusedSettings") == json::array({"inductorRippleRatio"}));
}

// ABT #3978: one setting chooses the insulation level with its typical values; each value can be changed.
TEST_CASE("config: insulationType gives the transformer its insulation, with changeable typical values", "[config][insulation]") {
    for (const std::string topology : {"flyback", "active_clamp_flyback"}) {
        INFO(topology);
        auto insulation = [&](const json& config, bool isolationVoltage) {
            json s = spec(48, 12, 30, config);
            if (isolationVoltage) s["designRequirements"]["isolationVoltage"] = 1500;
            const std::string out = Kirchhoff::api::design_tas(topology, s.dump());
            INFO(out.substr(0, 300));
            REQUIRE(out.rfind("Exception:", 0) != 0);
            const json tas = json::parse(out);
            for (const auto& stage : tas.at("topology").at("stages"))
                for (const auto& c : stage.at("circuit").at("components"))
                    if (c.at("name") == "T1") {
                        json ins = c.at("data").at("inputs").at("designRequirements").value("insulation", json());
                        if (ins.is_object()) ins.erase("mainSupplyVoltage");
                        return ins;
                    }
            FAIL("no T1");
            return json();
        };
        json typical = {{"insulationType", "reinforced"}, {"overvoltageCategory", "II"}, {"pollutionDegree", "PD2"},
                        {"cti", "groupII"}, {"altitude", {{"maximum", 2000.0}}}, {"standards", {"IEC 62368-1"}}};
        CHECK(insulation(json::object(), false).is_null());
        CHECK(insulation(json::object(), true) == typical);
        typical["insulationType"] = "basic";
        CHECK(insulation({{"insulationType", "basic"}}, false) == typical);
        CHECK(insulation({{"insulationType", "basic"}}, true) == typical);
        const json custom = {{"insulationType", "double"}, {"insulationOvervoltageCategory", "III"},
                             {"insulationPollutionDegree", "PD3"}, {"insulationCti", "groupIIIA"},
                             {"insulationAltitude", 4000.0}, {"insulationStandards", {"IEC 61558-1", "IEC 60664-1"}}};
        CHECK(insulation(custom, false) ==
              json{{"insulationType", "double"}, {"overvoltageCategory", "III"}, {"pollutionDegree", "PD3"}, {"cti", "groupIIIA"},
                   {"altitude", {{"maximum", 4000.0}}}, {"standards", {"IEC 61558-1", "IEC 60664-1"}}});
        for (const json& wrong : {json{{"insulationType", "simple"}}, json{{"insulationType", "basic"}, {"insulationCti", "II"}},
                                  json{{"insulationType", "basic"}, {"insulationStandards", {"UL 1577"}}}})
            CHECK(Kirchhoff::api::design_tas(topology, spec(48, 12, 30, wrong).dump()).rfind("Exception:", 0) == 0);
    }
}

// The table and the code agree: nothing reads config past cfg::find, and every listed name is read somewhere.
TEST_CASE("config: every read goes through the settings table", "[config]") {
    const std::regex direct(R"(\b(config|fcfg)\s*(\.\s*(contains|at|value|find|count|get)\s*\(|\[\s*"\w+"\s*\]\s*[^\s=]))");
    const std::regex comment(R"(//.*)");
    std::string all;
    size_t files = 0;
    for (const auto& f : std::filesystem::directory_iterator(KH_SOURCE_DIR)) {
        const std::string name = f.path().filename().string(), type = f.path().extension().string();
        if ((type != ".cpp" && type != ".hpp") || name == "ConfigSettings.hpp") continue;
        std::ifstream in(f.path());
        ++files;
        for (std::string line; std::getline(in, line);) {
            line = std::regex_replace(line, comment, "");
            INFO(name << ": " << line);
            CHECK_FALSE(std::regex_search(line, direct));
            all += line + "\n";
        }
    }
    CHECK(files > 50);
    for (const auto& s : Kirchhoff::cfg::kSettings) {
        INFO(s.name);
        CHECK(all.find('"' + std::string(s.name) + '"') != std::string::npos);
    }
}
