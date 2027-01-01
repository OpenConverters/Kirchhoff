// One design for the whole input-voltage range (ABT #2160). The web designs a converter once over
// designRequirements.inputVoltage {minimum, nominal, maximum} and then evaluates THAT converter at every input
// voltage the user entered (operatingPoints[0].inputVoltage). Every part, and every rating the parts are sourced
// with, must therefore be the same at each of those voltages:
//   - parts the design sizes are sized at the range's worst corner (output inductor ripple at Vin_max, SRC turns
//     ratio at Vin_min, ...), never at the operating point;
//   - parts the web pins back from the design call (config.outputInductance, config.outputCapacitance, ...) are
//     honoured, and a malformed pin throws;
//   - semiconductor / capacitor / resistor ratings are the worst case over the range (api layer).
// Checked through the api layer every caller uses (process_converter), and on the typed designs where the value
// is a single field.
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>
#include "KirchhoffApi.hpp"
#include "Acf.hpp"
#include "Forward.hpp"
#include "TwoSwitchForward.hpp"
#include "Pfc.hpp"
#include "Src.hpp"
#include "Clllc.hpp"
#include "Fsbb.hpp"
#include "KirchhoffError.hpp"
#include "DimensionJson.hpp"
#include "ConverterAnalytical.hpp"
#include "Cllc.hpp"
#include "Fidelity.hpp"
#include "NgspiceRunner.hpp"
#include "TasAssembler.hpp"
#include "KirchhoffConfig.hpp"

using json = nlohmann::json;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {

json ranged_spec(double vmin, double vnom, double vmax, double vop, const std::vector<std::pair<double, double>>& outs,
                 double fsw, double efficiency) {
    json s;
    json& dr = s["designRequirements"];
    dr["inputVoltage"] = {{"minimum", vmin}, {"nominal", vnom}, {"maximum", vmax}};
    dr["switchingFrequency"]["nominal"] = fsw;
    dr["efficiency"] = efficiency;
    json op;
    op["name"] = "op";
    op["inputVoltage"] = vop;
    op["ambientTemperature"] = 25.0;
    for (size_t i = 0; i < outs.size(); ++i) {
        json o;
        o["name"] = "out" + std::to_string(i);
        o["voltage"]["nominal"] = outs[i].first;
        o["power"]["nominal"] = outs[i].first * outs[i].second;
        dr["outputs"].push_back(o);
        json oo;
        oo["name"] = o["name"];
        oo["voltage"] = outs[i].first;
        oo["power"] = outs[i].first * outs[i].second;
        op["outputs"].push_back(oo);
    }
    s["operatingPoints"] = json::array({op});
    return s;
}

json at_input_voltage(json spec, double vin) {
    spec["operatingPoints"][0]["inputVoltage"] = vin;
    return spec;
}

json run(const std::string& topology, const json& spec) {
    const std::string r = Kirchhoff::api::process_converter(topology, spec.dump(), "analytical");
    INFO(r.substr(0, 400));
    REQUIRE(r.rfind("Exception", 0) != 0);
    return json::parse(r);
}

std::string run_error(const std::string& topology, const json& spec) {
    const std::string r = Kirchhoff::api::process_converter(topology, spec.dump(), "analytical");
    REQUIRE(r.rfind("Exception", 0) == 0);
    return r;
}

// Every part value the design reports (magnetics, capacitors, extra inductors).
std::map<std::string, json> part_values(const json& result) {
    std::map<std::string, json> m;
    const json& d = result.at("diagnostics");
    for (const auto& x : d.value("magnetics", json::array())) {
        m["magnetic " + x.at("name").get<std::string>() + " L"] = x.at("magnetizingInductance");
        m["magnetic " + x.at("name").get<std::string>() + " n"] = x.value("turnsRatios", json::array());
    }
    for (const auto& x : d.value("capacitors", json::array()))
        m["capacitor " + x.at("name").get<std::string>()] = x;
    if (d.contains("computed") && d.at("computed").contains("extraInductors"))
        for (const auto& x : d.at("computed").at("extraInductors"))
            m["inductor " + x.at("name").get<std::string>()] = x.at("inductance");
    return m;
}

// What every non-magnetic TAS component is sourced with: its designRequirements (values AND ratings).
std::map<std::string, json> sourcing(const json& result) {
    std::map<std::string, json> m;
    for (const auto& st : result.at("tas").at("topology").at("stages"))
        for (const auto& c : st.at("circuit").value("components", json::array())) {
            const json& data = c.at("data");
            if (data.contains("magnetic") || !data.contains("inputs")) continue;
            if (!data.at("inputs").contains("designRequirements")) continue;
            m[st.at("name").get<std::string>() + "/" + c.at("name").get<std::string>()] =
                data.at("inputs").at("designRequirements");
        }
    return m;
}

// `operatingFrequencyKey`: a frequency-regulated converter's controller is seeded with the frequency the bridge runs
// at, which moves with the input voltage by design; that one entry is compared without its switchingFrequency.
void require_same_design(const json& a, const json& b, const std::string& operatingFrequencyKey = "") {
    const auto pa = part_values(a), pb = part_values(b);
    REQUIRE_FALSE(pa.empty());
    REQUIRE(pa.size() == pb.size());
    for (const auto& [k, v] : pa) {
        INFO(k << ": " << v.dump() << " vs " << (pb.count(k) ? pb.at(k).dump() : std::string("missing")));
        REQUIRE(pb.count(k) == 1);
        CHECK(pb.at(k) == v);
    }
    const auto sa = sourcing(a), sb = sourcing(b);
    REQUIRE_FALSE(sa.empty());
    REQUIRE(sa.size() == sb.size());
    for (const auto& [k, v] : sa) {
        INFO(k << ": " << v.dump() << " vs " << (sb.count(k) ? sb.at(k).dump() : std::string("missing")));
        REQUIRE(sb.count(k) == 1);
        if (k == operatingFrequencyKey) {
            json x = v, y = sb.at(k);
            REQUIRE(x.contains("switchingFrequency"));
            x.erase("switchingFrequency");
            y.erase("switchingFrequency");
            CHECK(x == y);
            continue;
        }
        CHECK(sb.at(k) == v);
    }
}

// The customer's active clamp forward: 24-125 V in, 13 V / 24 A out, n = 1, Lm = 50 uH, 140 kHz, Vd = 0.7 V,
// efficiency 92 %.
json customer_acf(double vop) {
    json s = ranged_spec(24.0, 74.5, 125.0, vop, {{13.0, 24.0}}, 140e3, 0.92);
    s["designRequirements"]["magnetizingInductance"]["nominal"] = 50e-6;
    s["designRequirements"]["turnsRatios"] = json::array({{{"nominal", 1.0}}});
    s["config"]["diodeVoltageDrop"] = 0.7;
    return s;
}

}  // namespace

TEST_CASE("Customer ACF: the same parts and ratings at 24 V and at 125 V", "[input-range][acf]") {
    const json at24 = run("acf", customer_acf(24.0));
    const json at125 = run("acf", customer_acf(125.0));
    require_same_design(at24, at125);
    // The evaluations really are at two different input voltages (the waveforms differ).
    CHECK(at24.at("diagnostics").at("dutyCycle").get<double>() > at125.at("diagnostics").at("dutyCycle").get<double>());
}

TEST_CASE("Customer ACF: the web's design pins reproduce the design call at every input voltage",
          "[input-range][acf]") {
    const json design = run("acf", customer_acf(74.5));
    double lout = 0.0;
    for (const auto& x : design.at("diagnostics").at("computed").at("extraInductors"))
        if (x.at("name") == "Lout") lout = x.at("inductance").get<double>();
    REQUIRE(lout > 0.0);
    for (const double vin : {24.0, 125.0}) {
        json s = customer_acf(vin);
        s["config"]["outputInductance"] = lout;
        INFO("evaluated at " << vin << " V");
        require_same_design(design, run("acf", s));
    }
}

TEST_CASE("Forward-family output inductor: Lout = Vout(1-D)/(fs * rippleRatio * Iout), D at Vin_max",
          "[input-range][lout]") {
    // The ripple ratio is relative to the output current (the same convention forward_timing's DCM test uses),
    // and the ripple's worst corner is the highest input, where the duty is smallest.
    const double vo = 13.0, io = 24.0, fs = 140e3, ripple = 0.4, vinMax = 125.0;
    for (const double vop : {24.0, 74.5, 125.0}) {
        INFO("operating point " << vop << " V");
        const json s = customer_acf(vop);
        {
            const auto d = Kirchhoff::design_acf(s);
            const double D = (vo + d.diodeDrop) * d.turnsRatio / vinMax;
            CHECK_THAT(d.outputInductance, WithinRel(vo * (1.0 - D) / (fs * ripple * io), 1e-12));
        }
        {
            const auto d = Kirchhoff::design_forward(s);
            const double D = d.turnsRatio * (vo + d.diodeDrop) / vinMax;
            CHECK_THAT(d.outputInductance, WithinRel(vo * (1.0 - D) / (fs * ripple * io), 1e-12));
        }
        {
            json s2 = s;   // the two-switch forward cannot reach 13 V at 24 V with n = 1: let it size n itself
            s2["designRequirements"].erase("turnsRatios");
            const auto d = Kirchhoff::design_two_switch_forward(s2);
            const double D = d.turnsRatio * (vo + d.diodeDrop) / vinMax;
            CHECK_THAT(d.outputInductance, WithinRel(vo * (1.0 - D) / (fs * ripple * io), 1e-12));
        }
    }
}

TEST_CASE("SRC: the turns ratio is sized at the lowest input of the range", "[input-range][src]") {
    const json base = ranged_spec(36.0, 48.0, 72.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
    // A spec whose only input voltage is the range minimum: its turns ratio is the one sized at Vin_min.
    json atMin = ranged_spec(36.0, 36.0, 36.0, 36.0, {{12.0, 5.0}}, 100e3, 0.9);
    const auto dMin = Kirchhoff::design_src(atMin);
    for (const double vop : {36.0, 48.0, 72.0}) {
        INFO("operating point " << vop << " V");
        const auto d = Kirchhoff::design_src(at_input_voltage(base, vop));
        CHECK(d.turnsRatio == dMin.turnsRatio);
        CHECK(d.resonantInductance == dMin.resonantInductance);
        CHECK(d.resonantCapacitance == dMin.resonantCapacitance);
    }
    // Sized at the nominal (48 V) the ratio would be a third larger: the test separates the two.
    json atNom = ranged_spec(48.0, 48.0, 48.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
    CHECK(Kirchhoff::design_src(atNom).turnsRatio > dMin.turnsRatio * 1.2);
}

TEST_CASE("SRC: frequency regulation delivers the output at every input of the range with the same parts",
          "[input-range][src][regulation]") {
    // 36-72 V -> 12 V / 5 A. The turns ratio is sized at 36 V (the tank only steps down from its unity peak), so
    // above 36 V the bridge runs above resonance, where the series tank's exact steady-state gain (state plane,
    // ABT #2173) falls to Vin_min/Vin.
    const double vinMin = 36.0, vo = 12.0, eta = 0.9, k = 0.5;
    const json base = ranged_spec(vinMin, 48.0, 72.0, vinMin, {{vo, 5.0}}, 100e3, eta);
    std::map<double, Kirchhoff::SrcDesign> d;
    std::map<double, json> r;
    for (const double vop : {36.0, 54.0, 72.0}) {
        d[vop] = Kirchhoff::design_src(at_input_voltage(base, vop));
        r[vop] = run("src", at_input_voltage(base, vop));
    }
    // One converter: identical parts and sourcing at both ends of the range.
    require_same_design(r.at(36.0), r.at(72.0), "control/U1");
    for (const double vop : {54.0, 72.0}) {
        CHECK(d.at(vop).turnsRatio == d.at(36.0).turnsRatio);
        CHECK(d.at(vop).resonantInductance == d.at(36.0).resonantInductance);
        CHECK(d.at(vop).resonantCapacitance == d.at(36.0).resonantCapacitance);
    }
    // The tank is solved through the converter's circuit (Lm, leakage, split caps, diode drop — ABT #2179), driven
    // at the bridge amplitude k·Vin; the stated efficiency is margin in the ratio and the current (ABT #2762).
    auto network = [&](const Kirchhoff::SrcDesign& dd, double vop) {
        return Kirchhoff::analytical::src_tank_network(Kirchhoff::src_tank_circuit(dd), dd.resonantInductance,
                                                       dd.resonantCapacitance, k * vop, {dd.turnsRatio});
    };
    // Alf 2026-10-31: Vin_min also runs at the frequency that delivers Vo (ABT #2171). The tank resonates at the
    // 100 kHz design frequency, and at 36 V the bridge runs just above it, at the gain n·(Vo+Vd)/(k·Vin_min) — the
    // efficiency the ratio carries (to its 0.01 rounding).
    {
        const double n36 = d.at(36.0).turnsRatio, Vd36 = d.at(36.0).outputs.at(0).diodeDrop;
        const auto& d36 = d.at(36.0);
        const double R0 = std::sqrt(d36.resonantInductance / d36.resonantCapacitance);
        CHECK(d36.switchingFrequency > 100e3);
        CHECK_THAT(d36.switchingFrequency,
                   WithinRel(Kirchhoff::analytical::src_exact_frequency_ratio(d36.tankGain, R0 / (n36 * n36 * d36.loadResistance),
                                                                                network(d36, vinMin)) *
                                 100e3, 1e-9));
        CHECK_THAT(d.at(36.0).tankGain, WithinRel(n36 * (vo + Vd36) / (k * vinMin), 1e-12));
        CHECK(d.at(36.0).tankGain < 1.0);
    }
    CHECK_THAT(1.0 / (2.0 * M_PI * std::sqrt(d.at(36.0).resonantInductance * d.at(36.0).resonantCapacitance)),
               WithinRel(100e3, 1e-12));
    // The operating frequency rises with the input voltage; the TAS, its stimulus and the diagnostics carry it.
    CHECK(d.at(54.0).switchingFrequency > d.at(36.0).switchingFrequency * 1.05);
    CHECK(d.at(72.0).switchingFrequency > d.at(54.0).switchingFrequency * 1.05);
    for (const double vop : {36.0, 54.0, 72.0}) {
        INFO("operating point " << vop << " V");
        const json& res = r.at(vop);
        CHECK(res.at("diagnostics").at("switchingFrequency").get<double>() == d.at(vop).switchingFrequency);
        CHECK(PEAS::resolve_dimensional_values(
                  res.at("tas").at("inputs").at("designRequirements").at("switchingFrequency")) ==
              d.at(vop).switchingFrequency);
        CHECK(PEAS::resolve_dimensional_values(sourcing(res).at("control/U1").at("switchingFrequency")) ==
              d.at(vop).switchingFrequency);
        const json stimuli = res.at("tas").at("simulation").at("stimulus");
        REQUIRE(stimuli.size() == 2);
        for (const auto& st : stimuli)
            CHECK(st.at("waveform").at("frequency").get<double>() == d.at(vop).switchingFrequency);
        // The output reaches its target at every input: the series tank's exact gain at the operating frequency into
        // the reflected load (the rectifier's DC resistance referred to the primary, n²·R) delivers exactly the 12 V
        // target, n·(Vo+Vd) = M·k·Vin. Alf 2026-10-31: Vin_min also runs at the frequency that delivers Vo (ABT
        // #2171) — before, 36 V ran at resonance and every input delivered that point's headroom.
        const auto& dd = d.at(vop);
        const double n = dd.turnsRatio, Vd = dd.outputs.at(0).diodeDrop;
        const double R0 = std::sqrt(dd.resonantInductance / dd.resonantCapacitance);
        const double f0 = 1.0 / (2.0 * M_PI * std::sqrt(dd.resonantInductance * dd.resonantCapacitance));
        const auto tank = Kirchhoff::analytical::src_exact_tank(dd.switchingFrequency / f0,
                                                                R0 / (n * n * dd.loadResistance), network(dd, vop));
        const double M = tank.gain;
        const double delivered = M * k * vop / n - Vd;
        CHECK_THAT(M, WithinRel(n * (vo + Vd) / (k * vop), 1e-9));
        CHECK_THAT(delivered, WithinRel(vo, 1e-9));
        CHECK(dd.outputVoltage == vo);
        // Regulated, the primary carries the same rectified (load) current at every input (unregulated at resonance it
        // doubled from 36 V to 72 V: 6.07 A -> 12.15 A rms); its rms is the exact tank current's, a sine at 36 V and
        // two arcs per half period above resonance. 1 %: the 256-sample waveform.
        CHECK_THAT(res.at("diagnostics").at("primaryRmsCurrent").get<double>(),
                   WithinRel(tank.currentRms() * k * vop / R0 / eta, 0.01));
        // Alf 2026-10-31: Vin_min also runs at the frequency that delivers Vo (ABT #2171): 36 V now runs above
        // resonance too (two arcs, not a sine), and the rms rises with the frequency, 5.35 / 5.51 / 5.54 A at
        // 36 / 54 / 72 V (it was 6.07 / 6.17 / 6.27 A with 36 V at resonance delivering a 1.08 headroom).
        CHECK_THAT(res.at("diagnostics").at("primaryRmsCurrent").get<double>(),
                   WithinRel(r.at(36.0).at("diagnostics").at("primaryRmsCurrent").get<double>(), 0.04));
    }
    // Below the range minimum the margin of the ratio (stated efficiency 0.9) still carries the output down to
    // 32 V, about 36 V * 0.9, at the tank's resonance and with the same ratio (refused until ABT #2762; 30 V while the
    // ratio also carried a fixed 1.08 headroom, ABT #4397).
    {
        const auto below = Kirchhoff::design_src(at_input_voltage(base, 32.0));
        CHECK(below.turnsRatio == d.at(36.0).turnsRatio);
        CHECK(below.switchingFrequency >= 100e3);
        CHECK_THAT(below.switchingFrequency, WithinRel(100e3, 0.02));
        CHECK_THAT(below.outputVoltage, WithinRel(vo, 1e-6));
    }
    // Further down no frequency delivers the output: refused, naming the input and the range (Alf 2026-12-30).
    {
        const std::string e = run_error("src", at_input_voltage(base, 25.0));
        CHECK_THAT(e, ContainsSubstring("at the input voltage 25 V"));
        CHECK_THAT(e, ContainsSubstring("range minimum 36 V"));
    }
    // A switching band whose maximum lies below the frequency 72 V needs is refused, with the output it reaches.
    {
        json banded = at_input_voltage(base, 72.0);
        banded["config"]["maxSwitchingFrequency"] = 200e3;
        const std::string e = run_error("src", banded);
        CHECK_THAT(e, ContainsSubstring("at the input voltage 72 V"));
        CHECK_THAT(e, ContainsSubstring("above the switching band maximum 200000 Hz"));
    }
}

TEST_CASE("SRC: a pinned tank whose resonance lies a few ppm above the design frequency runs above its own resonance",
          "[input-range][src][regulation]") {
    // 50 uH / 50.66 nF resonate at 100000.58 Hz: within design_src's 1 % acceptance of the 100 kHz design frequency,
    // but 5.8 ppm above it, which analytical_src refuses as below-resonance. Single- and multi-output.
    for (const auto& outs : {std::vector<std::pair<double, double>>{{48.0, 500.0 / 48.0}},
                             std::vector<std::pair<double, double>>{{48.0, 500.0 / 48.0}, {12.0, 50.0 / 12.0}}}) {
        json s = ranged_spec(300.0, 300.0, 300.0, 300.0, outs, 100e3, 0.9);
        s["designRequirements"]["desiredResonantInductance"] = 5e-5;
        s["designRequirements"]["desiredResonantCapacitance"] = 5.066e-8;
        const auto d = Kirchhoff::design_src(s);
        const double ftank = 1.0 / (2.0 * M_PI * std::sqrt(5e-5 * 5.066e-8));
        CHECK(d.resonantInductance == 5e-5);
        CHECK(d.resonantCapacitance == 5.066e-8);
        // Alf 2026-10-31: Vin_min also runs at the frequency that delivers Vo (ABT #2171): the bridge runs above the
        // tank's OWN resonance (the gain solve starts from the pinned Lr·Cr, never from the 100 kHz design frequency),
        // so the pinned tank is not refused as below-resonance; before, it ran exactly at ftank.
        CHECK(d.switchingFrequency > ftank);
        CHECK(d.tankGain < 1.0);
        const json res = run("src", s);
        CHECK(res.at("diagnostics").at("switchingFrequency").get<double>() == d.switchingFrequency);
    }
}

TEST_CASE("PFC: designed at the nominal line, run at the operating point's line voltage", "[input-range][pfc]") {
    json s;
    json& dr = s["designRequirements"];
    dr["efficiency"] = 0.95;
    dr["inputType"] = "acSinglePhase";
    dr["inputVoltage"] = {{"minimum", 90.0}, {"nominal", 230.0}, {"maximum", 265.0}};
    dr["lineFrequency"]["nominal"] = 50.0;
    dr["switchingFrequency"]["nominal"] = 65e3;
    dr["outputs"] = json::array({{{"name", "out"}, {"regulation", "voltage"}, {"voltage", {{"nominal", 400.0}}}}});
    s["operatingPoints"] = json::array(
        {{{"name", "op"}, {"inputVoltage", 230.0}, {"ambientTemperature", 25.0},
          {"outputs", json::array({{{"name", "out"}, {"power", 300.0}}})}}});
    const auto nominal = Kirchhoff::design_pfc(s);
    const auto lowLine = Kirchhoff::design_pfc(at_input_voltage(s, 115.0));
    CHECK(lowLine.inputVoltageRms == 115.0);
    CHECK(lowLine.designInputVoltageRms == 230.0);
    CHECK(lowLine.boostInductance == nominal.boostInductance);
    CHECK(lowLine.outputCapacitance == nominal.outputCapacitance);
    // The current reference follows the operating line: half the line voltage, twice the emulated conductance.
    CHECK_THAT(lowLine.referenceGain, WithinRel(4.0 * nominal.referenceGain, 1e-12));
    // Through the api: the same inductor, and the line current of the lower line.
    const json r230 = run("pfc", s), r115 = run("pfc", at_input_voltage(s, 115.0));
    CHECK(part_values(r230) == part_values(r115));
    CHECK(r115.at("diagnostics").at("primaryRmsCurrent").get<double>() >
          1.8 * r230.at("diagnostics").at("primaryRmsCurrent").get<double>());
    // A boost PFC cannot run with the line peak above its output: refused at the operating point.
    CHECK_THAT(run_error("pfc", at_input_voltage(s, 290.0)), ContainsSubstring("at the operating line voltage"));
}

TEST_CASE("Design pins: honoured, and a malformed pin throws", "[input-range][pins]") {
    SECTION("config.outputCapacitance (flyback)") {
        json s = ranged_spec(36.0, 48.0, 72.0, 72.0, {{12.0, 2.0}}, 100e3, 0.9);
        s["config"]["outputCapacitance"] = 123e-6;
        bool found = false;
        const json r = run("flyback", s);
        for (const auto& c : r.at("diagnostics").at("capacitors"))
            if (c.at("name") == "Cout") { found = true; CHECK(c.at("capacitance").get<double>() == 123e-6); }
        CHECK(found);
        s["config"]["outputCapacitance"] = "123u";
        CHECK_THAT(run_error("flyback", s), ContainsSubstring("config.outputCapacitance must be a number"));
        s["config"]["outputCapacitance"] = json::array({1e-4, 1e-4});
        CHECK_THAT(run_error("flyback", s), ContainsSubstring("has 2 values but the design has 1 outputs"));
    }
    SECTION("the design's own values, stated back, keep the parts when only the efficiency changes (SEPIC, Weinberg)") {
        // The web sizes with the efficiency typed and simulates that design without it (ABT #2762).
        for (const std::string topology : {"sepic", "weinberg"}) {
            json s = ranged_spec(20.0, 25.0, 30.0, 25.0, {{48.0, 2.0}}, 200e3, 0.85);
            const auto part = [&](const json& r, const char* list, const char* name, const char* field) {
                for (const auto& c : r.at("diagnostics").at(list))
                    if (c.at("name") == name) return c.at(field).get<double>();
                throw std::runtime_error(std::string("no ") + name);
            };
            const json sized = run(topology, s);
            const double cout = part(sized, "capacitors", "Cout", "capacitance");
            s["designRequirements"]["efficiency"] = 1.0;
            s["config"]["outputCapacitance"] = cout;
            if (topology == "weinberg") {
                const double l1 = part(sized, "magnetics", "L1", "magnetizingInductance");
                CHECK(std::abs(part(run(topology, s), "magnetics", "L1", "magnetizingInductance") / l1 - 1.0) > 0.1);
                s["config"]["inputInductance"] = l1;
                CHECK(part(run(topology, s), "magnetics", "L1", "magnetizingInductance") == l1);
            }
            CHECK(part(run(topology, s), "capacitors", "Cout", "capacitance") == cout);
        }
    }
    SECTION("config.outputInductance (forward family)") {
        json s = customer_acf(74.5);
        s["config"]["outputInductance"] = -5e-6;
        CHECK_THAT(run_error("acf", s), ContainsSubstring("config.outputInductance must be a positive, finite value"));
        s["config"]["outputInductance"] = 0.0;
        CHECK_THAT(run_error("forward", s), ContainsSubstring("config.outputInductance must be a positive, finite value"));
    }
    SECTION("config.inductanceL2 / config.couplingCapacitance (SEPIC, Cuk, Zeta)") {
        json s = ranged_spec(9.0, 12.0, 15.0, 12.0, {{12.0, 1.0}}, 100e3, 0.9);
        s["config"]["inductanceL2"] = -1.0;
        CHECK_THAT(run_error("sepic", s), ContainsSubstring("config.inductanceL2"));
        s["config"].erase("inductanceL2");
        s["config"]["couplingCapacitance"] = "big";
        CHECK_THAT(run_error("cuk", s), ContainsSubstring("config.couplingCapacitance"));
        CHECK_THAT(run_error("zeta", s), ContainsSubstring("config.couplingCapacitance"));
    }
    SECTION("config.snubberCap (energy-budget snubbers)") {
        json s = ranged_spec(36.0, 48.0, 72.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
        s["config"]["snubberCap"] = 0.0;
        CHECK_THAT(run_error("push_pull", s), ContainsSubstring("config.snubberCap must be a positive, finite"));
        s["config"]["snubberCap"] = 1e-9;
        const json r = run("push_pull", s);
        int snubbers = 0;
        for (const auto& c : r.at("diagnostics").at("capacitors"))
            if (c.at("name").get<std::string>().rfind("Csn", 0) == 0) {
                ++snubbers;
                CHECK(c.at("capacitance").get<double>() == 1e-9);
            }
        CHECK(snubbers > 0);
    }
}

TEST_CASE("Sourcing ratings are the worst case over the input range", "[input-range][ratings]") {
    // Without pins, every topology whose parts are sized from the range gives one part list; the ratings follow
    // the worst corner even where the operating point is the mildest one.
    for (const std::string topology : {"flyback", "forward", "boost", "push_pull", "full_bridge"}) {
        INFO(topology);
        const bool boostClass = topology == "boost";
        const json s = boostClass ? ranged_spec(9.0, 12.0, 15.0, 12.0, {{24.0, 1.0}}, 100e3, 0.9)
                                  : ranged_spec(36.0, 48.0, 72.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
        const json lo = run(topology, at_input_voltage(s, boostClass ? 9.0 : 36.0));
        const json hi = run(topology, at_input_voltage(s, boostClass ? 15.0 : 72.0));
        const auto a = sourcing(lo), b = sourcing(hi);
        REQUIRE(a.size() == b.size());
        for (const auto& [k, v] : a) {
            INFO(k << ": " << v.dump() << " vs " << b.at(k).dump());
            CHECK(b.at(k) == v);
        }
    }
    // A spec without a range is rated at its one input voltage (the corners are that voltage).
    const json single = ranged_spec(48.0, 48.0, 48.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
    const json ranged = ranged_spec(36.0, 48.0, 72.0, 48.0, {{12.0, 5.0}}, 100e3, 0.9);
    const auto a = sourcing(run("flyback", single)), b = sourcing(run("flyback", ranged));
    bool higher = false;
    for (const auto& [k, v] : b)
        if (v.contains("ratedDrainSourceVoltage") &&
            v.at("ratedDrainSourceVoltage").get<double>() > a.at(k).at("ratedDrainSourceVoltage").get<double>())
            higher = true;
    CHECK(higher);   // the 72 V corner rates the switch above what 48 V alone would
}

TEST_CASE("Forward family: the duty-sized turns ratio runs at the range minimum", "[input-range][forward]") {
    // 43.2-52.8 V -> 12 V / 5 A. n = η·Vin_min·0.5/(Vout+Vd) rounded to 2 dp can round UP, putting D(Vin_min) just
    // past the 0.5 reset limit; capped only at the operating point (or the range nominal) the design then could not
    // run at its own range minimum and refused to be rated over the range. The cap is at Vin_min.
    const json s = ranged_spec(43.2, 48.0, 52.8, 48.0, {{12.0, 5.0}}, 100e3, 1.0);
    {
        const auto d = Kirchhoff::design_forward(s);
        CHECK(d.turnsRatio * (d.outputVoltage + d.diodeDrop) / 43.2 <= 0.5);
    }
    {
        const auto d = Kirchhoff::design_two_switch_forward(s);
        CHECK(d.turnsRatio * (d.outputVoltage + d.diodeDrop) / 43.2 <= 0.5);
    }
    for (const char* topo : {"forward", "two_switch_forward"}) {
        INFO(topo);
        require_same_design(run(topo, s), run(topo, at_input_voltage(s, 43.2)));
    }
}

TEST_CASE("A component without ratings may exist at only some corners: it is not folded", "[input-range][ratings]") {
    // The web PFC wizard (85-265 V, run at 175 V, 250 uH pinned): at 175 V the inductance is too small for
    // continuous conduction at the line peak and the control stage runs average-current control (oscillator
    // 'Osc'); at 85 V it runs the hysteretic law. 'Osc' carries no rating, so the fold does not look for it at 85 V.
    json s;
    json& dr = s["designRequirements"];
    dr["inputType"] = "acSinglePhase";
    dr["inputVoltage"] = {{"minimum", 85.0}, {"maximum", 265.0}};
    dr["switchingFrequency"]["nominal"] = 65e3;
    dr["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 400.0}}}, {"regulation", "voltage"}}});
    dr["efficiency"] = 0.95;
    dr["lineFrequency"]["nominal"] = 50.0;
    dr["magnetizingInductance"]["nominal"] = 250e-6;
    s["operatingPoints"] = json::array({{{"name", "full_load"}, {"inputVoltage", 175.0}, {"ambientTemperature", 25.0},
                                         {"outputs", json::array({{{"name", "out"}, {"power", 300.0}}})}}});
    s["config"] = {{"currentRippleFraction", 0.3}, {"diodeVoltageDrop", 0.6}, {"topologyVariant", "boost"}};
    const json r = run("pfc", s);
    bool hasOsc = false;
    for (const auto& st : r.at("tas").at("topology").at("stages"))
        for (const auto& c : st.at("circuit").value("components", json::array()))
            if (c.value("name", std::string()) == "Osc") hasOsc = true;
    CHECK(hasOsc);   // premise: the operating point really runs the law with the oscillator
}

TEST_CASE("A design that cannot run at a corner of its range is refused, naming the corner",
          "[input-range][ratings]") {
    // n = 1 two-switch forward: 13 V needs D = 0.57 at 24 V, past the reset limit of 0.5. The operating point
    // (74.5 V) runs, but the parts cannot be rated over a range the design does not cover.
    json s = customer_acf(74.5);
    const std::string e = run_error("two_switch_forward", s);
    CHECK_THAT(e, ContainsSubstring("rating the parts over the input range"));
    CHECK_THAT(e, ContainsSubstring("cannot be evaluated at the input voltage 24 V"));
    // A spec refused at its own operating point keeps its own message.
    const std::string own = run_error("two_switch_forward", at_input_voltage(s, 24.0));
    CHECK_THAT(own, !ContainsSubstring("rating the parts over the input range"));
}

namespace {

// The web's CLLLC wizard defaults ("Help me with the design"): 380-420 V -> 48 V / 5 A, 95 % efficiency, the tank
// resonating at 120 kHz with quality factor 0.4, switching band 90-150 kHz. The design call runs at the nominal
// (the midpoint, 400 V: the wizard states no nominal); the web then pins that design at each entered input.
json clllc_web_spec(double vop, const std::string& direction = "") {
    json s;
    json& dr = s["designRequirements"];
    dr["inputType"] = "dc";
    dr["inputVoltage"] = {{"minimum", 380.0}, {"maximum", 420.0}};
    dr["switchingFrequency"]["nominal"] = 120e3;
    dr["efficiency"] = 0.95;
    dr["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 48.0}}}, {"regulation", "voltage"}}});
    s["operatingPoints"] = json::array({{{"name", "full_load"}, {"inputVoltage", vop}, {"ambientTemperature", 25.0},
                                         {"outputs", json::array({{{"name", "out"}, {"power", 240.0}}})}}});
    s["config"] = {{"qualityFactor", 0.4}, {"resonantBandMin", 90e3}, {"resonantBandMax", 150e3},
                   {"diodeVoltageDrop", 0.7}};
    if (!direction.empty()) s["config"]["powerFlowDirection"] = direction;
    return s;
}

double named_value(const json& list, const std::string& name, const char* field) {
    for (const auto& x : list)
        if (x.at("name") == name) return x.at(field).get<double>();
    FAIL("no part named " << name);
    return 0.0;
}

// The web's design pins (WebSharedComponents kirchhoffRuntime.js khDesignPins + KH_EXTRA_DESIGN_PINS.clllc): the
// main magnetic's inductance and turns ratios, Lr1 and Cr1.
json clllc_pinned(json spec, const json& designDiagnostics) {
    json main;
    for (const auto& m : designDiagnostics.at("magnetics"))
        if (m.value("isMain", false)) main = m;
    REQUIRE(main.is_object());
    spec["designRequirements"]["magnetizingInductance"]["nominal"] = main.at("magnetizingInductance");
    spec["designRequirements"]["turnsRatios"] = json::array();
    for (const auto& n : main.at("turnsRatios")) spec["designRequirements"]["turnsRatios"].push_back({{"nominal", n}});
    spec["config"]["primarySeriesInductance"] =
        named_value(designDiagnostics.at("computed").at("extraInductors"), "Lr1", "inductance");
    spec["config"]["primaryResonantCapacitance"] = named_value(designDiagnostics.at("capacitors"), "Cr1", "capacitance");
    return spec;
}

// The design against its own simulation (Alf 2026-12-25): it delivers the design's rail, whatever the stated efficiency (ABT
// #2762); in reverse that rail has no capacitor of its own in the deck and gets 10 uF here.
void check_clllc_simulated(const Kirchhoff::ClllcDesign& d) {
    json tas = Kirchhoff::build_clllc_tas(d);
    for (auto& an : tas.at("simulation").at("analyses"))
        if (an.value("type", "") == "transient") an["stopTime"] = 0.030;
    std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    if (d.reverse) {
        const auto end = deck.rfind(".end");
        REQUIRE(end != std::string::npos);
        deck.insert(end, "Cbus Vin 0 10u\n");
    }
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(Kirchhoff::to_string(r.status) << ": " << r.error);
    REQUIRE(r.success);
    const auto delivered = r.average(d.reverse ? "vin" : "vout", r.time.back() - 100.0 / d.operatingFrequency, r.time.back());
    REQUIRE(delivered.has_value());
    CHECK_THAT(*delivered, WithinRel(d.reverse ? d.inputVoltage : d.outputVoltage, 0.01));
}

void check_clllc_design_then_pin(const std::string& direction) {
    const json design = run("clllc", clllc_web_spec(400.0, direction));
    const auto dDesign = Kirchhoff::design_clllc(clllc_web_spec(400.0, direction));
    for (const double vin : {380.0, 400.0, 420.0}) {
        INFO(direction << " evaluated at " << vin << " V");
        const json spec = clllc_pinned(clllc_web_spec(vin, direction), design.at("diagnostics"));
        const json r = run("clllc", spec);
        require_same_design(design, r, "control/U1");
        const auto d = Kirchhoff::design_clllc(spec);
        CHECK(d.turnsRatio == dDesign.turnsRatio);
        // Regulated inside the 90-150 kHz band, and the simulated tank delivers the 48 V target (forward) or the input-side
        // rail (reverse).
        CHECK(d.operatingFrequency >= 90e3);
        CHECK(d.operatingFrequency <= 150e3);
        CHECK(r.at("diagnostics").at("switchingFrequency").get<double>() == d.operatingFrequency);
        check_clllc_simulated(d);
    }
}

}  // namespace

TEST_CASE("CLLLC: the web's design, pinned at 380, 400 and 420 V, delivers the output at every input",
          "[input-range][clllc]") {
    // Sized at the 400 V operating point alone the ratio was 0.95*400/48 = 7.91667, which needs a gain of 1.0526 at
    // 380 V while the tank's regulation branch tops out at 1.032 at 90 kHz: "pinned turns ratio 7.91667 cannot
    // deliver 48 V from 380 V".
    check_clllc_design_then_pin("");
}

TEST_CASE("CLLLC: a reverse-flow design, pinned, delivers the input-side rail at every input",
          "[input-range][clllc]") {
    check_clllc_design_then_pin("reverse");
}

TEST_CASE("CLLLC: an input range no turns ratio covers inside the band is refused, naming the input",
          "[input-range][clllc]") {
    // A 300-420 V range needs a gain span of 1.4 from the tank; the 90-150 kHz regulation branch spans 1.16.
    json s = clllc_web_spec(360.0);
    s["designRequirements"]["inputVoltage"] = {{"minimum", 300.0}, {"maximum", 420.0}};
    const std::string e = run_error("clllc", s);
    CHECK_THAT(e, ContainsSubstring("cannot be evaluated at the input voltage"));
    CHECK_THAT(e, ContainsSubstring("over the whole input range [300, 420] V"));
}
TEST_CASE("CLLLC: the ratio sits the stated gain margin inside the end of the working window nearest unity",
          "[input-range][clllc]") {
    // Alf 2026-11-01: "End nearest unity, with a margin". Over 350-450 V (Alf 2026-12-25: 380-420 V no longer needs a
    // shifted ratio) the ratio 0.95*400/48 = 7.91667 (unity at nominal, less the efficiency) leaves the 450 V corner less
    // than cfg::kClllcRatioGainMargin above the lowest gain of the band. The design steps up until that corner needs exactly
    // lowest*(1 + margin), and the 350 V corner keeps at least the margin under the tank's peak. (With the efficiency in the
    // running gain it was the 350 V corner that bound, and the ratio stepped down; ABT #2762.)
    json s = clllc_web_spec(400.0);
    s["designRequirements"]["inputVoltage"] = {{"minimum", 350.0}, {"maximum", 450.0}};
    const auto d = Kirchhoff::design_clllc(s);
    const double m = Kirchhoff::cfg::kClllcRatioGainMargin;
    const auto at = [&](double vin) {
        const auto chk = Kirchhoff::two_sided_regulation_check(
            "design_clllc", s.at("config"), false, d.turnsRatio, Kirchhoff::kRunningEfficiency, vin, 48.0, 240.0, d.magnetizingInductance,
            d.primaryResonantInductance, d.primaryResonantCapacitance, d.secondaryResonantInductance, d.secondaryResonantCapacitance);
        REQUIRE(chk.reachable);
        return chk;
    };
    const auto low = at(350.0), high = at(450.0);
    // The ratio is settled to a hundredth of the margin it keeps (range_turns_ratio).
    CHECK(low.requiredGain <= low.reachable->maximum / (1.0 + m));
    CHECK_THAT(high.requiredGain, WithinRel(high.reachable->minimum * (1.0 + m), 0.01 * m));
    CHECK(d.turnsRatio > 0.95 * 400.0 / 48.0);
    // Both ends deliver in simulation with the ratio kept.
    for (double vin : {350.0, 450.0}) {
        INFO("at " << vin << " V");
        json end = s;
        end["operatingPoints"][0]["inputVoltage"] = vin;
        const auto e = Kirchhoff::design_clllc(end);
        CHECK_THAT(e.turnsRatio, WithinRel(d.turnsRatio, 1e-9));
        check_clllc_simulated(e);
    }
}

TEST_CASE("CLLLC: a range whose working ratios cannot keep the gain margin at both ends is refused",
          "[input-range][clllc]") {
    // 340-460 V (Alf 2026-12-25: 380-425 V works): a 2.1 % window, narrower than the 2 % margin at both ends.
    json s = clllc_web_spec(400.0);
    s["designRequirements"]["inputVoltage"] = {{"minimum", 340.0}, {"maximum", 460.0}};
    const std::string e = run_error("clllc", s);
    CHECK_THAT(e, ContainsSubstring("over the whole input range [340, 460] V inside the switching band lie in ["));
    CHECK_THAT(e, ContainsSubstring("too narrow to keep a 2 % gain margin at both ends"));
}

// ---------------------------------------------------------------------------------------------------------------------
// A stated efficiency where the winding currents do not show it (ABT #4397, Alf 2026-12-31)
// ---------------------------------------------------------------------------------------------------------------------
namespace {
json efficiency_design(const std::string& topology, double vin, double vout, double power, double efficiency, size_t rails,
                       const json& config = json::object()) {
    json s, outs = json::array(), loads = json::array();
    for (size_t i = 0; i < rails; ++i) {
        outs.push_back({{"name", "out" + std::to_string(i)}, {"regulation", "voltage"}, {"voltage", {{"nominal", vout}}}});
        loads.push_back({{"name", "out" + std::to_string(i)}, {"power", power}});
    }
    s["designRequirements"] = {{"efficiency", efficiency}, {"outputs", outs}, {"switchingFrequency", {{"nominal", 200e3}}},
                               {"inputVoltage", {{"minimum", 0.95 * vin}, {"nominal", vin}, {"maximum", 1.05 * vin}}}};
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", loads}}});
    s["config"] = config;
    const std::string raw = Kirchhoff::api::process_converter(topology, s.dump(), "analytical");
    INFO(topology << ": " << raw.substr(0, 400));
    REQUIRE(raw.rfind("Exception:", 0) != 0);
    return json::parse(raw);
}

json switch_requirements(const json& design, const std::string& name) {
    for (const auto& stage : design.at("tas").at("topology").at("stages"))
        for (const auto& c : stage.at("circuit").at("components"))
            if (c.at("name") == name) return c.at("data").at("inputs").at("designRequirements");
    FAIL("no component " << name);
    return {};
}
} // namespace

TEST_CASE("The input switch of the buck family is rated for the input current at the stated efficiency (ABT #4397)",
          "[input-range][stated-efficiency]") {
    struct Case { std::string topology; double vin; size_t rails; json config; std::string input, other; };
    const std::vector<Case> cases{
        {"buck", 48.0, 1, json::object(), "Q1", ""},
        {"buck", 48.0, 1, {{"rectifier", "synchronous"}}, "Q1", "Q2"},
        {"buck", 48.0, 1, {{"levels", 3}}, "QH1", "QL1"},
        {"fsbb", 24.0, 1, json::object(), "Q1", "Q3"},
        {"isolated_buck", 48.0, 2, json::object(), "QS1", "QS2"},
        {"isolated_buck", 48.0, 3, json::object(), "QS1", "QS2"},
        {"isolated_buck_boost", 48.0, 2, json::object(), "QS1", ""},
        {"isolated_buck_boost", 48.0, 3, json::object(), "QS1", ""}};
    for (const auto& c : cases) {
        INFO(c.topology << ", " << c.rails << " rails, " << c.config.dump());
        const json ideal = efficiency_design(c.topology, c.vin, 12.0, 20.0, 1.0, c.rails, c.config);
        const json lossy = efficiency_design(c.topology, c.vin, 12.0, 20.0, 0.8, c.rails, c.config);
        const json a = switch_requirements(ideal, c.input), b = switch_requirements(lossy, c.input);
        CHECK(b.at("ratedContinuousDrainCurrent").get<double>() ==
              Catch::Approx(a.at("ratedContinuousDrainCurrent").get<double>() / 0.8).epsilon(1e-12));
        CHECK(b.at("maximumOnResistance").get<double>() ==
              Catch::Approx(a.at("maximumOnResistance").get<double>() * 0.64).epsilon(1e-12));
        if (!c.other.empty()) CHECK(switch_requirements(lossy, c.other) == switch_requirements(ideal, c.other));
        // The magnetic and the way it runs stay.
        CHECK(lossy.at("operatingPoint") == ideal.at("operatingPoint"));
    }
}

TEST_CASE("A boosting four-switch converter carries the stated efficiency once (ABT #4397)", "[input-range][stated-efficiency]") {
    // Its inductor current is the input current, margin included: the input switch is rated like the others.
    const json lossy = efficiency_design("fsbb", 6.0, 12.0, 20.0, 0.8, 1);
    CHECK(switch_requirements(lossy, "Q1") == switch_requirements(lossy, "Q4"));
}

TEST_CASE("The SRC and CLLC turns ratios carry the stated efficiency and nothing else (ABT #4397)", "[input-range][stated-efficiency]") {
    for (const char* rectifier : {"centerTapped", "fullBridge", "currentDoubler"}) {
        INFO(rectifier);
        const json ideal = efficiency_design("src", 400.0, 48.0, 480.0, 1.0, 1, {{"rectifierType", rectifier}});
        const json lossy = efficiency_design("src", 400.0, 48.0, 480.0, 0.8, 1, {{"rectifierType", rectifier}});
        const auto ratio = [](const json& d) {
            return PEAS::resolve_dimensional_values(d.at("inputs").at("designRequirements").at("turnsRatios").at(0)); };
        const json unset = efficiency_design("src", 400.0, 48.0, 480.0, 0.8, 1, {{"rectifierType", rectifier},
                                                                                {"gainHeadroom", 1.0}});
        CHECK(unset.at("inputs") == lossy.at("inputs"));   // no headroom unless it is stated
        // The ratio is wound in steps of 0.01.
        CHECK(std::abs(ratio(lossy) - 0.8 * ratio(ideal)) <= 0.01 + 1e-9);
        const json headroom = efficiency_design("src", 400.0, 48.0, 480.0, 1.0, 1, {{"rectifierType", rectifier},
                                                                                   {"gainHeadroom", 1.25}});
        CHECK(std::abs(ratio(headroom) - ratio(lossy)) <= 0.01 + 1e-9);   // a stated headroom acts the same way
    }
    const json ideal = efficiency_design("cllc", 400.0, 48.0, 480.0, 1.0, 1);
    const json lossy = efficiency_design("cllc", 400.0, 48.0, 480.0, 0.8, 1);
    const auto ratio = [](const json& d) {
        return PEAS::resolve_dimensional_values(d.at("inputs").at("designRequirements").at("turnsRatios").at(0)); };
    CHECK(ratio(ideal) == Catch::Approx(400.0 / 48.0));
    CHECK(ratio(lossy) == Catch::Approx(0.8 * 400.0 / 48.0));
}

// Read from the TAS: process_converter names no main magnetic for an interleaved four-switch converter.
TEST_CASE("Every phase's input switch of an interleaved four-switch converter is rated for the input current (ABT #4397)",
          "[input-range][stated-efficiency]") {
    const auto rated = [](double efficiency, const std::string& name) {
        json s = ranged_spec(22.8, 24.0, 25.2, 24.0, {{12.0, 5.0}}, 200e3, efficiency);
        s["config"]["phaseCount"] = 2;
        const std::string raw = Kirchhoff::api::design_tas("fsbb", s.dump());
        INFO(raw.substr(0, 400));
        REQUIRE(raw.rfind("Exception:", 0) != 0);
        return switch_requirements({{"tas", json::parse(raw)}}, name).at("ratedContinuousDrainCurrent").get<double>();
    };
    for (const char* phase : {"_1", "_2"}) {
        CHECK(rated(0.8, std::string("Q1") + phase) == Catch::Approx(rated(1.0, std::string("Q1") + phase) / 0.8).epsilon(1e-12));
        CHECK(rated(0.8, std::string("Q3") + phase) == rated(1.0, std::string("Q3") + phase));
    }
}

// All four switches run only where one leg alone would need an on or off time shorter than its two dead times (ABT #4406).
// Before, the drive changed over at a fixed 10 % while the inductor current changed over at another limit, which moved with
// the stated efficiency: 28 V to 24 V at 90 % ran as a buck and reported 7.8 A instead of 4.2 A.
TEST_CASE("Four-switch buck-boost: one limit decides the drive and the inductor current (ABT #4406)", "[input-range][fsbb-limit]") {
    constexpr double vout = 24.0, power = 100.0, load = power / vout;
    const auto design = [&](double vin, double efficiency, const json& config) {
        json s;
        auto& dr = s["designRequirements"];
        dr["efficiency"] = efficiency;
        dr["inputVoltage"] = {{"minimum", 18.0}, {"nominal", vin}, {"maximum", 32.0}};
        dr["switchingFrequency"]["nominal"] = 200e3;
        dr["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", vout}}}}});
        s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}}});
        s["config"] = config;
        return Kirchhoff::design_fsbb(s);
    };
    const auto current = [&](const Kirchhoff::FsbbDesign& d) {
        const json tas = Kirchhoff::build_fsbb_tas(d);
        for (const auto& stage : tas.at("topology").at("stages"))
            for (const auto& c : stage.at("circuit").at("components"))
                if (c.at("data").contains("magnetic"))
                    return c.at("data").at("inputs").at("operatingPoints").at(0).at("excitationsPerWinding").at(0)
                        .at("current").at("processed").at("average").get<double>();
        throw std::runtime_error("no inductor");
    };
    for (const double phases : {1.0, 2.0})
        for (const double efficiency : {1.0, 0.95, 0.9, 0.8}) {
            INFO(phases << " phases, efficiency " << efficiency);
            const json config{{"phaseCount", phases}};
            const double perLeg = load / phases;
            // A dead time of 1 % of the period: the limits lie at 2 % duty.
            const auto buck = design(24.0 / 0.98 + 0.01, efficiency, config), boost = design(24.0 * 0.98 - 0.01, efficiency, config);
            const auto above = design(24.0 / 0.98 - 0.01, efficiency, config), below = design(24.0 * 0.98 + 0.01, efficiency, config);
            CHECK(buck.region == "buck");
            CHECK(current(buck) == Catch::Approx(perLeg).epsilon(1e-3));
            CHECK(current(design(28.0, efficiency, config)) == Catch::Approx(perLeg).epsilon(1e-3));
            CHECK(boost.region == "boost");
            CHECK(current(boost) == Catch::Approx(perLeg * vout / (boost.inputVoltage * efficiency)).epsilon(1e-3));
            for (const auto& d : {above, below}) {
                CHECK(d.region == "buckBoost");
                CHECK(current(d) == Catch::Approx(perLeg / (1.0 - d.splitBoostDuty)).epsilon(1e-2));
            }
        }
    // A longer dead time, a stated band and a stated maximum duty each move the limit.
    CHECK(design(25.0, 1.0, {{"deadTimeFraction", 0.03}}).region == "buckBoost");
    CHECK(design(25.0, 1.0, {{"fsbbTransitionBand", 0.10}}).region == "buckBoost");
    CHECK(design(25.0, 1.0, {{"maximumDutyCycle", 0.9}}).region == "buckBoost");
    CHECK(design(25.0, 1.0, json::object()).region == "buck");
    CHECK_THROWS_AS(design(25.0, 1.0, {{"fsbbTransitionBand", 1.0}}), Kirchhoff::KirchhoffError);
    CHECK_THROWS_AS(design(25.0, 1.0, {{"deadTimeFraction", 0.3}}), Kirchhoff::KirchhoffError);
}

// The switches are rated for the whole input range, whichever region its nominal voltage lies in (ABT #4414): 18-32 V to
// 24 V carries its largest current at 18 V, also when the nominal 28 V is a buck.
TEST_CASE("Four-switch buck-boost: the switches are rated at the worst input of the range (ABT #4414)", "[input-range][fsbb-limit]") {
    const auto ratings = [](double lowest, double nominal, double highest, int phases) {
        json s;
        auto& dr = s["designRequirements"];
        dr["efficiency"] = 1.0;
        dr["inputVoltage"] = {{"minimum", lowest}, {"nominal", nominal}, {"maximum", highest}};
        dr["switchingFrequency"]["nominal"] = 200e3;
        dr["desiredInductance"] = 18e-6;
        dr["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 24.0}}}}});
        s["operatingPoints"] = json::array({{{"inputVoltage", nominal}, {"outputs", json::array({{{"power", 100.0}}})}}});
        s["config"] = {{"phaseCount", phases}};
        const json tas = Kirchhoff::build_fsbb_tas(Kirchhoff::design_fsbb(s));
        std::map<std::string, double> out;
        for (const auto& stage : tas.at("topology").at("stages"))
            for (const auto& c : stage.at("circuit").at("components")) {
                const json& data = c.at("data");
                if (!data.contains("semiconductor") || !data.at("semiconductor").contains("mosfet")) continue;
                out[c.at("name")] = PEAS::resolve_dimensional_values(
                    data.at("inputs").at("designRequirements").at("ratedContinuousDrainCurrent"));
            }
        REQUIRE(out.size() == size_t(4 * phases));
        return out;
    };
    for (const int phases : {1, 2}) {
        INFO(phases << " phases");
        // Boost at 18 V: 24/18 of the load current plus half the ripple, 18 V for a quarter of the period over 18 uH.
        const double atLowest = 100.0 / 24.0 / phases * 24.0 / 18.0 + 0.5 * 18.0 * 0.25 / (18e-6 * 200e3);
        // Buck at 32 V: the load current plus half the ripple, 24 V for a quarter of the period.
        const double atHighest = 100.0 / 24.0 / phases + 0.5 * 24.0 * 0.25 / (18e-6 * 200e3);
        for (const auto& [name, current] : ratings(18.0, 28.0, 32.0, phases)) {
            INFO(name);
            CHECK(current == Catch::Approx(atLowest).epsilon(1e-3));
        }
        for (const auto& [name, current] : ratings(27.0, 28.0, 32.0, phases)) {
            INFO(name);
            CHECK(current == Catch::Approx(atHighest).epsilon(1e-3));
        }
    }
}
