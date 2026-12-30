// The MAS topology-schema fields Kirchhoff honours natively (2026-09-24): each one either changes the design
// as the model parameter it names, or is a constraint that throws with a specific message. The PyOpenMagnetics
// adapter maps the schema fields onto these config / designRequirements keys; this suite pins the Kirchhoff
// side. Tag [schema].

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "Acf.hpp"
#include "Ahb.hpp"
#include "Buck.hpp"
#include "Cllc.hpp"
#include "Cmc.hpp"
#include "ComponentRequirements.hpp"
#include "Dmc.hpp"
#include "Flyback.hpp"
#include "Forward.hpp"
#include "HardSwitchedBridge.hpp"
#include "KirchhoffConfig.hpp"
#include "KirchhoffError.hpp"
#include "Llc.hpp"
#include "Pfc.hpp"
#include "Psfb.hpp"
#include "PushPull.hpp"
#include "Pshb.hpp"
#include "TwoSwitchFlyback.hpp"
#include "Vienna.hpp"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <utility>

using nlohmann::json;
using Catch::Matchers::ContainsSubstring;

namespace {
json spec(double vin, double vout, double power, double fsw) {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.95}, {"nominal", vin}, {"maximum", vin * 1.05}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", vout}}}}});
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}}});
    return s;
}
// The component `name` of a TAS (null when absent).
json component(const json& tas, const std::string& name) {
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").contains("components"))
            for (const auto& c : st.at("circuit").at("components"))
                if (c.value("name", std::string()) == name) return c;
    return nullptr;
}
}  // namespace

TEST_CASE("schema: diodeVoltageDrop is a fixed rectifier drop, DIDEAL only without it", "[schema]") {
    json s = spec(48, 12, 30, 100e3);
    const auto dideal = Kirchhoff::design_flyback(s);
    s["config"]["diodeVoltageDrop"] = 2.0;
    const auto fixed = Kirchhoff::design_flyback(s);
    CHECK(fixed.diodeDrop == Catch::Approx(2.0));
    CHECK(dideal.diodeDrop != Catch::Approx(2.0));
    CHECK(fixed.dutyCycle > dideal.dutyCycle);   // Vor = n(Vo + Vd) grows with the stated drop
    s["config"]["diodeVoltageDrop"] = -0.1;
    CHECK_THROWS_WITH(Kirchhoff::design_flyback(s), ContainsSubstring("diodeVoltageDrop"));
}

TEST_CASE("schema: maximumSwitchCurrent / maximumDrainSourceVoltage are enforced", "[schema]") {
    json fwd = spec(48, 5, 50, 200e3);
    fwd["config"]["maximumSwitchCurrent"] = 0.5;
    CHECK_THROWS_WITH(Kirchhoff::build_forward_tas(Kirchhoff::design_forward(fwd)),
                      ContainsSubstring("exceeds maximumSwitchCurrent"));
    fwd["config"]["maximumSwitchCurrent"] = 50.0;
    CHECK_NOTHROW(Kirchhoff::build_forward_tas(Kirchhoff::design_forward(fwd)));

    json fb = spec(48, 12, 30, 100e3);
    fb["config"]["maximumDrainSourceVoltage"] = 60.0;
    CHECK_THROWS_WITH(Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(fb)),
                      ContainsSubstring("exceeds maximumDrainSourceVoltage"));
    json pp = spec(48, 12, 60, 100e3);
    pp["config"]["maximumDrainSourceVoltage"] = 80.0;   // push-pull switches block 2·Vin_max
    CHECK_THROWS_WITH(Kirchhoff::build_push_pull_tas(Kirchhoff::design_push_pull(pp)),
                      ContainsSubstring("exceeds maximumDrainSourceVoltage"));
}

TEST_CASE("schema: a switch-current cap and a ripple ratio are both honoured (larger inductance)", "[schema]") {
    json s = spec(12, 5, 10, 200e3);
    s["config"]["maximumSwitchCurrent"] = 3.0;
    const double capOnly = Kirchhoff::design_buck(s).inductance;
    s["config"]["rippleRatio"] = 0.1;   // tighter than the cap allows
    const double both = Kirchhoff::design_buck(s).inductance;
    CHECK(both > capOnly);
}

TEST_CASE("schema: integrated / leakage series inductors are folded into the transformer", "[schema]") {
    json llc = spec(400, 24, 240, 100e3);
    llc["config"]["integratedResonantInductor"] = true;
    const auto d = Kirchhoff::design_llc(llc);
    const json tas = Kirchhoff::build_llc_tas(d);
    CHECK(component(tas, "Lr").is_null());
    const json t1 = component(tas, "T1");
    REQUIRE(!t1.is_null());
    const json leak = t1.at("data").at("inputs").at("designRequirements").at("leakageInductance");
    for (const auto& l : leak) CHECK(l.at("nominal").get<double>() == Catch::Approx(d.resonantInductance));

    json psfb = spec(400, 24, 1200, 100e3);
    psfb["config"]["useLeakageInductance"] = true;
    const auto p = Kirchhoff::design_psfb(psfb);
    const json ptas = Kirchhoff::build_psfb_tas(p);
    CHECK(component(ptas, "Lr").is_null());
    CHECK(component(ptas, "T1").at("data").at("inputs").at("designRequirements").at("leakageInductance").at(0)
              .at("nominal").get<double>() == Catch::Approx(p.seriesInductance));
}

TEST_CASE("schema: CLLC asymmetric tank ratios and the switching-frequency band", "[schema]") {
    json s = spec(400, 48, 480, 200e3);
    s["config"]["resonantInductorRatio"] = 0.95;
    s["config"]["resonantCapacitorRatio"] = 1.05;
    const auto d = Kirchhoff::design_cllc(s);
    const double n = d.turnsRatio;
    CHECK(d.secondaryResonantInductance == Catch::Approx(0.95 * d.primaryResonantInductance / (n * n)));
    CHECK(d.secondaryResonantCapacitance == Catch::Approx(1.05 * n * n * d.primaryResonantCapacitance));
    s["config"]["symmetricDesign"] = true;   // contradicts the ratios
    CHECK_THROWS_WITH(Kirchhoff::design_cllc(s), ContainsSubstring("symmetricDesign"));
    // The band bounds the OPERATING frequency, which is solved from the FHA gain (ABT #1503): the default 1.08 gain
    // headroom needs gain 1/1.08, reached ~17 % above the 200 kHz resonance. A band starting at 210 kHz holds that
    // operating point but not the stated 200 kHz, and a stated frequency outside its own band is refused (Alf
    // 2026-12-30); a band ending at 210 kHz holds the stated frequency but not the operating point, and is refused too.
    json band = spec(400, 48, 480, 200e3);
    band["config"]["minSwitchingFrequency"] = 210e3;
    std::optional<Kirchhoff::KirchhoffErrorCode> refusal;
    try { Kirchhoff::design_cllc(band); } catch (const Kirchhoff::KirchhoffError& e) { refusal = e.code(); }
    CHECK(refusal == Kirchhoff::KirchhoffErrorCode::SWITCHING_FREQUENCY_OUTSIDE_BAND);
    json below = spec(400, 48, 480, 200e3);
    below["config"]["maxSwitchingFrequency"] = 210e3;
    // The headroom ratio, stated: an unstated one would now be moved to suit this band (ABT #4006).
    below["designRequirements"]["turnsRatios"] = json::array({{{"nominal", 400.0 / (1.08 * 48.0)}}});
    CHECK_THROWS_WITH(Kirchhoff::design_cllc(below), ContainsSubstring("no switching frequency in the band delivers the output"));
}

TEST_CASE("schema: AHB input-voltage step adds a transient operating point, explicit Lo/Cb honoured", "[schema]") {
    json s = spec(100, 12, 192, 100e3);
    s["config"]["operatingDutyCycle"] = 0.4;
    s["config"]["inputVoltageStepRange"] = 20.0;
    s["config"]["outputInductance"] = 22e-6;
    s["config"]["dcBlockingCapacitance"] = 3.3e-6;
    const auto d = Kirchhoff::design_ahb(s);
    CHECK(d.outputInductance == Catch::Approx(22e-6));
    CHECK(d.dcBlockingCapacitance == Catch::Approx(3.3e-6));
    const json t1 = component(Kirchhoff::build_ahb_tas(d), "T1");
    const json ops = t1.at("data").at("inputs").at("operatingPoints");
    REQUIRE(ops.size() == 2);
    const double off0 = ops.at(0).at("excitationsPerWinding").at(0).at("current").at("processed").at("offset").get<double>();
    const double off1 = ops.at(1).at("excitationsPerWinding").at(0).at("current").at("processed").at("offset").get<double>();
    // The stated 0.4 is the duty at the lowest input (95 V); at 100 V the design runs a smaller one.
    CHECK(off1 - off0 == Catch::Approx(d.dutyCycle * 20.0 / 100e3 / (2.0 * d.magnetizingInductance)));
    s["config"]["maximumDutyCycle"] = 0.3;
    CHECK_THROWS_WITH(Kirchhoff::design_ahb(s), ContainsSubstring("maximumDutyCycle"));
}

TEST_CASE("schema: EMI chokes read the MAS impedance point, attenuation targets and leakage limit", "[schema]") {
    json cmc = {{"operatingVoltage", {{"nominal", 230}}}, {"operatingCurrent", 6.0}, {"lineFrequency", 50.0},
                {"ambientTemperature", 25.0},
                {"minimumImpedance", json::array({{{"frequency", 150e3}, {"impedance", {{"magnitude", 1000.0}, {"phase", 60.0}}}}})},
                {"parasiticCap_pF", 100.0}, {"dvdt_V_ns", 10.0},   // the noise source, required since ABT #3976
                {"maximumLeakageInductance", 5e-6}};
    const MAS::Inputs in = Kirchhoff::build_cmc_inputs(Kirchhoff::design_cmc(cmc));
    const auto mi = in.get_design_requirements().get_minimum_impedance();
    REQUIRE(mi);
    CHECK(mi->at(0).get_impedance().get_magnitude() == Catch::Approx(1000.0));
    REQUIRE(mi->at(0).get_impedance().get_phase());
    CHECK(*mi->at(0).get_impedance().get_phase() == Catch::Approx(60.0));
    const auto leak = in.get_design_requirements().get_leakage_inductance();
    REQUIRE(leak);
    CHECK(*leak->at(0).get_maximum() == Catch::Approx(5e-6));
    json gap = cmc;
    gap["maximumDcResistance"] = 0.05;
    CHECK_THROWS_WITH(Kirchhoff::design_cmc(gap), ContainsSubstring("schema gap"));

    json dmc = {{"inputVoltage", {{"nominal", 230}}}, {"operatingCurrent", 6.0}, {"lineFrequency", 50.0},
                {"ambientTemperature", 25.0}, {"switchingFrequency", 100e3}, {"filterCapacitance", 1e-6},
                {"minimumInductance", 10e-6}};
    const double lMin = Kirchhoff::design_dmc(dmc).computedInductance;
    dmc["targetAttenuation"] = json::array({{{"frequency", 150e3}, {"attenuation", 60.0}}});
    CHECK(Kirchhoff::design_dmc(dmc).computedInductance > lMin);
    dmc.erase("filterCapacitance");
    CHECK_THROWS_WITH(Kirchhoff::design_dmc(dmc), ContainsSubstring("filterCapacitance"));
}

// ABT #3972: diodes are rated at their design current / config.iDerateDiode (0.7 unless stated), clamps included, and
// state the drop the converter was designed with instead of 0.6 V / 1.2 V by reverse voltage. No recovery-time limit.
TEST_CASE("schema: iDerateDiode rates every diode, and a diode states the design's own drop", "[schema]") {
    const auto requirements = [](const json& tas, const std::string& name) {
        const json c = component(tas, name);
        INFO(name);
        REQUIRE_FALSE(c.is_null());
        return c.at("data").at("inputs").at("designRequirements");
    };
    const auto forward = [](const json& r) { return r.at("ratedForwardCurrent").get<double>(); };
    const auto drop = [](const json& r) { return r.at("maximumForwardVoltage").get<double>(); };

    json s = spec(48, 12, 60, 100e3);
    const auto d = Kirchhoff::design_flyback(s);
    const json standard = requirements(Kirchhoff::build_flyback_tas(d), "D1");
    CHECK(forward(standard) == Catch::Approx(5.0 / 0.7));                 // 60 W / 12 V
    CHECK(drop(standard) == Catch::Approx(d.diodeDrop));
    CHECK_FALSE(standard.contains("maximumReverseRecoveryTime"));
    s["config"] = {{"iDerateDiode", 0.5}, {"diodeVoltageDrop", 0.9}};
    const json stated = requirements(Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(s)), "D1");
    CHECK(forward(stated) == Catch::Approx(10.0));
    CHECK(drop(stated) == Catch::Approx(0.9));
    for (const double wrong : {0.0, -0.5, 1.1}) {
        s["config"] = {{"iDerateDiode", wrong}};
        CHECK_THROWS_WITH(Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(s)), ContainsSubstring("iDerateDiode"));
    }

    // The clamp diodes of the two-switch flyback and the phase-shifted half bridge: no margin before.
    for (const char* name : {"Dc1", "DC1"}) {
        const bool halfBridge = std::string(name) == "DC1";
        json c = halfBridge ? spec(400, 48, 480, 100e3) : spec(48, 12, 60, 100e3);
        const auto rating = [&](double derate) {
            c["config"]["iDerateDiode"] = derate;
            return forward(requirements(halfBridge ? Kirchhoff::build_pshb_tas(Kirchhoff::design_pshb(c))
                                                   : Kirchhoff::build_two_switch_flyback_tas(Kirchhoff::design_two_switch_flyback(c)), name));
        };
        INFO(name);
        CHECK(rating(0.7) == Catch::Approx(rating(1.0) / 0.7));
    }
}

// ABT #3973: the bus, input, clamp and split capacitors used to be fixed values (220 uF, 470 uF, 10 uF). Each is now
// sized from a ripple target; the ripple is recomputed here from the circuit's currents, not from the sizing formula.
namespace {
// Peak-to-peak voltage of a capacitor carrying current(t) over one period.
template <typename Current> double ripple(const Current& current, double period, double capacitance) {
    constexpr int kSteps = 20000;
    double charge = 0.0, low = 0.0, high = 0.0;
    for (int i = 0; i < kSteps; ++i) {
        charge += current((i + 0.5) * period / kSteps) * period / kSteps;
        low = std::min(low, charge); high = std::max(high, charge);
    }
    return (high - low) / capacitance;
}
json line_fed(const char* type, double vrms, double bus, double power) {
    json s = spec(vrms, bus, power, 20e3);
    s["designRequirements"]["inputType"] = type;
    s["designRequirements"]["lineFrequency"]["nominal"] = 50.0;
    s["designRequirements"]["inputVoltage"] = {{"nominal", vrms}};
    return s;
}
constexpr double kLine = 2.0 * 3.14159265358979323846 * 50.0;
}  // namespace

TEST_CASE("schema: the PFC and Vienna bus capacitors hold the bus ripple, and a stated hold-up", "[schema][capacitors]") {
    const auto pfcRipple = [](const json& s) {
        const auto d = Kirchhoff::design_pfc(s);
        return ripple([&](double t) { return -d.outputPower / d.outputVoltage * std::cos(2.0 * kLine * t); }, 0.02, d.outputCapacitance) / d.outputVoltage;
    };
    const auto viennaRipple = [](const json& s) {
        const auto d = Kirchhoff::design_vienna(s);
        const double peakV = d.inputVoltageRms * std::sqrt(2.0), peakI = 2.0 * d.outputPower / (3.0 * peakV), rail = 0.5 * d.outputVoltage;
        // Each phase feeds the + rail for |v|/rail of the time while its current is positive; the load takes P/Vbus.
        const auto current = [&](double t) {
            double sum = -d.outputPower / d.outputVoltage;
            for (int k = 0; k < 3; ++k) { const double x = std::sin(kLine * t - k * kLine * 0.02 / 3.0); if (x > 0) sum += peakV * x / rail * peakI * x; }
            return sum;
        };
        return ripple(current, 0.02, d.busCapacitance) / rail;
    };
    for (const double power : {300.0, 3000.0}) {
        json p = line_fed("acSinglePhase", 230, 400, power), v = line_fed("acThreePhase", 230, 800, power);
        INFO(power << " W");
        CHECK(pfcRipple(p) == Catch::Approx(0.05).epsilon(1e-3));
        CHECK(viennaRipple(v) == Catch::Approx(0.05).epsilon(1e-3));
        p["config"]["outputRippleFraction"] = v["config"]["outputRippleFraction"] = 0.02;
        CHECK(pfcRipple(p) == Catch::Approx(0.02).epsilon(1e-3));
        CHECK(viennaRipple(v) == Catch::Approx(0.02).epsilon(1e-3));
    }
    // 20 ms at full load: the energy between the two bus voltages is the load's. A short hold-up leaves the ripple's value.
    json p = line_fed("acSinglePhase", 230, 400, 300), v = line_fed("acThreePhase", 230, 800, 3000);
    const double pfcForRipple = Kirchhoff::design_pfc(p).outputCapacitance;
    p["config"] = {{"holdUpTime", 0.02}, {"minimumHoldUpVoltage", 300}};
    v["config"] = {{"holdUpTime", 0.02}, {"minimumHoldUpVoltage", 600}};
    CHECK(0.5 * Kirchhoff::design_pfc(p).outputCapacitance * (400. * 400. - 300. * 300.) == Catch::Approx(300 * 0.02));
    CHECK(0.5 * 0.5 * Kirchhoff::design_vienna(v).busCapacitance * (800. * 800. - 600. * 600.) == Catch::Approx(3000 * 0.02));
    p["config"]["holdUpTime"] = 1e-4;
    CHECK(Kirchhoff::design_pfc(p).outputCapacitance == Catch::Approx(pfcForRipple));
    p["config"] = {{"holdUpTime", 0.02}};
    CHECK_THROWS_WITH(Kirchhoff::design_pfc(p), ContainsSubstring("minimumHoldUpVoltage"));
    p["config"] = {{"holdUpTime", 0.02}, {"minimumHoldUpVoltage", 400}};
    CHECK_THROWS_WITH(Kirchhoff::design_pfc(p), ContainsSubstring("not below"));
}

TEST_CASE("schema: the flyback input, forward clamp and half-bridge split capacitors hold their ripple", "[schema][capacitors]") {
    for (const char* mode : {"ccm", "dcm"}) {
        json s = spec(48, 12, 60, 100e3);
        s["designRequirements"]["inputVoltage"] = {{"minimum", 36}, {"nominal", 48}, {"maximum", 72}};
        s["config"]["mode"] = mode;
        const auto d = Kirchhoff::design_flyback(s);
        const double period = 1e-5, vin = 36.0, reflected = (12.0 + d.diodeDrop) * d.turnsRatio, mean = 60.0 / vin;
        // The duty that carries the power at the lowest input: volt-seconds in CCM, energy per cycle in DCM.
        const double duty = std::string(mode) == "ccm" ? reflected / (vin + reflected)
                                                       : std::sqrt(2.0 * 60.0 * d.magnetizingInductance / period) / vin;
        const double ramp = vin * duty * period / d.magnetizingInductance, start = mean / duty - 0.5 * ramp;
        const double measured = ripple([&](double t) { return mean - (t < duty * period ? start + ramp * t / (duty * period) : 0.0); }, period, d.inputCapacitance);
        INFO(mode);
        CHECK(measured / vin == Catch::Approx(0.05).epsilon(0.03));
    }

    // Clamp: over the off-time the magnetizing current runs from +Im/2 to -Im/2 through it, and each edge charges the
    // clamp node's capacitance through it. The worst input holds 5 %.
    for (const std::pair<double, double> range : {std::pair{36.0, 72.0}, std::pair{60.0, 72.0}}) {
        json s = spec(66, 12, 60, 100e3);
        s["designRequirements"]["inputVoltage"] = {{"minimum", range.first}, {"nominal", 0.5 * (range.first + range.second)}, {"maximum", range.second}};
        const auto d = Kirchhoff::design_acf(s);
        double worst = 0.0;
        for (double vin = range.first; vin <= range.second + 1e-9; vin += 0.25) {
            const double duty = (12.0 + d.diodeDrop) * d.turnsRatio / vin, off = (1.0 - duty) * 1e-5, im = vin * duty * 1e-5 / d.magnetizingInductance;
            worst = std::max(worst, ripple([&](double t) { return im * (0.5 - t / off); }, off, d.clampCapacitance) / (vin / (1.0 - duty)) +
                                        Kirchhoff::cfg::node_snubber_cap(d.config) / d.clampCapacitance);   // the clamp node's own charge
        }
        INFO(range.first << " V");
        CHECK(worst == Catch::Approx(0.05).epsilon(5e-3));
        // The main switch is rated for the top of the ripple.
        json wide = s; wide["config"]["clampCapacitorRipple"] = 0.2;
        const auto rating = [](const json& x) {
            return component(Kirchhoff::build_acf_tas(Kirchhoff::design_acf(x)), "Q1").at("data").at("inputs").at("designRequirements").at("ratedDrainSourceVoltage").get<double>();
        };
        CHECK(rating(wide) > rating(s));
    }

    // Split capacitors: the reflected load current for the commanded part of each half period, shared by the two.
    json s = spec(400, 12, 240, 100e3);
    const auto d = Kirchhoff::design_pshb(s);
    const double interval = d.commandedDuty * 0.5e-5, half = 0.5 * 380.0;
    const double midpoint = ripple([&](double) { return 0.5 * 20.0 / d.turnsRatio; }, interval, d.splitCapacitance) / half;
    CHECK(midpoint <= 0.02 * 1.001);        // the nominal input's interval is a little shorter than the lowest input's
    CHECK(midpoint > 0.017);
    s["config"]["splitCapacitorRipple"] = 0.01;
    CHECK(Kirchhoff::design_pshb(s).splitCapacitance == Catch::Approx(2.0 * d.splitCapacitance));
}

TEST_CASE("schema: a stated bus, input, clamp or split capacitor is used as given", "[schema][capacitors]") {
    const auto check = [](json s, const char* key, const std::function<double(const json&)>& capacitance) {
        INFO(key);
        s["config"][key] = 33e-6;
        CHECK(capacitance(s) == 33e-6);
        s["config"][key] = 0.0;
        CHECK_THROWS(capacitance(s));
    };
    check(line_fed("acSinglePhase", 230, 400, 300), "outputCapacitance", [](const json& s) { return Kirchhoff::design_pfc(s).outputCapacitance; });
    check(line_fed("acThreePhase", 230, 800, 3000), "busCapacitance", [](const json& s) { return Kirchhoff::design_vienna(s).busCapacitance; });
    check(spec(48, 12, 60, 100e3), "inputCapacitance", [](const json& s) { return Kirchhoff::design_flyback(s).inputCapacitance; });
    check(spec(48, 12, 60, 100e3), "clampCapacitance", [](const json& s) { return Kirchhoff::design_acf(s).clampCapacitance; });
    check(spec(400, 12, 240, 100e3), "splitCapacitance", [](const json& s) { return Kirchhoff::design_pshb(s).splitCapacitance; });
    check(spec(400, 12, 240, 100e3), "splitCapacitance", [](const json& s) { return Kirchhoff::design_half_bridge(s).splitCapacitance; });
}
