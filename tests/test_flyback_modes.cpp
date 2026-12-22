// The flyback's discontinuous, boundary and quasi-resonant modes over a RANGE of input voltage (ABT #3881, #3882).
// One design (one transformer) is run at the minimum, the nominal and the maximum input voltage, as the web wizard
// does: the converter must stay in its mode at each, and ngspice must show the peak current the design states.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <regex>
#include <sstream>
#include <string>
#include <vector>
#include "Flyback.hpp"
#include "TasAssembler.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

using nlohmann::json;
using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::MessageMatches;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using Kirchhoff::FlybackDesign;
using Kirchhoff::design_flyback;

namespace {

constexpr double kVinMin = 120.0, kVinNom = 325.0, kVinMax = 375.0;

// Rectified-mains flyback, 12 V 5 A, 100 kHz: the input range is 3:1.
json spec(double vin, json config, std::vector<std::pair<double, double>> rails = {{12.0, 60.0}}) {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", kVinMin}, {"nominal", kVinNom}, {"maximum", kVinMax}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = 100e3;
    s["designRequirements"]["outputs"] = json::array();
    json powers = json::array();
    for (std::size_t i = 0; i < rails.size(); ++i) {
        s["designRequirements"]["outputs"].push_back({{"name", "out" + std::to_string(i)}, {"voltage", {{"nominal", rails[i].first}}}});
        powers.push_back({{"power", rails[i].second}});
    }
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", powers}}});
    s["config"] = std::move(config);
    return s;
}

json with_inductance(json s, double L) {
    s["designRequirements"]["magnetizingInductance"]["nominal"] = L;
    return s;
}

double reflected(const FlybackDesign& d) { return d.turnsRatio * (d.outputVoltage + d.diodeDrop); }

// Share of the period the magnetizing current is not zero: on-time plus reset.
double conduction(const FlybackDesign& d) { return d.dutyCycle * (1.0 + d.inputVoltage / reflected(d)); }

std::string num(double v) { std::ostringstream o; o.precision(10); o << v; return o.str(); }

// The designRequirements of one component of a TAS.
json requirements_of(const json& tas, const std::string& name) {
    for (const auto& stage : tas.at("topology").at("stages"))
        if (stage.contains("circuit") && stage.at("circuit").contains("components"))
            for (const auto& c : stage.at("circuit").at("components"))
                if (c.at("name") == name) return c.at("data").at("inputs").at("designRequirements");
    throw std::runtime_error("no component " + name);
}

struct Sim { double peak, vout; };

Sim simulate(const FlybackDesign& d) {
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_flyback_tas(d), ideal);
    const double period = 1.0 / d.switchingFrequency, tstop = 1500.0 * period, tstep = period / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + num(tstep) + " " + num(tstop) + " 0 " + num(tstep));
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    INFO("ngspice error: " << r.error);
    REQUIRE(r.success);
    const auto vout = r.average("v(Vout)", tstop - 20.0 * period, tstop);
    REQUIRE(vout.has_value());
    const std::vector<double>* current = nullptr;
    for (const auto& kv : r.vectors) {
        std::string k = kv.first;
        std::transform(k.begin(), k.end(), k.begin(), ::tolower);
        if (k.find("t1") != std::string::npos && k.find("pri") != std::string::npos && k.find("#branch") != std::string::npos)
            current = &kv.second;
    }
    REQUIRE(current != nullptr);
    double peak = 0.0;
    for (std::size_t i = 0; i < r.time.size(); ++i)
        if (r.time[i] >= tstop - 20.0 * period) peak = std::max(peak, std::fabs((*current)[i]));
    return {peak, *vout};
}

} // namespace

TEST_CASE("flyback dcm: one inductance stays discontinuous over the whole input range", "[flymodes][design]") {
    const auto design = design_flyback(spec(kVinNom, {{"mode", "dcm"}}));
    // The tolerance the transformer is ordered with (read from the TAS): a part at its top still sits in the mode.
    const json tas = Kirchhoff::build_flyback_tas(design);
    const double top = requirements_of(tas, "T1").at("magnetizingInductance").at("maximum").get<double>();
    REQUIRE(top > design.magnetizingInductance);
    for (double L : {design.magnetizingInductance, top})
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            INFO("L " << L << " Vin " << vin);
            const auto d = design_flyback(with_inductance(spec(vin, {{"mode", "dcm"}}), L));
            CHECK(conduction(d) <= 1.0 + 1e-9);
            CHECK(d.switchingFrequency == 100e3);
        }
    // No margin is wasted: that part is exactly at the boundary at the minimum input.
    const auto atMin = design_flyback(with_inductance(spec(kVinMin, {{"mode", "dcm"}}), top));
    CHECK_THAT(conduction(atMin), WithinRel(1.0, 1e-9));

    // An inductance that leaves the mode at the minimum input is refused, not run in another mode.
    CHECK_THROWS_MATCHES(design_flyback(with_inductance(spec(kVinNom, {{"mode", "dcm"}}), 1.01 * top)),
                         std::invalid_argument, MessageMatches(ContainsSubstring("Magnetizing Inductance")));
}

TEST_CASE("flyback bcm and qrm: the frequency follows the input voltage, the mode holds", "[flymodes][design]") {
    for (const std::string mode : {"bcm", "qrm"}) {
        INFO("mode " << mode);
        const json config = {{"mode", mode}};
        const auto design = design_flyback(spec(kVinNom, config));
        CHECK(design.switchingFrequency == 100e3);   // the declared frequency is the one at the operating point
        CHECK(design.switchingFrequencyAtMinimumInput < 100e3);
        CHECK(design.switchingFrequencyAtMaximumInput > 100e3);
        const auto tas = Kirchhoff::build_flyback_tas(design);
        const json& f = tas.at("inputs").at("designRequirements").at("switchingFrequency");
        CHECK(f.at("minimum").get<double>() == design.switchingFrequencyAtMinimumInput);
        CHECK(f.at("maximum").get<double>() == design.switchingFrequencyAtMaximumInput);
        double lowest = 0.0;
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            INFO("Vin " << vin);
            const auto d = design_flyback(with_inductance(spec(vin, config), design.magnetizingInductance));
            const double idle = d.valleyDeadTime * d.switchingFrequency;
            CHECK_THAT(conduction(d) + idle, WithinRel(1.0, 1e-6));   // on-time + reset (+ valley idle) = period
            // Energy per cycle times frequency is the input power.
            const double ipk = vin * d.dutyCycle / d.switchingFrequency / d.magnetizingInductance;
            CHECK_THAT(0.5 * d.magnetizingInductance * ipk * ipk * d.switchingFrequency, WithinRel(60.0, 1e-9));
            CHECK(d.switchingFrequency > lowest);
            lowest = d.switchingFrequency;
        }
        const auto atMin = design_flyback(with_inductance(spec(kVinMin, config), design.magnetizingInductance));
        CHECK_THAT(atMin.switchingFrequency, WithinRel(design.switchingFrequencyAtMinimumInput, 1e-9));
    }
}

TEST_CASE("flyback minimum switching frequency", "[flymodes][design]") {
    for (const std::string mode : {"bcm", "qrm"}) {
        INFO("mode " << mode);
        const auto free = design_flyback(spec(kVinNom, {{"mode", mode}}));
        // Above what the design would fall to: the inductance is reduced until the limit holds at the minimum input.
        const auto held = design_flyback(spec(kVinNom, {{"mode", mode}, {"minimumSwitchingFrequency", 70e3}}));
        REQUIRE(free.switchingFrequencyAtMinimumInput < 70e3);
        CHECK_THAT(held.switchingFrequencyAtMinimumInput, WithinRel(70e3, 1e-6));
        CHECK(held.magnetizingInductance < free.magnetizingInductance);
        CHECK(held.switchingFrequency > 100e3);
        // Below it: nothing changes.
        const auto loose = design_flyback(spec(kVinNom, {{"mode", mode}, {"minimumSwitchingFrequency", 20e3}}));
        CHECK(loose.magnetizingInductance == free.magnetizingInductance);
        CHECK(loose.switchingFrequency == free.switchingFrequency);
        // The design's own inductance, pinned, is accepted; a larger one falls below the limit and is refused.
        const json limited = {{"mode", mode}, {"minimumSwitchingFrequency", 70e3}};
        CHECK_NOTHROW(design_flyback(with_inductance(spec(kVinMin, limited), held.magnetizingInductance)));
        CHECK_THROWS_MATCHES(design_flyback(with_inductance(spec(kVinNom, limited), free.magnetizingInductance)),
                             std::invalid_argument, MessageMatches(ContainsSubstring("Minimum Switching Frequency")));
        CHECK_THROWS_AS(design_flyback(spec(kVinNom, {{"mode", mode}, {"minimumSwitchingFrequency", 200e3}})), std::invalid_argument);
        CHECK_THROWS_AS(design_flyback(spec(kVinNom, {{"mode", mode}, {"minimumSwitchingFrequency", "70k"}})), std::invalid_argument);
        // The mode sets the on-time: a duty cannot be imposed.
        CHECK_THROWS_MATCHES(design_flyback(spec(kVinNom, {{"mode", mode}, {"forcedDutyCycle", 0.3}})),
                             std::invalid_argument, MessageMatches(ContainsSubstring("Duty Cycle")));
    }
    for (const char* mode : {"ccm", "dcm"})
        CHECK_THROWS_AS(design_flyback(spec(kVinNom, {{"mode", mode}, {"minimumSwitchingFrequency", 70e3}})), std::invalid_argument);
}

TEST_CASE("flyback modes are sized for the power of every rail", "[flymodes][design]") {
    for (const std::string mode : {"dcm", "bcm", "qrm"}) {
        INFO("mode " << mode);
        // The same 60 W, on one 12 V rail or split over two: the same transformer energy, so the same inductance.
        const json config = {{"mode", mode}, {"diodeVoltageDrop", 0.7}};
        const auto one = design_flyback(spec(kVinNom, config));
        const auto two = design_flyback(spec(kVinNom, config, {{12.0, 30.0}, {12.0, 30.0}}));
        CHECK_THAT(two.turnsRatio, WithinRel(one.turnsRatio, 1e-12));
        CHECK_THAT(two.magnetizingInductance, WithinRel(one.magnetizingInductance, 1e-9));
        CHECK_THAT(two.dutyCycle, WithinRel(one.dutyCycle, 1e-9));
    }
}

TEST_CASE("flyback modes in ngspice at the minimum, nominal and maximum input", "[flymodes][ngspice]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        WARN("Kirchhoff built without libngspice — the simulation half of this gate did not run");
        return;
    }
    for (const std::string mode : {"dcm", "bcm", "qrm"}) {
        const json config = {{"mode", mode}};
        const auto design = design_flyback(spec(kVinNom, config));
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            json s = with_inductance(spec(vin, config), design.magnetizingInductance);
            const auto d = design_flyback(s);
            // The peak is the ramp from zero, Vin·t_on/L; or, where there is no idle time (bcm), the current that carries
            // the load through the off-time, Io/(n·(1−D)), plus half the ramp, which the rectifier drop puts a little
            // higher. What the switch node's capacitance adds or takes is the current it rings with while the
            // transformer idles, Vor·√(C/L): the limit of the comparison.
            const double ramp = vin * d.dutyCycle / d.switchingFrequency / d.magnetizingInductance;
            const double load = d.outputPower / d.outputVoltage / (d.turnsRatio * (1.0 - d.dutyCycle));
            const double expected = std::max(ramp, load + 0.5 * ramp);
            const double nodeCapacitance = d.resonantCapacitance + requirements_of(Kirchhoff::build_flyback_tas(d), "Cclmp")
                                                                       .at("capacitance").at("nominal").get<double>();
            const double ringing = reflected(d) * std::sqrt(nodeCapacitance / d.magnetizingInductance);
            const Sim sim = simulate(d);
            std::cerr << "[flymodes " << mode << " " << vin << " V] f=" << d.switchingFrequency << " L=" << d.magnetizingInductance
                      << " Ipk sim " << sim.peak << " vs " << expected << " +/- " << ringing << ", Vout " << sim.vout << "\n";
            INFO("mode " << mode << " Vin " << vin);
            CHECK_THAT(sim.peak, WithinAbs(expected, ringing));
        }
    }
}
