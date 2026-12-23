// What a design promises, measured in its own simulation: the output voltage with a turns ratio the user pinned, the
// voltage a switch or a diode is bought for, and the output ripple the capacitor is sized for.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <regex>
#include <sstream>
#include <string>
#include <vector>
#include "Ahb.hpp"
#include "Cuk.hpp"
#include "Dab.hpp"
#include "Flyback.hpp"
#include "IsolatedBuckBoost.hpp"
#include "KirchhoffConfig.hpp"
#include "Psfb.hpp"
#include "Pshb.hpp"
#include "Sepic.hpp"
#include "TasAssembler.hpp"
#include "NgspiceRunner.hpp"
#include "Fidelity.hpp"

using nlohmann::json;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace cfg = Kirchhoff::cfg;

namespace {

constexpr double kVinMin = 36.0, kVinNom = 48.0, kVinMax = 60.0, kFsw = 100e3;
constexpr int kWindow = 100;   // periods

struct Rail { double voltage, power; };

json spec(double vin, const std::vector<Rail>& rails, json config = json::object()) {
    json s;
    s["designRequirements"]["efficiency"] = 1.0;
    s["designRequirements"]["inputVoltage"] = {{"minimum", kVinMin}, {"nominal", kVinNom}, {"maximum", kVinMax}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = kFsw;
    s["designRequirements"]["outputs"] = json::array();
    json powers = json::array();
    for (std::size_t i = 0; i < rails.size(); ++i) {
        s["designRequirements"]["outputs"].push_back({{"name", "out" + std::to_string(i)}, {"voltage", {{"nominal", rails[i].voltage}}}});
        powers.push_back({{"power", rails[i].power}});
    }
    s["operatingPoints"] = json::array({{{"inputVoltage", vin}, {"outputs", powers}}});
    s["config"] = std::move(config);
    return s;
}

json with_ratio(json s, double n) {
    s["designRequirements"]["turnsRatios"] = json::array({{{"nominal", n}}});
    return s;
}

std::string num(double v) { std::ostringstream o; o.precision(12); o << v; return o.str(); }

// The last 100 periods of a run long enough to settle: 10 time constants of the output, 400 periods at least.
struct Settled {
    Kirchhoff::NgspiceRunResult run;
    double from, to;
    double mean(const std::string& v) const { const auto a = run.average(v, from, to); REQUIRE(a.has_value()); return *a; }
    // Node a minus node b ("" = ground) at a point of the switching cycle (0 = turn-on), averaged over the window's
    // cycles. A point inside an interval reads the voltage a part blocks, not the spike of the ideal transformer's
    // residual leakage at the edge; and the cycles average the ideal circuit's slow, undamped oscillation out.
    double at_phase(double phase, const std::string& a, const std::string& b = "") const {
        const auto& x = samples(a);
        const std::vector<double>* y = b.empty() ? nullptr : &samples(b);
        double sum = 0.0;
        for (int k = 0; k < kWindow; ++k) {
            const double t = from + (k + phase) / kFsw;
            const auto i = static_cast<std::size_t>(std::lower_bound(run.time.begin(), run.time.end(), t) - run.time.begin());
            REQUIRE(i > 0);
            REQUIRE(i < run.time.size());
            const double w = (t - run.time[i - 1]) / (run.time[i] - run.time[i - 1]);
            auto value = [&](std::size_t j) { return x[j] - (y ? (*y)[j] : 0.0); };
            sum += value(i - 1) + w * (value(i) - value(i - 1));
        }
        return sum / kWindow;
    }
    const std::vector<double>& samples(const std::string& node) const {
        for (const auto& kv : run.vectors) {
            std::string k = kv.first;
            std::transform(k.begin(), k.end(), k.begin(), ::tolower);
            const auto dot = k.rfind("." + node);
            if (k == node || k == "v(" + node + ")" || (dot != std::string::npos && dot + 1 + node.size() == k.size())) return kv.second;
        }
        throw std::runtime_error("no node " + node);
    }
};

Settled simulate(const json& tas, double outputTimeConstant) {
    std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    const double period = 1.0 / kFsw, stop = std::max(400.0 * period, 10.0 * outputTimeConstant), step = period / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + num(step) + " " + num(stop) + " 0 " + num(step));
    Settled s{Kirchhoff::run_ngspice_in_process(deck), stop - kWindow * period, stop};
    INFO("ngspice: " << s.run.error);
    REQUIRE(s.run.success);
    return s;
}

double rated_voltage(const json& tas, const std::string& name, const char* key) {
    for (const auto& stage : tas.at("topology").at("stages"))
        if (stage.contains("circuit") && stage.at("circuit").contains("components"))
            for (const auto& c : stage.at("circuit").at("components"))
                if (c.at("name") == name) return c.at("data").at("inputs").at("designRequirements").at(key).get<double>();
    throw std::runtime_error("no component " + name);
}

} // namespace

TEST_CASE("flyback: a pinned turns ratio still delivers the voltage asked for", "[promises][flyback]") {
    const double derived = Kirchhoff::design_flyback(spec(kVinNom, {{12.0, 24.0}})).turnsRatio;
    for (double n : {derived, 2.0, 4.0})
        for (double vin : {kVinMin, kVinMax}) {
            INFO("ratio " << n << " Vin " << vin);
            const auto d = Kirchhoff::design_flyback(with_ratio(spec(vin, {{12.0, 24.0}}), n));
            CHECK(d.turnsRatio == n);
            const double vout = simulate(Kirchhoff::build_flyback_tas(d), d.loadResistance * d.outputCapacitance).mean("v(Vout)");
            CHECK_THAT(vout, WithinAbs(12.0, 0.01 * 12.0));   // the 1 % the output is allowed to ripple
        }
    // Pinning the ratio the design finds by itself changes nothing at the operating point.
    const auto free = Kirchhoff::design_flyback(spec(kVinNom, {{12.0, 24.0}}));
    const auto same = Kirchhoff::design_flyback(with_ratio(spec(kVinNom, {{12.0, 24.0}}), derived));
    CHECK(same.dutyCycle == free.dutyCycle);
}

TEST_CASE("isolated Cuk: the switch and the rectifier are bought for the voltage they block", "[promises][cuk]") {
    for (double n : {0.5, 1.0, 4.0}) {
        INFO("ratio " << n);
        const auto d = Kirchhoff::design_cuk(spec(kVinMax, {{12.0, 24.0}}, {{"isolated", true}, {"turnsRatio", n}}));
        const json tas = Kirchhoff::build_cuk_tas(d);
        const Settled s = simulate(tas, d.loadResistance * d.outputCapacitance);
        CHECK_THAT(std::fabs(s.mean("v(Vout)")), WithinAbs(12.0, 0.01 * 12.0));
        const double sw = rated_voltage(tas, "Q1", "ratedDrainSourceVoltage"), rect = rated_voltage(tas, "D1", "ratedReverseVoltage");
        CHECK_THAT(sw * cfg::v_derate_mosfet(d.config), WithinRel(kVinMax + n * 12.0, 1e-9));
        CHECK_THAT(rect * cfg::v_derate_diode(d.config), WithinRel(kVinMax / n + 12.0, 1e-9));
        // What they block in the simulation, in the middle of the interval they are off: the calculated voltage,
        // give or take the ripple the coupling capacitors are sized for (couplingCapRipple, 5 %).
        CHECK_THAT(s.at_phase(0.5 * (1.0 + d.dutyCycle), "nodea"), WithinRel(kVinMax + n * 12.0, 0.05));
        CHECK_THAT(-s.at_phase(0.5 * d.dutyCycle, "nodeb"), WithinRel(kVinMax / n + 12.0, 0.05));
    }
}

TEST_CASE("isolated Cuk: the transformer's windings agree with its turns ratio and pass the output power", "[promises][cuk]") {
    for (double n : {0.5, 4.0}) {
        INFO("ratio " << n);
        const auto d = Kirchhoff::design_cuk(spec(kVinNom, {{12.0, 24.0}}, {{"isolated", true}, {"turnsRatio", n}}));
        const json tas = Kirchhoff::build_cuk_tas(d);
        json inputs;
        for (const auto& stage : tas.at("topology").at("stages"))
            if (stage.contains("circuit") && stage.at("circuit").contains("components"))
                for (const auto& c : stage.at("circuit").at("components"))
                    if (c.at("name") == "T1") inputs = c.at("data").at("inputs");
        REQUIRE_FALSE(inputs.is_null());
        const json& w = inputs.at("operatingPoints").at(0).at("excitationsPerWinding");
        REQUIRE(w.size() == 2);
        CHECK_THAT(w[0]["voltage"]["processed"]["peakToPeak"].get<double>() / w[1]["voltage"]["processed"]["peakToPeak"].get<double>(),
                   WithinRel(n, 1e-9));
        for (const auto& e : w) {
            const json &v = e.at("voltage").at("waveform"), &i = e.at("current").at("waveform");
            double power = 0.0, meanCurrent = 0.0;
            for (std::size_t k = 1; k < v["time"].size(); ++k) {
                const double dt = v["time"][k].get<double>() - v["time"][k - 1].get<double>();
                const double i0 = i["data"][k - 1], i1 = i["data"][k], v0 = v["data"][k - 1];
                power += v0 * 0.5 * (i0 + i1) * dt * kFsw;
                meanCurrent += 0.5 * (i0 + i1) * dt * kFsw;
            }
            CHECK_THAT(power, WithinRel(2.0 * (12.0 + d.diodeDrop), 1e-9));   // the 2 A output and the rectifier's drop
            CHECK_THAT(meanCurrent, WithinAbs(0.0, 1e-9));                   // fed through a capacitor
        }
    }
}

TEST_CASE("isolated buck-boost: the primary diode is bought for the input plus the negative rail", "[promises][isolated_buck_boost]") {
    const auto d = Kirchhoff::design_isolated_buck_boost(spec(kVinMax, {{36.0, 12.0}, {12.0, 24.0}}));
    const json tas = Kirchhoff::build_isolated_buck_boost_tas(d);
    const Settled s = simulate(tas, d.loadResistance * d.outputCapacitance);
    const double rated = rated_voltage(tas, "Dpri", "ratedReverseVoltage");
    CHECK_THAT(rated * cfg::v_derate_diode(d.config), WithinRel(kVinMax + 36.0, 1e-9));
    const double blocked = s.at_phase(0.5 * d.dutyCycle, "pri_in", "vout");   // while the switch is on
    CHECK(blocked <= rated);
    CHECK_THAT(blocked, WithinRel(kVinMax + 36.0, 0.01));                      // the 1 % the rail may ripple
}

TEST_CASE("SEPIC: the output capacitor holds the ripple it is sized for over the input range", "[promises][sepic]") {
    for (double vin : {kVinMin, kVinNom, kVinMax}) {
        const auto d = Kirchhoff::design_sepic(spec(vin, {{12.0, 24.0}}));
        const Settled s = simulate(Kirchhoff::build_sepic_tas(d), d.loadResistance * d.outputCapacitance);
        // While the switch is on the capacitor alone feeds the load: what the output falls by is its ripple.
        const double ripple = s.at_phase(0.0, "vout") - s.at_phase(d.dutyCycle, "vout");
        INFO("Vin " << vin << " ripple " << ripple << " V, mean " << s.mean("v(Vout)"));
        CHECK(ripple <= 0.01 * 12.0);
        if (vin == kVinMin) CHECK_THAT(ripple, WithinRel(0.01 * 12.0, 0.01));   // and no larger capacitor than that
    }
}

// One converter covers the input range: the same transformer and inductors at every input voltage, and the output stays
// where it was asked. The designs' equations leave out the dead time, two per period, so the output may be off by as much
// as that share of the period moves it, and by no more.
namespace {
template <class Design> void check_same_parts(const Design& a, const Design& b) {
    CHECK(a.turnsRatio == b.turnsRatio);
    CHECK_THAT(a.magnetizingInductance, WithinRel(b.magnetizingInductance, 1e-12));
}
}  // namespace

TEST_CASE("asymmetric half bridge: one transformer holds the output over the input range", "[promises][ahb]") {
    for (const char* rectifier : {"fullBridge", "ahbFlyback"}) {
        const auto lowest = Kirchhoff::design_ahb(spec(kVinMin, {{12.0, 24.0}}, {{"rectifierType", rectifier}}));
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            INFO(rectifier << " Vin " << vin);
            const auto d = Kirchhoff::design_ahb(spec(vin, {{12.0, 24.0}}, {{"rectifierType", rectifier}}));
            check_same_parts(d, lowest);
            CHECK(d.outputInductance == lowest.outputInductance);
            CHECK(d.dcBlockingCapacitance == lowest.dcBlockingCapacitance);
            const double D = d.dutyCycle, dead = 2.0 * d.deadFraction;
            // Vo = D*Vin/n for the flyback variant, 2*D*(1-D)*Vin/n for the others: relative change per change of D.
            const double sensitivity = d.ahbFlyback ? 1.0 / D : (1.0 - 2.0 * D) / (D * (1.0 - D));
            const double vout = simulate(Kirchhoff::build_ahb_tas(d), d.loadResistance * d.outputCapacitance).mean("v(Vout)");
            CHECK_THAT(vout, WithinRel(12.0, sensitivity * dead));
        }
    }
}

TEST_CASE("phase-shifted bridges: one transformer holds the output over the input range", "[promises][psfb][pshb]") {
    const auto check = [](auto design, auto build, auto deadShare) {
        const auto lowest = design(spec(kVinMin, {{12.0, 24.0}}));
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            INFO("Vin " << vin);
            const auto d = design(spec(vin, {{12.0, 24.0}}));
            check_same_parts(d, lowest);
            CHECK(d.seriesInductance == lowest.seriesInductance);
            CHECK(d.outputInductance == lowest.outputInductance);
            const double vout = simulate(build(d), d.loadResistance * d.outputCapacitance).mean("v(Vout)");
            CHECK_THAT(vout, WithinRel(12.0, deadShare(d) / d.commandedDuty));
        }
    };
    SECTION("full bridge") {
        check(Kirchhoff::design_psfb, Kirchhoff::build_psfb_tas, [](const auto& d) { return 2.0 * (0.5 - d.switchDuty); });
    }
    SECTION("half bridge") {   // its outer switches also conduct 0.005 of the period longer than commanded (ABT #3572)
        check(Kirchhoff::design_pshb, Kirchhoff::build_pshb_tas, [](const auto& d) { return 2.0 * (d.deadFraction + 0.005); });
    }
}

TEST_CASE("dual active bridge: one transformer and inductor hold the output over the input range", "[promises][dab]") {
    const auto lowest = Kirchhoff::design_dab(spec(kVinMin, {{12.0, 24.0}}));
    CHECK_THAT(lowest.phaseShiftDeg, WithinRel(25.0, 1e-9));   // the design's shift, where the power needs the most
    for (double vin : {kVinMin, kVinNom, kVinMax}) {
        INFO("Vin " << vin);
        const auto d = Kirchhoff::design_dab(spec(vin, {{12.0, 24.0}}));
        check_same_parts(d, lowest);
        CHECK(d.seriesInductance == lowest.seriesInductance);
        const double phi = d.phaseShiftDeg / 180.0;
        const double sensitivity = (1.0 - 2.0 * phi) / (phi * (1.0 - phi));   // the power goes with phi*(1 - phi)
        const double vout = simulate(Kirchhoff::build_dab_tas(d), d.loadResistance * d.outputCapacitance).mean("v(Vout)");
        CHECK_THAT(vout, WithinRel(12.0, sensitivity * 2.0 * 2.0 * (0.5 - d.switchDuty)));   // in half periods
    }
}

TEST_CASE("bridges: a ratio that cannot reach the output at the lowest input is refused", "[promises][ahb][psfb][pshb]") {
    const json s = with_ratio(spec(kVinNom, {{12.0, 24.0}}), 2.9);
    CHECK_NOTHROW(Kirchhoff::design_psfb(with_ratio(s, 2.0)));
    CHECK_THROWS_WITH(Kirchhoff::design_psfb(s), Catch::Matchers::ContainsSubstring("lowest input voltage"));
    CHECK_THROWS_WITH(Kirchhoff::design_pshb(s), Catch::Matchers::ContainsSubstring("lowest input voltage"));
    CHECK_THROWS_WITH(Kirchhoff::design_ahb(s), Catch::Matchers::ContainsSubstring("cannot be reached"));
}
