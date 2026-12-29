// What a design promises, measured in its own simulation: the output voltage with a turns ratio the user pinned, the
// voltage a switch or a diode is bought for, and the output ripple the capacitor is sized for.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include "Acf.hpp"
#include "Ahb.hpp"
#include "Cllc.hpp"
#include "Clllc.hpp"
#include "Cuk.hpp"
#include "Dab.hpp"
#include "Flyback.hpp"
#include "Forward.hpp"
#include "Fsbb.hpp"
#include "HardSwitchedBridge.hpp"
#include "IsolatedBuck.hpp"
#include "IsolatedBuckBoost.hpp"
#include "KirchhoffConfig.hpp"
#include "Psfb.hpp"
#include "Llc.hpp"
#include "Pshb.hpp"
#include "PushPull.hpp"
#include "Sepic.hpp"
#include "Src.hpp"
#include "TasAssembler.hpp"
#include "TwoSwitchForward.hpp"
#include "Weinberg.hpp"
#include "Zeta.hpp"
#include "conduction.hpp"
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
    // Peak to peak of a node within one switching cycle, averaged over the window's cycles.
    double ripple(const std::string& node) const {
        const auto& x = samples(node);
        double sum = 0.0;
        for (int k = 0; k < kWindow; ++k) {
            double low = std::numeric_limits<double>::max(), high = std::numeric_limits<double>::lowest();
            for (std::size_t i = 0; i < run.time.size(); ++i)
                if (run.time[i] >= from + k / kFsw && run.time[i] <= from + (k + 1) / kFsw) {
                    low = std::min(low, x[i]);
                    high = std::max(high, x[i]);
                }
            sum += high - low;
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
    const double period = 1.0 / kFsw, step = period / 200.0;
    const double stop = std::max(400.0, std::ceil(10.0 * outputTimeConstant / period)) * period;   // whole periods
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

// The output capacitor is sized for the 1 % the output may ripple, at the input voltage where it ripples most: the same
// capacitor at every input voltage, and that ripple is what the simulation shows. Within 5 % where the inductor's
// triangle is all there is; the open-loop decks' dead times (which the sizing equations leave out) move the rest.
TEST_CASE("output capacitors hold the ripple they are sized for over the input range", "[promises][output_capacitor]") {
    const auto check = [](auto design, auto build, const std::vector<Rail>& rails, json config, double tolerance) {
        const double capacitance = design(spec(kVinNom, rails, config)).outputCapacitance;
        double worst = 0.0;
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            const auto d = design(spec(vin, rails, config));
            CHECK_THAT(d.outputCapacitance, WithinRel(capacitance, 1e-12));
            const Settled s = simulate(build(d), d.loadResistance * d.outputCapacitance);
            const double ripple = s.ripple("vout") / rails[0].voltage;
            UNSCOPED_INFO("Vin " << vin << " C " << d.outputCapacitance << " mean " << s.mean("v(Vout)") << " ripple " << ripple);
            worst = std::max(worst, ripple);
        }
        CHECK_THAT(worst, WithinRel(0.01, tolerance));
        config["outputCapacitance"] = rails.size() == 1 ? json(123e-6) : json(std::vector<double>(rails.size(), 123e-6));
        CHECK(design(spec(kVinNom, rails, config)).outputCapacitance == 123e-6);
        config.erase("outputCapacitance");
        config["outputRippleFraction"] = 0.02;
        CHECK_THAT(design(spec(kVinNom, rails, config)).outputCapacitance, WithinRel(0.5 * capacitance, 1e-12));
    };
    const std::vector<Rail> one{{12.0, 24.0}}, two{{12.0, 24.0}, {5.0, 5.0}};
    const json none = json::object();
    SECTION("forward") { check(Kirchhoff::design_forward, Kirchhoff::build_forward_tas, one, none, 0.05); }
    SECTION("two-switch forward") { check(Kirchhoff::design_two_switch_forward, Kirchhoff::build_two_switch_forward_tas, one, none, 0.05); }
    SECTION("active clamp forward") { check(Kirchhoff::design_acf, Kirchhoff::build_acf_tas, one, none, 0.05); }
    SECTION("push-pull") { check(Kirchhoff::design_push_pull, Kirchhoff::build_push_pull_tas, one, none, 0.10); }   // its output sits 3.5 % high
    SECTION("half bridge") { check(Kirchhoff::design_half_bridge, Kirchhoff::build_half_bridge_tas, one, none, 0.05); }
    SECTION("full bridge") { check(Kirchhoff::design_full_bridge, Kirchhoff::build_full_bridge_tas, one, none, 0.05); }
    SECTION("full bridge, current doubler") { check(Kirchhoff::design_full_bridge, Kirchhoff::build_full_bridge_tas, one, json{{"rectifierType", "currentDoubler"}}, 0.05); }
    SECTION("phase-shifted full bridge") { check(Kirchhoff::design_psfb, Kirchhoff::build_psfb_tas, one, none, 0.05); }
    SECTION("phase-shifted full bridge, current doubler") { check(Kirchhoff::design_psfb, Kirchhoff::build_psfb_tas, one, json{{"rectifierType", "currentDoubler"}}, 0.05); }
    SECTION("phase-shifted half bridge") { check(Kirchhoff::design_pshb, Kirchhoff::build_pshb_tas, one, none, 0.05); }
    SECTION("asymmetric half bridge") { check(Kirchhoff::design_ahb, Kirchhoff::build_ahb_tas, one, none, 0.05); }
    SECTION("asymmetric half bridge, current doubler") { check(Kirchhoff::design_ahb, Kirchhoff::build_ahb_tas, one, json{{"rectifierType", "currentDoubler"}}, 0.05); }
    SECTION("asymmetric half bridge, flyback") { check(Kirchhoff::design_ahb, Kirchhoff::build_ahb_tas, one, json{{"rectifierType", "ahbFlyback"}}, 0.10); }   // the dead time adds to the unfed on-time
    SECTION("dual active bridge") { check(Kirchhoff::design_dab, Kirchhoff::build_dab_tas, one, none, 0.06); }
    SECTION("isolated buck") { check(Kirchhoff::design_isolated_buck, Kirchhoff::build_isolated_buck_tas, two, none, 0.25); }   // the winding current is not flat: less charge than sized for
    SECTION("isolated buck-boost") { check(Kirchhoff::design_isolated_buck_boost, Kirchhoff::build_isolated_buck_boost_tas, two, none, 0.05); }
    SECTION("four-switch buck-boost, boost") { check(Kirchhoff::design_fsbb, Kirchhoff::build_fsbb_tas, {{72.0, 72.0}}, none, 0.05); }
    SECTION("four-switch buck-boost, buck") { check(Kirchhoff::design_fsbb, Kirchhoff::build_fsbb_tas, one, none, 0.05); }
}

// A capacitor's requirements state the ripple current it must carry, for the input voltage where it is largest: what the
// simulation puts through it. `low` and `high` bound stated / simulated rms.
namespace {
// The frequency a design is simulated at: a resonant converter's own, the requested one for the others.
template <class D, class = void> struct SimulatedFrequency { static double of(const D&) { return kFsw; } };
template <class D> struct SimulatedFrequency<D, std::void_t<decltype(std::declval<const D&>().operatingFrequency)>> {
    static double of(const D& d) { return d.operatingFrequency; }
};

// `clamping`: an active clamp's capacitor carries the converter's current while its switch conducts; at the switching edges
// only the simulation's own node capacitor loads it. All of the interval counts: its first microampere-seconds are the
// leakage's current, not a needle (ABT #4227).
double capacitor_rms(const Settled& s, const std::string& name, double frequency, std::optional<Conduction> clamping = std::nullopt) {
    std::string lower = "c" + name;   // the device in its brick's subcircuit: @c.x<brick>.c<name>[i]
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
    const std::vector<double>* current = nullptr;
    for (const auto& [vector, values] : s.run.vectors)
        if (vector.rfind("@c", 0) == 0 && vector.size() > lower.size() + 4 &&
            vector.compare(vector.size() - lower.size() - 4, lower.size() + 4, "." + lower + "[i]") == 0) current = &values;
    INFO("capacitor " << name);
    REQUIRE(current);
    // Read at 400 points of every cycle, without the largest 2 %: the needles at the switching edges are the near-ideal
    // transformer's, not the converter's. Each cycle about its own mean: the lossless circuit also swings slowly.
    double sum = 0.0;
    std::vector<double> cycle(400);
    const int cycles = static_cast<int>(kWindow / kFsw * frequency);
    for (int k = 0; k < cycles; ++k) {
        double mean = 0.0;
        for (std::size_t p = 0; p < cycle.size(); ++p) {
            const double t = s.from + (k + (p + 0.5) / cycle.size()) / frequency;
            const auto i = static_cast<std::size_t>(std::lower_bound(s.run.time.begin(), s.run.time.end(), t) - s.run.time.begin());
            REQUIRE((i > 0 && i < s.run.time.size()));
            const double w = (t - s.run.time[i - 1]) / (s.run.time[i] - s.run.time[i - 1]);
            cycle[p] = (*current)[i - 1] + w * ((*current)[i] - (*current)[i - 1]);
            const double phase = (p + 0.5) / cycle.size();
            if (clamping && !(phase >= clamping->startFraction && phase < clamping->startFraction + clamping->onFraction)) cycle[p] = 0.0;
        }
        std::sort(cycle.begin(), cycle.end(), [](double a, double b) { return std::fabs(a) < std::fabs(b); });
        const std::size_t kept = clamping ? cycle.size() : cycle.size() * 98 / 100;
        for (std::size_t p = 0; p < kept; ++p) mean += cycle[p] / kept;
        double square = 0.0;
        for (std::size_t p = 0; p < kept; ++p) square += (cycle[p] - mean) * (cycle[p] - mean) / kept;
        sum += std::sqrt(square);
    }
    return sum / cycles;
}
std::map<std::string, json> stated_capacitors(const json& tas) {
    std::map<std::string, json> found;
    for (const auto& stage : tas.at("topology").at("stages"))
        for (const auto& c : stage.at("circuit").value("components", json::array())) {
            const json& data = c.at("data");
            if (!data.contains("capacitor") || !data.contains("inputs")) continue;
            const json& dr = data.at("inputs").at("designRequirements");
            if (dr.contains("minimumRippleCurrent") && dr.value("role", "") != "snubber") found[c.at("name").get<std::string>()] = dr;
        }
    return found;
}
}  // namespace

// The active clamp's switch, in a converter that has one (the Zeta's Cc is its coupling capacitor).
static std::optional<Conduction> clamp_conduction(const json& tas) {
    for (const auto& st : tas.at("simulation").at("stimulus"))
        if (st.at("component") == "Sc") return conduction(st.at("waveform"));
    return std::nullopt;
}

TEST_CASE("capacitors state the ripple current they carry", "[promises][capacitor_current]") {
    const auto check = [](auto design, auto build, const std::vector<Rail>& rails, json config,
                          const std::set<std::string>& names, double low, double high, bool fixedInput = false) {
        std::map<std::string, double> worst;
        std::map<std::string, json> stated;
        for (double vin : fixedInput ? std::vector<double>{kVinNom} : std::vector<double>{kVinMin, kVinNom, kVinMax}) {
            json s0 = spec(vin, rails, config);
            if (fixedInput) s0["designRequirements"]["inputVoltage"] = {{"nominal", kVinNom}};
            const auto d = design(s0);
            const json tas = build(d);
            for (const auto& [name, dr] : stated_capacitors(tas))   // the resonant converters' follow the input voltage
                if (!stated.count(name) || dr.at("minimumRippleCurrent") > stated.at(name).at("minimumRippleCurrent")) stated[name] = dr;
            const Settled s = simulate(tas, d.loadResistance * d.outputCapacitance);
            for (const auto& name : names) {
                const double rms = capacitor_rms(s, name, SimulatedFrequency<std::decay_t<decltype(d)>>::of(d),
                                                 name == "Cc" ? clamp_conduction(tas) : std::nullopt);
                UNSCOPED_INFO("at Vin " << vin << " (output " << s.mean("v(Vout)") << " V) " << name << " carries " << rms << " A");
                worst[name] = std::max(worst[name], rms);
            }
        }
        std::set<std::string> found;
        for (const auto& [name, dr] : stated) found.insert(name);
        CHECK(found == names);
        for (const auto& [name, dr] : stated) {
            const double rms = dr.at("minimumRippleCurrent").get<double>();
            INFO(name << ": stated " << rms << " A, simulated " << worst[name] << " A, ratio " << rms / worst[name]
                      << ", largest ESR " << dr.value("maximumEsr", 0.0));
            CHECK(rms >= low * worst[name]);
            CHECK(rms <= high * worst[name]);
        }
    };
    const std::vector<Rail> one{{12.0, 24.0}}, two{{12.0, 24.0}, {5.0, 5.0}};
    const json none = json::object();
#define KH_SECTION(name, topology, ...) SECTION(name) { check(Kirchhoff::design_##topology, Kirchhoff::build_##topology##_tas, __VA_ARGS__); }
    using Names = std::set<std::string>;
    KH_SECTION("forward", forward, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("forward, two outputs", forward, two, none, Names({"Cout", "Cout2"}), 0.95, 1.05)
    KH_SECTION("two-switch forward", two_switch_forward, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("active clamp forward", acf, one, none, Names({"Cout", "Cc"}), 0.95, 1.05)
    KH_SECTION("push-pull", push_pull, one, none, Names({"Cout"}), 0.95, 1.15)   // its output sits 3.5 % high, so its inductor ripples less
    KH_SECTION("half bridge", half_bridge, one, none, Names({"Cout", "CsHi", "CsLo"}), 0.95, 1.05)
    KH_SECTION("full bridge", full_bridge, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("full bridge, current doubler", full_bridge, one, json{{"rectifierType", "currentDoubler"}}, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("phase-shifted full bridge", psfb, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("phase-shifted half bridge", pshb, one, none, Names({"Cout", "CsHi", "CsLo"}), 0.94, 1.05)   // its output sits 4 % high (ABT #3572)
    KH_SECTION("asymmetric half bridge", ahb, one, none, Names({"Cout", "Cb"}), 0.95, 1.05)
    KH_SECTION("asymmetric half bridge, flyback", ahb, one, (json{{"rectifierType", "ahbFlyback"}, {"leakageInductance", 1.2e-6}}), Names({"Cout", "Cb"}), 0.95, 1.25)   // stated for the half sine of a full resonance
    KH_SECTION("dual active bridge", dab, one, none, Names({"Cout"}), 0.95, 1.20)   // its peaks are among the points left out
    KH_SECTION("isolated buck", isolated_buck, two, none, Names({"Cpri", "Csec"}), 0.95, 1.30)   // its secondary sits a rectifier drop below 5 V, and only the rectifier damps the model
    KH_SECTION("isolated buck-boost", isolated_buck_boost, two, none, Names({"Cpri", "Csec"}), 0.95, 1.15)   // its secondary sits a rectifier drop below 5 V
    KH_SECTION("SEPIC", sepic, one, none, Names({"Cs", "Cout"}), 0.95, 1.05)
    KH_SECTION("Cuk", cuk, one, none, Names({"C1", "Cout"}), 0.95, 1.05)
    KH_SECTION("Cuk, isolated", cuk, one, json{{"isolated", true}}, Names({"C1", "C1b", "Cout"}), 0.95, 1.05)
    KH_SECTION("Zeta", zeta, one, none, Names({"Cc", "Cout"}), 0.95, 1.05)
    KH_SECTION("Weinberg", weinberg, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("four-switch buck-boost, boost", fsbb, {{72.0, 72.0}}, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("four-switch buck-boost, buck", fsbb, one, none, Names({"Cout"}), 0.95, 1.05)
    KH_SECTION("LLC", llc, one, (json{{"inductanceRatio", 3.0}}), Names({"Cout", "Cr", "Chi", "Clo"}), 0.95, 1.05)
    KH_SECTION("LLC, voltage doubler", llc, one, (json{{"rectifierType", "voltageDoubler"}, {"inductanceRatio", 3.0}}), Names({"Cohi", "Colo", "Cr", "Chi", "Clo"}), 0.95, 1.05)
    KH_SECTION("SRC", src, one, none, Names({"Cout", "Cr", "Chi", "Clo"}), 0.95, 1.05)
    // At one input voltage: away from it the CLLC still misses its output (ABT #4084).
    KH_SECTION("CLLC", cllc, one, none, Names({"Cout", "Cr1", "Cr2"}), 0.95, 1.15, true)   // its output sits 6 % low
    KH_SECTION("CLLLC", clllc, one, none, Names({"Cout", "Cr1", "Cr2"}), 0.95, 1.05)
#undef KH_SECTION
}

// One converter for the whole input range (ABT #4006): the transformer and the tank do not depend on which input voltage
// of the range the operating point states, and a range no ratio covers is refused.
TEST_CASE("LLC, CLLC, CLLLC: one transformer and tank over the input range", "[promises][input_range]") {
    const auto check = [](auto design, auto parts, json config) {
        const std::vector<double> nominalParts = parts(design(spec(kVinNom, {{12.0, 24.0}}, config)));
        for (double vin : {kVinMin, kVinMax}) {
            const std::vector<double> at = parts(design(spec(vin, {{12.0, 24.0}}, config)));
            REQUIRE(at.size() == nominalParts.size());
            for (size_t i = 0; i < at.size(); ++i) {
                INFO("Vin " << vin << " part " << i << ": " << at[i] << ", at the nominal input " << nominalParts[i]);
                CHECK(std::abs(at[i] - nominalParts[i]) <= 1e-9 * nominalParts[i]);
            }
        }
    };
    const auto twoSided = [](const auto& d) {
        return std::vector<double>{d.turnsRatio, d.magnetizingInductance, d.primaryResonantInductance, d.primaryResonantCapacitance,
                                   d.secondaryResonantInductance, d.secondaryResonantCapacitance, d.outputCapacitance};
    };
    const auto llc = [](const auto& d) {
        return std::vector<double>{d.turnsRatio, d.magnetizingInductance, d.resonantInductance, d.resonantCapacitance, d.outputCapacitance};
    };
    SECTION("LLC") { check(Kirchhoff::design_llc, llc, json::object()); }
    SECTION("CLLC") { check(Kirchhoff::design_cllc, twoSided, json::object()); }
    SECTION("CLLLC") { check(Kirchhoff::design_clllc, twoSided, json::object()); }
    SECTION("the default LLC tank cannot cover 20-60 V") {
        for (double vin : {20.0, kVinNom, kVinMax}) {
            json wide = spec(vin, {{12.0, 24.0}}, json::object());
            wide["designRequirements"]["inputVoltage"]["minimum"] = 20.0;
            CHECK_THROWS_AS(Kirchhoff::design_llc(wide), std::invalid_argument);
        }
    }
}

// The resonant converters: at the lowest frequency they run at, which is the resonance here. The dead time shortens the
// current pulses, so the ripple comes out up to 7 % larger; `least` is how much of the 1 % the simulation shows.
TEST_CASE("resonant converters: the output capacitor holds the ripple it is sized for", "[promises][output_capacitor][resonant]") {
    const auto check = [](auto design, auto build, json config, double least) {
        json s = spec(kVinNom, {{12.0, 24.0}}, config);
        s["designRequirements"]["inputVoltage"] = {{"nominal", kVinNom}};
        const auto d = design(s);
        const Settled run = simulate(build(d), d.loadResistance * d.outputCapacitance);
        const double ripple = run.ripple("vout") / 12.0;
        UNSCOPED_INFO("C " << d.outputCapacitance << " mean " << run.mean("v(Vout)") << " ripple " << ripple);
        CHECK(ripple <= 0.0107);
        CHECK(ripple >= 0.01 * least);
        s["config"]["outputCapacitance"] = 123e-6;
        CHECK(design(s).outputCapacitance == 123e-6);
    };
    const json band{{"resonantBandMin", kFsw}, {"resonantBandMax", kFsw}};
    auto with = [&](json extra) { extra.update(band); return extra; };
    SECTION("LLC") { check(Kirchhoff::design_llc, Kirchhoff::build_llc_tas, band, 0.93); }
    SECTION("LLC, full-bridge rectifier") { check(Kirchhoff::design_llc, Kirchhoff::build_llc_tas, with({{"rectifierType", "fullBridge"}}), 0.93); }
    SECTION("LLC, voltage doubler") { check(Kirchhoff::design_llc, Kirchhoff::build_llc_tas, with({{"rectifierType", "voltageDoubler"}}), 0.93); }
    SECTION("LLC, current doubler") { check(Kirchhoff::design_llc, Kirchhoff::build_llc_tas, with({{"rectifierType", "currentDoubler"}}), 0.0); }   // its two inductors' ripples cancel
    SECTION("SRC") { check(Kirchhoff::design_src, Kirchhoff::build_src_tas, json::object(), 0.70); }   // its current is flatter than a half sine
    SECTION("CLLC") { check(Kirchhoff::design_cllc, Kirchhoff::build_cllc_tas, json::object(), 0.92); }   // its output sits 6 % low
    SECTION("CLLLC") { check(Kirchhoff::design_clllc, Kirchhoff::build_clllc_tas, json::object(), 0.93); }
}

// ABT #3485: with nothing on the rectifier's leg nodes the start-up aborted ("Timestep too small") at most input
// voltages and output capacitors.
TEST_CASE("CLLC: the simulation runs over the input range and the output capacitor", "[promises][cllc][leg-cap]") {
    for (double capacitance : {60e-6, 100e-6, 220e-6})
        for (double vin : {kVinMin, kVinNom, kVinMax}) {
            INFO("Cout " << capacitance << " Vin " << vin);
            const auto d = Kirchhoff::design_cllc(spec(vin, {{12.0, 24.0}}, {{"outputCapacitance", capacitance}}));
            simulate(Kirchhoff::build_cllc_tas(d), d.loadResistance * d.outputCapacitance);
        }
}
