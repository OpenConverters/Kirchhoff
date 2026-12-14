// CIAS state natures in a circuit, run in-process through libngspice and checked against an ODE reference.
//
// CIAS emitted the generic behavioral 'charge' and 'flux' natures, and the datasheet L(I) flux table, as
// ngspice B I=ddt(Q) / V=ddt(Psi). ngspice's ddt() is not integrated by the transient method: PTddt
// (ptfuncs.c) is a finite difference over PREVIOUS accepted time points and its parse-tree derivative is 0
// (inpptree.c PTF_DDT), so the element's current (or voltage) is explicit, lagged and absent from the
// Jacobian. CIAS now holds the state on a real capacitor through a scaled aux node in the Norton form of
// piecewiseLinearCharge (no voltage-source branch carries the capacitor current; the derivative passes a
// first-order lag of kPwlChargeTau = 1e-14 s). The scale is 1/(the largest slope): for an expression, over the
// variable range its record states (behavioral.variableRange); for the L(I) table, 1/L_max.
// Each case below steps a source through a resistor into one such element and
// compares the simulated waveform with an RK4 integration of the same ODE, with and without the
// '.options cshunt' real Kirchhoff decks set.

#include "NgspiceRunner.hpp"
#include "CiasCircuitConverter.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

using nlohmann::json;

namespace {

json pin_port_net(const std::string& net, const std::string& comp, const std::string& pin, const std::string& port) {
    return {{"name", net}, {"endpoints", json::array({{{"component", comp}, {"pin", pin}}, {{"port", port}}})}};
}

// A one-element brick 'dut' with ports a, b.
json behavioral_brick(const std::string& nature, const std::string& expression) {
    json beh = {{"behavioral", {{"nature", nature}, {"expression", expression}}},
                {"inputs", {{"designRequirements", json::object()}}}};
    return {{"name", "dut"},
            {"ports", json::array({{{"name", "a"}}, {{"name", "b"}}})},
            {"components", json::array({{{"name", "X1"}, {"data", beh}}})},
            {"connections", json::array({pin_port_net("na", "X1", "1", "a"), pin_port_net("nb", "X1", "2", "b")})}};
}

json inductor_table_brick(const json& points) {
    json mag = {{"magnetic",
                 {{"manufacturerInfo",
                   {{"name", "Wurth Elektronik"}, {"reference", "test-LI"},
                    {"datasheetInfo",
                     {{"electrical", json::array({{{"subtype", "inductor"}, {"inductance", 1e-6},
                                                    {"inductancePoints", points}}})}}}}}}}};
    return {{"name", "dut"},
            {"ports", json::array({{{"name", "a"}}, {{"name", "b"}}})},
            {"components", json::array({{{"name", "L1"}, {"data", mag}}})},
            {"connections", json::array({pin_port_net("na", "L1", "primary_start", "a"),
                                         pin_port_net("nb", "L1", "primary_end", "b")})}};
}

// The stimulus: 0 V, a ramp to v0 over [t1, t1 + tr], hold, a ramp back to 0 over [t2, t2 + tr].
struct Step {
    double v0, t1, tr, t2;
    double at(double t) const {
        if (t <= t1) return 0.0;
        if (t <= t1 + tr) return v0 * (t - t1) / tr;
        if (t <= t2) return v0;
        if (t <= t2 + tr) return v0 * (1.0 - (t - t2) / tr);
        return 0.0;
    }
    std::string pwl() const {
        std::ostringstream o;
        o.precision(12);
        o << "PWL(0 0 " << t1 << " 0 " << t1 + tr << " " << v0 << " " << t2 << " " << v0 << " " << t2 + tr << " 0)";
        return o.str();
    }
};

struct Run {
    Kirchhoff::NgspiceRunStatus status;
    std::string error;
    double maxErr = 0.0, rmsErr = 0.0;   // in the units of the compared quantity
    double tLast = 0.0;
};

// Deck: Vs s 0 <step>; R1 s n R; Xdut n 0 dut. `observe` maps (time, v(s), v(n)) to the compared quantity,
// `reference` gives it from the RK4 solution at a time.
Run run_case(const std::string& subckt, const Step& st, double r, double tstop, double tmax, bool cshunt,
             const std::function<double(double, double, double)>& observe,
             const std::function<double(double)>& reference) {
    std::ostringstream d;
    d.precision(12);
    d << "* CIAS state nature, RC/RL step\n" << subckt << "\n"
      << "Vs s 0 " << st.pwl() << "\nR1 s n " << r << "\nXdut n 0 dut\n"
      << ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear" << (cshunt ? " cshunt=1e-12" : "") << "\n"
      << ".tran " << tmax << " " << tstop << " 0 " << tmax << "\n.end\n";
    const auto res = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
    Run out{res.status, res.error};
    out.tLast = res.time.empty() ? 0.0 : res.time.back();
    if (!res.success) return out;
    const std::vector<double>* vs = nullptr;
    const std::vector<double>* vn = nullptr;
    for (const auto& [k, v] : res.vectors) {
        std::string kl = k;
        for (auto& c : kl) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (kl == "s" || kl == "v(s)") vs = &v;
        if (kl == "n" || kl == "v(n)") vn = &v;
    }
    REQUIRE(vs);
    REQUIRE(vn);
    double sq = 0.0;
    for (size_t k = 0; k < res.time.size(); ++k) {
        const double e = observe(res.time[k], (*vs)[k], (*vn)[k]) - reference(res.time[k]);
        out.maxErr = std::max(out.maxErr, std::fabs(e));
        sq += e * e;
    }
    out.rmsErr = std::sqrt(sq / static_cast<double>(res.time.size()));
    return out;
}

// RK4 on dx/dt = f(t, x), sampled every h; linear interpolation between samples.
struct Rk4 {
    double h;
    std::vector<double> x;
    Rk4(const std::function<double(double, double)>& f, double tstop, double step) : h(step) {
        double t = 0.0, y = 0.0;
        x.push_back(y);
        while (t < tstop) {
            const double k1 = f(t, y), k2 = f(t + h / 2, y + h / 2 * k1), k3 = f(t + h / 2, y + h / 2 * k2),
                         k4 = f(t + h, y + h * k3);
            y += h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
            t += h;
            x.push_back(y);
        }
    }
    double operator()(double t) const {
        const double u = t / h;
        const size_t k = std::min(static_cast<size_t>(u), x.size() - 2);
        return x[k] + (x[k + 1] - x[k]) * (u - static_cast<double>(k));
    }
};

std::string emit(const json& brick) {
    return CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt_json(brick);
}

// An expression-defined element X1 whose record states its own variable's range [lo, hi]
// (behavioral.variableRange, PEAS-RFC 0008).
std::string emit_ranged(json brick, double lo, double hi) {
    brick["components"][0]["data"]["behavioral"]["variableRange"] = {{"minimum", lo}, {"maximum", hi}};
    return emit(brick);
}

void report(const char* what, bool cshunt, const Run& r) {
    UNSCOPED_INFO(what << (cshunt ? " (cshunt 1 pF)" : "") << ": status " << Kirchhoff::to_string(r.status)
                       << " at t = " << r.tLast << " s, max |err| " << r.maxErr << ", rms " << r.rmsErr);
}

}  // namespace

// Charge nature, Q(v) = a v + (b - a) k atan(sinh(v/k)) (the shape of the LTspice-extracted ceramic
// capacitors in the Heimdall corpus): C(v) = a + (b - a)/cosh(v/k), 1 nF at 0 V falling to 0.18 nF at
// 300 V. A 300 V step through 10 ohm, then back to 0. Compared quantity: the capacitor voltage V(n).
TEST_CASE("charge nature: an RC step matches its ODE reference within 0.5 % of the step", "[cias-natures]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const double a = 1e-10, b = 1e-9, k = 100.0, R = 10.0;
    const Step st{300.0, 1e-9, 5e-9, 50e-9};
    const double tstop = 100e-9;
    // The capacitor voltage spans the step, 0..300 V (largest slope C(0) = 1 nF).
    const std::string sub = emit_ranged(behavioral_brick(
        "charge", "(v*1e-10)+(1e-09*100*atan(sinh(v/100)))-(1e-10*100*atan(sinh(v/100)))"), 0.0, 300.0);
    // cshunt puts 1 pF from every node to ground; node n sits across the element (its aux nodes are source
    // driven or held at 0 V), so the deck then has 1 pF in parallel with it, and so has its reference.
    auto reference = [&](double cextra) {
        return Rk4([&, cextra](double t, double v) {
            return (st.at(t) - v) / (R * (a + (b - a) / std::cosh(v / k) + cextra));
        }, tstop, 1e-12);
    };
    const Rk4 ref0 = reference(0.0), ref1 = reference(1e-12);
    for (bool cshunt : {false, true}) {
        const Rk4& ref = cshunt ? ref1 : ref0;
        const Run r = run_case(sub, st, R, tstop, 1e-10, cshunt, [](double, double, double vn) { return vn; },
                               [&](double t) { return ref(t); });
        report("charge RC", cshunt, r);
        CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        CHECK(r.maxErr < 0.005 * st.v0);
        CHECK(r.rmsErr < 0.001 * st.v0);
    }
}

// Flux nature, Psi(i) = 2 uWb * tanh(i / 2 A) + 0.1 uH * i: L(i) = 1 uH/cosh^2(i/2) + 0.1 uH, 1.1 uH at
// 0 A saturating to 0.1 uH. A 10 V step through 1 ohm (to 10 A, deep saturation) and back to 0. Compared
// quantity: the inductor current (V(s) - V(n))/R.
TEST_CASE("flux nature: an RL step matches its ODE reference within 0.5 % of the final current", "[cias-natures]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const double R = 1.0;
    const Step st{10.0, 10e-9, 5e-9, 3e-6};
    const double tstop = 6e-6;
    // The inductor current spans 0..10 A (largest slope L(0) = 1.1 uH).
    const std::string sub = emit_ranged(behavioral_brick("flux", "2u*tanh(i/2)+0.1u*i"), 0.0, 10.0);
    const Rk4 ref([&](double t, double i) {
                      const double c = std::cosh(i / 2.0);
                      return (st.at(t) - R * i) / (1e-6 / (c * c) + 1e-7);
                  },
                  tstop, 1e-11);
    for (bool cshunt : {false, true}) {
        const Run r = run_case(sub, st, R, tstop, 5e-9, cshunt,
                               [&](double, double vs, double vn) { return (vs - vn) / R; },
                               [&](double t) { return ref(t); });
        report("flux RL", cshunt, r);
        CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        CHECK(r.maxErr < 0.005 * st.v0 / R);
        CHECK(r.rmsErr < 0.001 * st.v0 / R);
    }
}

// Datasheet L(I) curve, which CIAS renders as an odd flux table Psi(i) (trapezoid of the inductance points);
// its scale is 1/L_max, the table's largest segment inductance.
// 1 uH at 0 A, 0.9964 uH at 1.75 A, 0.6 uH at 14.3 A, 0.3 uH at 20 A. A 15 V step through 1 ohm and back.
TEST_CASE("datasheet L(I) flux table: an RL step matches its ODE reference within 0.5 % of the final current",
          "[cias-natures]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const std::vector<std::pair<double, double>> li = {{0.0, 1e-6}, {1.75, 9.964e-7}, {14.3, 6e-7}, {20.0, 3e-7}};
    json pts = json::array();
    for (const auto& [i, l] : li) pts.push_back({{"current", i}, {"inductance", l}});
    // The table's own differential inductance on each segment: dPsi/di = (L_k + L_{k+1})/2.
    auto ldiff = [&](double i) {
        const double x = std::fabs(i);
        for (size_t k = 1; k < li.size(); ++k)
            if (x <= li[k].first) return 0.5 * (li[k - 1].second + li[k].second);
        return 0.5 * (li[li.size() - 2].second + li.back().second);   // pwl() extends its end segment
    };
    const double R = 1.0;
    const Step st{15.0, 10e-9, 5e-9, 4e-6};
    const double tstop = 8e-6;
    const std::string sub = emit(inductor_table_brick(pts));
    const Rk4 ref([&](double t, double i) { return (st.at(t) - R * i) / ldiff(i); }, tstop, 1e-11);
    for (bool cshunt : {false, true}) {
        const Run r = run_case(sub, st, R, tstop, 5e-9, cshunt,
                               [&](double, double vs, double vn) { return (vs - vn) / R; },
                               [&](double t) { return ref(t); });
        report("L(I) table RL", cshunt, r);
        CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        CHECK(r.maxErr < 0.005 * st.v0 / R);
        CHECK(r.rmsErr < 0.001 * st.v0 / R);
    }
}

// A 0 ohm part is written as a small resistor (CIAS kZeroOhmRealization). 1 uF at 7.6 V with a pin strapped to it and no
// load keeps its voltage: the node shunts of a real deck take 0.03 mV in 2 ms. At 1e-12 ohm the strap's 1e12 S left
// 1e-4 S of rounding on the capacitor's row at each step and the node read 8.49 V at the end (PMP21274: the LM5122's VCC,
// strapped to MODE, drifted from 7.6 V to 9.3 V).
TEST_CASE("a 0 ohm strap does not charge the capacitor it is tied to", "[cias][zeroohm][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const json strap = {{"name", "dut"},
                        {"ports", json::array({{{"name", "a"}}, {{"name", "b"}}})},
                        {"components", json::array({{{"name", "R1"},
                            {"data", {{"resistor", json::object()},
                                      {"inputs", {{"designRequirements", {{"resistance", {{"nominal", 0.0}}}}}}}}}}})},
                        {"connections", json::array({pin_port_net("na", "R1", "1", "a"), pin_port_net("nb", "R1", "2", "b")})}};
    const std::string deck = "* 0 ohm strap\n" +
        CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt(CIAS::CiasCircuit::from_json(strap)) +
        "\nC1 vcc 0 1u\nXdut mode vcc dut\n.ic v(vcc)=7.6\n"
        ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear klu rshunt=1e9 itl4=100\n"
        ".tran 22n 2m 0 22n uic\n.end\n";
    INFO(deck);
    const auto r = Kirchhoff::run_ngspice_in_process(deck, 120.0);
    REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(r.time.back() >= 0.999 * 2e-3);
    bool seen = false;
    for (const auto& [k, v] : r.vectors) {
        std::string kl = k;
        for (auto& c : kl) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (kl != "vcc" && kl != "v(vcc)") continue;
        seen = true;
        // From 1 us: the first point under uic is before the capacitor's state is loaded.
        for (size_t i = 0; i < v.size(); ++i)
            if (r.time[i] >= 1e-6 && std::abs(v[i] - 7.6) > 1e-3) {
                FAIL_CHECK("V(vcc) = " << v[i] << " V at " << r.time[i] << " s");
                break;
            }
    }
    CHECK(seen);
}
