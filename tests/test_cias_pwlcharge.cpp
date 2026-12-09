// CIAS piecewiseLinearCharge (a MOSFET's Coss lowered from SAS cossVsVds) in a circuit, run in-process through
// libngspice.
//
// 1. An RC step into the C3M0021120K Coss table, compared with an RK4 integration of the same ODE, with and
//    without the '.options cshunt' real Kirchhoff decks set (the harness of test_cias_natures).
// 2. A cuk converter whose switch-node Coss is a piecewiseLinearCharge with a linear 1 nF table must run to the
//    end and give the same output voltage as the same deck with a plain 1 nF capacitor. With the CIAS 8bd6021
//    emission (B V= aux source, 0 V Vqsense, F) this deck aborted "timestep too small" at 5.2 us: the
//    capacitor current ran through a voltage-source branch, whose current is a Newton-checked unknown
//    (abstol 1e-9 A), and C/h times the node-voltage jitter between Newton iterations grows as the step
//    shrinks. CIAS now emits a Norton form in which no voltage-source branch carries dQ/dt.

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

// A one-element brick 'name' with ports d, s holding a piecewiseLinearCharge.
json pwl_charge_brick(const std::string& name, const std::vector<std::pair<double, double>>& vq) {
    json pts = json::array();
    for (const auto& [v, q] : vq) pts.push_back({{"voltage", v}, {"charge", q}});
    json beh = {{"behavioral", {{"nature", "piecewiseLinearCharge"}, {"points", pts}}},
                {"inputs", {{"designRequirements", json::object()}}}};
    return {{"name", name},
            {"ports", json::array({{{"name", "d"}}, {{"name", "s"}}})},
            {"components", json::array({{{"name", "Coss"}, {"data", beh}}})},
            {"connections", json::array({pin_port_net("nd", "Coss", "1", "d"), pin_port_net("ns", "Coss", "2", "s")})}};
}

std::string emit(const json& brick) {
    return CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt_json(brick);
}

const std::vector<double>* vec(const Kirchhoff::NgspiceRunResult& res, const std::string& node) {
    for (const auto& [k, v] : res.vectors) {
        std::string kl = k;
        for (auto& c : kl) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (kl == node || kl == "v(" + node + ")") return &v;
    }
    return nullptr;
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

// RK4 on dx/dt = f(t, x) from x = 0, sampled every h; linear interpolation between samples.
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

// Coss Q(v) of the Wolfspeed C3M0021120K as the SAS lowering emits it (31 breakpoints, the measured
// cossVsVds integrated, Q(0.05703 V) = 0): 4.88 nF near 0 V falling to 0.175 nF at 1199 V.
const std::vector<std::pair<double, double>> kC3m = {
    {-6.064688492, -2.95617786e-08}, {0.05703, 0}, {0.1279, 3.4223123e-10}, {0.1434, 4.1579423e-10},
    {0.1981, 6.7203638e-10}, {0.4088, 1.61860613e-09}, {0.5077, 2.04150253e-09}, {1.048, 4.20270253e-09},
    {1.623, 6.28535253e-09}, {2.384, 8.80464303e-09}, {3.478, 1.208172003e-08}, {4.418, 1.464792003e-08},
    {5.875, 1.828532053e-08}, {6.774, 2.035032353e-08}, {8.569, 2.412879853e-08}, {10.35, 2.748153103e-08},
    {10.85, 2.835328103e-08}, {11.92, 3.000643103e-08}, {12.5, 3.079059103e-08}, {20.99, 4.053583753e-08},
    {26.57, 4.558769053e-08}, {30.61, 4.882110453e-08}, {40.59, 5.592486853e-08}, {59.13, 6.703496353e-08},
    {191.6, 1.22996915e-07}, {426.5, 1.8300212e-07}, {539.4, 2.05271645e-07}, {592.6, 2.15041825e-07},
    {621.1, 2.20151875e-07}, {650.9, 2.25450315e-07}, {1199, 3.2205294e-07}};

// The table's segment capacitance at v (pwl() extends its end segments).
double seg_c(const std::vector<std::pair<double, double>>& vq, double v) {
    size_t k = 1;
    while (k + 1 < vq.size() && v > vq[k].first) ++k;
    return (vq[k].second - vq[k - 1].second) / (vq[k].first - vq[k - 1].first);
}

}  // namespace

// 400 V through 10 ohm into the C3M0021120K Coss and back to 0. Compared quantity: the capacitor voltage V(n).
TEST_CASE("piecewiseLinearCharge: an RC step into a measured Coss matches its ODE reference within 0.5 % of the step",
          "[cias-pwlcharge]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const double R = 10.0;
    const Step st{400.0, 10e-9, 5e-9, 310e-9};
    const double tstop = 700e-9;
    const std::string sub = emit(pwl_charge_brick("dut", kC3m));
    for (bool cshunt : {false, true}) {
        // cshunt puts 1 pF from every node to ground; node n sits across the element, so the reference has
        // 1 pF in parallel with it.
        const double cextra = cshunt ? 1e-12 : 0.0;
        const Rk4 ref([&](double t, double v) { return (st.at(t) - v) / (R * (seg_c(kC3m, v) + cextra)); }, tstop,
                      1e-12);
        std::ostringstream d;
        d.precision(12);
        d << "* CIAS piecewiseLinearCharge, RC step\n" << sub << "\n"
          << "Vs s 0 " << st.pwl() << "\nR1 s n " << R << "\nXdut n 0 dut\n"
          << ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear" << (cshunt ? " cshunt=1e-12" : "") << "\n"
          << ".tran 1e-10 " << tstop << " 0 1e-10\n.end\n";
        const auto res = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
        INFO("cshunt " << cshunt << ": status " << Kirchhoff::to_string(res.status) << " " << res.error);
        REQUIRE(res.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const auto* vn = vec(res, "n");
        REQUIRE(vn);
        double maxErr = 0.0, sq = 0.0;
        for (size_t k = 0; k < res.time.size(); ++k) {
            const double e = (*vn)[k] - ref(res.time[k]);
            maxErr = std::max(maxErr, std::fabs(e));
            sq += e * e;
        }
        const double rmsErr = std::sqrt(sq / static_cast<double>(res.time.size()));
        UNSCOPED_INFO("C3M RC" << (cshunt ? " (cshunt 1 pF)" : "") << ": max |err| " << maxErr << " V, rms " << rmsErr
                               << " V over " << res.time.size() << " points");
        CHECK(maxErr < 0.005 * st.v0);
        CHECK(rmsErr < 0.001 * st.v0);
    }
}

// Synthetic cuk, 12 V in, 6 ohm load, 100 kHz, D = 0.517: the switch-node Coss as a linear 1 nF
// piecewiseLinearCharge on [-1, 100] V versus a plain 1 nF capacitor, same deck and options as the Kirchhoff
// real decks (gear, reltol 1e-3, abstol 1e-9, cshunt 1 pF).
TEST_CASE("piecewiseLinearCharge: a cuk with a linear 1 nF Coss table runs to the end like a plain 1 nF capacitor",
          "[cias-pwlcharge]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const std::string cell = R"(.subckt cukCell vin gnd vout gate
LL1_pri vin nodeA 7.797238254e-05
LL2_pri nodeB vout 9.901254926e-05
SQ1_Q nodeA gnd gate 0 SW_Q1_Q
.model SW_Q1_Q SW(Vt=3 Vh=0.5 Ron=0.02 Roff=1e6)
XQ1_Coss nodeA gnd coss
DQ1_Dbody gnd nodeA D_Q1_Dbody
.model D_Q1_Dbody D(IS=7.597410084e-16 N=1 RS=1e-6)
CC1 nodeA nodeB 8.740513866e-06
DD1 nodeB gnd D_D1
.model D_D1 D(IS=3.635729942e-14 N=1 RS=1e-6 CJO=1e-09 VJ=1 M=0.5 BV=1200)
RRrc_sw nodeB snub 100
CCrc_sw snub gnd 1e-09
.ends cukCell
XcukCell Vin 0 Vout gate cukCell
CCout Vout 0 6.25e-06
VVin Vin 0 DC 12
Rload Vout 0 6
Vstim gate 0 PULSE(0 5 0 1n 1n 5.171282505e-06 1e-05)
.options reltol=1e-3 abstol=1e-9 vntol=1e-06 method=gear savecurrents cshunt=1e-12 rshunt=1000000000 itl4=100
.tran 5e-08 0.0003 0 5e-08
.end
)";
    const std::string pwl = "* cuk, Coss piecewiseLinearCharge\n" + emit(pwl_charge_brick("coss", {{-1.0, -1e-9}, {100.0, 1e-7}})) +
                            "\n" + cell;
    const std::string plain = "* cuk, Coss plain C\n.subckt coss d s\nCCoss d s 1e-09\n.ends coss\n" + cell;
    const auto rp = Kirchhoff::run_ngspice_in_process(pwl, 300.0);
    const auto rc = Kirchhoff::run_ngspice_in_process(plain, 300.0);
    INFO("pwl: " << Kirchhoff::to_string(rp.status) << " at t = " << (rp.time.empty() ? 0.0 : rp.time.back()) << " "
                 << rp.error);
    INFO("plain: " << Kirchhoff::to_string(rc.status) << " " << rc.error);
    REQUIRE(rc.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(rp.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    const auto ap = rp.average("vout", 280e-6, 300e-6), ac = rc.average("vout", 280e-6, 300e-6);
    REQUIRE(ap);
    REQUIRE(ac);
    const double mp = *ap, mc = *ac;
    UNSCOPED_INFO("cuk Vout mean of the last 20 us: pwl " << mp << " V, plain C " << mc << " V");
    CHECK(std::fabs(mp - mc) < 0.002 * std::fabs(mc));
}
