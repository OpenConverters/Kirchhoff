// CIAS piecewiseLinearCapacitance (continuous Coss: a MOSFET's Coss lowered by SAS from its measured cossVsVds with
// CossModel::PIECEWISE_LINEAR_CAPACITANCE, C linear between the measured points) in a circuit, run in-process through
// libngspice. The parts are the real TAS records, lowered through SAS at DATASHEET fidelity as Kirchhoff lowers them
// (Kirchhoff::sas_request): Infineon IPW60R024CFD7 (600 V Si superjunction, C falls 7x across a 0.32 V cliff at
// 22 V) and Wolfspeed C3M0021120K (1200 V SiC).
//
// 1. A voltage ramp across the element, with a source corner at every breakpoint (ngspice puts a timepoint there):
//    the simulated capacitance I/(dv/dt) at every breakpoint is the measured C within 0.1 %.
// 2. A constant current into the element: the charge I*t at which V crosses every breakpoint is the trapezoid charge
//    of the measured C within 0.1 % of the span.
// 3. An RC step into each Coss, compared with an RK4 integration of the same ODE (C(v) linear between points).
// 4. From 20 V below the first point to 200 V above the last: C held at the end values, Q linear, within 0.1 %.
// 5. A cuk whose switch-node Coss is a constant 1 nF piecewiseLinearCapacitance runs to the end like a plain 1 nF
//    capacitor (the synthetic deck of test_cias_pwlcharge).
// A missing catalogue directory FAILS these tests; it never skips them.

#include "NgspiceRunner.hpp"
#include "CiasCircuitConverter.hpp"
#include "CatalogueResolver.hpp"
#include "LoweringRequests.hpp"
#include "SasConverter.hpp"
#include "Fidelity.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <sys/stat.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

using nlohmann::json;

namespace {

std::string catalogue_dir() {
    const std::string d = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << d << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!d.empty());
    struct stat st{};
    REQUIRE(::stat(d.c_str(), &st) == 0);
    REQUIRE(S_ISDIR(st.st_mode));
    return d;
}

// The catalogue record behind TAS/data/<catalogue>.ndjson?partNumber=<pn>, through Kirchhoff's resolver.
json record(const std::string& catalogue, const std::string& pn) {
    json c = json::array({json{{"name", "X"}, {"data", "TAS/data/" + catalogue + ".ndjson?partNumber=" + pn}}});
    json stage;
    stage["name"] = "s";
    stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"components", c}, {"connections", json::array()}};
    json doc;
    doc["topology"]["stages"] = json::array({stage});
    const json d = Kirchhoff::resolve_catalogue_uris(doc, catalogue_dir());
    return d.at("topology").at("stages").at(0).at("circuit").at("components").at(0).at("data");
}

// The (v, C) breakpoints of the MOSFET's Coss atom as Kirchhoff lowers it (DATASHEET, 25 degC, the Coss model
// Kirchhoff states).
std::vector<std::pair<double, double>> lowered_coss(const std::string& pn) {
    Kirchhoff::LoweringConditions at25;
    at25.junctionTemperature = 25.0;
    const SAS::SasLowering low = SAS::sas_lower(record("mosfets", pn), PEAS::Fidelity(PEAS::Fidelity::Origin::DATASHEET),
                                                Kirchhoff::sas_request(at25), "Q1");
    REQUIRE(low.coss.has_value());
    REQUIRE(low.coss->model == SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE);
    const json* coss = nullptr;
    for (const auto& c : low.leaf.at("components"))
        if (c.at("name") == "Coss") coss = &c;
    REQUIRE(coss);
    const json& beh = coss->at("data").at("behavioral");
    REQUIRE(beh.at("nature") == "piecewiseLinearCapacitance");
    std::vector<std::pair<double, double>> vc;
    for (const auto& p : beh.at("points")) vc.emplace_back(p.at("voltage").get<double>(), p.at("capacitance").get<double>());
    REQUIRE(vc.size() >= 2);
    return vc;
}

json pin_port_net(const std::string& net, const std::string& comp, const std::string& pin, const std::string& port) {
    return {{"name", net}, {"endpoints", json::array({{{"component", comp}, {"pin", pin}}, {{"port", port}}})}};
}

// A one-element brick 'name' with ports d, s holding a piecewiseLinearCapacitance.
json pwl_cap_brick(const std::string& name, const std::vector<std::pair<double, double>>& vc) {
    json pts = json::array();
    for (const auto& [v, c] : vc) pts.push_back({{"voltage", v}, {"capacitance", c}});
    json beh = {{"behavioral", {{"nature", "piecewiseLinearCapacitance"}, {"points", pts}}},
                {"inputs", {{"designRequirements", json::object()}}}};
    return {{"name", name},
            {"ports", json::array({{{"name", "d"}}, {{"name", "s"}}})},
            {"components", json::array({{{"name", "Coss"}, {"data", beh}}})},
            {"connections", json::array({pin_port_net("nd", "Coss", "1", "d"), pin_port_net("ns", "Coss", "2", "s")})}};
}

std::string emit(const json& brick) {
    return CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt_json(brick);
}

const std::vector<double>* vec(const Kirchhoff::NgspiceRunResult& res, const std::string& name) {
    for (const auto& [k, v] : res.vectors) {
        std::string kl = k;
        for (auto& c : kl) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (kl == name || kl == "v(" + name + ")") return &v;
    }
    return nullptr;
}

// C(v) of the atom: linear between breakpoints, held at the end values outside (as CIAS emits it).
double cap_at(const std::vector<std::pair<double, double>>& vc, double v) {
    if (v <= vc.front().first) return vc.front().second;
    if (v >= vc.back().first) return vc.back().second;
    size_t k = 1;
    while (vc[k].first < v) ++k;
    const auto& [va, ca] = vc[k - 1];
    const auto& [vb, cb] = vc[k];
    return ca + (cb - ca) * (v - va) / (vb - va);
}

// The trapezoid charge of the atom from its first breakpoint to breakpoint k (exact for C linear between points).
std::vector<double> trapezoid_charge(const std::vector<std::pair<double, double>>& vc) {
    std::vector<double> q(vc.size(), 0.0);
    for (size_t k = 1; k < vc.size(); ++k)
        q[k] = q[k - 1] + (vc[k].second + vc[k - 1].second) / 2.0 * (vc[k].first - vc[k - 1].first);
    return q;
}

std::string fmt(double v) {
    std::ostringstream o;
    o.precision(17);
    o << v;
    return o.str();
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

const char* kOptions = ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear";

}  // namespace

TEST_CASE("piecewiseLinearCapacitance: a voltage ramp across a real Coss draws I = C(v) dv/dt with C within 0.1 % of "
          "every measured point", "[cias-pwlcap]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    for (const std::string pn : {"IPW60R024CFD7", "C3M0021120K"}) {
        const auto vc = lowered_coss(pn);
        // From the first to the last breakpoint at a constant slope, one source corner at every breakpoint.
        const double slope = 1e9;   // V/s
        const double t0 = 1e-9;
        std::ostringstream src;
        src << "PWL(0 " << fmt(vc.front().first);
        for (const auto& [v, c] : vc) src << " " << fmt(t0 + (v - vc.front().first) / slope) << " " << fmt(v);
        src << ")";
        const double tstop = t0 + (vc.back().first - vc.front().first) / slope;
        std::ostringstream d;
        d << "* CIAS piecewiseLinearCapacitance, voltage ramp, " << pn << "\n" << emit(pwl_cap_brick("dut", vc)) << "\n"
          << "Vs n 0 " << src.str() << "\nXdut n 0 dut\n" << kOptions << "\n"
          << ".tran 1e-11 " << fmt(tstop) << " 0 1e-10\n.end\n";
        const auto res = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
        INFO(pn << ": status " << Kirchhoff::to_string(res.status) << " " << res.error);
        REQUIRE(res.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const auto* vn = vec(res, "n");
        const auto* is = vec(res, "vs#branch");
        REQUIRE(vn);
        REQUIRE(is);
        // At every breakpoint after the first (the ramp starts there): the timepoint ngspice placed on the corner.
        double worst = 0.0;
        size_t checked = 0;
        for (size_t k = 1; k < vc.size(); ++k) {
            const double tk = t0 + (vc[k].first - vc.front().first) / slope;
            size_t j = 0;
            double best = 1e300;
            for (size_t i = 0; i < res.time.size(); ++i)
                if (std::fabs(res.time[i] - tk) < best) { best = std::fabs(res.time[i] - tk); j = i; }
            INFO(pn << " breakpoint " << k << " at " << vc[k].first << " V: nearest timepoint " << best << " s off");
            REQUIRE(best < 1e-15);
            // The source branch current flows into its + node: the element draws -I(Vs).
            const double cSim = -(*is)[j] / slope;
            worst = std::max(worst, std::fabs(cSim / vc[k].second - 1.0));
            ++checked;
        }
        UNSCOPED_INFO(pn << " ramp: max |C_sim/C_meas - 1| = " << worst << " over " << checked << " breakpoints, "
                         << res.time.size() << " points");
        CHECK(checked == vc.size() - 1);
        CHECK(worst < 1e-3);
    }
}

TEST_CASE("piecewiseLinearCapacitance: a constant current charges a real Coss through the trapezoid charge of its "
          "measured C within 0.1 % of the span", "[cias-pwlcap]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    for (const std::string pn : {"IPW60R024CFD7", "C3M0021120K"}) {
        const auto vc = lowered_coss(pn);
        const auto q = trapezoid_charge(vc);
        const double qSpan = q.back();
        // From 0 V (the element's charge reference q0 = Q(0)) up past the last breakpoint, at I = 1 A.
        const double I = 1.0;
        size_t k0 = 0;
        while (k0 < vc.size() && vc[k0].first <= 0.0) ++k0;   // the first breakpoint above 0 V
        REQUIRE(k0 < vc.size());
        const double q0 = q[k0 - 1] + (cap_at(vc, vc[k0 - 1].first) + cap_at(vc, 0.0)) / 2.0 * (0.0 - vc[k0 - 1].first);
        const double tstop = 1.02 * (qSpan - q0) / I;
        std::ostringstream d;
        d << "* CIAS piecewiseLinearCapacitance, constant current, " << pn << "\n" << emit(pwl_cap_brick("dut", vc))
          << "\n" << "Is 0 n DC " << fmt(I) << "\nXdut n 0 dut\n.ic v(n)=0\n" << kOptions << "\n"
          << ".tran 1e-11 " << fmt(tstop) << " 0 " << fmt(tstop / 20000.0) << " uic\n.end\n";
        const auto res = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
        INFO(pn << ": status " << Kirchhoff::to_string(res.status) << " " << res.error);
        REQUIRE(res.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const auto* vn = vec(res, "n");
        REQUIRE(vn);
        // Every breakpoint above 0 V: the time V(n) crosses it (linear between timepoints) times I is Q(v_k) - q0.
        double worst = 0.0;
        size_t checked = 0;
        for (size_t k = k0; k < vc.size(); ++k) {
            size_t i = 1;
            while (i < vn->size() && (*vn)[i] < vc[k].first) ++i;
            REQUIRE(i < vn->size());
            const double f = (vc[k].first - (*vn)[i - 1]) / ((*vn)[i] - (*vn)[i - 1]);
            const double tk = res.time[i - 1] + f * (res.time[i] - res.time[i - 1]);
            worst = std::max(worst, std::fabs(I * tk - (q[k] - q0)) / qSpan);
            ++checked;
        }
        UNSCOPED_INFO(pn << " constant current: max |I t_k - (Q_k - Q(0))| / Q span = " << worst << " over " << checked
                         << " breakpoints, " << res.time.size() << " points");
        CHECK(checked == vc.size() - k0);
        CHECK(worst < 1e-3);
    }
}

// Outside the table CIAS holds the end capacitances, so Q is linear there: from 20 V below the first breakpoint to 200 V
// above the last one, a ramp must draw the held C and a constant current must move the held-C charge.
TEST_CASE("piecewiseLinearCapacitance: outside the measured range a real Coss keeps its end capacitance and its charge "
          "grows linearly, within 0.1 %", "[cias-pwlcap]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    for (const std::string pn : {"IPW60R024CFD7", "C3M0021120K"}) {
        const auto vc = lowered_coss(pn);
        const double vFirst = vc.front().first, vLast = vc.back().first, cFirst = vc.front().second, cLast = vc.back().second;
        const double vLo = vFirst - 20.0, vHi = vLast + 200.0;
        const std::string brick = emit(pwl_cap_brick("dut", vc));

        // Ramp: source corners at the two breakpoints and at points outside them; C = I / slope at each outside corner.
        const double slope = 1e9, t0 = 1e-9;   // V/s, s
        const auto tAt = [&](double v) { return t0 + (v - vLo) / slope; };
        const std::vector<std::pair<double, double>> outside = {
            {vFirst - 15.0, cFirst}, {vFirst - 5.0, cFirst}, {vLast + 10.0, cLast}, {vLast + 100.0, cLast}, {vHi, cLast}};
        std::ostringstream src;
        src << "PWL(0 " << fmt(vLo) << " " << fmt(t0) << " " << fmt(vLo);
        for (const double v : {vFirst - 15.0, vFirst - 5.0, vFirst, vLast, vLast + 10.0, vLast + 100.0, vHi})
            src << " " << fmt(tAt(v)) << " " << fmt(v);
        src << ")";
        std::ostringstream d;
        d << "* CIAS piecewiseLinearCapacitance, ramp beyond the table, " << pn << "\n" << brick << "\nVs n 0 " << src.str()
          << "\nXdut n 0 dut\n" << kOptions << "\n.tran 1e-11 " << fmt(tAt(vHi)) << " 0 1e-10\n.end\n";
        const auto ramp = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
        INFO(pn << " ramp: status " << Kirchhoff::to_string(ramp.status) << " " << ramp.error);
        REQUIRE(ramp.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        const auto* is = vec(ramp, "vs#branch");
        REQUIRE(is);
        double worstC = 0.0;
        for (const auto& [v, c] : outside) {
            size_t j = 0;
            for (size_t i = 0; i < ramp.time.size(); ++i)
                if (std::fabs(ramp.time[i] - tAt(v)) < std::fabs(ramp.time[j] - tAt(v))) j = i;
            INFO(pn << " corner at " << v << " V, nearest timepoint " << ramp.time[j]);
            REQUIRE(std::fabs(ramp.time[j] - tAt(v)) < 1e-15);
            worstC = std::max(worstC, std::fabs(-(*is)[j] / slope / c - 1.0));
        }

        // +1 A and -1 A from 0 V (the element's charge reference, Q(0) = 0) out of both ends of the table: I t at each
        // crossing is the trapezoid charge to the end of the table plus the held-C charge beyond it.
        const auto q = trapezoid_charge(vc);
        size_t k0 = 0;
        while (k0 < vc.size() && vc[k0].first <= 0.0) ++k0;   // the first breakpoint above 0 V
        REQUIRE(k0 > 0);
        REQUIRE(k0 < vc.size());
        const double q0 = q[k0 - 1] + (vc[k0 - 1].second + cap_at(vc, 0.0)) / 2.0 * (0.0 - vc[k0 - 1].first);
        const double qSpan = q.back();
        double worstQ = 0.0;
        for (const double I : {1.0, -1.0}) {
            const bool up = I > 0.0;
            const double vEnd = up ? vLast : vFirst, cEnd = up ? cLast : cFirst, qEnd = (up ? q.back() : 0.0) - q0;
            const std::vector<double> beyond = up ? std::vector<double>{0.0, 50.0, 200.0} : std::vector<double>{0.0, -10.0, -20.0};
            const double tstop = 1.02 * (qEnd + cEnd * beyond.back()) / I;
            REQUIRE(tstop > 0.0);
            std::ostringstream k;
            k << "* CIAS piecewiseLinearCapacitance, constant current beyond the table, " << pn << "\n" << brick << "\nIs 0 n DC "
              << fmt(I) << "\nXdut n 0 dut\n.ic v(n)=0\n" << kOptions << "\n.tran 1e-11 " << fmt(tstop) << " 0 "
              << fmt(tstop / 20000.0) << " uic\n.end\n";
            const auto cc = Kirchhoff::run_ngspice_in_process(k.str(), 120.0);
            INFO(pn << " constant current " << I << " A: status " << Kirchhoff::to_string(cc.status) << " " << cc.error);
            REQUIRE(cc.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
            const auto* vn = vec(cc, "n");
            REQUIRE(vn);
            for (const double dv : beyond) {
                const double v = vEnd + dv;
                size_t i = 1;
                while (i < vn->size() && (up ? (*vn)[i] < v : (*vn)[i] > v)) ++i;
                REQUIRE(i < vn->size());
                const double f = (v - (*vn)[i - 1]) / ((*vn)[i] - (*vn)[i - 1]);
                const double qSim = I * (cc.time[i - 1] + f * (cc.time[i] - cc.time[i - 1]));
                worstQ = std::max(worstQ, std::fabs(qSim - (qEnd + cEnd * dv)) / qSpan);
            }
        }
        UNSCOPED_INFO(pn << " outside the table: max |C_sim/C_end - 1| = " << worstC << ", max |I t - Q| / Q span = " << worstQ);
        CHECK(worstC < 1e-3);
        CHECK(worstQ < 1e-3);
    }
}

// 400 V through 10 ohm into each real Coss and back to 0. Compared quantity: the capacitor voltage V(n).
TEST_CASE("piecewiseLinearCapacitance: an RC step into a real Coss matches its ODE reference within 0.5 % of the step",
          "[cias-pwlcap]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const double R = 10.0;
    const Step st{400.0, 10e-9, 5e-9, 310e-9};
    const double tstop = 700e-9;
    for (const std::string pn : {"IPW60R024CFD7", "C3M0021120K"}) {
        const auto vc = lowered_coss(pn);
        const Rk4 ref([&](double t, double v) { return (st.at(t) - v) / (R * cap_at(vc, v)); }, tstop, 1e-12);
        std::ostringstream d;
        d.precision(12);
        d << "* CIAS piecewiseLinearCapacitance, RC step, " << pn << "\n" << emit(pwl_cap_brick("dut", vc)) << "\n"
          << "Vs s 0 " << st.pwl() << "\nR1 s n " << R << "\nXdut n 0 dut\n" << kOptions << "\n"
          << ".tran 1e-10 " << tstop << " 0 1e-10\n.end\n";
        const auto res = Kirchhoff::run_ngspice_in_process(d.str(), 120.0);
        INFO(pn << ": status " << Kirchhoff::to_string(res.status) << " " << res.error);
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
        UNSCOPED_INFO(pn << " RC: max |err| " << maxErr << " V, rms " << rmsErr << " V over " << res.time.size()
                         << " points");
        CHECK(maxErr < 0.005 * st.v0);
        CHECK(rmsErr < 0.001 * st.v0);
    }
}

// Synthetic cuk of test_cias_pwlcharge, 12 V in, 6 ohm load, 100 kHz, D = 0.517: the switch-node Coss as a constant
// 1 nF piecewiseLinearCapacitance on [-1, 100] V versus a plain 1 nF capacitor, same deck and options.
TEST_CASE("piecewiseLinearCapacitance: a cuk with a constant 1 nF Coss table runs to the end like a plain 1 nF "
          "capacitor", "[cias-pwlcap]") {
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
    const std::string pwl = "* cuk, Coss piecewiseLinearCapacitance\n" +
                            emit(pwl_cap_brick("coss", {{-1.0, 1e-9}, {100.0, 1e-9}})) + "\n" + cell;
    const std::string plain = "* cuk, Coss plain C\n.subckt coss d s\nCCoss d s 1e-09\n.ends coss\n" + cell;
    const auto rp = Kirchhoff::run_ngspice_in_process(pwl, 300.0);
    const auto rc = Kirchhoff::run_ngspice_in_process(plain, 300.0);
    INFO("pwlcap: " << Kirchhoff::to_string(rp.status) << " at t = " << (rp.time.empty() ? 0.0 : rp.time.back()) << " "
                    << rp.error);
    INFO("plain: " << Kirchhoff::to_string(rc.status) << " " << rc.error);
    REQUIRE(rc.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE(rp.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    const auto ap = rp.average("vout", 280e-6, 300e-6), ac = rc.average("vout", 280e-6, 300e-6);
    REQUIRE(ap);
    REQUIRE(ac);
    const double mp = *ap, mc = *ac;
    UNSCOPED_INFO("cuk Vout mean of the last 20 us: pwlcap " << mp << " V, plain C " << mc << " V");
    CHECK(std::fabs(mp - mc) < 0.002 * std::fabs(mc));
}
