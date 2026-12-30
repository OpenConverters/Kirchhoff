#include "PeriodicState.hpp"

#include "NgspiceNodes.hpp"
#include "NgspiceRunner.hpp"
#include "TasAssembler.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {

namespace {
using nlohmann::json;
using ngnodes::lower;

// The simulated vector of one declared initial condition: a winding's branch current, or a node voltage
// (a "<stage>.<net>" node matched exactly, so it cannot land on another stage's net of the same name).
const std::vector<double>& ic_vector(const NgspiceRunResult& rr, const json& ic) {
    if (ic.contains("current")) {
        const int w = ic.value("winding", 0);
        const std::string tok = lower("l" + ic.at("component").get<std::string>() + "_"
                                      + (w == 0 ? std::string("pri") : "sec" + std::to_string(w)));
        const std::string stagePrefix = lower("x" + ngnodes::sanitize(ic.at("stage").get<std::string>()) + ".");
        for (const auto& kv : rr.vectors) {
            const std::string k = lower(kv.first);
            if (k.find("#branch") != std::string::npos && k.find(tok) != std::string::npos
                && k.find(stagePrefix) != std::string::npos)
                return kv.second;
        }
        throw std::runtime_error("solve_periodic_state: initial current " + ic.dump()
                                 + " names no winding branch in the simulated deck");
    }
    const std::string node = ic.at("node").get<std::string>();
    const auto dot = node.find('.');
    const std::string deckNode = (dot == std::string::npos)
        ? lower(node)
        : lower("x" + ngnodes::sanitize(node.substr(0, dot)) + "." + node.substr(dot + 1));
    for (const auto& kv : rr.vectors) {
        const std::string k = lower(kv.first);
        if (k == deckNode || k == "v(" + deckNode + ")") return kv.second;
    }
    throw std::runtime_error("solve_periodic_state: initial condition node '" + node
                             + "' has no voltage in the simulated deck");
}
double value_at(const NgspiceRunResult& rr, const std::vector<double>& v, double t) {
    size_t j = static_cast<size_t>(std::upper_bound(rr.time.begin(), rr.time.end(), t) - rr.time.begin());
    if (j == 0) return v.front();
    if (j >= rr.time.size()) return v.back();
    const double f = (t - rr.time[j - 1]) / (rr.time[j] - rr.time[j - 1]);
    return v[j - 1] + f * (v[j] - v[j - 1]);
}
}  // namespace

bool declares_current_state(const json& tas) {
    if (!tas.contains("simulation") || !tas.at("simulation").contains("initialConditions")) return false;
    for (const auto& ic : tas.at("simulation").at("initialConditions"))
        if (ic.contains("current")) return true;
    return false;
}

double solve_periodic_state(json& t, const PEAS::Fidelity& fidelity, double period, std::optional<double> junctionTemperature) {
    constexpr int    kShootPeriods = 4;
    constexpr int    kMaxNewton = 16;
    json& ics = t.at("simulation").at("initialConditions");
    const size_t n = ics.size();
    std::vector<double> x(n);
    std::vector<bool> isCurrent(n);
    for (size_t i = 0; i < n; ++i) {
        isCurrent[i] = ics[i].contains("current");
        x[i] = ics[i].at(isCurrent[i] ? "current" : "voltage").get<double>();
    }
    json ts = t;
    const double tShoot = kShootPeriods * period;
    for (auto& an : ts.at("simulation").at("analyses"))
        if (an.value("type", "") == "transient") an["stopTime"] = tShoot;
    AssemblyOptions options;
    options.junctionTemperature = junctionTemperature;   // caller-stated; none -> SAS refuses DATASHEET semis
    options.deviceCurrents = DeviceCurrents::NOT_SAVED;
    // A trial state Newton proposes can be one the circuit cannot be in: the step is a linear extrapolation,
    // and a declared node a conducting diode clamps (a rectifier leg, the forward CLLLC's senseM / node_d)
    // extrapolates straight past its clamp. Started 77 V into forward conduction, ngspice's first Newton
    // solve at t = 0 never converges and never aborts either: it stalls, and the run hit the full 300 s limit
    // (ABT #3535, the web CLLLC at 420 V). So a shooting run gets a time limit scaled to the first run of the
    // solve (from the declared state, which ran), and a trial whose run does not complete -- stalled, aborted,
    // timestep collapsed, as the runner's status says -- is a rejected step, like one that raises the residual.
    double shotTimeout = 300.0;
    auto phi = [&](const std::vector<double>& xx) -> std::optional<std::vector<double>> {
        for (size_t i = 0; i < n; ++i) ts.at("simulation").at("initialConditions")[i][isCurrent[i] ? "current" : "voltage"] = xx[i];
        const NgspiceRunResult rr = run_ngspice_in_process(tas_to_ngspice(ts, fidelity, options), shotTimeout);
        if (rr.status != NgspiceRunStatus::COMPLETED || rr.time.size() < 2) return std::nullopt;
        // The state just before the edge that starts the next cycle — where the initial conditions sit.
        const double tSample = std::min(tShoot, rr.time.back()) - 1e-6 * period;
        std::vector<double> out(n);
        for (size_t i = 0; i < n; ++i) out[i] = value_at(rr, ic_vector(rr, ts.at("simulation").at("initialConditions")[i]), tSample);
        return out;
    };
    // Scales: voltages against the largest declared voltage, currents against the largest current seen.
    auto scales = [&](const std::vector<double>& a, const std::vector<double>& b) {
        double vs = 0.0, cs = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double& g = isCurrent[i] ? cs : vs;
            g = std::max(g, std::max(std::abs(a[i]), std::abs(b[i])));
        }
        std::vector<double> sc(n);
        for (size_t i = 0; i < n; ++i) sc[i] = isCurrent[i] ? cs : vs;
        return sc;
    };
    std::vector<double> pxNext;
    double residual = std::numeric_limits<double>::infinity();
    for (int it = 0; it < kMaxNewton; ++it) {
        std::vector<double> px = pxNext;
        if (px.empty()) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto first = phi(x);
            if (!first) break;   // the declared state itself does not run: nothing to solve from
            px = *first;
            // A trial run is allowed kShotTimeoutFactor times as long as this one, never less than
            // kShotTimeoutFloor (the run time of a few-period deck is milliseconds and jitters).
            constexpr double kShotTimeoutFactor = 50.0, kShotTimeoutFloor = 2.0;
            shotTimeout = std::max(kShotTimeoutFloor, kShotTimeoutFactor
                * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        }
        std::vector<double> sc = scales(x, px);
        double worst = 0.0;
        for (size_t i = 0; i < n; ++i) if (sc[i] > 0) worst = std::max(worst, std::abs(px[i] - x[i]) / sc[i]);
        residual = worst;
        if (worst <= kPeriodicStateTolerance) break;
        // J = dΦ/dx − I, column by column.
        std::vector<std::vector<double>> J(n, std::vector<double>(n + 1));
        bool jacobianFailed = false;
        for (size_t j = 0; j < n; ++j) {
            const double h = 1e-4 * (sc[j] > 0 ? sc[j] : 1.0);
            std::vector<double> xp = x; xp[j] += h;
            const auto pp = phi(xp);
            if (!pp) { jacobianFailed = true; break; }
            for (size_t i = 0; i < n; ++i) J[i][j] = ((*pp)[i] - px[i]) / h - (i == j ? 1.0 : 0.0);
        }
        // A perturbation of 1e-4 of the scale that does not run: no Jacobian, Newton has done what it can.
        if (jacobianFailed) break;
        for (size_t i = 0; i < n; ++i) J[i][n] = -(px[i] - x[i]);
        // Gaussian elimination with partial pivoting.
        bool singular = false;
        for (size_t c = 0; c < n && !singular; ++c) {
            size_t piv = c;
            for (size_t rI = c + 1; rI < n; ++rI) if (std::abs(J[rI][c]) > std::abs(J[piv][c])) piv = rI;
            if (!(std::abs(J[piv][c]) > 1e-12)) { singular = true; break; }
            std::swap(J[c], J[piv]);
            for (size_t rI = c + 1; rI < n; ++rI) {
                const double f = J[rI][c] / J[c][c];
                for (size_t k = c; k <= n; ++k) J[rI][k] -= f * J[c][k];
            }
        }
        // A neutral state (a floating node with nothing setting its level) has no fixed point to find;
        // stop and let the verification run judge the state we have.
        if (singular) break;
        std::vector<double> dx(n);
        for (size_t c = n; c-- > 0; ) {
            double acc = J[c][n];
            for (size_t k = c + 1; k < n; ++k) acc -= J[c][k] * dx[k];
            dx[c] = acc / J[c][c];
        }
        // Limit the step to half of each group's scale: a diode that starts or stops conducting makes Φ
        // piecewise, and a full Newton step across such a kink can overshoot far.
        double lim = 1.0;
        for (size_t i = 0; i < n; ++i)
            if (sc[i] > 0 && std::abs(dx[i]) > 0.5 * sc[i]) lim = std::min(lim, 0.5 * sc[i] / std::abs(dx[i]));
        // Backtrack: accept the (limited) step only if it lowers the residual, else halve it. The residual
        // of the accepted point is the next iteration's, so no run is wasted.
        double step = lim;
        std::vector<double> xn(n), pn;
        double worstN = 0.0;
        for (int bt = 0; bt < 6; ++bt, step *= 0.5) {
            for (size_t i = 0; i < n; ++i) xn[i] = x[i] + step * dx[i];
            const auto trial = phi(xn);
            if (!trial) { worstN = std::numeric_limits<double>::infinity(); continue; }   // rejected step
            pn = *trial;
            const std::vector<double> scn = scales(xn, pn);
            worstN = 0.0;
            for (size_t i = 0; i < n; ++i) if (scn[i] > 0) worstN = std::max(worstN, std::abs(pn[i] - xn[i]) / scn[i]);
            if (worstN < worst) break;
        }
        if (!(worstN < worst)) break;   // no step lowers the residual: Newton has done what it can
        x = xn;
        pxNext = pn;
        residual = worstN;
    }
    for (size_t i = 0; i < n; ++i) ics[i][isCurrent[i] ? "current" : "voltage"] = x[i];
    return residual;
}

}  // namespace Kirchhoff
