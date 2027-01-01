// Multi-operating-point SPICE validation harness for the resonant analytical solvers.
//
// This exists to PREVENT a repeat of the MKF resonant-model failure (a lossless, load-blind time-domain
// model that "passed" because it was only ever checked against ANOTHER analytical model, at a SINGLE
// operating point = the tank resonance fr, which is also its singular point). The anti-MKF rules baked in:
//   1. Ground truth is ngspice (an INDEPENDENT circuit sim), never another analytical model.
//   2. Every solver is swept over a GRID of operating points: frequency {below, at, above} fr x load
//      {light, heavy}. A single-point gate hides load-blindness and off-resonance error.
//   3. Load-scaling is asserted explicitly (heavier load => larger tank current).
//   4. The gate is TIGHT everywhere (a wrong model must fail, not hide behind a loose "characterization").
// Decks are converged with method=trap (the CLLLC/resonant netlists stall on the default method=gear).
//
// FHA is the SHIPPED resonant model (decision, docs/RESONANT_ACCURACY_PLAN.md): it is exact at
// resonance / unity gain — where these converters actually operate — and has a reduced-order fidelity
// floor OFF resonance that a fast analytical solver cannot beat (an idealized time-domain model hits the
// same ~0.30 floor; < 0.10 everywhere needs full-circuit detail = ngspice, or a research-level state-plane
// model). So each grid asserts a REGRESSION GUARD at the documented FHA worst-case per topology (not the
// abandoned < 0.10 target). The harness remains the acceptance test should a corrected model ever be built.

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "Kirchhoff.hpp"
#include "ConverterAnalytical.hpp"
#include "KirchhoffApi.hpp"
#include "KirchhoffConfig.hpp"
#include "waveform_gate.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;
namespace wc = Kirchhoff::wavecmp;

namespace {

json spec_for(double vin, double vout, double power, double fsw, double eta = 1.0) {
    json s;
    s["designRequirements"]["efficiency"] = eta;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.9}, {"nominal", vin}, {"maximum", vin * 1.1}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({ {{"name", "out"}, {"voltage", {{"nominal", vout}}}} });
    s["operatingPoints"] = json::array({ {{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}} });
    return s;
}

// The periodic gate's window (Alf 2026-12-08, round 6 fix a): the deck's last kGatePeriods periods, which must start
// at least kSettlePeriods into the run. A 10-period window sampled a deck that is not exactly periodic period to period
// (the CLLC SR comparator's relay jitter, the CLLLC output ring) and the same deck scored up to 6x apart depending on
// which 10 periods it ended on; over 200 periods the window-to-window spread of every metric falls below the 1 %
// policy on the LLC and CLLC grids (runlogs/r7/window.base14.txt). The decks' rails settle in ~40 periods.
constexpr std::size_t kGatePeriods = 200;
constexpr std::size_t kSettlePeriods = 100;

// The periodic comparison over the gate window, after checking the run reaches past the settle time.
wc::PeriodicComparison periodic_window(const std::string& caseId, const wc::Trace& deck, const wc::Trace& solverPeriod,
                                       double T) {
    INFO(caseId << ": the run ends at " << deck.time.back() / T << " periods; the gate needs " << kSettlePeriods
                << " settle + " << kGatePeriods << " gate periods");
    REQUIRE(deck.time.back() >= static_cast<double>(kSettlePeriods + kGatePeriods) * T);
    return wavegate::periodic_gate(caseId, deck, solverPeriod, T, kGatePeriods, false);
}

double analytical_tank_rms(const MAS::OperatingPoint& op) {
    return *op.get_excitations_per_winding()[0].get_current()->get_processed()->get_rms();
}

// The resonant grids' transient maximum step (config tranMaxTimeStep) for LLC and CLLLC; the builders' default stays 5e-8 s.
constexpr double kGridMaxTimeStep = 1e-8;

// One measured grid point.
struct Pt { double fratio, loadfac, vout, iout, nrmse, aPk, sPk; wc::PeriodicComparison periodic; std::string caseId; };

// Sweep a resonant topology over freq x load and return the grid. `makeDeckAndAnalytical` closes over the
// topology-specific design/build/analytical calls; it returns (nrmse, aPk, sPk, vout, iout, tankRms) and the
// periodic steady-state comparison of the tank current for a given (drive-frequency, load-resistance-scale).
template <class F>
std::vector<Pt> sweep(const char* name, double fr, const std::vector<double>& fratios,
                      const std::vector<double>& loadfacs, F eval, std::vector<double>& tankRmsByLoadAtFr) {
    std::vector<Pt> grid;
    std::cerr << "\n=== " << name << " resonant validation grid (fr=" << fr << ") ===\n";
    std::cerr << "  f/fr   load%   Vout     Iout    tankNRMSE   aPk    sPk\n";
    for (double fra : fratios) {
        for (double lf : loadfacs) {
            double nrmse, aPk, sPk, vout, iout, trms;
            wc::PeriodicComparison periodic{};
            std::ostringstream caseId; caseId << "resval " << name << " f/fr=" << fra << " load=" << lf;
            bool ok = eval(fra * fr, lf, caseId.str(), nrmse, aPk, sPk, vout, iout, trms, periodic);
            // A grid point whose deck does not simulate (or yields no usable tank/output trace) is a FAILED check naming the
            // point, never a silent skip: a skipped point would let the gate cover fewer points than the grid states.
            if (!ok) {
                std::cerr << "  (sim failed at f/fr=" << fra << " load=" << lf << ")\n";
                FAIL_CHECK("grid point did not simulate: " << caseId.str());
                continue;
            }
            grid.push_back({fra, lf, vout, iout, nrmse, aPk, sPk, periodic, caseId.str()});
            std::cerr << "  " << std::fixed << std::setprecision(2) << fra << "   " << (int)(100 * lf)
                      << "    " << std::setprecision(2) << vout << "   " << iout << "   "
                      << std::setprecision(4) << nrmse << "    " << std::setprecision(2) << aPk << "   " << sPk << "\n";
            if (std::abs(fra - 1.0) < 1e-9) tankRmsByLoadAtFr.push_back(trms);
        }
    }
    return grid;
}

}  // namespace

TEST_CASE("resonant validation grid: LLC (FHA baseline)", "[resval][llc]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    auto d = Kirchhoff::design_llc(spec_for(400, 12, 120, 100000));
    const double fr = d.resonantFrequency, baseRload = d.outputVoltage / (d.outputPower / d.outputVoltage);
    std::vector<double> tankAtFr;
    auto grid = sweep("LLC", fr, {0.85, 0.95, 1.0, 1.10}, {1.0, 0.5}, [&](double fdrive, double lf, const std::string& caseId,
                       double& nrmse, double& aPk, double& sPk, double& vout, double& iout, double& trms,
                       wc::PeriodicComparison& periodic) {
        // The deck drives at operatingFrequency (ABT #1503); switchingFrequency is only the request.
        auto dd = d; dd.switchingFrequency = fdrive; dd.operatingFrequency = fdrive;
        // The load the deck runs (the Rload line is replaced below): the CLLLC builder precharges Vout to the output it
        // predicts at this operating point (Alf 2026-12-05, fix A). The circuit is unchanged.
        dd.loadResistance = baseRload / lf;
        // Resolved step (Alf 2026-12-08, ABT #3016): at the builder's default 5e-8 s (~150 steps per period) the gate
        // metrics carry discretisation error and timestep-aliasing bursts; at 1e-8 s they sit within 0.0007 of the
        // converged values (reltol 1e-5, tmax 5e-9) the known-difference bounds are pinned on.
        dd.config["tranMaxTimeStep"] = kGridMaxTimeStep;
        std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_llc_tas(dd), ideal);
        deck = std::regex_replace(deck, std::regex("method=gear"), "method=trap");
        deck = std::regex_replace(deck, std::regex(R"(Rload Vout 0 \S+)"), "Rload Vout 0 " + std::to_string(baseRload / lf));
        auto r = Kirchhoff::run_ngspice_in_process(deck);
        if (!r.success || r.time.size() < 1000) return false;
        double T = 1.0 / fdrive;
        vout = r.average("v(vout)", r.time.back() - T, r.time.back()).value_or(0);
        if (vout < 0.3) return false;
        iout = vout / (baseRload / lf);
        auto op = Kirchhoff::analytical::analytical_llc(dd.inputVoltage, {vout}, {iout}, {dd.turnsRatio},
                     fdrive, dd.magnetizingInductance, dd.resonantInductance, dd.resonantCapacitance,
                     0.5, Kirchhoff::analytical::SrcRectifier::CENTER_TAPPED, Kirchhoff::llc_tank_circuit(dd));
        trms = analytical_tank_rms(op);
        const auto& wf = op.get_excitations_per_winding()[0].get_current()->get_waveform();
        std::vector<double> aVal = wf->get_data(); const std::size_t N = 256;
        std::vector<double> aTime(aVal.size());
        for (size_t i = 0; i < aVal.size(); ++i) aTime[i] = T * static_cast<double>(i) / static_cast<double>(aVal.size() - 1);
        const wc::Trace aTrace{aTime, aVal};
        std::vector<double> aRes = wc::resample_uniform(aTrace, 0.0, T, N);
        const wc::Trace sTrace{r.time, r.vectors.at("l.xllccell.llr_pri#branch")};
        auto sRes = wc::resample_uniform(sTrace, r.time.back() - T, T, N);
        nrmse = wc::phase_invariant_nrmse(aRes, sRes, wc::NrmseNormalisation::REFERENCE_RMS);
        periodic = periodic_window(caseId, sTrace, aTrace, T);
        aPk = *std::max_element(aRes.begin(), aRes.end()); sPk = *std::max_element(sRes.begin(), sRes.end());
        return true;
    }, tankAtFr);

    REQUIRE(!grid.empty());
    // Anti-MKF check #3: load scaling (at fr, heavier load => larger tank rms).
    if (tankAtFr.size() >= 2) CHECK(tankAtFr.front() > 1.2 * tankAtFr.back());  // 100% load vs 50% load
    // BASELINE (not yet the tight gate): report worst NRMSE across the grid.
    double worst = 0; for (auto& p : grid) worst = std::max(worst, p.nrmse);
    std::cerr << "  LLC worst-case NRMSE across grid = " << worst << "\n";
    // Regression guard at the documented FHA baseline (worst ~0.29 below resonance). FHA is the shipped
    // resonant model — exact at resonance (0.027), with a reduced-order floor off-resonance that a fast
    // analytical solver cannot beat (see docs/RESONANT_ACCURACY_PLAN.md). Catches a regression, not the
    // abandoned < 0.10 TDA target.
    CHECK(worst < 0.40);
    // Periodic steady state (ABT #2721) at every grid point, next to the NRMSE regression guard: the deck's last
    // kGatePeriods periods (after kSettlePeriods) against the solver's period tiled, by period, mean, RMS and 2 % / 98 % levels (1 % of the deck's
    // peak-to-peak). Phase-free, so the tank's phase against the drive neither helps nor hurts it.
    for (const auto& p : grid) {
        INFO("f/fr " << p.fratio << " load " << p.loadfac << ": rms err " << p.periodic.rmsError << " q02 "
             << p.periodic.quantile02Error << " q98 " << p.periodic.quantile98Error << " mean " << p.periodic.meanError);
        CHECK(wavegate::periodic_status(p.caseId, "tank current", p.periodic) != wavegate::GateStatus::FAIL);
    }
}

// Shared body for the two-sided (CLLC/CLLLC) FB solvers across the freq x load grid.
namespace {
// The circuit the CLLC / CLLLC deck has (its rectifier switches, their controller's level, the sense resistor), for the
// solver's waveform at the output the deck settled at (Alf 2026-12-25).
template <class D>
Kirchhoff::analytical::SrcTankNetwork two_sided_network(const D& x, double vo, double io) {
    return Kirchhoff::two_sided_tank(x.config, false, x.turnsRatio, x.inputVoltage, vo, vo * io, x.magnetizingInductance,
                                     x.primaryResonantInductance, x.primaryResonantCapacitance, x.secondaryResonantInductance,
                                     x.secondaryResonantCapacitance, x.outputPower).network;
}
template <class DesignT, class BuildT, class AnaT>
void run_two_sided(const char* name, DesignT d, BuildT buildTas, AnaT analyticalFn, const std::string& tankVec, bool trap, double worstBound,
                   std::optional<double> maxTimeStep) {
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    const double fr = d.resonantFrequency, baseRload = d.outputVoltage / (d.outputPower / d.outputVoltage);
    std::vector<double> tankAtFr;
    auto grid = sweep(name, fr, {0.85, 0.95, 1.0, 1.10}, {1.0, 0.5}, [&](double fdrive, double lf, const std::string& caseId,
                       double& nrmse, double& aPk, double& sPk, double& vout, double& iout, double& trms,
                       wc::PeriodicComparison& periodic) {
        // The deck drives at operatingFrequency (ABT #1503); switchingFrequency is only the request.
        auto dd = d; dd.switchingFrequency = fdrive; dd.operatingFrequency = fdrive;
        // The load the deck runs (the Rload line is replaced below): the CLLLC builder precharges Vout to the output it
        // predicts at this operating point (Alf 2026-12-05, fix A). The circuit is unchanged.
        dd.loadResistance = baseRload / lf;
        // Per-topology step (ABT #3016): nullopt keeps the builder default (CLLC: its light-load decks do not complete
        // at a finer step, so no converged reference exists for them yet).
        if (maxTimeStep) dd.config["tranMaxTimeStep"] = *maxTimeStep;
        std::string deck = Kirchhoff::tas_to_ngspice(buildTas(dd), ideal);
        if (trap) deck = std::regex_replace(deck, std::regex("method=gear"), "method=trap");
        deck = std::regex_replace(deck, std::regex(R"(Rload Vout 0 \S+)"), "Rload Vout 0 " + std::to_string(baseRload / lf));
        auto r = Kirchhoff::run_ngspice_in_process(deck);
        if (!r.success || r.time.size() < 1000) return false;
        double T = 1.0 / fdrive;
        vout = r.average("v(vout)", r.time.back() - T, r.time.back()).value_or(0);
        if (vout < 0.3) return false;
        iout = vout / (baseRload / lf);
        auto op = analyticalFn(dd, vout, iout, fdrive);
        trms = analytical_tank_rms(op);
        const auto& wf = op.get_excitations_per_winding()[0].get_current()->get_waveform();
        std::vector<double> aVal = wf->get_data(); const std::size_t N = 256;
        std::vector<double> aTime(aVal.size());
        for (size_t i = 0; i < aVal.size(); ++i) aTime[i] = T * static_cast<double>(i) / static_cast<double>(aVal.size() - 1);
        const wc::Trace aTrace{aTime, aVal};
        std::vector<double> aRes = wc::resample_uniform(aTrace, 0.0, T, N);
        if (!r.vectors.count(tankVec)) return false;
        const wc::Trace sTrace{r.time, r.vectors.at(tankVec)};
        auto sRes = wc::resample_uniform(sTrace, r.time.back() - T, T, N);
        nrmse = wc::phase_invariant_nrmse(aRes, sRes, wc::NrmseNormalisation::REFERENCE_RMS);
        periodic = periodic_window(caseId, sTrace, aTrace, T);
        aPk = *std::max_element(aRes.begin(), aRes.end()); sPk = *std::max_element(sRes.begin(), sRes.end());
        return true;
    }, tankAtFr);
    REQUIRE(!grid.empty());
    if (tankAtFr.size() >= 2) CHECK(tankAtFr.front() > 1.2 * tankAtFr.back());
    double worst = 0; for (auto& p : grid) worst = std::max(worst, p.nrmse);
    std::cerr << "  " << name << " worst-case NRMSE across grid = " << worst << "\n";
    // Regression guard at the DOCUMENTED FHA baseline (FHA is the shipped resonant model; it is exact at
    // resonance/unity gain — the design point — and degrades off-resonance, a reduced-order-model floor that
    // a fast analytical solver cannot beat; see docs/RESONANT_ACCURACY_PLAN.md). This bound catches a
    // regression, it is NOT the (abandoned) < 0.10 corrected-TDA target.
    CHECK(worst < worstBound);
    // Periodic steady state (ABT #2721) at every grid point, next to the NRMSE regression guard: the deck's last
    // kGatePeriods periods (after kSettlePeriods) against the solver's period tiled, by period, mean, RMS and 2 % / 98 % levels (1 % of the deck's
    // peak-to-peak). Phase-free, so the tank's phase against the drive neither helps nor hurts it.
    for (const auto& p : grid) {
        INFO("f/fr " << p.fratio << " load " << p.loadfac << ": rms err " << p.periodic.rmsError << " q02 "
             << p.periodic.quantile02Error << " q98 " << p.periodic.quantile98Error << " mean " << p.periodic.meanError);
        CHECK(wavegate::periodic_status(p.caseId, "tank current", p.periodic) != wavegate::GateStatus::FAIL);
    }
}
}  // namespace

TEST_CASE("resonant validation grid: CLLC (FHA baseline)", "[resval][cllc]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    json spec = spec_for(400, 48, 480, 100000);
    spec["config"]["outputCapacitance"] = 10e-6;   // the capacitor the bounds below were measured with (Alf 2026-12-23)
    auto d = Kirchhoff::design_cllc(spec);
    run_two_sided("CLLC", d,
        [](const Kirchhoff::CllcDesign& x){ return Kirchhoff::build_cllc_tas(x); },
        [](const Kirchhoff::CllcDesign& x, double vo, double io, double f){
            return Kirchhoff::analytical::analytical_cllc(x.inputVoltage,{vo},{io},{x.turnsRatio},f,x.magnetizingInductance,x.primaryResonantInductance,x.primaryResonantCapacitance,x.secondaryResonantInductance,x.secondaryResonantCapacitance,1.0,
                Kirchhoff::analytical::SrcRectifier::FULL_BRIDGE, two_sided_network(x, vo, io)); },
        "l.xcllccell.llr1_pri#branch", false, /*worstBound=*/1.60, /*maxTimeStep=*/std::nullopt);   // FHA off-unity worst ~1.37
}

TEST_CASE("resonant validation grid: CLLLC (FHA baseline)", "[resval][clllc]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    auto d = Kirchhoff::design_clllc(spec_for(400, 48, 480, 100000));
    run_two_sided("CLLLC", d,
        [](const Kirchhoff::ClllcDesign& x){ return Kirchhoff::build_clllc_tas(x); },
        [](const Kirchhoff::ClllcDesign& x, double vo, double io, double f){
            return Kirchhoff::analytical::analytical_clllc(x.inputVoltage,{vo},{io},{x.turnsRatio},f,x.magnetizingInductance,x.primaryResonantInductance,x.primaryResonantCapacitance,x.secondaryResonantInductance,x.secondaryResonantCapacitance,1.0,
                Kirchhoff::analytical::SrcRectifier::FULL_BRIDGE, two_sided_network(x, vo, io)); },
        "l.xclllcpower.llr1_pri#branch", true, /*worstBound=*/0.75, /*maxTimeStep=*/kGridMaxTimeStep);   // FHA off-resonance worst ~0.57
}

// ── SRC: the analytical tank agrees with the ngspice deck across the input range (ABT #2179) ──────────────────────
// Alf 2026-10-31 ("New agreement test"): the SRC design (design_src) runs each input at the frequency that delivers Vo,
// solving the series tank through the deck's own circuit (src_tank_circuit: Lm and the coupling, the half bridge's
// split bus caps, the diode drop) — the model analytical_src emits. The deck is the same circuit, open loop, at the
// design's frequency. The design solves the tank at the efficiency-derated drive η·k·Vin; the deck drives k·Vin and
// its parts are near-lossless, so the comparison is on the lossless basis: the same model evaluated at the deck's
// undrated drive k·Vin. Output voltage and primary (Lr) rms current must agree within 1 % at Vin min, nominal and max
// for (a) the 36-72 V -> 12 V / 5 A design of test_input_range_sizing and (b) test_ptp's SRC (360-440 V -> 48 V / 10 A).
// Guards both halves: a deck that grows parts the model lacks (the rectifier R‖C snubbers) and a model that drops a
// part the deck has (Lm) each move one side off the other.
namespace {

json src_agreement_spec(double vmin, double vnom, double vmax, double vop, double vo, double io, double fsw, double eta,
                        bool ptpForm) {
    json s;
    s["designRequirements"]["efficiency"] = eta;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vmin}, {"nominal", vnom}, {"maximum", vmax}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    if (ptpForm) {
        // test_ptp's spec_for, with the operating point moved across the range.
        s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", vo}}}}});
        s["operatingPoints"] = json::array({{{"inputVoltage", vop}, {"outputs", json::array({{{"power", vo * io}}})}}});
    } else {
        // test_input_range_sizing's ranged_spec.
        s["designRequirements"]["outputs"] = json::array(
            {{{"name", "out0"}, {"voltage", {{"nominal", vo}}}, {"power", {{"nominal", vo * io}}}}});
        s["operatingPoints"] = json::array({{{"name", "op"}, {"inputVoltage", vop}, {"ambientTemperature", 25.0},
                                             {"outputs", json::array({{{"name", "out0"}, {"voltage", vo},
                                                                       {"power", vo * io}}})}}});
    }
    return s;
}

std::string src_num(double v) {
    std::ostringstream o;
    o.precision(12);
    o << v;
    return o.str();
}

}  // namespace

TEST_CASE("SRC: the analytical tank agrees with the ngspice deck within 1 % across the input range (ABT #2179)",
          "[src][abt2179][agreement]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    struct Case { const char* name; double vmin, vnom, vmax, vo, io, fsw, eta; bool ptpForm; };
    const std::vector<Case> cases = {
        {"12V5A 36-72 V", 36.0, 48.0, 72.0, 12.0, 5.0, 100e3, 0.9, false},
        {"ptp 500W-FB 360-440 V", 360.0, 400.0, 440.0, 48.0, 10.0, 100e3, 1.0, true},
    };
    for (const auto& c : cases) {
        for (const double vop : {c.vmin, c.vnom, c.vmax}) {
            json spec = src_agreement_spec(c.vmin, c.vnom, c.vmax, vop, c.vo, c.io, c.fsw, c.eta, c.ptpForm);
            // The lossless spec (efficiency 1) has no margin for the deck's switch losses at Vin min, where the gain is
            // at its peak; a stated headroom gives it one (ABT #4397).
            if (c.eta == 1.0) spec["config"]["gainHeadroom"] = 1.08;
            const Kirchhoff::SrcDesign d = Kirchhoff::design_src(spec);
            REQUIRE(d.outputs.size() == 1);
            const double fsw = d.switchingFrequency, T = 1.0 / fsw;
            // Model: the design's tank network, at the deck's undrated bridge amplitude k·Vin.
            const double vg = (d.fullBridge ? 1.0 : 0.5) * d.inputVoltage;
            const double n = d.turnsRatio, vd = d.outputs.at(0).diodeDrop;
            const double lr = d.resonantInductance, cr = d.resonantCapacitance;
            const double r0 = std::sqrt(lr / cr), f0 = 1.0 / (2.0 * M_PI * std::sqrt(lr * cr));
            const auto network = Kirchhoff::analytical::src_tank_network(Kirchhoff::src_tank_circuit(d), lr, cr, vg, {n});
            const auto tank = Kirchhoff::analytical::src_exact_tank(fsw / f0, r0 / (n * n * d.loadResistance), network);
            const double voutModel = tank.gain * vg / n - vd;
            const double priRmsModel = tank.currentRms() * vg / r0;
            // Deck: open loop at the design's frequency, settled past 30 output RC constants (>= 400 periods).
            PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
            std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_src_tas(d), ideal);
            const double rc = d.loadResistance * d.outputCapacitance;
            const double tstop = std::max(400.0 * T, std::ceil(30.0 * rc / T) * T), tstep = T / 200.0;
            deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                                      ".tran " + src_num(tstep) + " " + src_num(tstop) + " 0 " + src_num(tstep));
            const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
            INFO(c.name << " @ " << vop << " V, fsw " << fsw << " Hz: " << r.error);
            REQUIRE(r.success);
            const auto vout = r.average("v(Vout)", tstop - 40.0 * T, tstop);
            REQUIRE(vout.has_value());
            std::string lrKey;
            for (const auto& [k, v] : r.vectors)
                if (k.find("llr_pri#branch") != std::string::npos) {
                    REQUIRE(lrKey.empty());
                    lrKey = k;
                }
            REQUIRE(!lrKey.empty());
            const auto& x = r.vectors.at(lrKey);
            const auto& t = r.time;
            REQUIRE(x.size() == t.size());
            double a2 = 0.0, span = 0.0;
            for (size_t k = 1; k < t.size(); ++k) {
                if (t[k - 1] < tstop - 20.0 * T) continue;
                const double dt = t[k] - t[k - 1];
                a2 += 0.5 * dt * (x[k] * x[k] + x[k - 1] * x[k - 1]);
                span += dt;
            }
            REQUIRE(span > 19.0 * T);
            const double priRmsDeck = std::sqrt(a2 / span);
            const double voutDeck = std::abs(*vout);
            std::cout << std::setprecision(6) << "[abt2179] " << c.name << " @ " << vop << " V  fsw=" << fsw
                      << "  Vout model=" << voutModel << " deck=" << voutDeck << " ("
                      << 100.0 * (voutDeck / voutModel - 1.0) << " %)  priRms model=" << priRmsModel
                      << " deck=" << priRmsDeck << " (" << 100.0 * (priRmsDeck / priRmsModel - 1.0) << " %)\n";
            INFO("Vout model " << voutModel << " deck " << voutDeck << "; priRms model " << priRmsModel << " deck "
                               << priRmsDeck);
            CHECK(std::abs(voutDeck / voutModel - 1.0) <= 0.01);
            CHECK(std::abs(priRmsDeck / priRmsModel - 1.0) <= 0.01);
        }
    }
}

// ── SRC: the web's default design simulates in ngspice (full-bridge rectifier, ABT #2189) ──────────────────────────────────────
// The SrcWizard defaults (400 V ±10 % -> 48 V / 500 W, full-bridge inverter AND full-bridge rectifier, Q 1, band
// 80-150 kHz, η 0.96) reach Kirchhoff as the two process_converter requests webKirchhoff builds from them: the
// design call, then the Simulated (ngspice) call at the nominal input with the design's parts pinned. Both specs
// below are those requests as the web sent them (captured 2026-11-01 through the node probe on Kirchhoff dd9b666).
// Once the rectifier R‖C snubbers left the deck (ABT #2179) the full-bridge rectifier's secondary hung on its four
// ideal junctions alone, and the Simulated call aborted at t = 10 ps ("Timestep too small ... node xsrccell.sec_a");
// the agreement test above covers only the centre-tapped rectifier, which ties the secondary to sgnd. Guards:
// (a) the web's Simulated call returns a waveform on every winding; (b) the same deck still agrees with the
// lossless exact-tank model within 1 % (whatever lets the deck run must not load the tank).
TEST_CASE("SRC: the web's default full-bridge-rectifier design simulates in ngspice",
          "[src][abt2189][web-default][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const json designSpec = json::parse(R"js({"designRequirements": {"inputType": "dc", "inputVoltage": {"nominal": 400, "tolerance": 0.1}, "switchingFrequency": {"nominal": 100000}, "outputs": [{"name": "out", "voltage": {"nominal": 48}, "regulation": "voltage"}], "efficiency": 0.96}, "operatingPoints": [{"name": "full_load", "inputVoltage": 400, "ambientTemperature": 25, "outputs": [{"name": "out", "power": 500}]}], "config": {"qualityFactor": 1, "resonantBandMin": 80000, "resonantBandMax": 150000, "rectifierType": "fullBridge", "bridgeType": "fullBridge", "tranStopTime": 0.00052}})js");
    const json simSpec = json::parse(R"js({"designRequirements": {"inputType": "dc", "inputVoltage": {"nominal": 400, "tolerance": 0.1}, "switchingFrequency": {"nominal": 100000}, "outputs": [{"name": "out", "voltage": {"nominal": 48}, "regulation": "voltage"}], "efficiency": 0.96, "magnetizingInductance": {"nominal": 0.003031719771947776}, "turnsRatios": [{"nominal": 7.14}], "desiredResonantInductance": 0.0003031719771947776, "desiredResonantCapacitance": 8.355091438517288e-09}, "operatingPoints": [{"name": "Nom. input (400 V)", "inputVoltage": 400, "ambientTemperature": 25, "outputs": [{"name": "out", "power": 500}]}], "config": {"qualityFactor": 1, "resonantBandMin": 80000, "resonantBandMax": 150000, "rectifierType": "fullBridge", "bridgeType": "fullBridge", "tranStopTime": 0.00052}})js");

    // The design call the web makes first (the Analytical engine) must stand.
    const std::string designRaw = Kirchhoff::api::process_converter("src", designSpec.dump(), "analytical");
    INFO(designRaw.substr(0, 400));
    REQUIRE(designRaw.rfind("Exception", 0) != 0);

    // (a) The Simulated call.
    const std::string simRaw = Kirchhoff::api::process_converter("src", simSpec.dump(), "ngspice");
    INFO(simRaw.substr(0, 600));
    REQUIRE(simRaw.rfind("Exception", 0) != 0);
    const json sim = json::parse(simRaw);
    const json& exc = sim.at("operatingPoint").at("excitationsPerWinding");
    REQUIRE(exc.size() >= 2);
    for (const auto& e : exc) {
        CHECK(e.at("current").at("waveform").at("data").size() > 10);
        CHECK(e.at("voltage").at("waveform").at("data").size() > 10);
    }

    // (b) The same deck against the lossless exact-tank model (the agreement test's basis).
    const Kirchhoff::SrcDesign d = Kirchhoff::design_src(simSpec);
    REQUIRE(d.fullBridge);
    REQUIRE(d.rectifierType == Kirchhoff::RectifierType::FullBridge);
    const double fsw = d.switchingFrequency, T = 1.0 / fsw;
    const double vg = d.inputVoltage, n = d.turnsRatio, vd = d.outputs.at(0).diodeDrop;
    const double lr = d.resonantInductance, cr = d.resonantCapacitance;
    const double r0 = std::sqrt(lr / cr), f0 = 1.0 / (2.0 * M_PI * std::sqrt(lr * cr));
    const auto network = Kirchhoff::analytical::src_tank_network(Kirchhoff::src_tank_circuit(d), lr, cr, vg, {n});
    const auto tank = Kirchhoff::analytical::src_exact_tank(fsw / f0, r0 / (n * n * d.loadResistance), network);
    // The tank gain is the winding clamp over the drive: the full-bridge rectifier puts two diode drops in its path.
    const double voutModel = tank.gain * vg / n - 2.0 * vd;
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_src_tas(d), ideal);
    const double rc = d.loadResistance * d.outputCapacitance;
    const double tstop = std::max(400.0 * T, std::ceil(30.0 * rc / T) * T), tstep = T / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + src_num(tstep) + " " + src_num(tstop) + " 0 " + src_num(tstep));
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    INFO("fsw " << fsw << " Hz: " << r.error);
    REQUIRE(r.success);
    const auto vout = r.average("v(Vout)", tstop - 40.0 * T, tstop);
    REQUIRE(vout.has_value());
    const double voutDeck = std::abs(*vout);
    std::cout << std::setprecision(6) << "[src web default] fsw=" << fsw << " Hz  Vout model=" << voutModel
              << " deck=" << voutDeck << " (" << 100.0 * (voutDeck / voutModel - 1.0) << " %)\n";
    CHECK(std::abs(voutDeck / voutModel - 1.0) <= 0.01);
}

// ── SRC: the web's "I know the design" default simulates in ngspice (full-bridge rectifier, ABT #2189) ───────────────
// The same SrcWizard defaults in "I know the design I want": turns ratio 8.33 and the drive forced at the 100 kHz
// resonance (driveAtSwitchingFrequency), so the output is the result (~46 V). Both specs are the requests the web sent
// (captured 2026-11-02 through the node probe on Kirchhoff 193bb99). At resonance the tank current reaches zero at
// every half period and all four rectifier diodes block until the next edge, so the secondary's common mode spent
// every half period on junction leakage alone and the Simulated call aborted at t = 78 us ("Timestep too small ...
// node xsrccell.sec_a") even at gmin 1e-9: the deck now gives each secondary terminal its rectifier node capacitance
// (cfg::kSrcRectifierNodeCap). Guards: the design call stands, and the Simulated call returns a waveform on every
// winding at the nominal input and at both ends of the range.
TEST_CASE("SRC: the web's I-know full-bridge-rectifier design, driven at resonance, simulates in ngspice",
          "[src][abt2189][web-default][i-know][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const json designSpec = json::parse(R"js({"designRequirements":{"inputType":"dc","inputVoltage":{"nominal":400,"tolerance":0.1},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.96,"turnsRatios":[{"nominal":8.33}]},"operatingPoints":[{"name":"full_load","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":500}]}],"config":{"qualityFactor":1,"resonantBandMin":80000,"resonantBandMax":150000,"driveAtSwitchingFrequency":true,"resonantFrequency":100000,"rectifierType":"fullBridge","bridgeType":"fullBridge","tranStopTime":0.00052}})js");
    const json simSpec = json::parse(R"js({"designRequirements":{"inputType":"dc","inputVoltage":{"nominal":400,"tolerance":0.1},"switchingFrequency":{"nominal":100000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.96,"turnsRatios":[{"nominal":8.33}],"magnetizingInductance":{"nominal":0.003031719771947776},"desiredResonantInductance":0.0003031719771947776,"desiredResonantCapacitance":8.355091438517288e-9},"operatingPoints":[{"name":"Nom. input (400 V)","inputVoltage":400,"ambientTemperature":25,"outputs":[{"name":"out","power":500}]}],"config":{"qualityFactor":1,"resonantBandMin":80000,"resonantBandMax":150000,"driveAtSwitchingFrequency":true,"resonantFrequency":100000,"rectifierType":"fullBridge","bridgeType":"fullBridge","tranStopTime":0.00052}})js");

    const std::string designRaw = Kirchhoff::api::process_converter("src", designSpec.dump(), "analytical");
    INFO(designRaw.substr(0, 400));
    REQUIRE(designRaw.rfind("Exception", 0) != 0);

    for (const double vin : {400.0, 360.0, 440.0}) {
        CAPTURE(vin);
        json spec = simSpec;
        spec["operatingPoints"][0]["inputVoltage"] = vin;
        const std::string simRaw = Kirchhoff::api::process_converter("src", spec.dump(), "ngspice");
        INFO(simRaw.substr(0, 600));
        REQUIRE(simRaw.rfind("Exception", 0) != 0);
        const json sim = json::parse(simRaw);
        const json& exc = sim.at("operatingPoint").at("excitationsPerWinding");
        REQUIRE(exc.size() >= 2);
        for (const auto& e : exc) {
            CHECK(e.at("current").at("waveform").at("data").size() > 10);
            CHECK(e.at("voltage").at("waveform").at("data").size() > 10);
        }
    }

    // The same deck against the lossless exact-tank model at the nominal input, as in the help-me test above (the
    // node capacitance that lets the deck run must not load the tank).
    const Kirchhoff::SrcDesign d = Kirchhoff::design_src(simSpec);
    const double fsw = d.switchingFrequency, T = 1.0 / fsw;
    const double vg = d.inputVoltage, n = d.turnsRatio, vd = d.outputs.at(0).diodeDrop;
    const double lr = d.resonantInductance, cr = d.resonantCapacitance;
    const double r0 = std::sqrt(lr / cr), f0 = 1.0 / (2.0 * M_PI * std::sqrt(lr * cr));
    const auto network = Kirchhoff::analytical::src_tank_network(Kirchhoff::src_tank_circuit(d), lr, cr, vg, {n});
    const auto tank = Kirchhoff::analytical::src_exact_tank(fsw / f0, r0 / (n * n * d.loadResistance), network);
    const double voutModel = tank.gain * vg / n - 2.0 * vd;
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_src_tas(d), ideal);
    const double rc = d.loadResistance * d.outputCapacitance;
    const double tstop = std::max(400.0 * T, std::ceil(30.0 * rc / T) * T), tstep = T / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + src_num(tstep) + " " + src_num(tstop) + " 0 " + src_num(tstep));
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    INFO("fsw " << fsw << " Hz: " << r.error);
    REQUIRE(r.success);
    const auto vout = r.average("v(Vout)", tstop - 40.0 * T, tstop);
    REQUIRE(vout.has_value());
    std::cout << std::setprecision(6) << "[src web I-know] fsw=" << fsw << " Hz f0=" << f0 << " Hz  Vout model="
              << voutModel << " deck=" << std::abs(*vout) << " (" << 100.0 * (std::abs(*vout) / voutModel - 1.0)
              << " %)\n";
    CHECK(std::abs(std::abs(*vout) / voutModel - 1.0) <= 0.01);
}

// ── CLLC / CLLLC synchronous rectifier: one commutation per tank-current zero crossing (Alf 2026-12-03) ──────────────
// The SR controller (srControl, the CTAS synchronousRectifier law the builders state) used to commutate at threshold 0
// with 5 mV hysteresis: a diagonal turned off only after its current had reversed, the other diagonal turned on in the
// same instant, and the bridge chattered 3-9 times around every current zero at a phase that moved every period, so
// the tank current never became periodic. Modelled on UCC24612 (turn-off before the current reverses, both diagonals
// off in between), each SR gate must rise exactly once and fall exactly once per switching period, and the two
// diagonals must never be on together. Measured on the resonant grid's own decks (run_two_sided: the grid's method,
// load scaling and stop time) at the two points that chattered: CLLC f/fr 0.95 load 0.5 and CLLLC f/fr 0.95 load 1.
namespace {
struct SrEdges { int risingA = 0, fallingA = 0, risingB = 0, fallingB = 0; bool overlap = false; };
SrEdges sr_edges_last_periods(const Kirchhoff::NgspiceRunResult& r, double T, int periods) {
    const auto& t = r.time; const auto& a = r.vectors.at("srgatea"); const auto& b = r.vectors.at("srgateb");
    const double t0 = t.back() - periods * T, mid = 2.5;   // half the 0 V / 5 V SR drive
    SrEdges e;
    for (std::size_t i = 1; i < t.size(); ++i) {
        if (t[i - 1] < t0) continue;
        if (a[i - 1] < mid && a[i] >= mid) ++e.risingA;
        if (a[i - 1] >= mid && a[i] < mid) ++e.fallingA;
        if (b[i - 1] < mid && b[i] >= mid) ++e.risingB;
        if (b[i - 1] >= mid && b[i] < mid) ++e.fallingB;
        if (a[i] >= mid && b[i] >= mid) e.overlap = true;
    }
    return e;
}
template <class DesignT, class BuildT>
void check_sr_single_commutation(const char* name, DesignT d, BuildT buildTas, bool trap, double fratio, double loadfac) {
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    const double baseRload = d.outputVoltage / (d.outputPower / d.outputVoltage), fdrive = fratio * d.resonantFrequency;
    auto dd = d; dd.switchingFrequency = fdrive; dd.operatingFrequency = fdrive;
    std::string deck = Kirchhoff::tas_to_ngspice(buildTas(dd), ideal);
    if (trap) deck = std::regex_replace(deck, std::regex("method=gear"), "method=trap");
    deck = std::regex_replace(deck, std::regex(R"(Rload Vout 0 \S+)"), "Rload Vout 0 " + std::to_string(baseRload / loadfac));
    const auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(name << " f/fr " << fratio << " load " << loadfac << ": " << r.error);
    REQUIRE(r.success);
    REQUIRE(r.vectors.count("srgatea") == 1);
    REQUIRE(r.vectors.count("srgateb") == 1);
    constexpr int kPeriods = 10;
    const SrEdges e = sr_edges_last_periods(r, 1.0 / fdrive, kPeriods);
    INFO("last " << kPeriods << " periods: srGateA rises " << e.risingA << " / falls " << e.fallingA
         << ", srGateB rises " << e.risingB << " / falls " << e.fallingB);
    CHECK(e.risingA == kPeriods);
    CHECK(e.fallingA == kPeriods);
    CHECK(e.risingB == kPeriods);
    CHECK(e.fallingB == kPeriods);
    CHECK_FALSE(e.overlap);
}
}  // namespace

TEST_CASE("CLLC / CLLLC synchronous rectifier commutates once per tank-current zero crossing", "[resval][sr-commutation]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    check_sr_single_commutation("CLLC", Kirchhoff::design_cllc(spec_for(400, 48, 480, 100000)),
        [](const Kirchhoff::CllcDesign& x){ return Kirchhoff::build_cllc_tas(x); }, false, 0.95, 0.5);
    check_sr_single_commutation("CLLLC", Kirchhoff::design_clllc(spec_for(400, 48, 480, 100000)),
        [](const Kirchhoff::ClllcDesign& x){ return Kirchhoff::build_clllc_tas(x); }, true, 0.95, 1.0);
}

// ── CLLLC: each secondary-bridge leg has its numerical-aid capacitance to sgnd, so the light-load grid runs under trap ─
// Alf 2026-12-05 (option (a) of the Session 10 diagnosis, refdesigns_work/stimulus_migration/clllc_diag). The deck's
// SR switches have no Coss and their body diodes no junction capacitance, and the RC snubber sits leg to leg, so the
// two leg nodes (node_c = senseM, node_d) had no capacitance of their own. At load 0.5 and f/fr 0.85 / 0.95 / 1.0 the
// start-up overshoot parks the rectifier at its conduction edge, and the trap transient aborted there
// (TIMESTEP_TOO_SMALL, "trouble with node xclllcpower.pri_top"). Guards: the builder emits one capacitor
// (cfg::kClllcRectifierLegCap, tagged as a numerical aid) from each leg to the secondary return, and the three grid
// points that used to abort complete on the resonant grid's own decks (run_two_sided: trap, load scaling, stop time).
namespace {
bool endpoint_in(const json& net, const char* component, const char* pinName) {
    for (const auto& e : net.at("endpoints"))
        if (e.contains("component") && e.at("component") == component && e.at("pin") == pinName) return true;
    return false;
}
}  // namespace

TEST_CASE("CLLLC: the secondary-bridge legs carry a capacitance to sgnd and the light-load grid points run under trap",
          "[resval][clllc][leg-cap]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    const Kirchhoff::ClllcDesign d = Kirchhoff::design_clllc(spec_for(400, 48, 480, 100000));

    // The leg capacitors in the power cell.
    const json tas = Kirchhoff::build_clllc_tas(d);
    const json* cell = nullptr;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object() && st.at("circuit").at("name") == "clllc-power")
            cell = &st.at("circuit");
    REQUIRE(cell != nullptr);
    for (const char* leg : {"Clegc", "Clegd"}) {
        CAPTURE(leg);
        const json* c = nullptr;
        for (const auto& comp : cell->at("components")) if (comp.at("name") == leg) c = &comp.at("data");
        REQUIRE(c != nullptr);
        CHECK(Kirchhoff::cfg::is_numerical_aid(*c));
        CHECK(c->at("inputs").at("designRequirements").at("capacitance").at("nominal").get<double>()
              == Kirchhoff::cfg::kClllcRectifierLegCap);
    }
    std::map<std::string, const json*> nets;
    for (const auto& net : cell->at("connections")) nets[net.at("name").get<std::string>()] = &net;
    REQUIRE(nets.count("node_c") == 1); REQUIRE(nets.count("node_d") == 1); REQUIRE(nets.count("sgnd_net") == 1);
    CHECK(endpoint_in(*nets.at("node_c"), "Clegc", "1"));
    CHECK(endpoint_in(*nets.at("node_d"), "Clegd", "1"));
    CHECK(endpoint_in(*nets.at("sgnd_net"), "Clegc", "2"));
    CHECK(endpoint_in(*nets.at("sgnd_net"), "Clegd", "2"));

    // The three grid points that aborted without them.
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    const double baseRload = d.outputVoltage / (d.outputPower / d.outputVoltage), loadfac = 0.5;
    for (const double fratio : {0.85, 0.95, 1.0}) {
        auto dd = d; dd.switchingFrequency = fratio * d.resonantFrequency; dd.operatingFrequency = dd.switchingFrequency;
        std::string deck = Kirchhoff::tas_to_ngspice(Kirchhoff::build_clllc_tas(dd), ideal);
        deck = std::regex_replace(deck, std::regex("method=gear"), "method=trap");
        deck = std::regex_replace(deck, std::regex(R"(Rload Vout 0 \S+)"), "Rload Vout 0 " + std::to_string(baseRload / loadfac));
        const auto r = Kirchhoff::run_ngspice_in_process(deck);
        INFO("CLLLC f/fr " << fratio << " load " << loadfac << ": run status " << Kirchhoff::to_string(r.status) << " "
             << r.error);
        CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    }
}

// ── SRC: the centre-tapped secondary ends carry a capacitance to sgnd, so the start-up does not hang on the stimulus ppm ─
// Alf 2026-12-08 (ABT #3016, option (a) of refdesigns_work/stimulus_migration/p6/cllc_light.md Problem B). sec_top and
// sec_bot (the D1/D2 anodes of the centre-tapped rectifier) had no capacitance, so D2's turn-on at the Q2 gate edge of
// the start-up (t = 6.5 T) was an instantaneous change of an algebraic constraint on a gate-edge breakpoint. On the
// agreement test's "12V5A 36-72 V" deck at 36 V, whether the transient got through ("Timestep too small ... node
// xsrccell.pri_top" otherwise) depended on the stimulus timing to the ppm: with every PULSE time scaled by 1 + ppm, 6 of
// the 10 perturbations of +-1..10 ppm aborted. Guards: the builder emits one capacitor (cfg::kSrcSecondaryNodeCap,
// tagged as a numerical aid) from each secondary end to the secondary return, and the agreement deck completes at every
// one of those perturbations.
namespace {
std::string scale_pulse_times(const std::string& deck, double factor) {
    // PULSE(v1 v2 td tr tf pw per): scale the delay, the width and the period (the edge times stay).
    static const std::regex pulse(R"(PULSE\(([^)]*)\))");
    std::string out;
    auto it = std::sregex_iterator(deck.begin(), deck.end(), pulse);
    std::size_t last = 0;
    for (; it != std::sregex_iterator(); ++it) {
        const auto& m = *it;
        out += deck.substr(last, m.position(0) - last);
        std::istringstream in(m[1].str());
        std::vector<std::string> f; for (std::string w; in >> w;) f.push_back(w);
        REQUIRE(f.size() == 7);
        for (const int i : {2, 5, 6}) f[i] = src_num(std::stod(f[i]) * factor);
        out += "PULSE(";
        for (std::size_t i = 0; i < f.size(); ++i) out += (i ? " " : "") + f[i];
        out += ")";
        last = m.position(0) + m.length(0);
    }
    return out + deck.substr(last);
}
}  // namespace

TEST_CASE("SRC: the centre-tapped secondary ends carry a capacitance to sgnd and the start-up survives ppm stimulus shifts",
          "[src][sec-cap]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const Kirchhoff::SrcDesign d = Kirchhoff::design_src(
        src_agreement_spec(36.0, 48.0, 72.0, 36.0, 12.0, 5.0, 100e3, 0.9, false));
    REQUIRE(d.rectifierType == Kirchhoff::RectifierType::CenterTapped);

    // The secondary-end capacitors in the cell.
    const json tas = Kirchhoff::build_src_tas(d);
    const json* cell = nullptr;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object() && st.at("circuit").at("name") == "src-cell")
            cell = &st.at("circuit");
    REQUIRE(cell != nullptr);
    for (const char* cap : {"Cswst", "Cswsb"}) {
        CAPTURE(cap);
        const json* c = nullptr;
        for (const auto& comp : cell->at("components")) if (comp.at("name") == cap) c = &comp.at("data");
        REQUIRE(c != nullptr);
        CHECK(Kirchhoff::cfg::is_numerical_aid(*c));
        CHECK(c->at("inputs").at("designRequirements").at("capacitance").at("nominal").get<double>()
              == Kirchhoff::cfg::kSrcSecondaryNodeCap);
    }
    std::map<std::string, const json*> nets;
    for (const auto& net : cell->at("connections")) nets[net.at("name").get<std::string>()] = &net;
    REQUIRE(nets.count("sec_top") == 1); REQUIRE(nets.count("sec_bot") == 1); REQUIRE(nets.count("sgnd_net") == 1);
    CHECK(endpoint_in(*nets.at("sec_top"), "Cswst", "1"));
    CHECK(endpoint_in(*nets.at("sec_bot"), "Cswsb", "1"));
    CHECK(endpoint_in(*nets.at("sgnd_net"), "Cswst", "2"));
    CHECK(endpoint_in(*nets.at("sgnd_net"), "Cswsb", "2"));

    // The agreement deck at 36 V, every PULSE time scaled by 1 + ppm: each run completes.
    const double T = 1.0 / d.switchingFrequency;
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(tas, ideal);
    const double rc = d.loadResistance * d.outputCapacitance;
    const double tstop = std::max(400.0 * T, std::ceil(30.0 * rc / T) * T), tstep = T / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + src_num(tstep) + " " + src_num(tstop) + " 0 " + src_num(tstep));
    REQUIRE(deck.find("PULSE(") != std::string::npos);
    for (const int ppm : {-10, -5, -3, -2, -1, 0, 1, 2, 3, 5, 10}) {
        const auto r = Kirchhoff::run_ngspice_in_process(scale_pulse_times(deck, 1.0 + ppm * 1e-6));
        INFO("SRC 12V5A @ 36 V, PULSE times x (1 " << (ppm < 0 ? "- " : "+ ") << std::abs(ppm) << " ppm): run status "
             << Kirchhoff::to_string(r.status) << " " << r.error);
        CHECK(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        if (r.status == Kirchhoff::NgspiceRunStatus::COMPLETED && ppm == 0) {
            const auto vout = r.average("v(Vout)", tstop - 40.0 * T, tstop);
            REQUIRE(vout.has_value());
            std::cout << std::setprecision(8) << "[src sec-cap] 12V5A @ 36 V  Vout deck=" << std::abs(*vout) << "\n";
        }
    }
}

// ── Shooting: a trial state the circuit cannot be in is a rejected step, not a 300 s stall (ABT #3535) ─────────────
// The web CLLLC wizard's default at its 420 V point (design pinned from the analytical call, as the web sends it).
// The forward CLLLC declares its whole tank state, including the secondary legs a conducting diode clamps (senseM,
// node_d). The shooting solve's first Newton step extrapolated those 77 V past their clamps; ngspice's t = 0 solve
// from that state never converges and never aborts, so the extraction waited out the full 300 s and threw. The trial
// run now has a time limit scaled to the solve's first run, and a run that does not complete rejects the step.
TEST_CASE("CLLLC web default at 420 V: the ngspice extraction completes when a shooting trial stalls",
          "[resval][clllc][abt3535]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    const std::string spec = R"KH({"designRequirements":{"inputType":"dc","inputVoltage":{"minimum":380,"maximum":420},"switchingFrequency":{"nominal":120000},"outputs":[{"name":"out","voltage":{"nominal":48},"regulation":"voltage"}],"efficiency":0.95,"magnetizingInductance":{"nominal":0.0014352948241192335},"turnsRatios":[{"nominal":7.612280069555241}]},"operatingPoints":[{"name":"Max. input (420 V)","inputVoltage":420,"ambientTemperature":25,"outputs":[{"name":"out","power":240}]}],"config":{"qualityFactor":0.4,"resonantBandMin":90000,"resonantBandMax":150000,"tranStopTime":0.0004333333333333333,"primarySeriesInductance":0.00023921580401987225,"primaryResonantCapacitance":7.353395125088772e-9}})KH";
    const json out = json::parse(Kirchhoff::api::process_converter("clllc", spec, "ngspice"));
    REQUIRE_FALSE(out.contains("error"));
    const auto& windings = out.at("operatingPoint").at("excitationsPerWinding");
    REQUIRE(windings.size() == 2);
    // The secondary carries the 48 V output (square-wave rms ~ Vout) and the 5 A load (near-sinusoidal rms ~ 1.1 Io).
    CHECK(windings[1].at("voltage").at("processed").at("rms").get<double>() == Catch::Approx(48.0).epsilon(0.05));
    CHECK(windings[1].at("current").at("processed").at("rms").get<double>() == Catch::Approx(5.55).epsilon(0.05));
}
