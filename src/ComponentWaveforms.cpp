#include "ComponentWaveforms.hpp"

#include "TasAssembler.hpp"          // tas_to_ngspice
#include "ConverterExtract.hpp"      // topology_waveforms (magnetic names + the main one)
#include "PeriodicState.hpp"         // solve_periodic_state
#include "NgspiceRunner.hpp"         // run_ngspice_in_process, ngspice_in_process_available
#include "NgspiceNodes.hpp"          // shared TAS->ngspice node/name reconstruction (sanitize/node_of_pin/...)
#include "DimensionJson.hpp"         // PEAS::resolve_dimensional_values (nlohmann::json overload)
#include "processors/WaveformProcessor.h"  // shared DSP (harmonics/processed) — reused, not re-implemented
#include "KirchhoffError.hpp"        // NOT_STEADY_STATE

#include <algorithm>
#include <cctype>
#include <map>
#include <optional>
#include <regex>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {

namespace {

using nlohmann::json;
using WP = OpenMagnetics::WaveformProcessor;
using ngnodes::lower;
using ngnodes::sanitize;
using ngnodes::InterStage;
using ngnodes::BrickNets;
using ngnodes::read_inter_stage;
using ngnodes::read_brick_nets;
using ngnodes::node_of_pin;
using ngnodes::node_voltage;

// A component's SPICE device letter + savecurrents current key, per kind at REQUIREMENTS fidelity
// (ideal switch S, diode D, capacitor C, resistor R). Real-model (DATASHEET mosfet -> M) devices are a
// follow-up: their vector simply won't match and the component is omitted from currents (still gets V).
struct DeviceType { char letter; const char* key; };
bool device_type_of(const json& data, DeviceType& out) {
    if (data.contains("semiconductor") && data.at("semiconductor").is_object()) {
        const json& s = data.at("semiconductor");
        if (s.contains("mosfet")) { out = {'s', "i"};  return true; }   // ideal switch
        if (s.contains("diode"))  { out = {'d', "id"}; return true; }
        return false;
    }
    if (data.contains("capacitor")) { out = {'c', "i"}; return true; }
    if (data.contains("resistor"))  { out = {'r', "i"}; return true; }
    return false;   // magnetic (handled elsewhere) / controller / unknown
}

std::string kind_of(const json& data) {
    if (data.contains("semiconductor") && data.at("semiconductor").is_object()) {
        const json& s = data.at("semiconductor");
        if (s.contains("mosfet")) return "mosfet";
        if (s.contains("diode"))  return "diode";
    }
    if (data.contains("capacitor")) return "capacitor";
    if (data.contains("resistor"))  return "resistor";
    return "other";
}

// The two terminals whose node difference is the component's headline voltage, plus a label.
// (mosfet -> V_DS across drain/source; diode -> anode/cathode; 2-terminal passive -> pins 1/2.)
struct VoltagePins { std::string pos, neg, label; };
bool voltage_pins_of(const std::string& kind, VoltagePins& out) {
    if (kind == "mosfet") { out = {"drain", "source", "V_DS"}; return true; }
    if (kind == "diode")  { out = {"anode", "cathode", "V_AK"}; return true; }
    if (kind == "capacitor" || kind == "resistor") { out = {"1", "2", "V"}; return true; }
    return false;
}

// Resample a raw (time, signal) pair over the switching period [tBeg, tBeg + period) onto N=128 points at
// t∈[0,period) — the exact grid the winding extraction uses, so every waveform in the app shares one
// convention. The window is chosen once per run (resolve_window) and shared by every component and rail.
MAS::Waveform resample_period(const std::vector<double>& time, const std::vector<double>& sig,
                              double tBeg, double period) {
    const int N = 128;
    std::vector<double> data(N), t(N);
    size_t j = 0;
    for (int k = 0; k < N; ++k) {
        double tt = tBeg + period * k / N;
        while (j + 1 < time.size() && time[j + 1] < tt) ++j;
        if (j + 1 >= time.size()) j = time.size() - 2;
        double f = (time[j + 1] - time[j] > 0) ? (tt - time[j]) / (time[j + 1] - time[j]) : 0.0;
        data[k] = sig[j] + f * (sig[std::min(j + 1, sig.size() - 1)] - sig[j]);
        t[k] = period * k / N;
    }
    MAS::Waveform wf;
    wf.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    wf.set_data(data);
    wf.set_time(t);
    return wf;
}

// ── Period statistics from the RAW run (ABT #2732) ─────────────────────────────────────────────────────
// The 128-point grid above is for drawing. A part whose edge is shorter than T/128 (a clamp RC of 14 ns on a
// 10 us period) is mis-measured on it: one point sample stands for 78 ns of the edge, and a 0.096 W resistor
// read 0.42 W. Means, RMS, peaks and mean power are therefore integrated over the simulator's own time points
// (trapezoid; ngspice refines its step at every edge), with the window ends interpolated.

// Linear interpolation of a raw signal at time t (time ascending).
double raw_at(const std::vector<double>& time, const std::vector<double>& sig, double t) {
    auto it = std::upper_bound(time.begin(), time.end(), t);
    if (it == time.begin()) return sig.front();
    if (it == time.end()) return sig[std::min(sig.size(), time.size()) - 1];
    const size_t j = static_cast<size_t>(it - time.begin());
    const double t0 = time[j - 1], t1 = time[j];
    const double f = t1 > t0 ? (t - t0) / (t1 - t0) : 0.0;
    return sig[j - 1] + f * (sig[j] - sig[j - 1]);
}

// The raw samples of [t0, t1]: the interpolated end points and every simulated point strictly between them.
std::vector<std::pair<double, double>> raw_window(const std::vector<double>& time, const std::vector<double>& sig,
                                                  double t0, double t1) {
    if (sig.size() < time.size())
        throw std::runtime_error("component_waveforms: a vector is shorter than the run's time vector");
    std::vector<std::pair<double, double>> w;
    w.emplace_back(t0, raw_at(time, sig, t0));
    for (auto it = std::upper_bound(time.begin(), time.end(), t0); it != time.end() && *it < t1; ++it)
        w.emplace_back(*it, sig[static_cast<size_t>(it - time.begin())]);
    w.emplace_back(t1, raw_at(time, sig, t1));
    return w;
}

// min / max / peak (largest |x|) / mean / rms of a raw signal over [t0, t0 + T].
json raw_stats(const std::vector<double>& time, const std::vector<double>& sig, double t0, double T) {
    const auto w = raw_window(time, sig, t0, t0 + T);
    double mn = w.front().second, mx = mn, s1 = 0.0, s2 = 0.0;
    for (size_t k = 0; k < w.size(); ++k) {
        mn = std::min(mn, w[k].second);
        mx = std::max(mx, w[k].second);
        if (k == 0) continue;
        const double dt = w[k].first - w[k - 1].first, a = w[k - 1].second, b = w[k].second;
        s1 += 0.5 * (a + b) * dt;
        s2 += 0.5 * (a * a + b * b) * dt;
    }
    return json{{"min", mn}, {"max", mx}, {"peak", std::max(std::abs(mn), std::abs(mx))},
                {"mean", s1 / T}, {"rms", std::sqrt(std::max(0.0, s2 / T))}};
}

// Mean of v·i over [t0, t0 + T] on the raw points (positive = power absorbed, passive sign convention).
double raw_mean_power(const std::vector<double>& time, const std::vector<double>& v, const std::vector<double>& i,
                      double t0, double T) {
    const auto wv = raw_window(time, v, t0, t0 + T), wi = raw_window(time, i, t0, t0 + T);
    double s = 0.0;
    for (size_t k = 1; k < wv.size(); ++k)
        s += 0.5 * (wv[k - 1].second * wi[k - 1].second + wv[k].second * wi[k].second) * (wv[k].first - wv[k - 1].first);
    return s / T;
}

// {voltage, current, powerMean} period statistics of one two-terminal quantity; a side the run lacks is absent.
json period_stats(const std::vector<double>& time, const std::vector<double>* v, const std::vector<double>* i,
                  double t0, double T) {
    json ps = json::object();
    if (v) ps["voltage"] = raw_stats(time, *v, t0, T);
    if (i) ps["current"] = raw_stats(time, *i, t0, T);
    if (v && i) ps["powerMean"] = raw_mean_power(time, *v, *i, t0, T);
    return ps;
}

// Share of the input power the capacitors may still be charging with over the period (ABT #2731): the charge each
// gains, mean(v) x mean(i), as power. Charge balance, not mean(v.i): a part's own loss (ESR, a real magnetic's winding
// resistance and core) is v.i too and is periodic, so a net-power test refused perfectly periodic runs (a bound WE
// transformer: output drift 2e-11, yet 1.4 % "into storage").
constexpr double kSteadyStateStoredFraction = 0.01;
// How far each winding current may be from its value one period earlier, relative to its peak over the period: a
// winding's stored energy returns when its current does, whatever the winding loses on the way.
constexpr double kSteadyStateWindingStep = 0.01;
// How far an output's per-period mean may still move, relative to the last period's, over the last part of the
// run (ABT #2731). The energy test alone passes a slow swing at its crest, where the stored energy turns round:
// the default synchronous boost wanders 47.7-54.5 V for ~4000 periods with ~0 % stored in some of them.
constexpr double kSteadyStateOutputDrift = 0.01;
// The drift is read over the last kDriftRunShare of the run, and over at least kDriftMinPeriods periods.
constexpr double kDriftRunShare = 0.1;
constexpr int kDriftMinPeriods = 10;
// Auto settle (ABT #2731): a DC run goes to at most maxPeriods (window spec, default below) and is checked every
// kCheckPeriods from kMinSettlePeriods on; it ends at the first check that finds the period steady. The default
// cap covers the slowest web default (the synchronous boost swings for ~4000 periods and settles by 5000).
constexpr double kDefaultMaxPeriods = 6000.0;
// A deck that declares its state and has not settled after this many periods is solved for the periodic state instead.
constexpr double kSolvePeriods = 1000.0;
// A run still unsteady after that many (from the solved state, where there is one) may repeat every second period
// instead of every one: a nearly lossless rectifier swings past its balance by as much as it was short of it the
// period before (isolated buck at 750 kHz: 104 and 96 mA in turn, ABT #4410). Steady over two periods, it is reported
// over two.
constexpr int kAlternatingPeriods = 2;
constexpr double kCheckPeriods = 25.0;
constexpr double kMinSettlePeriods = 100.0;

// Largest spread (max - min) of the per-period means of `v` over the last `periods` whole periods ending at tEnd,
// relative to the last period's mean.
double output_drift(const std::vector<double>& time, const std::vector<double>& v, double tEnd, double period,
                    int periods) {
    double lo = 0.0, hi = 0.0, last = 0.0;
    for (int k = 0; k < periods; ++k) {
        const double m = raw_stats(time, v, tEnd - (k + 1) * period, period).at("mean").get<double>();
        if (k == 0) { lo = hi = last = m; continue; }
        lo = std::min(lo, m);
        hi = std::max(hi, m);
    }
    if (!(std::abs(last) > 0.0))
        throw std::runtime_error("component_waveforms: an output's last-period mean is 0 V, so its drift cannot be "
                                 "judged relative to it");
    return (hi - lo) / std::abs(last);
}

// A resampled waveform + its processed stats, serialized to the same shape the frontend already reads
// from an excitation's current/voltage side ({waveform:{data,time}, processed:{...}}).
json signal_json(const MAS::Waveform& wf, double fsw) {
    MAS::SignalDescriptor sd;
    sd.set_waveform(wf);
    sd.set_harmonics(WP::calculate_harmonics_data(wf, fsw));
    sd.set_processed(WP::calculate_processed_data(wf, fsw));
    json j = sd;
    j.erase("harmonics");   // the frontend only needs waveform + processed; harmonics bloat the payload
    return j;
}

// The switching period every component is read over (see ComponentWaveforms.hpp for the modes).
struct Window {
    std::string at;          // resolved mode: "end" | "inductorPeak" | "linePhase"
    double start = 0.0;      // absolute run time [s]
    std::string magnetic;    // inductorPeak only
};

Window resolve_window(const json& tas, const json& spec, const NgspiceRunResult& r, double period,
                      double linePeriod /* 0 = DC input */) {
    if (!spec.is_object())
        throw std::runtime_error("component_waveforms: window must be a JSON object, got " + spec.dump());
    for (const auto& kv : spec.items())
        if (kv.key() != "at" && kv.key() != "magnetic" && kv.key() != "linePhaseDegrees" && kv.key() != "maxPeriods")
            throw std::runtime_error("component_waveforms: unknown window key '" + kv.key() + "'");
    std::string at = spec.value("at", std::string("auto"));
    if (at == "auto") at = linePeriod > 0 ? "inductorPeak" : "end";
    const double tEnd = r.time.back();
    Window w;
    w.at = at;
    if (at == "end") { w.start = tEnd - period; return w; }
    if (at != "inductorPeak" && at != "linePhase")
        throw std::runtime_error("component_waveforms: unknown window 'at' value '" + at
                                 + "' (expected auto, end, inductorPeak or linePhase)");
    if (!(linePeriod > 0))
        throw std::runtime_error("component_waveforms: window '" + at + "' needs an AC-input converter "
                                 "(designRequirements.inputType acSinglePhase / acThreePhase with lineFrequency)");
    if (tEnd - r.time.front() < linePeriod * (1.0 - 1e-6))
        throw std::runtime_error("component_waveforms: the run (" + std::to_string(tEnd) + " s) is shorter than one "
                                 "line cycle (" + std::to_string(linePeriod) + " s); no line-cycle window exists");
    const double t0 = tEnd - linePeriod;   // the last simulated line cycle
    if (at == "linePhase") {
        if (!spec.contains("linePhaseDegrees") || !spec.at("linePhaseDegrees").is_number())
            throw std::runtime_error("component_waveforms: window 'linePhase' needs a numeric linePhaseDegrees");
        const double deg = spec.at("linePhaseDegrees").get<double>();
        if (!(deg >= 0.0 && deg <= 360.0))
            throw std::runtime_error("component_waveforms: linePhaseDegrees must be within 0..360, got "
                                     + std::to_string(deg));
        // The line sources are SIN(0 Vpk fline) with phase A at 0° at t = 0, so the line phase of absolute time t
        // is 360·frac(t·fline). Centre the window on the requested phase inside the last line cycle, kept whole.
        const double cyclesBefore = std::floor(t0 / linePeriod + 1e-9);
        double tc = (cyclesBefore + deg / 360.0) * linePeriod;
        if (tc < t0 - 1e-12 * linePeriod) tc += linePeriod;
        tc = std::clamp(tc, t0 + period / 2, tEnd - period / 2);
        w.start = tc - period / 2;
        return w;
    }
    // inductorPeak: the magnetic's primary winding branch current, as extract_operating_point reads it.
    const std::vector<MagneticExtract> mags = topology_waveforms(tas);
    std::string name;
    if (spec.contains("magnetic")) {
        if (!spec.at("magnetic").is_string())
            throw std::runtime_error("component_waveforms: window magnetic must be a string");
        name = spec.at("magnetic").get<std::string>();
        bool found = false;
        for (const auto& m : mags) if (m.name == name) { found = true; break; }
        if (!found) throw std::runtime_error("component_waveforms: window magnetic '" + name + "' is not in the TAS");
    } else {
        for (const auto& m : mags) if (m.isMain) { name = m.name; break; }
        if (name.empty()) throw std::runtime_error("component_waveforms: the TAS has no main magnetic");
    }
    const std::string token = "l" + lower(name) + "_pri";
    const std::vector<double>* sig = nullptr;
    for (const auto& kv : r.vectors) {
        const std::string k = lower(kv.first);
        if (k.find("#branch") != std::string::npos && k.find(token) != std::string::npos) { sig = &kv.second; break; }
    }
    if (!sig)
        throw std::runtime_error("component_waveforms: no ngspice branch matching '" + token
                                 + "' for the primary winding of magnetic '" + name + "'");
    // Largest magnitude of the one-switching-period moving average (the line envelope of the current), the
    // same criterion extract_operating_point uses for an AC-input magnetic's switching-period excitation.
    std::vector<double> cum(r.time.size(), 0.0);
    for (size_t i = 1; i < r.time.size(); ++i)
        cum[i] = cum[i - 1] + 0.5 * ((*sig)[i] + (*sig)[i - 1]) * (r.time[i] - r.time[i - 1]);
    auto integral_at = [&](double t) {
        const size_t j = static_cast<size_t>(std::upper_bound(r.time.begin(), r.time.end(), t) - r.time.begin());
        if (j == 0) return cum.front();
        if (j >= r.time.size()) return cum.back();
        const double f = (t - r.time[j - 1]) / (r.time[j] - r.time[j - 1]);
        return cum[j - 1] + f * (cum[j] - cum[j - 1]);
    };
    bool first = true;
    double best = 0.0;
    // One candidate centre per switching period across the line cycle (at least 512).
    const int steps = std::max(512, static_cast<int>(std::ceil(linePeriod / period)));
    for (int k = 0; k <= steps; ++k) {
        const double tc = t0 + period / 2 + (linePeriod - period) * k / steps;
        const double avg = std::abs(integral_at(tc + period / 2) - integral_at(tc - period / 2)) / period;
        if (first || avg > best) { best = avg; w.start = tc - period / 2; first = false; }
    }
    w.magnetic = name;
    return w;
}

// ── Live-schematic signals (ABT #2724) ─────────────────────────────────────────────────────────────
// What a schematic animated from this run needs beyond the per-component overlays: the voltage of every
// NODE a component pin sits on (the wire colours) and the current of every magnetic winding (which the
// component loop above leaves out). Read from the same run and the same window as everything else:
//   pins:     { "<ref>|<pin>": "<ngspice node>" } for every component pin of every stage brick, through
//             the shared node resolver (node_of_pin), so the names are the deck's own.
//   nodes:    { "<ngspice node>": [samples] } for each of those nodes that IS a vector of the run; ground
//             ("0") is identically zero. A node with no vector is absent, never zero-filled.
//   windings: [{ ref, stage, start, end, current:[samples] }] per magnetic winding whose inductor branch
//             (L<ref>_pri / L<ref>_sec<i>, or the 0 V sense source VL<ref>_<w>_sense of an MKF-model
//             magnetic) is in the run, in the deck's convention: positive INTO the start pin. A winding
//             with no branch vector is absent.
//   ports:    [{ name, direction, node }] per external port of the topology.
//   time:     the shared grid [s, from the window start].
json schematic_signals(const json& tas, const NgspiceRunResult& r, double tBeg, double period) {
    const json& topo = tas.at("topology");
    const InterStage is = read_inter_stage(topo);
    json pins = json::object();
    json nodes = json::object();
    json windings = json::array();
    auto sampled = [&](const std::vector<double>& v) { return resample_period(r.time, v, tBeg, period).get_data(); };
    for (const auto& stage : topo.at("stages")) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
        const json& brick = stage.at("circuit");
        if (!brick.contains("components") || !brick.contains("connections")) continue;
        const std::string sname = stage.at("name").get<std::string>();
        const std::string inst = "x" + lower(sanitize(sname));
        const BrickNets bn = read_brick_nets(brick);
        for (const auto& [key, net] : bn.pinNet) {
            const std::string node = node_of_pin(sname, key.first, key.second, bn, is);
            if (node.empty()) continue;
            pins[key.first + "|" + key.second] = node;
            if (nodes.contains(node)) continue;
            bool ok = false;
            const std::vector<double> v = node_voltage(node, r, ok);
            if (ok) nodes[node] = sampled(v);
        }
        for (const auto& comp : brick.at("components")) {
            if (!comp.contains("data") || !comp.at("data").is_object() || !comp.at("data").contains("magnetic")) continue;
            const std::string ref = comp.value("name", std::string{});
            // windings present in the brick: the primary, then secondary<i> while its start pin is wired
            for (int w = 0;; ++w) {
                const std::string start = w == 0 ? "primary_start" : "secondary" + std::to_string(w) + "_start";
                const std::string end   = w == 0 ? "primary_end"   : "secondary" + std::to_string(w) + "_end";
                if (!bn.pinNet.count({ref, start}) && !bn.pinNet.count({ref, end})) break;
                const std::string suffix = w == 0 ? std::string("pri") : "sec" + std::to_string(w);
                const std::string dev = lower(sanitize(ref)) + "_" + suffix;
                // exact vector names: the ideal inductor l.<inst>.l<dev>#branch, or the sense source
                // v.<inst>.vl<dev>_sense#branch of a magnetic emitted as an MKF subcircuit
                const std::vector<double>* cur = nullptr;
                for (const std::string k : {"l." + inst + ".l" + dev + "#branch", "v." + inst + ".vl" + dev + "_sense#branch"}) {
                    auto it = r.vectors.find(k);
                    if (it != r.vectors.end()) { cur = &it->second; break; }
                }
                if (!cur) continue;
                json wj{{"ref", ref}, {"stage", sname}, {"start", start}, {"end", end}, {"current", sampled(*cur)}};
                // V(start) - V(end) on the raw points, for the winding's period statistics (ABT #2732)
                std::vector<double> vw;
                const std::string nS = node_of_pin(sname, ref, start, bn, is), nE = node_of_pin(sname, ref, end, bn, is);
                if (!nS.empty() && !nE.empty()) {
                    bool okS = false, okE = false;
                    const std::vector<double> VS = node_voltage(nS, r, okS), VE = node_voltage(nE, r, okE);
                    if (okS && okE) {
                        vw.assign(r.time.size(), 0.0);
                        for (size_t k = 0; k < vw.size(); ++k)
                            vw[k] = (k < VS.size() ? VS[k] : 0.0) - (k < VE.size() ? VE[k] : 0.0);
                    }
                }
                wj["periodStats"] = period_stats(r.time, vw.empty() ? nullptr : &vw, cur, tBeg, period);
                windings.push_back(std::move(wj));
            }
        }
    }
    // The converter's external ports and the node each one is (the source drives the input port, a load
    // hangs on each output port), named by the same resolver as the pins.
    json ports = json::array();
    for (const auto& ic : topo.value("interStageConnections", json::array())) {
        if (ic.value("kind", std::string{}) != "externalPort") continue;
        const std::string name = ic.at("name").get<std::string>();
        ports.push_back(json{{"name", name}, {"direction", ic.value("direction", std::string{})},
                             {"node", lower(is.group_node(name))}});
    }
    const MAS::Waveform g = resample_period(r.time, r.time, tBeg, period);
    return json{{"time", *g.get_time()}, {"pins", std::move(pins)}, {"nodes", std::move(nodes)},
                {"windings", std::move(windings)}, {"ports", std::move(ports)}};
}

// What the steady-state rule reads, resolved from the TAS against a run's vector names: every storage element
// (capacitor, magnetic winding) as its current vector and terminal nodes, the input rail (node + source branch, the
// current the converter draws is its negation) and the output nodes. The same names component_waveforms reports.
struct SteadyProbes {
    struct Storage { std::string what, iKey, nPos, nNeg; bool isCapacitor; };
    std::vector<Storage> storage;
    std::string vinNode, iinKey;
    std::vector<std::string> outNodes;
};

// The device-current vector of a component's main atom ("" when the run does not carry it): the exact
// "@<L>.<inst>.<L><ref>[<key>]" of an ideal leaf, else the "<L><ref>_..." atom of a real multi-atom leaf.
std::string device_current_key(const NgspiceRunResult& r, const std::string& inst, const DeviceType& dt,
                               const std::string& ref) {
    const std::string base = std::string("@") + dt.letter + "." + inst + "." + dt.letter + lower(sanitize(ref));
    const std::string exact = base + "[" + dt.key + "]";
    if (r.vectors.count(exact)) return exact;
    const std::string pre = base + "_", suf = std::string("[") + dt.key + "]";
    for (const auto& kv : r.vectors)
        if (kv.first.rfind(pre, 0) == 0 && kv.first.size() >= suf.size() &&
            kv.first.compare(kv.first.size() - suf.size(), suf.size(), suf) == 0)
            return kv.first;
    return "";
}

SteadyProbes steady_probes(const json& tas, const NgspiceRunResult& r) {
    SteadyProbes p;
    const json& topo = tas.at("topology");
    const InterStage is = read_inter_stage(topo);
    for (const auto& stage : topo.at("stages")) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
        const json& brick = stage.at("circuit");
        if (!brick.contains("components") || !brick.contains("connections")) continue;
        const std::string sname = stage.at("name").get<std::string>();
        const std::string inst = "x" + lower(sanitize(sname));
        const BrickNets bn = read_brick_nets(brick);
        for (const auto& comp : brick.at("components")) {
            if (!comp.contains("data") || !comp.at("data").is_object()) continue;
            const json& data = comp.at("data");
            const std::string ref = comp.value("name", std::string{});
            if (data.contains("capacitor")) {
                const std::string key = device_current_key(r, inst, DeviceType{'c', "i"}, ref);
                if (key.empty())   // never skipped: a missing storage term would make the sum look steady
                    throw std::runtime_error("component_waveforms: capacitor " + ref + " has no current vector in "
                                             "the run, so steady state cannot be judged");
                p.storage.push_back({"capacitor " + ref, key, node_of_pin(sname, ref, "1", bn, is),
                                     node_of_pin(sname, ref, "2", bn, is), true});
            } else if (data.contains("magnetic")) {
                for (int w = 0;; ++w) {
                    const std::string start = w == 0 ? "primary_start" : "secondary" + std::to_string(w) + "_start";
                    const std::string end   = w == 0 ? "primary_end"   : "secondary" + std::to_string(w) + "_end";
                    if (!bn.pinNet.count({ref, start}) && !bn.pinNet.count({ref, end})) break;
                    const std::string dev = lower(sanitize(ref)) + "_" + (w == 0 ? std::string("pri") : "sec" + std::to_string(w));
                    std::string key;
                    for (const std::string k : {"l." + inst + ".l" + dev + "#branch", "v." + inst + ".vl" + dev + "_sense#branch"})
                        if (r.vectors.count(k)) { key = k; break; }
                    if (key.empty())
                        throw std::runtime_error("component_waveforms: winding " + ref + " " + start + " has no current "
                                                 "vector in the run, so steady state cannot be judged");
                    p.storage.push_back({"winding " + ref + " " + start, key, node_of_pin(sname, ref, start, bn, is),
                                         node_of_pin(sname, ref, end, bn, is), false});
                }
            }
        }
    }
    for (const auto& ic : topo.value("interStageConnections", json::array())) {
        if (ic.value("kind", std::string{}) != "externalPort") continue;
        const std::string nm = ic.value("name", std::string{});
        const std::string dir = ic.value("direction", std::string{});
        if (dir == "output") p.outNodes.push_back(lower(sanitize(nm)));
        else if (dir == "input" && p.vinNode.empty() && nm != "GND" && nm != "SGND") {
            p.vinNode = lower(sanitize(nm));
            for (const std::string k : {"@v" + p.vinNode + "[i]", "v" + p.vinNode + "#branch"})
                if (r.vectors.count(k)) { p.iinKey = k; break; }
        }
    }
    return p;
}

// The steady-state figures of the period ending at the run's last sample (see NOT_STEADY_STATE): capacitorPower,
// inputPower, storedFraction, storedLimit, windingStep, windingStepLimit, outputDrift, driftLimit, driftPeriods,
// simulatedTime. Throws when a
// figure cannot be measured (a storage element or rail without its vectors): never judged on a partial sum.
std::map<std::string, double> steady_measure(const SteadyProbes& p, const NgspiceRunResult& r, double period) {
    const double tEnd = r.time.back(), t0 = tEnd - period;
    auto node = [&](const std::string& n, const std::string& what) {
        if (n.empty()) throw std::runtime_error("component_waveforms: " + what + " has an unconnected terminal, so "
                                                "steady state cannot be judged");
        bool ok = false;
        std::vector<double> v = node_voltage(n, r, ok);
        if (!ok) throw std::runtime_error("component_waveforms: node " + n + " of " + what + " is not in the run, "
                                          "so steady state cannot be judged");
        return v;
    };
    const int runPeriods = static_cast<int>(std::floor(tEnd / period + 1e-9));
    const int keptPeriods = static_cast<int>(std::floor((tEnd - r.time.front()) / period + 1e-9));
    const int driftPeriods = std::min(keptPeriods,
        std::max(kDriftMinPeriods, static_cast<int>(std::ceil(kDriftRunShare * runPeriods))));
    if (driftPeriods < 2)
        throw std::runtime_error("component_waveforms: the run holds fewer than two whole periods, so steady state "
                                 "cannot be judged");
    double capacitorPower = 0.0, windingStep = 0.0;
    for (const auto& e : p.storage) {
        const std::vector<double>& i = r.vectors.at(e.iKey);
        if (e.isCapacitor) {
            const std::vector<double> a = node(e.nPos, e.what), b = node(e.nNeg, e.what);
            std::vector<double> v(r.time.size());
            for (size_t k = 0; k < v.size(); ++k) v[k] = a[k] - b[k];
            capacitorPower += raw_stats(r.time, v, t0, period).at("mean").get<double>() *
                              raw_stats(r.time, i, t0, period).at("mean").get<double>();
        } else {
            const double peak = raw_stats(r.time, i, t0, period).at("peak").get<double>();
            // The period's mean current against the one before it: a current that still drifts moves it by its step per
            // period. One instant would not do: the run ends where the switches change over, and there a nanosecond
            // moves the current by several percent (AHB 7 %, isolated buck 2 %, both settled).
            const double before = raw_stats(r.time, i, t0 - period, period).at("mean").get<double>();
            const double now = raw_stats(r.time, i, t0, period).at("mean").get<double>();
            if (peak > 0.0) windingStep = std::max(windingStep, std::abs(now - before) / peak);
        }
    }
    if (p.vinNode.empty() || p.iinKey.empty())
        throw std::runtime_error("component_waveforms: the run has no input voltage and current, so steady state "
                                 "cannot be judged");
    const std::vector<double> vin = node(p.vinNode, "the input");
    std::vector<double> iin = r.vectors.at(p.iinKey);
    for (double& x : iin) x = -x;   // the source's branch current, negated: what the converter draws
    const double pin = raw_mean_power(r.time, vin, iin, t0, period);
    if (!(std::abs(pin) > 0.0))
        throw std::runtime_error("component_waveforms: the input delivers no power over the period, so steady "
                                 "state cannot be judged");
    if (p.outNodes.empty())
        throw std::runtime_error("component_waveforms: the run has no output voltage, so steady state cannot be "
                                 "judged");
    double drift = 0.0;
    for (const auto& n : p.outNodes) drift = std::max(drift, output_drift(r.time, node(n, "an output"), tEnd, period, driftPeriods));
    return {{"capacitorPower", capacitorPower}, {"inputPower", pin},
            {"storedFraction", std::abs(capacitorPower) / std::abs(pin)}, {"storedLimit", kSteadyStateStoredFraction},
            {"windingStep", windingStep}, {"windingStepLimit", kSteadyStateWindingStep}, {"outputDrift", drift},
            {"driftLimit", kSteadyStateOutputDrift}, {"driftPeriods", static_cast<double>(driftPeriods)},
            {"simulatedTime", tEnd}};
}

bool is_steady(const std::map<std::string, double>& f) {
    return f.at("storedFraction") <= kSteadyStateStoredFraction && f.at("windingStep") <= kSteadyStateWindingStep &&
           f.at("outputDrift") <= kSteadyStateOutputDrift;
}

double switching_frequency(const json& tas) {
    const json& dr = tas.at("inputs").at("designRequirements");
    if (dr.contains("switchingFrequency"))
        return PEAS::resolve_dimensional_values(dr.at("switchingFrequency"));
    throw std::runtime_error("component_waveforms: designRequirements.switchingFrequency missing");
}

}  // namespace

nlohmann::json component_waveforms(const json& tas, const PEAS::Fidelity& fidelity, const json& windowSpec) {
    return component_waveforms(tas, fidelity, windowSpec, std::nullopt);
}

nlohmann::json component_waveforms(const json& tas, const PEAS::Fidelity& fidelity, const json& windowSpec,
                                   std::optional<double> junctionTemperature) {
    AssemblyOptions options;
    options.junctionTemperature = junctionTemperature;   // caller-stated; none -> SAS refuses DATASHEET semis
    if (!ngspice_in_process_available())
        throw std::runtime_error("component_waveforms: Kirchhoff built without libngspice");
    if (!tas.contains("topology") || !tas.at("topology").contains("stages"))
        throw std::runtime_error("component_waveforms: TAS has no topology.stages");

    const double fsw = switching_frequency(tas);
    if (!(fsw > 0)) throw std::runtime_error("component_waveforms: non-positive switching frequency");
    const double switchingPeriod = 1.0 / fsw;
    int switchingPeriods = 1;   // what the run repeats after, and is read over

    // AC-input converters (PFC, Vienna) carry a line cycle; the window may be placed inside it.
    const json& dreq = tas.at("inputs").at("designRequirements");
    const std::string inputType = dreq.value("inputType", std::string("dc"));
    double linePeriod = 0.0;
    if (inputType == "acSinglePhase" || inputType == "acThreePhase") {
        if (!dreq.contains("lineFrequency"))
            throw std::runtime_error("component_waveforms: AC-input TAS without lineFrequency");
        linePeriod = 1.0 / PEAS::resolve_dimensional_values(dreq.at("lineFrequency"));
    }

    NgspiceRunResult r;
    std::optional<SteadyProbes> probes;
    if (linePeriod > 0) {
        // AC input: the TAS's own run length (its line cycles), read whole
        r = run_ngspice_in_process(tas_to_ngspice(tas, fidelity, options));
    } else {
        // DC input, auto settle (ABT #2731): the run goes to at most maxPeriods and ends at the first check that
        // finds the period steady, so each design runs as long as it needs. The TAS's own stop time is replaced
        // by the cap; the pauses sit at the phase the assembler gives the stop time (clear of every gate edge).
        const double period = switchingPeriod;
        double maxPeriods = kDefaultMaxPeriods;
        if (windowSpec.is_object() && windowSpec.contains("maxPeriods")) {
            const json& m = windowSpec.at("maxPeriods");
            if (!m.is_number() || !(m.get<double>() >= kMinSettlePeriods))
                throw std::invalid_argument("component_waveforms: window.maxPeriods must be a number of periods >= " +
                                            std::to_string(kMinSettlePeriods) + ", got " + m.dump());
            maxPeriods = m.get<double>();
        }
        json capped = tas;
        auto set_cap = [&](double periods) {
            bool hasTran = false;
            for (auto& an : capped.at("simulation").at("analyses"))
                if (an.value("type", "") == "transient") { an["stopTime"] = periods * period; hasTran = true; }
            if (!hasTran) throw std::runtime_error("component_waveforms: the TAS has no transient analysis");
        };
        auto settle = [&](const json& from, bool mayAlternate) {
            const std::string deck = tas_to_ngspice(from, fidelity, options);
            std::smatch m;
            if (!std::regex_search(deck, m, std::regex(R"(\n\.tran\s+\S+\s+(\S+))")))
                throw std::runtime_error("component_waveforms: the assembled deck has no .tran line");
            const double stop = std::stod(m[1].str());
            const double offset = stop - std::round(stop / period) * period;
            return run_ngspice_in_process_chunked(deck, kCheckPeriods * period, offset, [&](NgspiceRunResult& part) {
                if (part.time.size() < 2 || part.time.back() < kMinSettlePeriods * period) return true;
                if (!probes) probes = steady_probes(tas, part);
                const auto f = steady_measure(*probes, part, period);
                if (is_steady(f)) return false;
                if (mayAlternate && part.time.back() >= kSolvePeriods * period &&
                    is_steady(steady_measure(*probes, part, kAlternatingPeriods * period))) {
                    switchingPeriods = kAlternatingPeriods;
                    return false;
                }
                // keep what the next checks read (the drift span grows with the run) and the last period
                part.drop_samples_before(part.time.back() - (f.at("driftPeriods") + 2.0) * period);
                return true;
            });
        };
        // A nearly lossless filter rings on past any affordable cap (the SEPIC's L1 + L2 with its coupling capacitor, ABT
        // #4335). Where the deck declares its state, it is solved for the periodic one and run again from it; a solve that
        // does not converge leaves the deck to run to the cap from the state it declared.
        const bool solvable = declares_current_state(tas);
        set_cap(solvable ? std::min(maxPeriods, kSolvePeriods) : maxPeriods);
        r = settle(capped, !solvable);
        if (solvable && r.success && r.time.size() >= 2 && r.time.back() >= 2.0 * period) {
            if (!probes) probes = steady_probes(tas, r);
            if (!is_steady(steady_measure(*probes, r, period))) {
                json solved = capped;
                if (solve_periodic_state(solved, fidelity, period, junctionTemperature) <= kPeriodicStateTolerance)
                    capped = std::move(solved);
                set_cap(maxPeriods);
                r = settle(capped, true);
            }
        }
    }
    if (!r.success)
        throw std::runtime_error("component_waveforms: ngspice run failed: " + r.error);
    if (r.time.size() < 2)
        throw std::runtime_error("component_waveforms: ngspice produced no transient data");
    const double period = switchingPeriods * switchingPeriod;
    if (r.time.back() < period)
        throw std::runtime_error("component_waveforms: transient shorter than one switching period");
    const Window win = resolve_window(tas, windowSpec, r, period, linePeriod);
    const double tBeg = win.start;

    const json& topo = tas.at("topology");
    const InterStage is = read_inter_stage(topo);

    json components = json::array();

    for (const auto& stage : topo.at("stages")) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
        const json& brick = stage.at("circuit");
        if (!brick.contains("components") || !brick.contains("connections")) continue;
        const std::string sname = stage.at("name").get<std::string>();
        const std::string inst = "x" + lower(sanitize(sname));
        const BrickNets bn = read_brick_nets(brick);

        for (const auto& comp : brick.at("components")) {
            if (!comp.contains("data") || !comp.at("data").is_object()) continue;
            const json& data = comp.at("data");
            DeviceType dt;
            if (!device_type_of(data, dt)) continue;   // magnetic / controller / unknown -> not here
            const std::string ref = comp.value("name", std::string{});
            const std::string kind = kind_of(data);

            // savecurrents token for this device's main atom (device_current_key: the ideal leaf's exact
            // "@<L>.<inst>.<L><ref>[<key>]", or a real multi-atom leaf's "<L><ref>_..." conduction branch; its
            // parasitic atoms sit under other device letters).
            const std::string curKey = device_current_key(r, inst, dt, ref);
            const std::vector<double>* cur = curKey.empty() ? nullptr : &r.vectors.at(curKey);
            if (!cur) continue;   // stripped / not simulated -> omit (honest)

            json cj;
            cj["ref"] = ref;
            cj["stage"] = sname;
            cj["kind"] = kind;
            cj["current"] = signal_json(resample_period(r.time, *cur, tBeg, period), 1.0 / period);
            std::vector<double> vdiff;   // the headline voltage on the raw time points, when resolvable

            // voltage across the headline terminals, when both nodes are resolvable
            VoltagePins vp;
            if (voltage_pins_of(kind, vp)) {
                const std::string np = node_of_pin(sname, ref, vp.pos, bn, is);
                const std::string nn = node_of_pin(sname, ref, vp.neg, bn, is);
                bool okP = false, okN = false;
                std::vector<double> A = node_voltage(np, r, okP);
                std::vector<double> B = node_voltage(nn, r, okN);
                if (okP && okN) {
                    vdiff.assign(r.time.size(), 0.0);
                    for (size_t i = 0; i < vdiff.size(); ++i)
                        vdiff[i] = (i < A.size() ? A[i] : 0.0) - (i < B.size() ? B[i] : 0.0);
                    json vj = signal_json(resample_period(r.time, vdiff, tBeg, period), 1.0 / period);
                    vj["label"] = vp.label;
                    cj["voltage"] = std::move(vj);
                }
            }
            cj["periodStats"] = period_stats(r.time, vdiff.empty() ? nullptr : &vdiff, cur, tBeg, period);
            components.push_back(std::move(cj));
        }
    }

    // ── External rails (ABT #905 follow-up) ───────────────────────────────────────────────────
    // The converter view wants the converter's own terminals, not only the per-component overlays:
    // without these the input rail and each output rail are only visible indirectly (as the output
    // cap's voltage). The assembler names external ports Vin / Vout / Vout2… and synthesizes the
    // source as V<port> and each load as Rload / Rload<i>, so read those. A rail whose vector is not
    // in the run is OMITTED rather than faked — same rule the component loop uses.
    std::string inPort;
    std::vector<std::string> outPorts;
    for (const auto& ic : topo.value("interStageConnections", json::array())) {
        if (ic.value("kind", std::string{}) != "externalPort") continue;
        const std::string nm = ic.value("name", std::string{});
        const std::string dir = ic.value("direction", std::string{});
        if (dir == "output") outPorts.push_back(nm);
        // GND / SGND are returns, not the driven input rail.
        else if (dir == "input" && inPort.empty() && nm != "GND" && nm != "SGND") inPort = nm;
    }

    // Flat {data,time} — the shape the wizard's converter view consumes for rails (components use
    // the nested signal shape instead).
    auto rail_signal = [&](const std::vector<double>& v) {
        return json(resample_period(r.time, v, tBeg, period));
    };
    // ngspice spells a saved branch current either "@<dev>[i]" (savecurrents) or "<dev>#branch"
    // (voltage sources). Try both before giving up.
    auto branch_current = [&](const std::string& dev, bool& ok) -> const std::vector<double>* {
        ok = false;
        for (const std::string key : {"@" + dev + "[i]", dev + "#branch"}) {
            auto it = r.vectors.find(key);
            if (it != r.vectors.end()) { ok = true; return &it->second; }
        }
        return nullptr;
    };

    json wj = json{{"at", win.at}, {"start", tBeg}, {"end", tBeg + period}};
    if (linePeriod > 0) {
        wj["linePeriod"] = linePeriod;
        const double centre = tBeg + period / 2;
        wj["linePhaseDegrees"] = 360.0 * (centre / linePeriod - std::floor(centre / linePeriod));
    }
    if (!win.magnetic.empty()) wj["magnetic"] = win.magnetic;
    json out = json{
        {"engine", "ngspice"},
        {"referencePeriod", period},
        {"switchingPeriods", switchingPeriods},
        {"window", std::move(wj)},
        {"components", std::move(components)},
    };

    json railStats = json::object();
    if (!inPort.empty()) {
        bool ok = false;
        const std::vector<double> vin = node_voltage(lower(sanitize(inPort)), r, ok);
        if (ok) out["inputVoltage"] = rail_signal(vin);
        std::vector<double> drawnIn;
        bool iok = false;
        // The synthesized DC source is V<port> (e.g. port "Vin" -> element VVin -> vector vvin).
        // SPICE reports a source's branch current INTO its + terminal, so a supply delivering power
        // reads negative. Negate it: "Input Current" means the current the converter DRAWS.
        if (const std::vector<double>* iin = branch_current("v" + lower(sanitize(inPort)), iok)) {
            std::vector<double> drawn(iin->size());
            for (size_t k = 0; k < iin->size(); ++k) drawn[k] = -(*iin)[k];
            out["inputCurrent"] = rail_signal(drawn);
            drawnIn = std::move(drawn);
        }
        railStats["input"] = period_stats(r.time, ok ? &vin : nullptr, drawnIn.empty() ? nullptr : &drawnIn,
                                          tBeg, period);
    }

    json outV = json::array(), outI = json::array(), outStats = json::array();
    for (size_t i = 0; i < outPorts.size(); ++i) {
        bool ok = false;
        const std::vector<double> v = node_voltage(lower(sanitize(outPorts[i])), r, ok);
        outV.push_back(ok ? rail_signal(v) : json(nullptr));
        // Loads are named bare for output 0 and numeric-suffixed after it (TasAssembler).
        const std::string load = "rload" + (i == 0 ? std::string{} : std::to_string(i));
        bool iok = false;
        const std::vector<double>* iv = branch_current(load, iok);
        outI.push_back(iok ? rail_signal(*iv) : json(nullptr));
        outStats.push_back(period_stats(r.time, ok ? &v : nullptr, iok ? iv : nullptr, tBeg, period));
    }
    if (!outV.empty()) out["outputVoltages"] = std::move(outV);
    if (!outI.empty()) out["outputCurrents"] = std::move(outI);
    if (!outStats.empty()) railStats["outputs"] = std::move(outStats);
    // Period statistics of the rails on the raw points (input: the current the converter DRAWS; outputs: the
    // load current), in the components' periodStats shape.
    out["railStats"] = std::move(railStats);

    out["schematic"] = schematic_signals(tas, r, tBeg, period);

    // ── Steady state (ABT #2731) ─────────────────────────────────────────────────────────────────────────
    // A DC-input converter's replayed period is its operating point only if nothing is still settling: over a
    // steady-state period the capacitors and windings hand back what they take, and the outputs stand still. The
    // run above stopped at the first steady check; one that reached its cap unsettled is refused with a code
    // instead of being shown. AC-input converters store and return energy over the line cycle, so one switching
    // period of theirs is not expected to net zero: not judged here.
    if (!(linePeriod > 0)) {
        if (!probes) probes = steady_probes(tas, r);
        const std::map<std::string, double> fields = steady_measure(*probes, r, period);
        out["steadyState"] = json(fields);
        if (!is_steady(fields))
            throw KirchhoffError(
                KirchhoffErrorCode::NOT_STEADY_STATE,
                "component_waveforms: the replayed period is not steady state after " +
                    std::to_string(fields.at("simulatedTime")) + " s (" +
                    std::to_string(fields.at("simulatedTime") / period) + " periods): " +
                    std::to_string(100.0 * fields.at("storedFraction")) +
                    " % of the input power still charges the capacitors (limit " +
                    std::to_string(100.0 * kSteadyStateStoredFraction) + " %), a winding's mean current misses the "
                    "period before by " + std::to_string(100.0 * fields.at("windingStep")) + " % of its peak (limit " +
                    std::to_string(100.0 * kSteadyStateWindingStep) + " %) and the output mean moves by " +
                    std::to_string(100.0 * fields.at("outputDrift")) + " % over the last " +
                    std::to_string(static_cast<int>(fields.at("driftPeriods"))) + " periods (limit " +
                    std::to_string(100.0 * kSteadyStateOutputDrift) + " %); allow a longer run (window.maxPeriods)",
                fields);
    }
    return out;
}

}  // namespace Kirchhoff
