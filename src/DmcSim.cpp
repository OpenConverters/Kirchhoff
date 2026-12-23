#include "Dmc.hpp"
#include "NgspiceRunner.hpp"          // run_ngspice_in_process + ngspice_in_process_available
#include "SimWindow.hpp"             // last_period (one canonical period, shared with the CMC sim)

#include <algorithm>
#include <cctype>
#include <cmath>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// DMC ngspice simulations — ported from MKF converter_models/DifferentialModeChoke.cpp
// (generate_ngspice_circuit :333 LC low-pass, simulate_and_extract_waveforms :423,
// verify_attenuation :572), adapted onto Kirchhoff::run_ngspice_in_process. Same tolerance set as the
// CMC decks (reltol=1e-3 abstol=1e-9 vntol=1e-6). Feeds the DMC wizard's EMI-spectrum + attenuation views.

namespace Kirchhoff {
using nlohmann::json;

namespace {

const std::string kDmcOptions = std::string(".options reltol=1e-3 abstol=1e-9 vntol=1e-6 ") + kNgspiceMatrixSolverOption + "\n";

std::string canon(std::string name) {
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c){ return std::tolower(c); });
    if (name.size() > 3 && (name.compare(0,2,"v(")==0 || name.compare(0,2,"i(")==0) && name.back()==')')
        name = name.substr(2, name.size() - 3);
    auto dot = name.rfind('.');
    if (dot != std::string::npos) name = name.substr(dot + 1);
    auto br = name.rfind("#branch");
    if (br != std::string::npos && br + 7 == name.size()) name = name.substr(0, br);
    return name;
}
std::vector<double> vec_of(const NgspiceRunResult& r, const std::string& name) {
    const std::string want = canon(name);
    for (const auto& kv : r.vectors)
        if (canon(kv.first) == want) return kv.second;
    return {};
}

// Settle window before the measurement opens: the LC natural mode (at the CUTOFF, far below the
// test frequency) must ring down, or the sine turn-on transient dominates v(filter_out) and the
// "measured" attenuation reads tens of dB low. The ring-down is set by the ACTUAL RLC decay: with
// the load R across C the poles decay no slower than max(2RC, L/R) (underdamped: tau = 2RC;
// overdamped slow pole: R/L) — 10 cutoff periods alone is ~1 tau for high-Q filters. Callers use
// the SAME value to trim the captured samples (NgspiceRunResult::drop_samples_before — the data
// callback streams every timepoint; .tran's tstart does not trim what the runner captures).
double dmc_settle_time(double inductance, double filterCap, double loadResistance) {
    const double cutoff = 1.0 / (2.0 * M_PI * std::sqrt(inductance * filterCap));
    const double decayTau = std::max(2.0 * loadResistance * filterCap, inductance / loadResistance);
    return std::max(10.0 / cutoff, 8.0 * decayTau);
}

// LC low-pass filter test deck (MKF DifferentialModeChoke::generate_ngspice_circuit). DC bus + DM noise
// sine → DMC L → filter cap → load. filterCap is the CALLER'S capacitance — the deck must simulate the
// exact filter the caller designed/reports on, never re-size its own per test frequency.
std::string dmc_deck(double inductance, double filterCap, double frequency,
                     double operatingVoltage, double operatingCurrent) {
    const double period = 1.0 / frequency;
    const int numPeriods = 20;
    const double stepTime = period / 100.0;
    const double loadResistance = operatingVoltage / operatingCurrent;
    const double settleTime = dmc_settle_time(inductance, filterCap, loadResistance);
    const double simTime = settleTime + numPeriods * period;

    std::ostringstream c;
    c << "* DMC LC low-pass filter test @ " << (frequency / 1e3) << " kHz\n";
    c << "Vdc in_dc 0 " << operatingVoltage << "\n";
    c << "Vnoise noise_src in_dc SIN(0 " << (operatingVoltage * 0.1) << " " << frequency << ")\n";
    c << "Vsense noise_src dmc_in 0\n";
    c << "Ldmc dmc_in dmc_out " << std::scientific << inductance << std::defaultfloat << "\n";
    c << "Rdmc_esr dmc_out filter_out 0.01\n";
    c << "Cfilt filter_out 0 " << std::scientific << filterCap << std::defaultfloat << "\n";
    c << "Rload filter_out 0 " << loadResistance << "\n";
    c << ".tran " << std::scientific << stepTime << " " << simTime << std::defaultfloat << "\n";
    c << ".save v(noise_src) v(dmc_in) v(dmc_out) v(filter_out) i(Vsense)\n";
    c << kDmcOptions << ".end\n";
    return c.str();
}

// Amplitude of a captured waveform's component at `frequency`, over the last whole periods of the record. What is left
// of the filter's own ring-down (at its cutoff) is not at that frequency; a peak reading took it for passed noise.
double amplitude_at(const std::vector<double>& time, const std::vector<double>& v, double frequency) {
    if (time.size() < 2 || time.size() != v.size())
        throw std::runtime_error("dmc simulation: the run returned no usable waveform");
    const double periods = std::floor((time.back() - time.front()) * frequency * (1.0 + 1e-9));
    if (periods < 1.0) throw std::runtime_error("dmc simulation: less than one period of the test frequency was captured");
    const double start = time.back() - periods / frequency, omega = 2.0 * M_PI * frequency;
    double mean = 0.0, c = 0.0, s = 0.0;
    for (int pass = 0; pass < 2; ++pass) {   // the mean first (the DC bus), then the component of the rest
        for (std::size_t i = 1; i < time.size(); ++i) {
            if (time[i] <= start) continue;
            const double t0 = std::max(time[i - 1], start), dt = time[i] - t0;
            if (!(dt > 0.0)) continue;
            const double v0 = v[i - 1] + (v[i] - v[i - 1]) * (t0 - time[i - 1]) / (time[i] - time[i - 1]);
            if (pass == 0) { mean += 0.5 * (v0 + v[i]) * dt * frequency / periods; continue; }
            c += 0.5 * ((v0 - mean) * std::cos(omega * t0) + (v[i] - mean) * std::cos(omega * time[i])) * dt;
            s += 0.5 * ((v0 - mean) * std::sin(omega * t0) + (v[i] - mean) * std::sin(omega * time[i])) * dt;
        }
    }
    return 2.0 * frequency / periods * std::hypot(c, s);
}

// DM attenuation (dB) at the test frequency, noise_src against filter_out.
double dm_attenuation(const NgspiceRunResult& r, double frequency) {
    const double vin = amplitude_at(r.time, vec_of(r, "noise_src"), frequency);
    const double vout = amplitude_at(r.time, vec_of(r, "filter_out"), frequency);
    if (!(vin > 0) || !(vout > 0)) throw std::runtime_error("dmc simulation: no signal at the test frequency");
    return 20.0 * std::log10(vin / vout);
}

// The frequencies to test: the spec impedance points, else the switching-frequency harmonics.
// THROWS when neither exists — testing at 50/60 Hz instead would "verify" a spectrum with no
// switching content (the silent lineFrequency substitute MKF's require_input existed to prevent).
std::vector<double> test_frequencies(const DmcDesign& d) {
    std::vector<double> f;
    for (const auto& target : d.attenuationTargets) f.push_back(target.frequency);
    if (f.empty()) {
        if (d.switchingFrequency <= 0)
            throw std::invalid_argument(
                "dmc simulation: no attenuation requirement and no switchingFrequency — nothing defines "
                "the test frequencies");
        f = {d.switchingFrequency, d.switchingFrequency * 2, d.switchingFrequency * 5};
    }
    return f;
}

// The ONE filter capacitance every sim/verify row uses: the explicit argument, else the spec's
// filterCapacitance, else the fc = fsw/10 sizing clamped to [1nF, 100µF] (MKF's rule) — which needs
// the real switching frequency, so it THROWS when that is absent too.
double resolve_filter_capacitance(const DmcDesign& d, double inductance, double explicitCap) {
    if (explicitCap > 0) return explicitCap;
    if (d.filterCapacitance) return *d.filterCapacitance;
    if (d.switchingFrequency <= 0)
        throw std::invalid_argument(
            "dmc simulation: filter capacitance cannot be auto-sized — supply filterCapacitance "
            "(or the capacitance argument), or switchingFrequency for the fc = fsw/10 rule");
    const double cutoff = d.switchingFrequency / 10.0;
    const double filterCap = 1.0 / (4.0 * M_PI * M_PI * cutoff * cutoff * inductance);
    return std::min(std::max(filterCap, 1e-9), 100e-6);
}

}  // namespace

// ═══ simulate_dmc_waveforms — MKF simulate_and_extract_waveforms (:423) over the test frequencies.
// Every frequency simulates the SAME resolved LC filter; failed runs are surfaced. ═══════════════════

json simulate_dmc_waveforms(const DmcDesign& d, double inductance, double capacitance) {
    if (!ngspice_in_process_available())
        return json{{"success", false}, {"error", "Kirchhoff built without libngspice"}};
    const double filterCap = resolve_filter_capacitance(d, inductance, capacitance);

    json converterWaveforms = json::array();
    json failedFrequencies = json::array();
    const double settle = dmc_settle_time(inductance, filterCap, d.inputVoltage / d.operatingCurrent);
    for (double frequency : test_frequencies(d)) {
        NgspiceRunResult r = run_ngspice_in_process(
            dmc_deck(inductance, filterCap, frequency, d.inputVoltage, d.operatingCurrent));
        if (!r.success) {
            failedFrequencies.push_back(json{{"frequency", frequency}, {"error", r.error}});
            continue;
        }
        r.drop_samples_before(settle);   // measure steady state only (see dmc_settle_time)
        const std::vector<double> inputVoltage = vec_of(r, "noise_src");
        const std::vector<double> outputVoltage = vec_of(r, "filter_out");
        const std::vector<double> inductorCurrent = vec_of(r, "vsense");
        // The choke's own winding voltage: across Ldmc (dmc_in -> dmc_out). v(noise_src) is the DC rail plus
        // the noise source, which is NOT the voltage on the winding (it carries the full 230 V rail).
        const std::vector<double> dmcIn = vec_of(r, "dmc_in");
        const std::vector<double> dmcOut = vec_of(r, "dmc_out");
        if (dmcIn.empty() || dmcIn.size() != dmcOut.size())
            throw std::runtime_error("DMC simulation @ " + std::to_string(frequency) +
                                     " Hz: v(dmc_in)/v(dmc_out) missing from the ngspice result");
        std::vector<double> inductorVoltageRaw(dmcIn.size());
        for (size_t i = 0; i < dmcIn.size(); ++i) inductorVoltageRaw[i] = dmcIn[i] - dmcOut[i];
        // The attenuation is measured over the WHOLE steady-state window (every captured period)...
        const double attenuation = dm_attenuation(r, frequency);
        // ...but the waveforms are returned as ONE canonical period rebased to t = 0 (SimWindow.hpp). The
        // raw window was 20 periods starting mid-simulation, which the wizard handed to MKF as one period
        // of `frequency`: MKF's sampler rejected it ("Error while sampling waveform in point: 0").
        const std::string who = "DMC simulation @ " + std::to_string(frequency) + " Hz";
        const double period = 1.0 / frequency;
        std::vector<double> t, vin, vout, il, tv, tl;
        last_period(r.time, inputVoltage, period, t, vin, who);
        last_period(r.time, outputVoltage, period, tv, vout, who);
        last_period(r.time, inductorCurrent, period, tl, il, who);
        std::vector<double> tlv, vl;
        last_period(r.time, inductorVoltageRaw, period, tlv, vl, who);
        converterWaveforms.push_back(json{
            {"frequency", frequency},
            {"time", std::move(t)},
            {"inputVoltage", std::move(vin)},
            {"outputVoltage", std::move(vout)},
            {"inductorCurrent", std::move(il)},
            {"inductorVoltage", std::move(vl)},   // v(dmc_in) - v(dmc_out): the winding voltage
            {"operatingPointName", "DMC_" + std::to_string(static_cast<int>(frequency / 1000)) + "kHz"},
            {"dmAttenuation", attenuation},
        });
    }
    if (converterWaveforms.empty() && !failedFrequencies.empty())
        return json{{"success", false},
                    {"error", "DMC simulation failed at every test frequency: "
                              + failedFrequencies[0].at("error").get<std::string>()},
                    {"failedFrequencies", std::move(failedFrequencies)}};
    json out{{"success", true}, {"converterWaveforms", std::move(converterWaveforms)}};
    if (!failedFrequencies.empty()) out["failedFrequencies"] = std::move(failedFrequencies);
    return out;
}

// ═══ generate_dmc_ngspice_netlist — the LC low-pass deck simulate_dmc_waveforms runs, for the SPICE
// button, at the FIRST test frequency (the first impedance requirement, else the switching frequency) with
// the same resolved filter capacitance. One netlist is one circuit; the sweep runs this deck per frequency.

std::string generate_dmc_ngspice_netlist(const DmcDesign& d, double inductance, double capacitance) {
    if (!(inductance > 0))
        throw std::invalid_argument("generate_dmc_ngspice_circuit: inductance must be > 0");
    const double filterCap = resolve_filter_capacitance(d, inductance, capacitance);
    const double frequency = test_frequencies(d).front();
    return dmc_deck(inductance, filterCap, frequency, d.inputVoltage, d.operatingCurrent);
}

// ═══ verify_dmc_attenuation — MKF verify_attenuation (:572). Required attenuation per impedance point
// (20·log10(Z/Rload)) and per targetAttenuation entry; theoretical LC attenuation (|1 − ω²LC + jωL/Rload|); measured
// from ngspice ON THE SAME FILTER (resolved L + C); pass if it reaches the requirement. Throws when the spec states
// no requirement. A row whose ngspice run failed (or a build without
// libngspice) judges on the theoretical value but SAYS so: simulated:false, measuredAttenuation:null,
// and a message that never claims "Measured" for a number that wasn't. ═══════════════════════════════

json verify_dmc_attenuation(const DmcDesign& d, double inductance, double capacitance) {
    const double filterCap = resolve_filter_capacitance(d, inductance, capacitance);
    const double loadImpedance = d.inputVoltage / d.operatingCurrent;
    if (d.attenuationTargets.empty())
        throw std::invalid_argument(
            "verify_dmc_attenuation: no attenuation is required — supply targetAttenuation[] {frequency, attenuation} "
            "or minimumImpedance[] {frequency, impedance}");

    const bool ngspiceAvailable = ngspice_in_process_available();

    json results = json::array();
    for (const auto& [frequency, requiredAttenuation] : d.attenuationTargets) {
        // |Vin/Vout| of L into C ∥ Rload: |1 − ω²LC + jωL/Rload|.
        const double omega = 2.0 * M_PI * frequency;
        const double theoretical = 20.0 * std::log10(std::hypot(1.0 - omega * omega * inductance * filterCap,
                                                                omega * inductance / loadImpedance));
        std::optional<double> measured;
        std::string simFailure;
        if (ngspiceAvailable) {
            NgspiceRunResult r = run_ngspice_in_process(
                dmc_deck(inductance, filterCap, frequency, d.inputVoltage, d.operatingCurrent));
            if (r.success) {
                r.drop_samples_before(
                    dmc_settle_time(inductance, filterCap, d.inputVoltage / d.operatingCurrent));
                measured = dm_attenuation(r, frequency);
            } else {
                simFailure = "ngspice run failed: " + r.error;
            }
        } else {
            simFailure = "built without libngspice";
        }
        const double effective = measured ? *measured : theoretical;
        const bool passed = effective >= requiredAttenuation;
        std::ostringstream msg;
        msg.setf(std::ios::fixed); msg.precision(1);
        msg << "At " << (frequency / 1e3) << " kHz: Required " << requiredAttenuation << " dB, ";
        if (measured)
            msg << "Measured " << *measured << " dB (Theoretical: " << theoretical << " dB)";
        else
            msg << "Theoretical " << theoretical << " dB (NOT simulated — " << simFailure << ")";
        msg << " - " << (passed ? "PASS" : "FAIL");
        results.push_back(json{
            {"frequency", frequency},
            {"requiredAttenuation", requiredAttenuation},
            {"measuredAttenuation", measured ? json(*measured) : json(nullptr)},
            {"theoreticalAttenuation", theoretical},
            {"simulated", measured.has_value()},
            {"passed", passed},
            {"message", msg.str()},
        });
    }
    return results;
}

} // namespace Kirchhoff
