#include "ConverterAnalytical.hpp"
#include "processors/WaveformProcessor.h"   // the shared DSP (MKF), reused — not re-implemented
#include "CommutationLeakage.hpp"   // coupling, lost_duty — shared with the designs
#include "PwmBridgeSolver.h"  // phase-shifted-bridge kernel — RELOCATED into KH (was MKF converter_models/)

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <deque>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "SasConverter.hpp"    // IDEAL_DIODE_VT
#include "JsonUtil.hpp"        // strip_nulls — a captured operating point is a schema-valid MAS document
#include "KirchhoffError.hpp"

namespace Kirchhoff {
namespace analytical {

// The converter solvers compute only the topology PHYSICS (the per-winding waveform parameters); the
// waveform construction, harmonics, and processed stresses come from OpenMagnetics::WaveformProcessor.
using WP = OpenMagnetics::WaveformProcessor;

// --- MAS excitation convention (2026-12-13) -------------------------------------------------------------
// Every multi-winding solver below emits its operating point in ONE convention:
//   * reference winding r = the first "primary" winding (always excitation 0 here);
//   * VOLTAGES in the common dot reference: v_k(t) = N_k dPhi/dt for one shared core flux, so every winding
//     voltage is in phase with the reference (positive together while the flux rises);
//   * CURRENTS: primary-side windings (incl. a demagnetisation/reset winding) PASSIVE (positive INTO the
//     dotted terminal); every other winding SOURCE (positive OUT of the dotted terminal), except the FLYBACK
//     OUTPUTS: a winding off the primary side that takes its energy from the field (flyback, active-clamp
//     flyback, isolated buck, isolated buck-boost) carries a positive current INTO its dotted terminal, so its
//     rectifier current is positive (MAS docs/inputs.md, "Sign convention of the excitations");
//   * hence i_m(t) = sum_k c_k N_k i_k(t) / N_r, c = +1 for primary-side windings and flyback outputs, -1 for the
//     others, and v_r(t) = L_m di_m/dt; i_m is continuous when the current passes to a flyback output.
// A winding modelled in its own "positive while conducting" reference is moved to the dot reference by
// negating BOTH its voltage and its current; a winding modelled with the wrong current convention by
// negating its current only. Guarded by tests/test_winding_convention.cpp ([convention]).
namespace {
// The waveform with every sample negated. The label becomes CUSTOM: the data no longer has the shape the
// library label names.
MAS::Waveform negated_waveform(MAS::Waveform w) {
    auto data = w.get_data();
    for (auto& x : data) x = -x;
    w.set_data(data);
    w.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    return w;
}
std::vector<double> negated(std::vector<double> v) {
    for (auto& x : v) x = -x;
    return v;
}
}  // namespace

// --- build_<topo>_tas bridge helpers (see header) ------------------------------------------------------
namespace {
// Emit the schema-valid current/voltage side (processed + waveform) into `dst[side]` from a
// SignalDescriptor.
void emit_processed(nlohmann::json& dst, const char* side, const std::optional<MAS::SignalDescriptor>& sig) {
    if (!sig) return;
    if (auto proc = sig->get_processed()) {
        nlohmann::json p;
        p["label"]  = nlohmann::json(proc->get_label());   // WaveformLabel enum (required)
        p["offset"] = proc->get_offset();                  // double (required)
        if (proc->get_peak())         p["peak"]       = *proc->get_peak();
        if (proc->get_rms())          p["rms"]        = *proc->get_rms();
        // The waveform's mean. Without it the diagnostics had only the offset (a pulse's ramp midpoint), which the
        // web showed as the average current, above the RMS (ABT #3501).
        if (proc->get_average())      p["average"]    = *proc->get_average();
        if (proc->get_peak_to_peak()) p["peakToPeak"] = *proc->get_peak_to_peak();
        if (proc->get_duty_cycle())   p["dutyCycle"]  = *proc->get_duty_cycle();
        dst[side]["processed"] = std::move(p);
    }
    // Also emit the sampled waveform. MKF reconstructs a STANDARD-label waveform (triangular,
    // rectangular, …) from `processed` alone, but a CUSTOM one — the bipolar/dead-time transformer
    // winding waveforms in push-pull and forward — cannot be reconstructed from stats, so
    // calculate_advised_magnetics_fast rejects the seed with "Waveform must have at least 2 data
    // points". The solvers already build these excitations with the full samples (WP::complete_
    // excitation), so serialize them here rather than dropping the data.
    if (auto wf = sig->get_waveform(); wf && wf->get_data().size() >= 2) {
        nlohmann::json w;
        w["data"] = wf->get_data();
        if (auto t = wf->get_time()) w["time"] = *t;
        dst[side]["waveform"] = std::move(w);
    }
}
}  // namespace

std::vector<nlohmann::json> excitations_processed(const MAS::OperatingPoint& op) {
    std::vector<nlohmann::json> out;
    for (const auto& e : op.get_excitations_per_winding()) {
        nlohmann::json j;
        j["frequency"] = e.get_frequency();
        if (e.get_name()) j["name"] = *e.get_name();
        emit_processed(j, "current", e.get_current());
        emit_processed(j, "voltage", e.get_voltage());
        out.push_back(std::move(j));
    }
    return out;
}

namespace {
std::vector<std::pair<std::string, nlohmann::json>>& captured_registry() {
    static thread_local std::vector<std::pair<std::string, nlohmann::json>> reg;
    return reg;
}

// The model duty of the operating points the solvers returned (with_model_duty), keyed by the sampled
// primary-winding current: a solver returns a value-type MAS::OperatingPoint that the builders copy and pass
// on, so the sampled data identifies it again when a builder captures it. Bounded: a long run of direct
// solver calls (tests, sweeps) keeps only the most recent entries.
std::deque<std::pair<std::vector<double>, ModelDuty>>& model_duty_registry() {
    static thread_local std::deque<std::pair<std::vector<double>, ModelDuty>> reg;
    return reg;
}
std::vector<std::pair<std::string, std::optional<ModelDuty>>>& captured_duty_registry() {
    static thread_local std::vector<std::pair<std::string, std::optional<ModelDuty>>> reg;
    return reg;
}
std::vector<std::pair<std::string, ModelDuty>>& declared_duty_registry() {
    static thread_local std::vector<std::pair<std::string, ModelDuty>> reg;
    return reg;
}
std::optional<std::vector<double>> primary_current_samples(const MAS::OperatingPoint& op) {
    const auto& exc = op.get_excitations_per_winding();
    if (exc.empty()) return std::nullopt;
    const auto current = exc.front().get_current();
    if (!current) return std::nullopt;
    const auto waveform = current->get_waveform();
    if (!waveform) return std::nullopt;
    return waveform->get_data();
}
}  // namespace

MAS::OperatingPoint with_model_duty(MAS::OperatingPoint op, double dutyCycle,
                                    std::optional<double> boostLegDutyCycle) {
    return with_model_duty(std::move(op), ModelDuty{dutyCycle, boostLegDutyCycle});
}

MAS::OperatingPoint with_model_duty(MAS::OperatingPoint op, const ModelDuty& duty) {
    const double dutyCycle = duty.dutyCycle;
    if (!(dutyCycle >= 0.0 && dutyCycle <= 1.0))
        throw std::runtime_error("with_model_duty: the model duty " + std::to_string(dutyCycle) +
                                 " is not a duty cycle");
    if (duty.boostLegDutyCycle && !(*duty.boostLegDutyCycle >= 0.0 && *duty.boostLegDutyCycle <= 1.0))
        throw std::runtime_error("with_model_duty: the model boost-leg duty " +
                                 std::to_string(*duty.boostLegDutyCycle) + " is not a duty cycle");
    const std::optional<std::vector<double>> samples = primary_current_samples(op);
    if (!samples || samples->empty())
        throw std::runtime_error("with_model_duty: the operating point has no sampled primary-winding current");
    auto& reg = model_duty_registry();
    reg.emplace_back(*samples, duty);
    constexpr std::size_t kKept = 64;
    while (reg.size() > kKept) reg.pop_front();
    return op;
}

std::optional<ModelDuty> model_duty_of(const MAS::OperatingPoint& op) {
    const std::optional<std::vector<double>> samples = primary_current_samples(op);
    if (!samples) return std::nullopt;
    std::optional<ModelDuty> found;
    for (const auto& [data, duty] : model_duty_registry()) {
        if (data != *samples) continue;
        if (found && !(*found == duty))
            throw std::runtime_error("model_duty_of: two solver runs with the same primary current report "
                                     "different duties (" + std::to_string(found->dutyCycle) + ", " +
                                     std::to_string(duty.dutyCycle) + ")");
        found = duty;
    }
    return found;
}

const std::vector<std::pair<std::string, std::optional<ModelDuty>>>& captured_model_duties() {
    return captured_duty_registry();
}

void declare_model_duty(const std::string& component, const ModelDuty& duty) {
    if (!(duty.dutyCycle >= 0.0 && duty.dutyCycle <= 1.0))
        throw std::runtime_error("declare_model_duty: the model duty " + std::to_string(duty.dutyCycle) +
                                 " of " + component + " is not a duty cycle");
    // Building another design replaces the duty of the one before: the last build is the one read, as for the captures.
    for (auto& [name, declared] : declared_duty_registry())
        if (name == component) { declared = duty; return; }
    declared_duty_registry().emplace_back(component, duty);
}

std::optional<ModelDuty> declared_model_duty(const std::string& component) {
    for (const auto& [name, duty] : declared_duty_registry())
        if (name == component) return duty;
    return std::nullopt;
}

void clear_captured_operating_points() {
    captured_registry().clear();
    captured_duty_registry().clear();
    model_duty_registry().clear();
    declared_duty_registry().clear();
}

void restamp_captured_ambient(double ambientTemperature) {
    // Overwrite the ambient the capturing overload stamped (its 25 C default) with the build's real ambient,
    // once the api layer has read it from the spec. Keeps the registry ambient consistent with the TAS.
    for (auto& kv : captured_registry())
        kv.second["conditions"]["ambientTemperature"] = ambientTemperature;
}

const std::vector<std::pair<std::string, nlohmann::json>>& captured_operating_points() {
    return captured_registry();
}

void replace_captured_component(const std::string& component, const std::vector<std::string>& copies) {
    auto& captures = captured_registry();
    auto& duties = captured_duty_registry();
    if (captures.size() != duties.size())
        throw std::logic_error("replace_captured_component: the capture and duty registries disagree in length");
    std::vector<std::pair<std::string, nlohmann::json>> newCaptures;
    std::vector<std::pair<std::string, std::optional<ModelDuty>>> newDuties;
    for (std::size_t i = 0; i < captures.size(); ++i) {
        const bool replaced = captures[i].first == component;
        for (const std::string& name : replaced ? copies : std::vector<std::string>{captures[i].first}) {
            newCaptures.emplace_back(name, captures[i].second);
            newDuties.emplace_back(name, duties[i].second);
        }
    }
    captures = std::move(newCaptures);
    duties = std::move(newDuties);
}

std::vector<nlohmann::json> excitations_processed(const MAS::OperatingPoint& op, const std::string& component,
                                                  double ambientTemperature) {
    // Stamp the ambient temperature onto a copy's conditions before serializing: the analytical solvers
    // build only excitations, so the default-constructed conditions block otherwise carries an
    // uninitialized (denormal-garbage) ambient temperature into the registry.
    MAS::OperatingPoint stamped = op;
    stamped.get_mutable_conditions().set_ambient_temperature(ambientTemperature);
    // MAS-typed serialization: waveforms + harmonics + processed. The generated to_json writes null for every
    // unset optional, which the schema (and the generated from_json, from quicktype 27) refuses.
    nlohmann::json full = strip_nulls(nlohmann::json(stamped));
    captured_registry().emplace_back(component, std::move(full));
    captured_duty_registry().emplace_back(component, model_duty_of(op));
    return excitations_processed(op);
}

namespace {
double processed_of(const MAS::SignalDescriptor* sig, const std::string& field, const char* side,
                    std::size_t w) {
    if (!sig) throw std::runtime_error("winding stress: winding " + std::to_string(w) + " has no " + side);
    auto proc = sig->get_processed();
    if (!proc) throw std::runtime_error("winding stress: winding " + std::to_string(w) + " " + side
                                        + " has no processed data");
    std::optional<double> v;
    if (field == "peak") v = proc->get_peak();
    else if (field == "rms") v = proc->get_rms();
    else if (field == "offset") v = proc->get_offset();
    else if (field == "peakToPeak") v = proc->get_peak_to_peak();
    else if (field == "dutyCycle") v = proc->get_duty_cycle();
    else throw std::runtime_error("winding stress: unknown field '" + field + "'");
    if (!v) throw std::runtime_error("winding stress: winding " + std::to_string(w) + " " + side + " has no "
                                     + field);
    return *v;
}
}  // namespace

MAS::OperatingPointExcitation with_negated_current(const MAS::OperatingPointExcitation& excitation) {
    const auto& current = excitation.get_current();
    const auto& voltage = excitation.get_voltage();
    if (!current || !current->get_waveform())
        throw std::runtime_error("with_negated_current: excitation has no current waveform");
    if (!voltage || !voltage->get_waveform())
        throw std::runtime_error("with_negated_current: excitation has no voltage waveform");
    const std::string name = excitation.get_name() ? *excitation.get_name() : std::string();
    return WP::complete_excitation(negated_waveform(*current->get_waveform()), *voltage->get_waveform(),
                                   excitation.get_frequency(), name);
}

double winding_current(const MAS::OperatingPoint& op, std::size_t w, const std::string& field) {
    const auto& excs = op.get_excitations_per_winding();
    if (w >= excs.size()) throw std::runtime_error("winding_current: winding index out of range");
    auto cur = excs[w].get_current();
    return processed_of(cur ? &*cur : nullptr, field, "current", w);
}

double winding_voltage(const MAS::OperatingPoint& op, std::size_t w, const std::string& field) {
    const auto& excs = op.get_excitations_per_winding();
    if (w >= excs.size()) throw std::runtime_error("winding_voltage: winding index out of range");
    auto vol = excs[w].get_voltage();
    return processed_of(vol ? &*vol : nullptr, field, "voltage", w);
}

// Ported from MKF converter_models/Buck.cpp (calculate_duty_cycle + process_operating_points_for_input_voltage).
MAS::OperatingPoint analytical_buck(double inputVoltage, double outputVoltage, double outputCurrent,
                                    double switchingFrequency, double inductance,
                                    double diodeVoltageDrop, double /*efficiency: the inductor carries the output current*/,
                                    double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;

    double dutyCycle = (outputVoltage + diodeVoltageDrop) / (inputVoltage + diodeVoltageDrop);
    if (dutyCycle >= 1.0)
        throw std::invalid_argument("analytical_buck: required duty cycle >= 1 (Vout too close to Vin)");
    if (dutyCycle > maximumDutyCycle)
        throw std::invalid_argument("analytical_buck: required duty cycle " + std::to_string(dutyCycle)
                                    + " exceeds maximumDutyCycle " + std::to_string(maximumDutyCycle));

    const double period = 1.0 / switchingFrequency;
    double tOn = dutyCycle / switchingFrequency;
    double primaryCurrentPeakToPeak = (inputVoltage - outputVoltage) * tOn / inductance;
    const double minimumCurrent = outputCurrent - primaryCurrentPeakToPeak / 2.0;
    const double primaryVoltageMinimum = -outputVoltage - diodeVoltageDrop;
    const double primaryVoltageMaximum = inputVoltage - outputVoltage;
    const double primaryVoltagePeakToPeak = primaryVoltageMaximum - primaryVoltageMinimum;

    MAS::Waveform currentWaveform, voltageWaveform;
    if (minimumCurrent >= 0) {  // CCM
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, primaryCurrentPeakToPeak, switchingFrequency,
                                          dutyCycle, outputCurrent);
        voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeakToPeak, switchingFrequency,
                                          dutyCycle, 0.0);
    } else {  // DCM — recompute the conduction interval (the CCM duty would overrun the period)
        tOn = std::sqrt(2 * outputCurrent * inductance * (outputVoltage + diodeVoltageDrop) /
                        (switchingFrequency * (inputVoltage - outputVoltage) * (inputVoltage + diodeVoltageDrop)));
        const double tOff = tOn * ((inputVoltage + diodeVoltageDrop) / (outputVoltage + diodeVoltageDrop) - 1);
        const double deadTime = period - tOn - tOff;
        primaryCurrentPeakToPeak = (inputVoltage - outputVoltage) * tOn / inductance;
        const double iAvg = primaryCurrentPeakToPeak / 2.0;       // area balance: avg = ΔIL/2
        const double dcmDutyCycle = tOn * switchingFrequency;
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR_WITH_DEADTIME, primaryCurrentPeakToPeak,
                                          switchingFrequency, dcmDutyCycle, iAvg, deadTime);
        // The DCM voltage needs explicit levels/times (a single duty can't express tOn + the level split).
        voltageWaveform.set_data(std::vector<double>{primaryVoltageMaximum, primaryVoltageMaximum,
                                                     primaryVoltageMinimum, primaryVoltageMinimum, 0, 0});
        voltageWaveform.set_time(std::vector<double>{0, tOn, tOn, tOn + tOff, tOn + tOff, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
    }

    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint),
                           minimumCurrent >= 0 ? dutyCycle : tOn * switchingFrequency);
}

// Ported from MKF converter_models/Boost.cpp.
MAS::OperatingPoint analytical_boost(double inputVoltage, double outputVoltage, double outputCurrent,
                                     double switchingFrequency, double inductance,
                                     double diodeVoltageDrop, double efficiency, double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;

    double dutyCycle = 1.0 - inputVoltage / (outputVoltage + diodeVoltageDrop);
    if (dutyCycle >= 1.0)
        throw std::invalid_argument("analytical_boost: required duty cycle >= 1");
    if (dutyCycle <= 0.0)
        throw std::invalid_argument("analytical_boost: duty cycle <= 0 (input voltage above output)");
    if (dutyCycle > maximumDutyCycle)
        throw std::invalid_argument("analytical_boost: required duty cycle " + std::to_string(dutyCycle)
                                    + " exceeds maximumDutyCycle " + std::to_string(maximumDutyCycle));

    const double period = 1.0 / switchingFrequency;
    double tOn = dutyCycle / switchingFrequency;
    double primaryCurrentPeakToPeak = inputVoltage * tOn / inductance;
    const double primaryCurrentAverage = outputCurrent * (outputVoltage + diodeVoltageDrop) / inputVoltage; // input I
    const double primaryCurrentMinimum = primaryCurrentAverage - primaryCurrentPeakToPeak / 2.0;
    const double primaryVoltageMinimum = inputVoltage - outputVoltage - diodeVoltageDrop;
    const double primaryVoltageMaximum = inputVoltage;
    const double primaryVoltagePeakToPeak = primaryVoltageMaximum - primaryVoltageMinimum;

    MAS::Waveform currentWaveform, voltageWaveform;
    if (primaryCurrentMinimum >= 0) {  // CCM
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, primaryCurrentPeakToPeak, switchingFrequency,
                                              dutyCycle, primaryCurrentAverage / efficiency);
        voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeakToPeak, switchingFrequency,
                                              dutyCycle, 0.0);
    } else {  // DCM
        tOn = std::sqrt(2 * outputCurrent * inductance * (outputVoltage + diodeVoltageDrop - inputVoltage) /
                        (switchingFrequency * inputVoltage * inputVoltage));
        const double tOff = tOn * ((outputVoltage + diodeVoltageDrop) / (outputVoltage + diodeVoltageDrop - inputVoltage) - 1);
        const double deadTime = period - tOn - tOff;
        primaryCurrentPeakToPeak = inputVoltage * tOn / inductance;
        const double iAvg = primaryCurrentPeakToPeak / 2.0;
        const double dcmDutyCycle = tOn * switchingFrequency;
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR_WITH_DEADTIME, primaryCurrentPeakToPeak,
                                              switchingFrequency, dcmDutyCycle, iAvg, deadTime);
        voltageWaveform.set_data(std::vector<double>{primaryVoltageMaximum, primaryVoltageMaximum,
                                                     primaryVoltageMinimum, primaryVoltageMinimum, 0, 0});
        voltageWaveform.set_time(std::vector<double>{0, tOn, tOn, tOn + tOff, tOn + tOff, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
    }

    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint),
                           primaryCurrentMinimum >= 0 ? dutyCycle : tOn * switchingFrequency);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 3: the PWM converter family. Each body ports one MKF
// process_operating_points_for_input_voltage faithfully (file:line cited per fn).
// ─────────────────────────────────────────────────────────────────────────────

// Flyback::get_total_input_power(currents, voltages, eff, Vd) — the reflected-power helper.
static double flyback_total_input_power(const std::vector<double>& outputCurrents,
                                        const std::vector<double>& outputVoltages,
                                        double efficiency, double diodeVoltageDrop) {
    double totalPower = 0;
    for (size_t i = 0; i < outputCurrents.size(); ++i)
        totalPower += outputCurrents[i] * (outputVoltages[i] + diodeVoltageDrop);
    return totalPower / efficiency;
}

// ── Switch timing of the duty-pinnable PWM converters (ABT #2134) ───────────────────────────────────────
// Bodies lifted verbatim out of the solvers below (which now call them), so the solvers are unchanged and the
// duty relation exists once.

FlybackTiming flyback_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                             const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                             double switchingFrequency, double inductance, double diodeVoltageDrop,
                             double efficiency) {
    double totalOutputPower = flyback_total_input_power(outputCurrents, outputVoltages, 1.0, 0.0);
    double maximumEffectiveLoadCurrent = totalOutputPower / outputVoltages[0];
    double maximumEffectiveLoadCurrentReflected = maximumEffectiveLoadCurrent / turnsRatios[0];
    double totalInputPower = flyback_total_input_power(outputCurrents, outputVoltages, efficiency, 0.0);
    double averageInputCurrent = totalInputPower / inputVoltage;

    double dCcm = averageInputCurrent / (averageInputCurrent + maximumEffectiveLoadCurrentReflected);

    // CCM/DCM boundary: critical primary inductance (Basso 2nd ed. p.747).
    double mainOutputVoltageWithDiode = outputVoltages[0] + diodeVoltageDrop;
    double aux = mainOutputVoltageWithDiode * turnsRatios[0];
    double criticalInductance = (totalOutputPower > 0)
        ? efficiency * inputVoltage * inputVoltage * aux * aux
            / (2.0 * totalOutputPower * switchingFrequency
               * (inputVoltage + aux) * (aux + efficiency * inputVoltage))
        : 0.0;
    bool isDcm = inductance < criticalInductance;

    double dutyCycle = isDcm
        ? std::sqrt(2.0 * totalInputPower * inductance * switchingFrequency) / inputVoltage  // DCM energy balance
        : dCcm;
    return FlybackTiming{dutyCycle, isDcm};
}

ForwardTiming forward_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                             const std::vector<double>& outputCurrents,
                             const std::vector<double>& secondaryTurnsRatios, double switchingFrequency,
                             double inductance, double mainOutputInductance, double currentRippleRatio,
                             double diodeVoltageDrop) {
    const double mainOutputCurrent = outputCurrents[0];
    const double mainOutputVoltage = outputVoltages[0];
    const double mainSecondaryTurnsRatio = secondaryTurnsRatios[0];
    const double period = 1.0 / switchingFrequency;
    ForwardTiming timing{};
    timing.t1Ccm = period * (mainOutputVoltage + diodeVoltageDrop) / (inputVoltage / mainSecondaryTurnsRatio);
    timing.t1 = timing.t1Ccm;
    const double magnetizationCurrent = inputVoltage * timing.t1Ccm / inductance;
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
        double minSec = outputCurrents[i] - outputCurrentRipple / 2;
        minimumPrimaryCurrent += minSec / secondaryTurnsRatios[i];
    }
    timing.dcm = minimumPrimaryCurrent < 0;
    timing.dcmRadicandNegative = false;
    if (timing.dcm) {
        double sqrtArg = 2 * mainOutputCurrent * mainOutputInductance * (mainOutputVoltage + diodeVoltageDrop) /
                         (switchingFrequency * (inputVoltage / mainSecondaryTurnsRatio - diodeVoltageDrop - mainOutputVoltage) *
                          (inputVoltage / mainSecondaryTurnsRatio));
        if (sqrtArg < 0) {
            timing.dcmRadicandNegative = true;
            timing.t1 = std::numeric_limits<double>::quiet_NaN();
        } else {
            timing.t1 = std::sqrt(sqrtArg);
        }
    }
    return timing;
}

PushPullTiming push_pull_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                                const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                                double switchingFrequency, double inductance, double mainOutputInductance,
                                double currentRippleRatio, double diodeVoltageDrop) {
    const double mainOutputVoltage = outputVoltages[0];
    const double mainOutputCurrent = outputCurrents[0];
    const double mainSecondaryTurnsRatio = turnsRatios[0];
    const double period = 1.0 / switchingFrequency;
    PushPullTiming timing{};
    timing.t1Ccm = period / 2 * (mainOutputVoltage + diodeVoltageDrop) / (inputVoltage / mainSecondaryTurnsRatio);
    timing.t1 = timing.t1Ccm;
    const double magnetizationCurrent = inputVoltage * timing.t1Ccm / inductance;
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        const double ripple_i = currentRippleRatio * outputCurrents[i];
        minimumPrimaryCurrent += (outputCurrents[i] - ripple_i / 2) / turnsRatios[i];
    }
    timing.dcm = !(minimumPrimaryCurrent > 0);
    if (timing.dcm) {
        timing.t1 = std::sqrt(2 * mainOutputCurrent * mainOutputInductance * (mainOutputVoltage + diodeVoltageDrop) /
                              (2 * switchingFrequency * (inputVoltage / mainSecondaryTurnsRatio - diodeVoltageDrop - mainOutputVoltage) *
                               (inputVoltage / mainSecondaryTurnsRatio)));
    }
    return timing;
}

double isolated_buck_duty_cycle(double inputVoltage, double primaryOutputVoltage, double efficiency) {
    return primaryOutputVoltage / inputVoltage * efficiency;
}

namespace {
// The fly-buck magnetizing current at the switching instants of a period with dead times: [0] t = 0 (QS1 on),
// [1] D·T (QS1 off), [2] D·T + td (QS2 on), [3] T - td (QS2 off), [4] T - td + conduction[1] (the end of the
// freewheel before the on-time; == T unless it idles). It rises over the on-time at (Vin - Vpri)/L and moves over
// each freewheel at its diode voltage. Without an idle the low-side interval closes the period (exactly -Vpri/L at
// the balanced duty with efficiency 1, as the model without dead times closes its triangle) and the period average
// sets the level. With an idle the period starts from zero and the length of the freewheel is what the average
// sets (returned in conduction[1]); THROWS when no freewheel length in (0, td] gives that average.
std::array<double, 5> isolated_buck_magnetizing_points(double dutyCycle, double inputVoltage,
                                                       double primaryOutputVoltage, double magnetizingCurrentAverage,
                                                       double period, double inductance, double deadTime, double vf,
                                                       const bool negative[2], double conduction[2], bool idle) {
    const double tOn = dutyCycle * period, td = deadTime, tOff = period - tOn - 2.0 * td;
    const double vOn = inputVoltage - primaryOutputVoltage;
    const auto vDead = [&](bool neg) { return neg ? inputVoltage + vf - primaryOutputVoltage : -(primaryOutputVoltage + vf); };
    const double r1 = vOn * tOn / inductance, r2 = r1 + vDead(negative[0]) * td / inductance;
    if (!idle) {
        conduction[0] = conduction[1] = td;
        const double r3 = -vDead(negative[1]) * td / inductance;   // relative to the value at t = 0
        const double area = 0.5 * r1 * tOn + 0.5 * (r1 + r2) * td + 0.5 * (r2 + r3) * tOff + 0.5 * r3 * td;
        const double i0 = magnetizingCurrentAverage - area / period;
        return {i0, i0 + r1, i0 + r2, i0 + r3, i0};
    }
    // From zero at t = 0, through the freewheel of length x that ends at zero: i(T - td) = -s·x with s its slope.
    // Average: 0.5·s·x² + 0.5·s·tOff·x + (A - 0.5·r2·tOff) = 0, A = ImAvg·T - (on-time and first dead time area).
    conduction[0] = td;
    const double sl = vDead(negative[1]) / inductance;
    const double A = magnetizingCurrentAverage * period - 0.5 * r1 * tOn - 0.5 * (r1 + r2) * td;
    const double qa = 0.5 * sl, qb = 0.5 * sl * tOff, qc = A - 0.5 * r2 * tOff;
    const double disc = qb * qb - 4.0 * qa * qc;
    double x = -1.0;
    if (disc >= 0.0)
        for (const double root : {(-qb + std::sqrt(disc)) / (2.0 * qa), (-qb - std::sqrt(disc)) / (2.0 * qa)})
            if (root > 0.0 && root <= td * (1.0 + 1e-12)) x = std::min(root, td);
    if (!(x > 0.0))
        throw std::runtime_error("isolated_buck_dead_times: the magnetizing current reaches zero in the dead time "
                                 "before the on-time, but no freewheel length gives the average " +
                                 std::to_string(magnetizingCurrentAverage) + " A");
    conduction[1] = x;
    return {0.0, r1, r2, -sl * x, 0.0};
}
}  // namespace

IsolatedBuckDeadTimes isolated_buck_dead_times(double baseDuty, double inputVoltage, double primaryOutputVoltage,
                                               double magnetizingCurrentAverage, double switchingFrequency,
                                               double inductance, double deadTime, double bodyDiodeVoltageDrop) {
    if (!(deadTime > 0.0) || !(switchingFrequency > 0.0) || !(inductance > 0.0) || !(inputVoltage > 0.0))
        throw std::invalid_argument("isolated_buck_dead_times: dead time, switching frequency, inductance and input "
                                    "voltage must be > 0");
    if (!(bodyDiodeVoltageDrop >= 0.0))
        throw std::invalid_argument("isolated_buck_dead_times: the body-diode voltage drop must be >= 0 V");
    const double period = 1.0 / switchingFrequency, td = deadTime, vf = bodyDiodeVoltageDrop;
    const double vpri = primaryOutputVoltage, vin = inputVoltage;
    IsolatedBuckDeadTimes r{0.0, {false, false}, {td, td}};
    // The duty shift of the volt-seconds of the two dead times: a diode freewheel at v (v + Vpri = Vin + Vf high
    // side, -Vf low side) for conduction[j], then an idle at v = 0 for the rest of the dead time.
    const auto shift_of = [&](const bool negative[2], const double conduction[2]) {
        double shift = 0.0;
        for (int j = 0; j < 2; ++j) {
            const double vPlusVpri = negative[j] ? vin + vf : -vf;
            shift -= vPlusVpri * conduction[j];
            shift -= vpri * (td - conduction[j]);
        }
        return shift / (period * vin);
    };
    // The idle regime: the period starts from zero current and the freewheel before the on-time returns it to zero
    // at T - td + x, so the duty (the volt-seconds the dead times move) and the freewheel length x (the period
    // average) are solved together. The average of the period as a function of x, with the duty that x sets.
    // The low-side interval closes the period, as in the regime without an idle (isolated_buck_magnetizing_points):
    // the current at its end is the one the freewheel of length x brings back to zero, -s·x. With efficiency 1 that
    // is exactly the -Vpri/L slope; the duty law D = Vpri·eta/Vin of an efficiency below 1 does not balance the
    // volt-seconds, and a low side at -Vpri/L then ended the period off zero, so the x that set this average was not
    // the x of the waveform (the web's I-know default threw "no freewheel length gives the average").
    const auto idle_average = [&](const bool negative[2], double x, double& duty) {
        const double conduction[2] = {td, x};
        duty = baseDuty + shift_of(negative, conduction);
        const double tOn = duty * period, tOff = period - tOn - 2.0 * td;
        const auto vDead = [&](bool neg) { return neg ? vin + vf - vpri : -(vpri + vf); };
        const double r1 = (vin - vpri) * tOn / inductance, r2 = r1 + vDead(negative[0]) * td / inductance;
        const double i3 = -vDead(negative[1]) * x / inductance;
        return (0.5 * r1 * tOn + 0.5 * (r1 + r2) * td + 0.5 * (r2 + i3) * tOff + 0.5 * i3 * x) / period;
    };
    const auto throw_no_on_time = [&](double duty) {
        throw std::invalid_argument("Dead Time: two dead times of " + std::to_string(deadTime) + " s at " +
                                    std::to_string(switchingFrequency) + " Hz leave the isolated buck no " +
                                    (duty > 0.0 ? "low-side" : "high-side") + " switch on-time (duty " +
                                    std::to_string(duty) + "). Lower the Dead Time.");
    };
    // Two dead times of a period or more leave no on-time in any regime (whatever the duty, D > 0 and
    // D + 2·td/T < 1 cannot both hold), so that is refused before the regimes are solved.
    if (!(2.0 * td / period < 1.0)) throw_no_on_time(baseDuty);
    bool idle = false;
    double D = baseDuty;
    for (int it = 0; it < 200; ++it) {
        if (idle) {
            // The iterate that found the idle came from the regime without one, whose sign of the current entering
            // the dead time before the on-time need not be the sign of the idle's freewheel (the current at T - td
            // can cross zero between the two). So both signs are solved, and the one whose solution holds the regime
            // it was solved in is kept. A sign whose average no freewheel length in (0, td] brackets has no solution.
            bool bracketed = false, consistent = false;
            double consistentDuty = 0.0;
            for (const bool neg1 : {r.negative[1], !r.negative[1]}) {
                const bool negative[2] = {r.negative[0], neg1};
                // Bisect x in (0, td] for the average; the average is continuous in x, so a sign change brackets it.
                double lo = 0.0, hi = td, dLo = 0.0, dHi = 0.0;
                const double fLo = idle_average(negative, lo, dLo) - magnetizingCurrentAverage;
                const double fHi = idle_average(negative, hi, dHi) - magnetizingCurrentAverage;
                if ((fLo > 0.0) == (fHi > 0.0)) continue;
                bracketed = true;
                for (int b = 0; b < 200 && hi - lo > 1e-15 * td; ++b) {
                    const double mid = 0.5 * (lo + hi);
                    double dMid = 0.0;
                    const double fMid = idle_average(negative, mid, dMid) - magnetizingCurrentAverage;
                    if ((fMid > 0.0) == (fLo > 0.0)) lo = mid; else hi = mid;
                }
                double conduction[2] = {td, 0.5 * (lo + hi)};
                double duty = 0.0;
                idle_average(negative, conduction[1], duty);
                // The regime it was solved in must hold at the solution: the current entering each dead time has
                // the sign of the diode that conducts it.
                const auto im = isolated_buck_magnetizing_points(duty, vin, vpri, magnetizingCurrentAverage, period,
                                                                 inductance, td, vf, negative, conduction, true);
                if ((im[1] < 0.0) != negative[0] || (im[3] < 0.0) != negative[1] || (im[1] > 0.0) != (im[2] > 0.0))
                    continue;
                consistent = true;
                consistentDuty = duty;
                if (!(duty > 0.0) || !(duty + 2.0 * td / period < 1.0)) continue;
                r.negative[1] = neg1;
                r.conduction[0] = conduction[0];
                r.conduction[1] = conduction[1];
                r.dutyShift = duty - baseDuty;
                return r;
            }
            if (consistent) throw_no_on_time(consistentDuty);
            if (!bracketed)
                throw std::runtime_error("isolated_buck_dead_times: the magnetizing current reaches zero in the dead "
                                         "time before the on-time, but no freewheel length in (0, " +
                                         std::to_string(td) + "] s gives the average " +
                                         std::to_string(magnetizingCurrentAverage) + " A");
            throw std::runtime_error("isolated_buck_dead_times: the freewheel of the dead times has no fixed point");
        }
        // The duty of an intermediate iterate may lie outside (0, 1 - 2·td/T); only the settled regime's must not.
        const auto im = isolated_buck_magnetizing_points(D, vin, vpri, magnetizingCurrentAverage, period, inductance,
                                                         td, vf, r.negative, r.conduction, false);
        // Which diode each dead time freewheels through, from the current entering it; the one before the on-time
        // idles when the current reaches zero inside it (the regular solution then ends the period past zero).
        const bool neg0 = im[1] < 0.0, neg1 = im[3] < 0.0;
        const bool nextIdle = (neg1 == r.negative[1]) && (neg1 ? im[0] > 0.0 : im[0] < 0.0);
        if ((im[1] > 0.0) != (im[2] > 0.0) && im[2] != 0.0)
            throw std::runtime_error("isolated_buck_dead_times: the magnetizing current reaches zero in the dead time "
                                     "after the on-time (light load); the model does not cover that");
        const double shift = shift_of(r.negative, r.conduction);
        const double next = baseDuty + shift;
        const bool settled = neg0 == r.negative[0] && neg1 == r.negative[1] && nextIdle == idle &&
                             std::abs(next - D) <= 1e-14;
        r.dutyShift = shift;
        if (settled) {
            if (!(D > 0.0) || !(D + 2.0 * td / period < 1.0)) throw_no_on_time(D);
            return r;
        }
        r.negative[0] = neg0;
        r.negative[1] = neg1;
        idle = nextIdle;
        D = next;
    }
    throw std::runtime_error("isolated_buck_dead_times: the freewheel of the dead times has no fixed point");
}

double isolated_buck_boost_duty_cycle(double inputVoltage, double primaryOutputVoltage, double diodeVoltageDrop,
                                      double efficiency) {
    const double reset = primaryOutputVoltage + diodeVoltageDrop;
    return reset / (inputVoltage * efficiency + reset);
}

double solve_output_voltage_for_duty(const std::function<double(double)>& dutyAt, double dutyCycle,
                                     double maximumOutputVoltage, const std::string& context) {
    if (!(dutyCycle > 0.0 && dutyCycle < 1.0))
        throw std::invalid_argument(context + ": the Duty Cycle must lie between 0 and 1; got " +
                                    std::to_string(dutyCycle) + ".");
    if (!(maximumOutputVoltage > 0.0) || !std::isfinite(maximumOutputVoltage))
        throw std::invalid_argument(context + ": no output voltage is possible at this input voltage.");
    // Bisection on the model's own duty relation, which rises with the output voltage (the load resistance is
    // held, so a higher rail is also a heavier load). lo: duty below the target; hi: at or above it.
    double lo = 0.0, hi = maximumOutputVoltage * (1.0 - 1e-12);
    const double dHi = dutyAt(hi);
    if (!(dHi >= dutyCycle)) {
        std::ostringstream msg;
        msg << context << ": the Duty Cycle " << dutyCycle << " is more than this converter can use at this input "
            << "voltage (it reaches only " << dHi << " before the output would exceed " << maximumOutputVoltage
            << " V). Lower the Duty Cycle.";
        throw std::invalid_argument(msg.str());
    }
    for (int k = 0; k < 200 && (hi - lo) > 1e-13 * maximumOutputVoltage; ++k) {
        const double mid = 0.5 * (lo + hi);
        if (dutyAt(mid) >= dutyCycle) hi = mid; else lo = mid;
    }
    const double reached = dutyAt(hi);
    const double below = (lo > 0.0) ? dutyAt(lo) : 0.0;
    if (std::abs(reached - dutyCycle) > 1e-9 * std::max(1.0, dutyCycle)) {
        std::ostringstream msg;
        msg << context << ": the model has no steady state at a Duty Cycle of " << dutyCycle << ": at an output of "
            << hi << " V the duty jumps from " << below << " to " << reached
            << " (the boundary between continuous and discontinuous conduction). Choose a Duty Cycle outside "
            << "that gap.";
        throw std::invalid_argument(msg.str());
    }
    return hi;
}

// Ported from MKF converter_models/Flyback.cpp:123 (process_operating_points_for_input_voltage).
MAS::OperatingPoint analytical_flyback(double inputVoltage,
                                       const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios,
                                       double switchingFrequency, double inductance,
                                       double diodeVoltageDrop, double efficiency,
                                       double currentRippleRatio, double resonantCapacitance) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_flyback: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");

    const double deadTime = 0.0;
    double maximumReflectedOutputVoltage = 0;
    for (size_t i = 0; i < outputVoltages.size(); ++i)
        maximumReflectedOutputVoltage = std::max(maximumReflectedOutputVoltage,
                                                 (outputVoltages[i] + diodeVoltageDrop) * turnsRatios[i]);
    double primaryVoltagePeaktoPeak = inputVoltage + maximumReflectedOutputVoltage;

    double totalOutputPower = flyback_total_input_power(outputCurrents, outputVoltages, 1.0, 0.0);
    double maximumEffectiveLoadCurrent = totalOutputPower / outputVoltages[0];

    // The duty (CCM steady state, or DCM energy balance below the critical inductance): flyback_timing.
    double dutyCycle = flyback_timing(inputVoltage, outputVoltages, outputCurrents, turnsRatios, switchingFrequency,
                                      inductance, diodeVoltageDrop, efficiency).dutyCycle;
    if (dutyCycle > 1)
        throw std::invalid_argument("analytical_flyback: dutyCycle cannot be larger than one: " +
                                    std::to_string(dutyCycle));

    double centerSecondaryCurrentRampLumped = maximumEffectiveLoadCurrent / (1 - dutyCycle);
    double centerPrimaryCurrentRamp = centerSecondaryCurrentRampLumped / turnsRatios[0];

    double primaryCurrentAverage = centerPrimaryCurrentRamp;
    // Magnetizing ramp straight from Faraday: ΔI = Vin·D·T/L — that IS the primary peak-to-peak.
    // NOTE: MKF's Flyback.cpp folded this through ripple = ΔI/center and then pkpk = center·ripple·2,
    // silently DOUBLING the ripple: 2× the primary peak in DCM/BCM/QRM and double the CCM ripple
    // (ngspice cross-check: DCM Ipk 6.41 A vs simulated 3.21 A before this fix). KH owns the converter
    // solvers now and enforces the physics. An explicitly supplied currentRippleRatio keeps MKF's
    // pkpk = 2·ratio·center convention.
    double primaryCurrentPeakToPeak = std::isnan(currentRippleRatio)
        ? inputVoltage * dutyCycle / switchingFrequency / inductance
        : centerPrimaryCurrentRamp * currentRippleRatio * 2;
    // Half-ripple over center: the secondary loop below scales each rail's pk-pk by ripple·2 so the
    // reflected ramp mirrors the primary's (pkpk_sec_i = N_i·powerDivider_i·pkpk_pri).
    double ripple = primaryCurrentPeakToPeak / (2.0 * centerPrimaryCurrentRamp);
    double primaryCurrentOffset = std::max(0.0, primaryCurrentAverage - primaryCurrentPeakToPeak / 2);

    // mode follows the primary current offset (CCM iff the ramp does not touch zero).
    bool modeIsCcm = (primaryCurrentOffset > 0);

    // DCM/boundary reset interval: the magnetizing current returns to zero after
    // t_reset = Vin·t_on/Vor (volt-second balance, identical to L·ΔI/Vor). min() against the off-window
    // is the CCM/DCM boundary condition itself — conduction cannot outlast the off-time; at the boundary
    // (t_reset = T−t_on) the dead segment degenerates to zero and the shape becomes the BCM rectangle.
    const double period = 1.0 / switchingFrequency;
    const double tOn = dutyCycle * period;
    const double tReset = std::min(inputVoltage * tOn / maximumReflectedOutputVoltage, period - tOn);
    const double idleTime = period - tOn - tReset;

    // Quasi-resonant valley ring: with a drain-node resonant capacitance and an idle tail after the
    // rectifier cuts off, Lm rings against Cr — winding voltage −Vor·cos(ω_r·τ) (drain Vin+Vor·cos,
    // first valley at Vds = Vin−Vor), magnetizing ring current −(Vor/Z_r)·sin(ω_r·τ). The QRM design
    // sizes the idle to exactly the half resonant period π·√(Lm·Cr) and turn-on lands at the valley;
    // the arc is rendered over the ACTUAL idle tail (phase 0→π), so the few-% skew from the Vd=0 call
    // convention stretches the arc slightly instead of leaving it open.
    const bool qrRing = !modeIsCcm && resonantCapacitance > 0.0 && idleTime > 1e-6 * period;
    constexpr int kQrArcPoints = 32;
    // Appends the ring arc over the idle tail: value = amp·shape(π·frac) for frac ∈ (0, 1].
    auto append_arc = [&](std::vector<double>& data, std::vector<double>& time, double amp,
                          double (*shape)(double)) {
        for (int k = 1; k <= kQrArcPoints; ++k) {
            const double frac = static_cast<double>(k) / kQrArcPoints;
            time.push_back(tOn + tReset + frac * idleTime);
            data.push_back(amp * shape(M_PI * frac));
        }
    };

    MAS::OperatingPoint operatingPoint;
    // Primary
    {
        MAS::Waveform currentWaveform;
        if (qrRing) {
            // Ramp 0→ΔI during t_on, zero while the rectifier conducts, then the magnetizing ring dip
            // −(Vor/Z_r)·sin — returning to exactly 0 at the valley/turn-on, closing the period.
            const double ringAmplitude = maximumReflectedOutputVoltage
                                         / std::sqrt(inductance / resonantCapacitance);
            std::vector<double> data{0, primaryCurrentPeakToPeak, 0, 0};
            std::vector<double> time{0, tOn, tOn, tOn + tReset};
            append_arc(data, time, -ringAmplitude, [](double p) { return std::sin(p); });
            currentWaveform.set_data(data);
            currentWaveform.set_time(time);
            currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        } else {
            currentWaveform = WP::create_waveform(Lbl::FLYBACK_PRIMARY, primaryCurrentPeakToPeak,
                                                  switchingFrequency, dutyCycle, primaryCurrentOffset, deadTime);
        }
        MAS::Waveform voltageWaveform;
        if (modeIsCcm) {
            voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeaktoPeak, switchingFrequency, dutyCycle, 0, deadTime);
        } else {
            // DCM/boundary: +Vin while the switch conducts, −Vor while the magnetizing current resets,
            // then the idle tail — flat 0 (plain DCM) or the QR valley arc −Vor·cos rising to +Vor at
            // turn-on. The RECTANGULAR_WITH_DEADTIME builder cannot render this — it rebalances the
            // levels over the full period and pins the negative segment to period−deadTime, which put
            // the reflected voltage across the winding for the whole off-time (no zero segment) — so
            // build the exact shape. Volt-second balance holds by construction of tReset.
            std::vector<double> data{inputVoltage, inputVoltage,
                                     -maximumReflectedOutputVoltage, -maximumReflectedOutputVoltage};
            std::vector<double> time{0, tOn, tOn, tOn + tReset};
            if (qrRing) {
                append_arc(data, time, -maximumReflectedOutputVoltage, [](double p) { return std::cos(p); });
            } else {
                data.insert(data.end(), {0.0, 0.0});
                time.insert(time.end(), {tOn + tReset, period});
            }
            voltageWaveform.set_data(data);
            voltageWaveform.set_time(time);
            voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        }
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    // Secondaries
    for (size_t i = 0; i < turnsRatios.size(); ++i) {
        double secondaryPower = outputCurrents[i] * (outputVoltages[i] + 0.0);
        double powerDivider = secondaryPower / totalOutputPower;
        double minimumSecondaryVoltage = -inputVoltage / turnsRatios[i];
        double maximumSecondaryVoltage = outputVoltages[i] + diodeVoltageDrop;
        double secondaryVoltagePeaktoPeak = maximumSecondaryVoltage - minimumSecondaryVoltage;
        double secondaryCurrentAverage = centerPrimaryCurrentRamp * turnsRatios[i] * powerDivider;
        double secondaryCurrentPeaktoPeak = secondaryCurrentAverage * ripple * 2;
        double secondaryCurrentOffset = std::max(0.0, secondaryCurrentAverage - secondaryCurrentPeaktoPeak / 2);

        MAS::Waveform currentWaveform, voltageWaveform;
        if (modeIsCcm) {
            voltageWaveform = WP::create_waveform(Lbl::SECONDARY_RECTANGULAR, secondaryVoltagePeaktoPeak, switchingFrequency, dutyCycle, 0, deadTime);
            // ABT #101: dot/start−end convention, matching the ngspice extraction (V(start)−V(end)
            // for every winding): the flyback secondary reads +Vin/n while the switch conducts and
            // −(Vout+Vd) while the rectifier does. MKF's SECONDARY_RECTANGULAR is rectifier-
            // conduction-positive, so NEGATE it — CCM volt-second balance makes the negated levels
            // exactly the physical ±values (+Vin/n / −(Vout+Vd)). Label goes CUSTOM: the data no
            // longer matches the library shape the label names.
            {
                auto vdata = voltageWaveform.get_data();
                for (auto& v : vdata) v = -v;
                voltageWaveform.set_data(vdata);
                voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
            }
            currentWaveform = WP::create_waveform(Lbl::FLYBACK_SECONDARY, secondaryCurrentPeaktoPeak, switchingFrequency, dutyCycle, secondaryCurrentOffset, deadTime);
            // ABT #3618: the t = 0 edge reads "before the step", as the primary's FLYBACK_PRIMARY shape does (0 before it
            // starts conducting). The secondary is still conducting there, at the offset its ramp ends at. The
            // library shape starts after the step, so both windings read 0 and the magnetizing current vanished for one
            // sample of the resampled waveforms.
            auto data = currentWaveform.get_data();
            auto time = currentWaveform.get_time().value();
            data.insert(data.begin(), secondaryCurrentOffset);
            time.insert(time.begin(), 0.0);
            currentWaveform.set_data(data);
            currentWaveform.set_time(time);
        } else {
            // DCM/boundary secondary voltage in the dot/start−end convention (ABT #101, matching the
            // ngspice extraction): +Vin/N_i while the switch conducts, −(Vout_i+Vd) while the
            // rectifier conducts (t_reset), then the idle tail — flat 0 (plain DCM) or the QR valley
            // arc −(Vout_i+Vd)·cos rising to +(Vout_i+Vd) at turn-on. Exact mirror of the primary's
            // custom shape, on the same timeline (the old SECONDARY_RECTANGULAR_WITH_DEADTIME
            // rendering put the on/off transition at a volt-second-fudged duty, out of sync with the
            // current waveform, and had no zero segment).
            std::vector<double> vdata{-minimumSecondaryVoltage, -minimumSecondaryVoltage,
                                      -maximumSecondaryVoltage, -maximumSecondaryVoltage};
            std::vector<double> vtime{0, tOn, tOn, tOn + tReset};
            if (qrRing) {
                append_arc(vdata, vtime, -maximumSecondaryVoltage, [](double p) { return std::cos(p); });
            } else {
                vdata.insert(vdata.end(), {0.0, 0.0});
                vtime.insert(vtime.end(), {tOn + tReset, period});
            }
            voltageWaveform.set_data(vdata);
            voltageWaveform.set_time(vtime);
            voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
            // DCM: the rectifier conducts only for t_sec (≤ toff), the reflected secondary current ramping
            // from its peak down to zero. With the corrected ripple above, secondaryCurrentPeaktoPeak IS the
            // physical reflected peak (= N_i·powerDivider_i·I_pri_pk; the primary offset is 0 in DCM).
            // Confine the falling ramp to t_sec via a derived dead time so the full-period average equals
            // the load current Iout_i: <i_sec> = (I_pk/2)·(t_sec·fsw) = Iout_i. The dead time is floored at
            // zero: at the CCM/DCM boundary t_sec fills the whole off-window (t_sec > toff cannot happen
            // physically — it IS the boundary condition).
            // NOTE: MKF's analytical Flyback.cpp leaves deadTime=0 here and the secondary integrates to
            // (I_pk/2)·(1−D) ≠ Iout (a latent bug; MKF only checks secondary-avg in its ngspice path). KH
            // owns the converter solvers now and enforces the correct physics, matching the ngspice waveform.
            const double secondaryPeakCurrent = secondaryCurrentPeaktoPeak;
            const double secondaryConductionTime = 2.0 * outputCurrents[i] / (secondaryPeakCurrent * switchingFrequency);
            const double secondaryDeadTime = std::max(0.0, period - tOn - secondaryConductionTime);
            currentWaveform = WP::create_waveform(Lbl::FLYBACK_SECONDARY_WITH_DEADTIME, secondaryPeakCurrent, switchingFrequency, dutyCycle, 0.0, secondaryDeadTime);
        }
        // MAS convention for a flyback output: the rectifier conducts while the dot-reference secondary voltage
        // is NEGATIVE (the flux falls), so the delivered current flows INTO the dotted terminal, and that is its
        // POSITIVE direction: N_p i_p + N_s i_s is the continuous magnetizing ampere-turns. The shapes above are
        // already that current. The label stays CUSTOM (as since 2026-09-24), so consumers read the samples.
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Secondary " + std::to_string(i)));
    }
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}

namespace {
// What a transformer's leakage adds around the power interval of a hard-switched converter (ABT #4227): after turn-on
// the winding voltage first takes the primary current up through the leakage (`ramp`, the secondary still freewheeling),
// then the output gets the coupling's share of it less what the leakage takes for the inductor's ripple (`power`); after
// turn-off the clamped winding gives those extra volt-seconds back (`fall`, at `fallVoltage`). Without leakage: 0, the
// ideal time, 0. The designs drive the switch for the same time (commutation::winding_swing).
struct LeakageTiming {
    double coupling, ramp, power, fall;
    double on() const { return ramp + power; }
    double share(double idealTime) const { return idealTime / power; }   // of the ideal secondary voltage, while powering
};
LeakageTiming leakage_timing(double leakage, double magnetizingInductance, double windingVoltage, double fallVoltage,
                             const commutation::Swing& swing, double idealTime, double period, const std::string& who) {
    if (leakage == 0.0) return {1.0, 0.0, idealTime, 0.0};
    if (!(leakage > 0.0)) throw std::invalid_argument(who + "the leakage inductance must be >= 0, got " + std::to_string(leakage));
    const double valley = std::max(0.0, swing.toValley);
    LeakageTiming t{};
    t.coupling = commutation::coupling(leakage, magnetizingInductance, who);
    t.ramp = commutation::lost_duty(leakage, windingVoltage, valley, 1.0 / period) * period;
    t.power = idealTime / t.coupling + commutation::lost_duty(leakage, windingVoltage, swing.toPeak - valley, 1.0 / period) * period;
    t.fall = (t.on() - idealTime) * windingVoltage / fallVoltage;
    return t;
}
// The primary-side voltages of the forward family: +V while the switch is on, -Vr over the reset, 0 after it.
MAS::Waveform forward_primary_voltage(double v, double vr, const LeakageTiming& lk, double resetTime, double period) {
    const double off = lk.on(), end = off + lk.fall + resetTime;
    MAS::Waveform w;
    w.set_data(std::vector<double>{0, v, v, -vr, -vr, 0, 0});
    w.set_time(std::vector<double>{0, 0, off, off, end, end, period});
    w.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    return w;
}
// A secondary's: nothing while its rectifiers commutate (ramp, fall), what the leakage leaves in between, then the reset's.
MAS::Waveform forward_secondary_voltage(double v, double vr, const LeakageTiming& lk, double idealTime, double resetTime, double period) {
    if (lk.ramp == 0.0) return forward_primary_voltage(v, vr, lk, resetTime, period);
    const double off = lk.on(), start = off + lk.fall, end = start + resetTime;
    MAS::Waveform w;
    const double seen = v * lk.share(idealTime);
    w.set_data(std::vector<double>{0, 0, seen, seen, 0, 0, -vr, -vr, 0, 0});
    w.set_time(std::vector<double>{0, lk.ramp, lk.ramp, off, off, start, start, end, end, period});
    w.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    return w;
}
// A period of `w` (corners, jumps allowed) as 128 samples, each its average over the sample's interval: the way a simulated
// period is recorded (ConverterExtract). For a commutation pulse about as short as one interval, whose single samples
// would misstate its charge.
MAS::Waveform interval_averaged(const MAS::Waveform& w, double period) {
    constexpr int kSamples = 128;
    const std::vector<double> y = w.get_data(), t = w.get_time().value();
    const double step = period / kSamples;
    std::vector<double> data(kSamples, 0.0), time(kSamples);
    for (int k = 0; k < kSamples; ++k) time[k] = k * step;
    const auto add = [&](int k, double from, double to) {   // the area of w over [from, to] into sample k
        for (size_t p = 1; p < t.size(); ++p) {
            const double a = std::max(from, t[p - 1]), b = std::min(to, t[p]);
            if (!(b > a)) continue;
            const double slope = (y[p] - y[p - 1]) / (t[p] - t[p - 1]);
            data[k] += (y[p - 1] + slope * (0.5 * (a + b) - t[p - 1])) * (b - a) / step;
        }
    };
    add(0, 0.0, 0.5 * step);
    add(0, period - 0.5 * step, period);   // the first interval is centred on 0
    for (int k = 1; k < kSamples; ++k) add(k, (k - 0.5) * step, (k + 0.5) * step);
    MAS::Waveform out;
    out.set_data(data);
    out.set_time(time);
    out.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    return out;
}
// `held`: how long after turn-off the switching node still falls and the current keeps its peak (active clamp).
MAS::Waveform forward_secondary_current(double low, double high, const LeakageTiming& lk, double frequency, double held = 0.0) {
    const double period = 1.0 / frequency;
    if (lk.ramp == 0.0)
        return WP::create_waveform(MAS::WaveformLabel::FLYBACK_PRIMARY, high - low, frequency, lk.power / period, low, 0);
    MAS::Waveform w;
    w.set_data(std::vector<double>{0, low, high, high, 0, 0});
    w.set_time(std::vector<double>{0, lk.ramp, lk.on(), lk.on() + held, lk.on() + held + lk.fall, period});
    w.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
    return w;
}
}  // namespace

// Ported from MKF converter_models/SingleSwitchForward.cpp:43.
MAS::OperatingPoint analytical_forward(double inputVoltage,
                                       const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios,
                                       double switchingFrequency, double inductance,
                                       double mainOutputInductance, double currentRippleRatio,
                                       double diodeVoltageDrop, double leakageInductance) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        turnsRatios.size() != outputVoltages.size() + 1)
        throw std::invalid_argument("analytical_forward: need turnsRatios = [demag, sec0, …] "
                                    "(one demag entry + one per output)");

    double mainOutputCurrent = outputCurrents[0];
    double mainOutputVoltage = outputVoltages[0];
    double mainSecondaryTurnsRatio = turnsRatios[1];

    const double period = 1.0 / switchingFrequency;
    const ForwardTiming timing = forward_timing(inputVoltage, outputVoltages, outputCurrents,
                                                std::vector<double>(turnsRatios.begin() + 1, turnsRatios.end()),
                                                switchingFrequency, inductance, mainOutputInductance,
                                                currentRippleRatio, diodeVoltageDrop);
    // Demagnetization winding turns ratio n_d = N_p/N_d: during the reset the demag winding clamps Vin, so the
    // primary sees -n_d·Vin and the reset lasts t_d = t1/n_d (volt-second balance).
    const double demagTurnsRatio = turnsRatios[0];
    if (!(demagTurnsRatio > 0))
        throw std::invalid_argument("analytical_forward: demagnetization turns ratio must be > 0, got " +
                                    std::to_string(demagTurnsRatio));
    // Reset limit: the core must reset (t_d = t1/n_d) inside the off-time, t1 + t1/n_d <= T, so the switch duty
    // is limited to D_max = n_d/(1+n_d) (1/2 for the 1:1 demag winding). Above it the core walks into saturation.
    // A coded refusal: the caller can offer the largest Np/Ns that runs here, D_max·Vin/(Vo+Vd).
    const auto with_leakage = [&](double idealTime) {
        const double ripple = currentRippleRatio * mainOutputCurrent;   // discontinuous: it starts at 0
        const commutation::Swing swing = commutation::winding_swing(timing.dcm ? 0.5 * ripple : mainOutputCurrent, ripple, 0.0,
                                                                    mainSecondaryTurnsRatio);
        return leakage_timing(leakageInductance, inductance, inputVoltage, demagTurnsRatio * inputVoltage, swing,
                              idealTime, period, "analytical_forward: "); };
    const auto check_reset_limit = [&](double idealTime) {
        const double limit = demagTurnsRatio / (1.0 + demagTurnsRatio);
        const LeakageTiming lk = with_leakage(idealTime);
        const double duty = lk.on() / period;
        if (duty <= limit) return;
        // Every ratio scales with the main one; what the leakage takes goes with its inverse.
        const double seen = idealTime / lk.coupling, taken = lk.on() - seen;
        const double scale = commutation::ratio_for_duty(1.0, limit,
            [&](double x) { return (x * seen + taken / x) / period; },
            [&](double x) { return x * seen / period; }, "analytical_forward: ");
        const double maximumTurnsRatio = scale * mainSecondaryTurnsRatio;
        throw KirchhoffError(KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT,
            "analytical_forward: infeasible at Vin = " + std::to_string(inputVoltage) + " V: turns ratio Np/Ns = " +
            std::to_string(mainSecondaryTurnsRatio) + " needs a switch duty of " + std::to_string(duty) +
            ", above the reset limit Np/Nd/(1 + Np/Nd) = " + std::to_string(limit) +
            " the demagnetizing winding allows; the maximum turns ratio at this input is " +
            std::to_string(maximumTurnsRatio),
            duty, limit, maximumTurnsRatio);
    };
    double t1 = timing.t1Ccm;
    check_reset_limit(t1);

    double magnetizationCurrent = inputVoltage * t1 / inductance;
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    double maximumPrimaryCurrent = magnetizationCurrent / 2;
    // CCM/DCM detection convention (shared by the buck-derived-output solvers: two-switch forward,
    // push-pull, …). minimumPrimaryCurrent is the DCM discriminant: DCM is entered when it goes negative,
    // i.e. when the reflected load current falls below the magnetizing peak (Σ minSec/n < mag/2). This is
    // NOT the textbook output-inductor DCM boundary (Io < ΔIL/2 for a fixed Lo — Erickson & Maksimović §5),
    // because the model represents the output ripple as load-PROPORTIONAL (currentRippleRatio*Io), so minSec
    // never reaches zero. That representation is EXACT at the rated operating point these solvers are called
    // at (it is how Lo was sized) and only diverges under a light-load sweep, which the solvers don't do.
    // Accurate light-load DCM would need load-INDEPENDENT ripple (ΔIL = V_L·t_on/Lo) plus a minSec<0 test —
    // a deliberate cross-solver redesign, intentionally not undertaken here.

    std::vector<double> minimumSecondaryCurrents, maximumSecondaryCurrents;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
        double minSec = outputCurrents[i] - outputCurrentRipple / 2;
        double maxSec = outputCurrents[i] + outputCurrentRipple / 2;
        minimumSecondaryCurrents.push_back(minSec);
        maximumSecondaryCurrents.push_back(maxSec);
        size_t turnsRatioSecondaryIndex = 1 + i;  // skip the demagnetization winding
        minimumPrimaryCurrent += minSec / turnsRatios[turnsRatioSecondaryIndex];
        maximumPrimaryCurrent += maxSec / turnsRatios[turnsRatioSecondaryIndex];
    }

    if (minimumPrimaryCurrent < 0) {  // DCM (the same discriminant forward_timing evaluates)
        if (timing.dcmRadicandNegative)
            throw std::invalid_argument("analytical_forward: negative value under sqrt in DCM t1 calculation");
        t1 = timing.t1;
        check_reset_limit(t1);
        magnetizationCurrent = inputVoltage * t1 / inductance;   // the magnetizing ramp of the DCM on-time
        minimumPrimaryCurrent = 0;
        maximumPrimaryCurrent = magnetizationCurrent;
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
            minimumSecondaryCurrents[i] = 0;
            maximumSecondaryCurrents[i] = outputCurrentRipple;
            size_t turnsRatioSecondaryIndex = 1 + i;
            minimumPrimaryCurrent += minimumSecondaryCurrents[i] / turnsRatios[turnsRatioSecondaryIndex];
            maximumPrimaryCurrent += maximumSecondaryCurrents[i] / turnsRatios[turnsRatioSecondaryIndex];
        }
    } else {
        // CCM: the core is fully reset every cycle (the demag winding returns the magnetizing current to
        // zero), so the magnetizing current ramps 0 -> Vin·t1/L during t1 — it does NOT start at -m/2. The
        // symmetric -m/2 offset above is only the CCM/DCM discriminant; the emitted primary current is the
        // magnetizing ramp plus the reflected secondary current, so the ampere-turns stay continuous into the
        // demagnetization interval (i_m = m at t1 on both sides).
        minimumPrimaryCurrent = 0;
        maximumPrimaryCurrent = magnetizationCurrent;
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            minimumPrimaryCurrent += minimumSecondaryCurrents[i] / turnsRatios[1 + i];
            maximumPrimaryCurrent += maximumSecondaryCurrents[i] / turnsRatios[1 + i];
        }
    }

    const LeakageTiming lk = with_leakage(t1);
    double td = t1 / demagTurnsRatio;  // reset time: Vin·t1 = n_d·Vin·t_d
    double deadTime = period - lk.on() - lk.fall - td;
    if (deadTime < 0)
        throw std::invalid_argument("analytical_forward: the demagnetization interval t1/n_d (n_d = " +
                                    std::to_string(demagTurnsRatio) + ") does not fit in the off-time; the core "
                                    "cannot reset — lower the duty or the demag turns ratio");
    double actualDutyCycle = t1 / period;

    MAS::OperatingPoint operatingPoint;
    // Primary — explicit +Vin / −Vin / 0 voltage levels.
    {
        double primaryCurrentPeakToPeak = maximumPrimaryCurrent - minimumPrimaryCurrent;
        MAS::Waveform currentWaveform = WP::create_waveform(Lbl::FLYBACK_PRIMARY, primaryCurrentPeakToPeak,
                                                            switchingFrequency, actualDutyCycle, minimumPrimaryCurrent, deadTime);
        if (lk.ramp > 0.0) {
            currentWaveform = MAS::Waveform();
            currentWaveform.set_data(std::vector<double>{0, minimumPrimaryCurrent, maximumPrimaryCurrent, 0, 0});
            currentWaveform.set_time(std::vector<double>{0, lk.ramp, lk.on(), lk.on(), period});
            currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        }
        const MAS::Waveform voltageWaveform = forward_primary_voltage(inputVoltage, demagTurnsRatio * inputVoltage, lk, td, period);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    // Demagnetization winding, in the DOT reference (MAS convention): +Vin/n_d while the flux rises (on-time),
    // -Vin while it clamps the reset. Its current is the UNIPOLAR magnetizing-reset pulse (0 during the
    // on-time, then n_d·magnetizationCurrent ramping back to 0 during the reset interval) — PASSIVE and
    // positive (it flows into the dotted terminal; the winding returns the energy to Vin, v·i < 0). Its
    // baseline offset is 0 — NOT minimumPrimaryCurrent, which folds in the reflected secondary LOAD current
    // that flows only in the primary/secondaries, never in the diode-clamped demag winding.
    {
        MAS::Waveform currentWaveform = WP::create_waveform(Lbl::FLYBACK_SECONDARY_WITH_DEADTIME,
                                                            demagTurnsRatio * magnetizationCurrent,
                                                            switchingFrequency, actualDutyCycle, 0.0, deadTime);
        if (lk.ramp > 0.0) {   // it also takes the load's current until the rectifiers have commutated
            currentWaveform = MAS::Waveform();
            currentWaveform.set_data(std::vector<double>{0, 0, demagTurnsRatio * maximumPrimaryCurrent,
                                                         demagTurnsRatio * magnetizationCurrent, 0, 0});
            currentWaveform.set_time(std::vector<double>{0, lk.on(), lk.on(), lk.on() + lk.fall, lk.on() + lk.fall + td, period});
            currentWaveform.set_ancillary_label(Lbl::CUSTOM);
            currentWaveform = interval_averaged(currentWaveform, period);
        }
        const MAS::Waveform voltageWaveform = forward_primary_voltage(inputVoltage / demagTurnsRatio, inputVoltage, lk, td, period);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Demagnetization winding"));
    }
    // Secondaries
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        size_t turnsRatioSecondaryIndex = 1 + i;
        // Dot-reference secondary voltage = the primary voltage reflected by N_s/N_p at every instant:
        // +Vin/n during t1, -n_d·Vin/n during the reset, 0 in the dead time. (The RECTANGULAR_WITH_DEADTIME
        // builder rebalanced these levels over the period — 14 V instead of Vin/n = 12 V at 48 V / n = 4 — so
        // the delivered power no longer matched the load.)
        const double n_s = turnsRatios[turnsRatioSecondaryIndex];

        const MAS::Waveform currentWaveform = forward_secondary_current(minimumSecondaryCurrents[i], maximumSecondaryCurrents[i],
                                                                        lk, switchingFrequency);
        const MAS::Waveform voltageWaveform = forward_secondary_voltage(inputVoltage / n_s, demagTurnsRatio * inputVoltage / n_s,
                                                                        lk, t1, td, period);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Secondary " + std::to_string(i)));
    }
    return with_model_duty(std::move(operatingPoint), lk.on() / period);
}

// Ported from MKF converter_models/TwoSwitchForward.cpp:41.
MAS::OperatingPoint analytical_two_switch_forward(double inputVoltage,
                                                  const std::vector<double>& outputVoltages,
                                                  const std::vector<double>& outputCurrents,
                                                  const std::vector<double>& turnsRatios,
                                                  double switchingFrequency, double inductance,
                                                  double mainOutputInductance, double currentRippleRatio,
                                                  double diodeVoltageDrop, double leakageInductance) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        turnsRatios.size() != outputVoltages.size())
        throw std::invalid_argument("analytical_two_switch_forward: need one turnsRatio per output");

    double mainOutputCurrent = outputCurrents[0];
    double mainOutputVoltage = outputVoltages[0];
    double mainSecondaryTurnsRatio = turnsRatios[0];

    const double period = 1.0 / switchingFrequency;
    const ForwardTiming timing = forward_timing(inputVoltage, outputVoltages, outputCurrents, turnsRatios,
                                                switchingFrequency, inductance, mainOutputInductance,
                                                currentRippleRatio, diodeVoltageDrop);
    double t1 = timing.t1Ccm;
    if (t1 > period / 2)
        throw std::invalid_argument("analytical_two_switch_forward: T1 cannot be larger than period/2, wrong topology configuration");

    double magnetizationCurrent = inputVoltage * t1 / inductance;
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    double maximumPrimaryCurrent = magnetizationCurrent / 2;

    std::vector<double> minimumSecondaryCurrents, maximumSecondaryCurrents;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
        double minSec = outputCurrents[i] - outputCurrentRipple / 2;
        double maxSec = outputCurrents[i] + outputCurrentRipple / 2;
        minimumSecondaryCurrents.push_back(minSec);
        maximumSecondaryCurrents.push_back(maxSec);
        minimumPrimaryCurrent += minSec / turnsRatios[i];
        maximumPrimaryCurrent += maxSec / turnsRatios[i];
    }

    if (minimumPrimaryCurrent < 0) {  // DCM (the same discriminant forward_timing evaluates)
        if (timing.dcmRadicandNegative)
            throw std::invalid_argument("analytical_two_switch_forward: negative value under sqrt in DCM t1 calculation");
        t1 = timing.t1;
        if (t1 > period / 2)
            throw std::invalid_argument("analytical_two_switch_forward: T1 cannot be larger than period/2, wrong topology configuration");
        magnetizationCurrent = inputVoltage * t1 / inductance;   // the magnetizing ramp of the DCM on-time
        minimumPrimaryCurrent = 0;
        maximumPrimaryCurrent = magnetizationCurrent;
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
            minimumSecondaryCurrents[i] = 0;
            maximumSecondaryCurrents[i] = outputCurrentRipple;
            minimumPrimaryCurrent += minimumSecondaryCurrents[i] / turnsRatios[i];
            maximumPrimaryCurrent += maximumSecondaryCurrents[i] / turnsRatios[i];
        }
    }
    if (minimumPrimaryCurrent > 0) {   // CCM (the discriminant above, unchanged)
        // CCM: the two clamp diodes reset the core to zero every cycle, so the magnetizing current ramps
        // 0 -> Vin·t1/L during t1 (not -m/2 -> +m/2; the symmetric offset is only the CCM/DCM discriminant).
        // The primary current = magnetizing ramp + reflected secondary current, continuous in ampere-turns
        // into the reset interval, where the primary carries the magnetizing current back to zero.
        minimumPrimaryCurrent = 0;
        maximumPrimaryCurrent = magnetizationCurrent;
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            minimumPrimaryCurrent += minimumSecondaryCurrents[i] / turnsRatios[i];
            maximumPrimaryCurrent += maximumSecondaryCurrents[i] / turnsRatios[i];
        }
    }

    double minimumPrimarySideTransformerVoltage = -inputVoltage - 2 * diodeVoltageDrop;
    double maximumPrimarySideTransformerVoltage = inputVoltage;
    // Reset time from volt-second balance against the diode-clamped reset voltage (Vin + 2 Vd).
    double td = t1 * inputVoltage / (inputVoltage + 2 * diodeVoltageDrop);
    const LeakageTiming lk = leakage_timing(leakageInductance, inductance, inputVoltage, inputVoltage + 2 * diodeVoltageDrop,
                                            {minimumSecondaryCurrents[0] / mainSecondaryTurnsRatio,
                                             maximumSecondaryCurrents[0] / mainSecondaryTurnsRatio}, t1, period, "analytical_two_switch_forward: ");
    if (lk.on() + lk.fall + td > period)
        throw std::invalid_argument("analytical_two_switch_forward: the reset interval does not fit in the off-time");

    MAS::OperatingPoint operatingPoint;
    // Primary (single combined winding)
    {
        MAS::Waveform currentWaveform, voltageWaveform;
        // Both modes: magnetizing + reflected load during t1, then the magnetizing current alone returning to
        // zero through the clamp diodes during the reset (the DCM branch used to drop the reset ramp, which
        // broke the magnetizing ampere-turns at t1).
        // The leading (0, 0) point makes the t = 0 edge read "before the step", exactly as the secondary's
        // FLYBACK_PRIMARY shape does — so the resampled winding currents stay ampere-turn consistent there.
        currentWaveform.set_data(std::vector<double>{0, minimumPrimaryCurrent, maximumPrimaryCurrent, magnetizationCurrent, 0, 0});
        currentWaveform.set_time(std::vector<double>{0, lk.ramp, lk.on(), lk.on() + lk.fall, lk.on() + lk.fall + td, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        voltageWaveform = forward_primary_voltage(maximumPrimarySideTransformerVoltage, -minimumPrimarySideTransformerVoltage, lk, td, period);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    double actualDutyCycle = t1 / period;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        // Dot-reference secondary voltage = the primary voltage reflected by N_s/N_p at every instant (the
        // RECTANGULAR_WITH_DEADTIME builder rebalanced the levels over the period, off by ~17 %).
        const double n_s = turnsRatios[i];

        const MAS::Waveform currentWaveform = forward_secondary_current(minimumSecondaryCurrents[i], maximumSecondaryCurrents[i],
                                                                        lk, switchingFrequency);
        const MAS::Waveform voltageWaveform = forward_secondary_voltage(maximumPrimarySideTransformerVoltage / n_s,
                                                                        -minimumPrimarySideTransformerVoltage / n_s, lk, t1, td, period);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Secondary " + std::to_string(i)));
    }
    return with_model_duty(std::move(operatingPoint), lk.on() / period);
}

// Ported from MKF converter_models/PushPull.cpp:71. Vectorized for N isolated outputs (ABT #86):
// each rail gets its OWN center-tapped secondary pair — "Secondary i Half 1/2" — sized from that
// rail's turns ratio / current / ripple; the two primary halves carry the SUM of every rail's
// reflected current. For a single output the auxiliary loop reproduces the canonical four
// center-tapped windings byte-for-byte. DCM is modeled for the single-output case only.
MAS::OperatingPoint analytical_push_pull(double inputVoltage,
                                         const std::vector<double>& outputVoltages,
                                         const std::vector<double>& outputCurrents,
                                         const std::vector<double>& turnsRatios,
                                         double switchingFrequency, double inductance,
                                         double mainOutputInductance, double currentRippleRatio,
                                         double diodeVoltageDrop, double leakageInductance) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        turnsRatios.size() != outputVoltages.size())
        throw std::invalid_argument("analytical_push_pull: need one turnsRatio per output");

    const double mainOutputVoltage = outputVoltages[0];
    const double mainOutputCurrent = outputCurrents[0];
    const double mainSecondaryTurnsRatio = turnsRatios[0];
    const double inductorCurrentRipple = currentRippleRatio * mainOutputCurrent;   // main-rail ΔI (DCM branch)
    const double outputInductance = mainOutputInductance;                          // main-rail Lo (DCM branch)
    const double period = 1.0 / switchingFrequency;
    if (!(mainSecondaryTurnsRatio > 0))
        throw std::invalid_argument("analytical_push_pull: turns ratio must be > 0, got " +
                                    std::to_string(mainSecondaryTurnsRatio));
    const PushPullTiming timing = push_pull_timing(inputVoltage, outputVoltages, outputCurrents, turnsRatios,
                                                   switchingFrequency, inductance, mainOutputInductance,
                                                   currentRippleRatio, diodeVoltageDrop);
    double t1 = timing.t1Ccm;
    if (t1 > period / 2) {
        // Each switch conducts for t1 per half period; the centre-tapped push-pull delivers
        // Vo + Vd = 2·D·Vin/N with D = t1/T <= 0.5, so this operating point needs D = N(Vo+Vd)/(2·Vin) > 0.5.
        const double neededDuty = mainSecondaryTurnsRatio * (mainOutputVoltage + diodeVoltageDrop) / (2.0 * inputVoltage);
        const double maximumTurnsRatio = inputVoltage / (mainOutputVoltage + diodeVoltageDrop);
        throw std::invalid_argument("analytical_push_pull: infeasible at Vin = " + std::to_string(inputVoltage) +
                                    " V: turns ratio N = " + std::to_string(mainSecondaryTurnsRatio) +
                                    " needs a per-switch duty N(Vo+Vd)/(2 Vin) = " + std::to_string(neededDuty) +
                                    " > 0.5; the maximum turns ratio at this input is Vin/(Vo+Vd) = " +
                                    std::to_string(maximumTurnsRatio));
    }

    double magnetizationCurrent = inputVoltage * t1 / inductance;
    // Per-rail secondary current extremes + running total of the reflected primary current. The two
    // primary halves see Σ_i (i_sec,i / N_i) ± magnetizing (DCM discriminant: minimumPrimaryCurrent < 0
    // when the reflected load falls below the magnetizing peak — see the note in analytical_forward).
    std::vector<double> minSec(outputVoltages.size()), maxSec(outputVoltages.size());
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    double maximumPrimaryCurrent =  magnetizationCurrent / 2;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        const double ripple_i = currentRippleRatio * outputCurrents[i];
        minSec[i] = outputCurrents[i] - ripple_i / 2;
        maxSec[i] = outputCurrents[i] + ripple_i / 2;
        minimumPrimaryCurrent += minSec[i] / turnsRatios[i];
        maximumPrimaryCurrent += maxSec[i] / turnsRatios[i];
    }
    const double minimumSecondaryCurrent = minSec[0], maximumSecondaryCurrent = maxSec[0];  // DCM branch aliases

    MAS::OperatingPoint operatingPoint;
    // The per-winding shapes below are written in each winding's OWN "positive while conducting" reference.
    // MAS convention: Primary Half 1 and Secondary Half 2 conduct in the first half period, Primary Half 2 and
    // Secondary Half 1 in the second, so the latter pair is brought to the former's dot reference by negating
    // BOTH voltage and current (toDotReference). The dots are the TAS "start" pins build_push_pull_tas wires:
    // Primary Half 1 starts at Q1's drain, so while Q1 conducts its dot-reference voltage is −Vin — every
    // winding is therefore emitted with the opposite sign of the first-half-positive shapes (all together,
    // which keeps the ampere-turn identity): the first pair negated, the second pair as written. Then every
    // winding voltage is in phase, the primary halves are PASSIVE and the secondary halves SOURCE, and
    // i_m = i_P1 + i_P2 - (i_S1 + i_S2)/N is the continuous ±m/2 magnetizing triangle.
    auto pushCustom = [&](const std::vector<double>& iData, const std::vector<double>& iTime,
                          const std::vector<double>& vData, const std::vector<double>& vTime,
                          const std::string& name, bool toDotReference) {
        MAS::Waveform currentWaveform, voltageWaveform;
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        currentWaveform.set_data(toDotReference ? iData : negated(iData));
        currentWaveform.set_time(iTime);
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        voltageWaveform.set_data(toDotReference ? vData : negated(vData));
        voltageWaveform.set_time(vTime);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, name));
    };

    if (minimumPrimaryCurrent > 0) {  // CCM
        double minPriI = minimumPrimaryCurrent, maxPriI = maximumPrimaryCurrent;
        const double minPriV = -inputVoltage, maxPriV = inputVoltage, half = period / 2;
        // With leakage (LeakageTiming): the current ramps up while the secondary still freewheels; after turn-off the
        // other half's body diode takes it back down against Vin, until the other switch turns on at the latest.
        LeakageTiming lk = leakage_timing(leakageInductance, inductance, inputVoltage, inputVoltage,
            commutation::winding_swing(outputCurrents[0], maxSec[0] - minSec[0],
                                       0.5 * (minSec[0] + turnsRatios[0] * magnetizationCurrent / 2), turnsRatios[0]),
                                          t1, period, "analytical_push_pull: ");
        if (lk.on() > half)
            throw std::invalid_argument("analytical_push_pull: infeasible at Vin = " + std::to_string(inputVoltage) + " V: with "
                                        "the transformer's leakage a switch has to stay on for " + std::to_string(lk.on() / period) +
                                        " of the period, above 0.5; lower the turns ratio or the leakage");
        lk.fall = std::min(lk.fall, half - lk.on());
        const double on = lk.on(), quiet = on + lk.fall;
        const std::vector<double> priVTime{0, on, on, quiet, quiet, half, half, half + on, half + on, half + quiet, half + quiet, period};
        const std::vector<double> priV{maxPriV, maxPriV, minPriV, minPriV, 0, 0, minPriV, minPriV, maxPriV, maxPriV, 0, 0};
        pushCustom({0, minPriI, maxPriI, 0, 0, 0, -maxPriI, 0, 0},
                   {0, lk.ramp, on, on, half, half + on, half + on, half + quiet, period}, priV, priVTime, "Primary Half 1", false);
        pushCustom({0, 0, -maxPriI, 0, 0, minPriI, maxPriI, 0, 0},
                   {0, on, on, quiet, half, half + lk.ramp, half + on, half + on, period}, negated(priV), priVTime, "Primary Half 2", true);
        // Per-rail center-tapped secondary pair. Each half anchors its freewheel share to that rail's
        // MAXIMUM secondary current (the shared magnetizing splits equally across both halves), with the
        // decay term using that rail's OWN inductor ripple. Generalizes the historical Secondary 0 pair.
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            const double N_i = turnsRatios[i];
            const double ripple_i = currentRippleRatio * outputCurrents[i];
            const double minSecT1OfFET = minSec[i], maxSecT1OfFET = maxSec[i];
            const double minSecT2Other = (maxSec[i] / N_i + magnetizationCurrent / 2) / 2 * N_i - ripple_i / 2;
            const double maxSecT2Other = (maxSec[i] / N_i + magnetizationCurrent / 2) / 2 * N_i;
            const double minSecT2OfFET = minSec[i] - minSecT2Other;
            const double maxSecT2OfFET = maxSec[i] - maxSecT2Other;
            const double secV = lk.share(t1) * inputVoltage / N_i;
            const std::vector<double> secVTime{0, lk.ramp, lk.ramp, on, on, half + lk.ramp, half + lk.ramp, half + on, half + on, period};
            const std::vector<double> secVFirst{0, 0, secV, secV, 0, 0, -secV, -secV, 0, 0};   // positive in the first half
            const std::vector<double> secTime{0, lk.ramp, on, quiet, half, half + lk.ramp, half + on, half + quiet, period};
            const std::string tag = "Secondary " + std::to_string(i);
            pushCustom({minSecT2OfFET, 0, 0, maxSecT2Other, minSecT2Other, minSecT1OfFET, maxSecT1OfFET, maxSecT2OfFET, minSecT2OfFET},
                       secTime, negated(secVFirst), secVTime, tag + " Half 1", true);
            pushCustom({minSecT2Other, minSecT1OfFET, maxSecT1OfFET, maxSecT2OfFET, minSecT2OfFET, 0, 0, maxSecT2Other, minSecT2Other},
                       secTime, secVFirst, secVTime, tag + " Half 2", false);
        }
        t1 = on;   // the time a switch is on
    } else {  // DCM
        if (outputVoltages.size() > 1)
            throw std::invalid_argument("analytical_push_pull: multi-output DCM is not modeled — "
                                        "design the push-pull in CCM (raise load / Lm) or use a single output");
        const double outputVoltage = mainOutputVoltage, outputCurrent = mainOutputCurrent;
        double t1d = timing.t1;   // push_pull_timing's DCM on-time (same discriminant as above)
        double t2 = t1d * (inputVoltage / mainSecondaryTurnsRatio) / (outputVoltage + diodeVoltageDrop) - t1d;
        if (t1d + t2 > period / 2)
            throw std::invalid_argument("analytical_push_pull: T1 + T2 cannot be larger than period/2, wrong topology configuration");
        t1 = t1d;

        double maxSecCurrent = inductorCurrentRipple;
        double minPriI = 0;
        double maxPriI = inductorCurrentRipple / mainSecondaryTurnsRatio + magnetizationCurrent / 2;
        double minPriV = -inputVoltage, maxPriV = inputVoltage;

        double maxSecT1OfFET = maxSecCurrent;
        double minSecT2Other = (maxSecCurrent / mainSecondaryTurnsRatio + magnetizationCurrent / 2) / 2 * mainSecondaryTurnsRatio - inductorCurrentRipple / 2;
        double maxSecT2Other = (maxSecCurrent / mainSecondaryTurnsRatio + magnetizationCurrent / 2) / 2 * mainSecondaryTurnsRatio;
        double minSecT2OfFET = 0;
        double maxSecT2OfFET = maxSecCurrent - maxSecT2Other;
        double minSecV = -inputVoltage / mainSecondaryTurnsRatio, maxSecV = inputVoltage / mainSecondaryTurnsRatio;

        double minPriVT3 = -(outputVoltage + diodeVoltageDrop) * mainSecondaryTurnsRatio;
        double maxPriVT3 = (outputVoltage + diodeVoltageDrop) * mainSecondaryTurnsRatio;
        double maxSecT3 = maxSecT2Other - maxSecT2OfFET;
        double minSecVT3 = -outputVoltage - diodeVoltageDrop;
        double maxSecVT3 = outputVoltage + diodeVoltageDrop;

        pushCustom({minPriI, maxPriI, 0, 0}, {0, t1, t1, period},
                   {maxPriV, maxPriV, 0, 0, minPriVT3, minPriVT3, minPriV, minPriV, 0, 0, maxPriVT3, maxPriVT3},
                   {0, t1, t1, t1 + t2, t1 + t2, period / 2, period / 2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period / 2 + t1 + t2, period},
                   "Primary Half 1", false);
        pushCustom({0, minPriI, maxPriI, 0, 0}, {0, period / 2, period / 2 + t1, period / 2 + t1, period},
                   {minPriV, minPriV, 0, 0, maxPriVT3, maxPriVT3, maxPriV, maxPriV, 0, 0, minPriVT3, minPriVT3},
                   {0, t1, t1, t1 + t2, t1 + t2, period / 2, period / 2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period / 2 + t1 + t2, period},
                   "Primary Half 2", true);
        pushCustom({0, 0, maxSecT2Other, minSecT2Other, maxSecT3, 0, maxSecT1OfFET, maxSecT2OfFET, minSecT2OfFET, 0},
                   {0, t1, t1, t1 + t2, t1 + t2, period / 2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period},
                   {minSecV, minSecV, 0, 0, maxSecVT3, maxSecVT3, maxSecV, maxSecV, 0, 0, minSecVT3, minSecVT3},
                   {0, t1, t1, t1 + t2, t1 + t2, period / 2, period / 2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period / 2 + t1 + t2, period},
                   "Secondary 0 Half 1", true);
        pushCustom({0, maxSecT1OfFET, maxSecT2OfFET, minSecT2OfFET, 0, maxSecT2Other, minSecT2Other, maxSecT3, 0},
                   {0, t1, t1, t1 + t2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period / 2 + t1 + t2, period},
                   {maxSecV, maxSecV, 0, 0, minSecVT3, minSecVT3, minSecV, minSecV, 0, 0, maxSecVT3, maxSecVT3},
                   {0, t1, t1, t1 + t2, t1 + t2, period / 2, period / 2, period / 2 + t1, period / 2 + t1, period / 2 + t1 + t2, period / 2 + t1 + t2, period},
                   "Secondary 0 Half 2", false);
    }
    // The per-switch duty: each switch conducts for t1 of the period (t1 <= T/2).
    return with_model_duty(std::move(operatingPoint), t1 / period);
}

// Weinberg helpers (ported from MKF Weinberg.cpp:19-112).
static double weinberg_conversion_ratio_boost(double dutyCycle, double turnsRatio) {
    if (turnsRatio <= 0.0) throw std::invalid_argument("analytical_weinberg: turnsRatio must be > 0");
    double oneMinusD = 1.0 - dutyCycle;
    if (oneMinusD <= 1e-6) throw std::invalid_argument("analytical_weinberg: D too close to 1 — singular gain");
    return 1.0 / (2.0 * turnsRatio * oneMinusD);
}
static double weinberg_duty_cycle(double inputVoltage, double outputVoltage, double turnsRatio,
                                  double diodeVoltageDrop, double efficiency, double maximumDutyCycle) {
    if (inputVoltage <= 0) throw std::invalid_argument("analytical_weinberg: input voltage must be > 0");
    if (outputVoltage <= 0) throw std::invalid_argument("analytical_weinberg: outputVoltage must be > 0");
    if (turnsRatio <= 0) throw std::invalid_argument("analytical_weinberg: turnsRatio must be > 0");
    double M = (outputVoltage + diodeVoltageDrop) / (inputVoltage * efficiency);
    double dBoost = 1.0 - 1.0 / (2.0 * turnsRatio * M);
    if (dBoost > 0.5) {
        if (dBoost >= maximumDutyCycle - 0.01)
            throw std::invalid_argument("analytical_weinberg: D exceeds maximumDutyCycle");
        return dBoost;
    }
    double dBuck = 0.5 * turnsRatio * M;
    if (dBuck >= 0.5) return 0.5;
    if (dBuck <= 1e-3) throw std::invalid_argument("analytical_weinberg: D <= 0.001 — converter would lose regulation");
    return dBuck;
}

// Ported from MKF converter_models/Weinberg.cpp:182 (the Primary + Secondary excitations only;
// the variant only affects diagnostic switch-stress, not the winding waveforms).
MAS::OperatingPoint analytical_weinberg(double inputVoltage, double outputVoltage,
                                        double outputCurrent, double switchingFrequency,
                                        double inductance, double turnsRatio,
                                        double diodeVoltageDrop, double efficiency,
                                        bool bridgeVariant, double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;
    if (!(inductance > 0)) throw std::invalid_argument("analytical_weinberg: input inductance L1 must be > 0");
    if (!(switchingFrequency > 0)) throw std::invalid_argument("analytical_weinberg: switching frequency must be > 0");
    const double D = weinberg_duty_cycle(inputVoltage, outputVoltage, turnsRatio, diodeVoltageDrop, kRunningEfficiency,
                                         maximumDutyCycle);
    // The classic Weinberg carries TWO magnetics fed only through the switches: the 1:1 input coupled
    // inductor L1 (one half in series with each T1 primary half) and the push-pull transformer T1. With both
    // switches OFF the L1 current has no path, so the buck-like regime (D < 0.5, no overlap) needs an extra
    // L1 freewheel winding + diode that this model (and the Kirchhoff deck) does not have. Refuse it rather
    // than emit waveforms that violate the ampere-turn balance.
    if (D < 0.5 - 1e-9)
        throw std::invalid_argument("analytical_weinberg: the operating point needs D = " + std::to_string(D) +
                                    " < 0.5 (buck regime, M = 2D/n); the classic Weinberg (L1 "
                                    "fed only through the switches) is modelled in the boost regime D >= 0.5 only — "
                                    "lower the turns ratio n so M = 1/(2·n·(1−D)) lands D above 0.5");
    // Boost regime, M = (Vo+Vd)/Vin = 1/(2·n·(1−D)). The secondaries deliver n·Iin during 2·(1−D)·T, so
    // ampere-turn balance fixes Iin = Iout/(2n(1−D)) = Iout·M; the stated efficiency adds its margin once:
    // Vin·Iin = (Vo+Vd)·Iout/η.
    const double M = weinberg_conversion_ratio_boost(D, turnsRatio);
    const double Iin = outputCurrent * M / efficiency;
    const double n = turnsRatio;
    const double period = 1.0 / switchingFrequency, half = period / 2.0;
    const double tOv = (2.0 * D - 1.0) * half;      // each overlap (both switches on), twice per period
    const double tS = half - tOv;                    // each single conduction, = (1−D)·T
    if (!(tS > 0)) throw std::invalid_argument("analytical_weinberg: D = 1 leaves no single-conduction interval");
    // L1 (flux of the 1:1 coupled pair, referred to one winding): +Vin during each overlap, −vReset during each
    // single conduction (volt-second balanced: vReset = Vin·tOv/tS = n(Vo+Vd) − Vin at η = 1). Its total
    // current iL = i_L1a + i_L1b is the triangle Iin ± ΔI/2 at 2·fsw, ΔI = Vin·tOv/L1.
    const double vReset = inputVoltage * tOv / tS;
    const double dI = inputVoltage * tOv / inductance;
    const double iMin = Iin - dI / 2.0, iMax = Iin + dI / 2.0;
    // T1 is clamped by the conducting rectifier: ±(Vo+Vd) on the secondary, ±n(Vo+Vd) on each primary half
    // while ONE switch conducts, 0 during the overlaps (the two primary MMFs cancel).
    const double vSecLevel = outputVoltage + diodeVoltageDrop;
    const double vPriLevel = n * vSecLevel;

    // Exact piecewise-linear shapes on the switching events 0, tOv, T/2, T/2+tOv, T:
    //   overlap         : each primary / L1 half carries iL/2 (equal and opposite T1 MMFs), secondaries 0;
    //   single A (B off): primary a and L1a carry the whole iL (L1's MMF is conserved at B's turn-off),
    //                     secondary a carries n·iL — the T1 ampere-turns balance at every instant;
    //   single B        : the mirror on the b halves.
    const std::vector<double> t{0.0, tOv, tOv, half, half, half + tOv, half + tOv, period};
    const std::vector<double> iA{iMin / 2, iMax / 2, iMax, iMin, iMin / 2, iMax / 2, 0.0, 0.0};
    const std::vector<double> iB{iMin / 2, iMax / 2, 0.0, 0.0, iMin / 2, iMax / 2, iMax, iMin};
    const std::vector<double> sA{0.0, 0.0, n * iMax, n * iMin, 0.0, 0.0, 0.0, 0.0};
    const std::vector<double> sB{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, n * iMax, n * iMin};
    const std::vector<double> vL1{inputVoltage, inputVoltage, -vReset, -vReset, inputVoltage, inputVoltage, -vReset, -vReset};
    const std::vector<double> vPri{0.0, 0.0, vPriLevel, vPriLevel, 0.0, 0.0, -vPriLevel, -vPriLevel};
    const std::vector<double> vSec{0.0, 0.0, vSecLevel, vSecLevel, 0.0, 0.0, -vSecLevel, -vSecLevel};
    auto wf = [&](const std::vector<double>& d) {
        MAS::Waveform w; w.set_ancillary_label(Lbl::CUSTOM); w.set_data(d); w.set_time(t); return w; };

    // Emitted in the MAS convention. L1: both windings primary-side, same sense, PASSIVE, i_m(L1) = iL. T1: the
    // b halves are wound opposite to the a halves, so in the common dot reference their voltage equals the a
    // half's and their conducting current is NEGATIVE (primary b passive, secondary b source). The dots are the
    // TAS "start" pins build_weinberg_tas wires: primary a starts at Q1's drain, so while Q1 conducts
    // (single A) the dot-reference primary voltage is −n(Vo+Vd) and its current negative — the T1 shapes above
    // are therefore emitted NEGATED (all windings together, which keeps the ampere-turn identity), matching
    // the simulated V(start)−V(end) and branch currents of the deck.
    MAS::OperatingPoint operatingPoint;
    auto& exc = operatingPoint.get_mutable_excitations_per_winding();
    exc.push_back(WP::complete_excitation(wf(iA), wf(vL1), switchingFrequency, "L1 primary a"));
    exc.push_back(WP::complete_excitation(wf(iB), wf(vL1), switchingFrequency, "L1 primary b"));
    // The bridge variant (ABT #88) drives the same two halves in SERIES from a 4-switch H-bridge; the per-half
    // voltage and current are unchanged (only the switch that carries them differs).
    const char* priDrive = bridgeVariant ? "bridge" : "push-pull";
    exc.push_back(WP::complete_excitation(wf(negated(iA)), wf(negated(vPri)), switchingFrequency, std::string("T1 ") + priDrive + " primary a"));
    exc.push_back(WP::complete_excitation(wf(iB), wf(negated(vPri)), switchingFrequency, std::string("T1 ") + priDrive + " primary b"));
    exc.push_back(WP::complete_excitation(wf(negated(sA)), wf(negated(vSec)), switchingFrequency, "T1 secondary a"));
    exc.push_back(WP::complete_excitation(wf(sB), wf(negated(vSec)), switchingFrequency, "T1 secondary b"));
    // D is each switch's own duty (>= 0.5: the two conduction intervals overlap).
    return with_model_duty(std::move(operatingPoint), D);
}

// SEPIC/Cuk/Zeta share the same CCM duty: D = (Vo+Vd)·n / (Vin·η + (Vo+Vd)·n), η = kRunningEfficiency for the waveforms.
static double single_inductor_duty_cycle(double inputVoltage, double outputVoltage, double diodeVoltageDrop,
                                         double efficiency, double turnsRatio, double maximumDutyCycle,
                                         const char* who) {
    if (inputVoltage <= 0) throw std::invalid_argument(std::string(who) + ": input voltage must be > 0");
    if (outputVoltage <= 0) throw std::invalid_argument(std::string(who) + ": Vo must be > 0");
    double reflectedVo = (outputVoltage + diodeVoltageDrop) * turnsRatio;
    double dutyCycle = reflectedVo / (reflectedVo + inputVoltage * efficiency);
    if (dutyCycle > maximumDutyCycle * 1.01)
        throw std::invalid_argument(std::string(who) + ": duty cycle exceeds maximumDutyCycle");
    return dutyCycle;
}

// Ported from MKF converter_models/Sepic.cpp:97.
MAS::OperatingPoint analytical_sepic(double inputVoltage, double outputVoltage,
                                     double outputCurrent, double switchingFrequency,
                                     double inductanceL1, double diodeVoltageDrop, double efficiency,
                                     double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;
    double dutyCycle = single_inductor_duty_cycle(inputVoltage, outputVoltage, diodeVoltageDrop, kRunningEfficiency, 1.0, maximumDutyCycle, "analytical_sepic");
    double IL1avg = outputCurrent * dutyCycle / ((1.0 - dutyCycle) * efficiency);
    double deltaIL1 = inductanceL1 > 0 ? (inputVoltage * dutyCycle) / (inductanceL1 * switchingFrequency) : 0.0;
    double primaryVoltagePeakToPeak = inputVoltage + outputVoltage;

    MAS::OperatingPoint operatingPoint;
    MAS::Waveform currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, deltaIL1, switchingFrequency, dutyCycle, IL1avg, 0);
    MAS::Waveform voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeakToPeak, switchingFrequency, dutyCycle, 0, 0);
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}

// Ported from MKF converter_models/Cuk.cpp:174 (V1/V2 non-isolated path).
namespace {
// An inductor of the Cuk cell, carrying `averageCurrent`: the source's and the delivered side's see the same voltage.
MAS::OperatingPoint cuk_inductor(double inputVoltage, double dutyCycle, double averageCurrent, double switchingFrequency,
                                 double inductance) {
    using Lbl = MAS::WaveformLabel;
    double VC1 = inputVoltage / (1.0 - dutyCycle);
    double deltaIL = inductance > 0 ? (inputVoltage * dutyCycle) / (inductance * switchingFrequency) : 0.0;
    double primaryVoltagePeakToPeak = VC1;  // it sees +Vin (ON) / Vin−VC1 (OFF), pp = VC1

    MAS::OperatingPoint operatingPoint;
    MAS::Waveform currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, deltaIL, switchingFrequency, dutyCycle, averageCurrent, 0);
    MAS::Waveform voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeakToPeak, switchingFrequency, dutyCycle, 0, 0);
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}
}  // namespace

MAS::OperatingPoint analytical_cuk(double inputVoltage, double outputVoltage,
                                   double outputCurrent, double switchingFrequency,
                                   double inductanceL1, double diodeVoltageDrop, double efficiency,
                                   double maximumDutyCycle) {
    const double dutyCycle = single_inductor_duty_cycle(inputVoltage, std::abs(outputVoltage), diodeVoltageDrop, kRunningEfficiency, 1.0, maximumDutyCycle, "analytical_cuk");
    const double IL1avg = outputCurrent * dutyCycle / ((1.0 - dutyCycle) * 1.0 * efficiency);
    return cuk_inductor(inputVoltage, dutyCycle, IL1avg, switchingFrequency, inductanceL1);
}

MAS::OperatingPoint analytical_cuk_delivered_inductor(double sourceVoltage, double deliveredVoltage,
                                                      double deliveredCurrent, double switchingFrequency,
                                                      double inductance, double diodeVoltageDrop, double efficiency,
                                                      double maximumDutyCycle) {
    const double dutyCycle = single_inductor_duty_cycle(sourceVoltage, std::abs(deliveredVoltage), diodeVoltageDrop, kRunningEfficiency, 1.0, maximumDutyCycle, "analytical_cuk_delivered_inductor");
    return cuk_inductor(sourceVoltage, dutyCycle, deliveredCurrent, switchingFrequency, inductance);
}

// Ported from MKF converter_models/Zeta.cpp:100.
MAS::OperatingPoint analytical_zeta(double inputVoltage, double outputVoltage,
                                    double outputCurrent, double switchingFrequency,
                                    double inductanceL1, double diodeVoltageDrop, double efficiency,
                                    double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;
    double dutyCycle = single_inductor_duty_cycle(inputVoltage, outputVoltage, diodeVoltageDrop, kRunningEfficiency, 1.0, maximumDutyCycle, "analytical_zeta");
    double IL1avg = outputCurrent * dutyCycle / ((1.0 - dutyCycle) * efficiency);
    double deltaIL1 = inductanceL1 > 0 ? (inputVoltage * dutyCycle) / (inductanceL1 * switchingFrequency) : 0.0;
    double primaryVoltagePeakToPeak = inputVoltage + outputVoltage;

    MAS::OperatingPoint operatingPoint;
    MAS::Waveform currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, deltaIL1, switchingFrequency, dutyCycle, IL1avg, 0);
    MAS::Waveform voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeakToPeak, switchingFrequency, dutyCycle, 0, 0);
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}

std::pair<std::vector<double>, std::vector<double>> winding_current_samples(const MAS::OperatingPoint& op,
                                                                            std::size_t winding, double period) {
    const auto& excs = op.get_excitations_per_winding();
    if (winding >= excs.size()) throw std::out_of_range("winding_current_samples: winding index out of range");
    const auto current = excs[winding].get_current();
    if (!current) throw std::runtime_error("winding_current_samples: winding has no current excitation");
    const auto waveform = current->get_waveform();
    if (!waveform) throw std::runtime_error("winding_current_samples: winding current has no waveform");
    std::vector<double> data = waveform->get_data();
    if (data.size() < 2) throw std::runtime_error("winding_current_samples: waveform has fewer than 2 points");
    std::vector<double> time;
    if (waveform->get_time() && waveform->get_time()->size() == data.size()) time = *waveform->get_time();
    else for (std::size_t i = 0; i < data.size(); ++i) time.push_back(period * static_cast<double>(i) / (data.size() - 1));
    return {time, data};
}

InvertingBuckBoostTiming inverting_buck_boost_timing(double inputVoltage, double outputVoltage,
                                                     double outputCurrent, double switchingFrequency,
                                                     double inductance, double diodeVoltageDrop,
                                                     double efficiency) {
    const char* who = "analytical_inverting_buck_boost";
    if (inductance <= 0) throw std::invalid_argument(std::string(who) + ": inductance must be > 0");
    if (switchingFrequency <= 0) throw std::invalid_argument(std::string(who) + ": switching frequency must be > 0");
    if (outputCurrent <= 0) throw std::invalid_argument(std::string(who) + ": output current must be > 0");
    if (!(efficiency > 0 && efficiency <= 1)) throw std::invalid_argument(std::string(who) + ": efficiency must be in (0, 1]");
    const double voMag = std::abs(outputVoltage);
    // CCM duty from volt-second balance (throws on Vin<=0 / Vo<=0, never on the duty limit: that is the caller's).
    const double dCcm = single_inductor_duty_cycle(inputVoltage, voMag, diodeVoltageDrop, efficiency, 1.0, 1.0, who);
    const double period = 1.0 / switchingFrequency;
    const double iAvg = outputCurrent / (1.0 - dCcm);
    const double dI = inputVoltage * dCcm / (inductance * switchingFrequency);
    if (iAvg - dI / 2.0 >= 0.0)
        return {dCcm, dCcm * period, (1.0 - dCcm) * period, period, false};
    const double vOff = voMag + diodeVoltageDrop;
    const double tOn = std::sqrt(2.0 * inductance * outputCurrent * vOff / (efficiency * switchingFrequency))
                       / inputVoltage;
    const double tOff = inputVoltage * tOn / vOff;   // L·Ipk / vOff with Ipk = Vin·tOn/L
    if (tOn + tOff > period)
        throw std::logic_error(std::string(who) + ": DCM timing overruns the period although CCM was rejected");
    return {tOn / period, tOn, tOff, period, true};
}

MAS::OperatingPoint analytical_inverting_buck_boost(double inputVoltage, double outputVoltage,
                                                    double outputCurrent, double switchingFrequency,
                                                    double inductance, double diodeVoltageDrop,
                                                    double efficiency, double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;
    const InvertingBuckBoostTiming tm = inverting_buck_boost_timing(inputVoltage, outputVoltage, outputCurrent,
                                                                    switchingFrequency, inductance,
                                                                    diodeVoltageDrop, kRunningEfficiency);
    if (tm.dutyCycle > maximumDutyCycle)
        throw std::invalid_argument("analytical_inverting_buck_boost: required duty cycle " + std::to_string(tm.dutyCycle)
                                    + " exceeds maximumDutyCycle " + std::to_string(maximumDutyCycle));
    const double vOn = inputVoltage, vOff = -(std::abs(outputVoltage) + diodeVoltageDrop);
    const double dI = inputVoltage * tm.tOn / inductance;
    MAS::Waveform currentWaveform, voltageWaveform;
    if (!tm.dcm) {
        // The output's current plus the input's, the latter with the stated efficiency's margin.
        const double iAvg = outputCurrent * (1.0 + tm.dutyCycle / ((1.0 - tm.dutyCycle) * efficiency));
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, dI, switchingFrequency, tm.dutyCycle, iAvg);
        voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, vOn - vOff, switchingFrequency, tm.dutyCycle, 0.0);
    } else {
        const double deadTime = tm.period - tm.tOn - tm.tOff;
        currentWaveform = WP::create_waveform(Lbl::TRIANGULAR_WITH_DEADTIME, dI, switchingFrequency,
                                              tm.dutyCycle, dI / 2.0, deadTime);
        voltageWaveform.set_data(std::vector<double>{vOn, vOn, vOff, vOff, 0, 0});
        voltageWaveform.set_time(std::vector<double>{0, tm.tOn, tm.tOn, tm.tOn + tm.tOff, tm.tOn + tm.tOff, tm.period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
    }
    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    return with_model_duty(std::move(operatingPoint), tm.dutyCycle);
}

// Ported from MKF converter_models/FourSwitchBuckBoost.cpp (BUCK + BOOST branches of
// process_operating_point_for_excitation; compute_buck_duty:56 / compute_boost_duty:76).
MAS::OperatingPoint analytical_fsbb(double inputVoltage, double outputVoltage,
                                    double outputCurrent, double switchingFrequency,
                                    double inductance, double efficiency, FsbbMode mode,
                                    double splitRatio, double maximumDutyCycle) {
    using Lbl = MAS::WaveformLabel;
    const double period = 1.0 / switchingFrequency;
    if (inputVoltage <= 0) throw std::invalid_argument("analytical_fsbb: input voltage must be > 0");
    if (outputVoltage <= 0) throw std::invalid_argument("analytical_fsbb: output voltage must be > 0");
    if (inductance <= 0) throw std::invalid_argument("analytical_fsbb: inductance must be > 0");

    if (mode == FsbbMode::SPLIT_PWM) {
        // MKF-default transition-band scheme (LM5176/LT8390): the buck leg (Q1/Q2) and boost leg
        // (Q4/Q3) run at DIFFERENT, phase-shifted duties so the inductor never sees the full ±Vin/∓Vo
        // swing of SIMULTANEOUS. Three sub-intervals per period (edge-aligned at t=0):
        //   state 1 [0, t1]     Q1+Q4 on : v_L = +Vin           (charge)
        //   state 2 [t1, t2]    Q1+Q3 on : v_L = Vin−Vo         (mild freewheel, ≈0 near transition)
        //   state 4 [t2, 1]     Q2+Q3 on : v_L = −Vo            (discharge, feeds output via Q3)
        // Volt-second balance sets Vout on target: t2 = Vo·(1−t1)/Vin, with t1 = κ·D (κ=splitRatio,
        // D = Vo/(Vin+Vo) the SIMULTANEOUS duty). κ→1 ⇒ t1=t2=D ⇒ state 2 vanishes ⇒ SIMULTANEOUS.
        // The output is fed whenever Q3 conducts (states 2+4 = 1−t1), so iL_avg = Iout/(1−t1); the
        // shortened +Vin charge (t1 < D) makes ΔiL strictly lower than SIMULTANEOUS at the same L.
        if (!(splitRatio > 0.0 && splitRatio <= 1.0))
            throw std::invalid_argument("analytical_fsbb: SPLIT_PWM splitRatio must be in (0, 1]");
        const double D = outputVoltage / (inputVoltage + outputVoltage);
        const double t1 = splitRatio * D;                       // boost-LS (Q4) charge duty
        const double t2 = outputVoltage * (1.0 - t1) / inputVoltage;   // buck-HS (Q1) duty (VSB)
        if (t2 >= maximumDutyCycle)
            throw std::invalid_argument("analytical_fsbb: SPLIT_PWM buck-leg duty exceeds maximumDutyCycle "
                                        "(splitRatio too small for this Vin/Vo)");
        if (t2 < t1)   // must not cross (numerical guard; VSB keeps t2>=t1 for κ<=1)
            throw std::invalid_argument("analytical_fsbb: SPLIT_PWM inconsistent duties (t2 < t1)");
        const double iL_avg = outputCurrent / (1.0 - t1);
        // Per-interval inductor-current change (volt-second / L). r1+r2+r3 == 0 by VSB.
        const double r1 =  inputVoltage                 * (t1 * period)        / inductance;
        const double r2 = (inputVoltage - outputVoltage) * ((t2 - t1) * period) / inductance;
        const double r3 = -outputVoltage                * ((1.0 - t2) * period) / inductance;
        // Piecewise current i(0)=s, i(t1)=s+r1, i(t2)=s+r1+r2, i(T)=s (periodic). Choose s so the
        // trapezoidal mean equals iL_avg (offset of the piecewise-linear waveform about its start).
        const double offset = 0.5 * r1 * t1
                            + (r1 + 0.5 * r2) * (t2 - t1)
                            - 0.5 * r3 * (1.0 - t2);            // note r1+r2 = −r3
        const double s = iL_avg - offset;
        MAS::Waveform currentWaveform;
        currentWaveform.set_data(std::vector<double>{s, s + r1, s + r1 + r2, s});
        currentWaveform.set_time(std::vector<double>{0.0, t1 * period, t2 * period, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::Waveform voltageWaveform;   // 3-level staircase: +Vin / (Vin−Vo) / −Vo
        voltageWaveform.set_data(std::vector<double>{inputVoltage, inputVoltage,
                                                     inputVoltage - outputVoltage, inputVoltage - outputVoltage,
                                                     -outputVoltage, -outputVoltage});
        voltageWaveform.set_time(std::vector<double>{0.0, t1 * period, t1 * period,
                                                     t2 * period, t2 * period, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::OperatingPoint operatingPoint;
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Inductor"));
        // Two legs, two duties (ABT #2134): dutyCycle is the buck leg's high-side Q1 (t2, the duty that sets Vout
        // once t1 = κ·D is chosen), boostLegDutyCycle the boost leg's low-side Q4 (t1).
        return with_model_duty(std::move(operatingPoint), t2, t1);
    }

    double dutyForWaveform, dIL, iL_avg, primaryVoltagePtp;
    // BUCK_BOOST_AUTO: route the transition band into the SIMULTANEOUS waveform instead of
    // failing. A 4-switch converter cannot run pure buck all the way down to Vin == Vo — the
    // efficiency-adjusted buck duty D = Vo/(Vin·eta) saturates against maximumDutyCycle while
    // Vin is still above Vo (window Vin < Vo/(eta·(maxDuty−0.01))), and Vo == Vin has no pure
    // buck/boost duty at all. Real controllers (LM5176/LT8390) enter the buck-boost region
    // there; the SIMULTANEOUS branch models exactly that and is regular at Vo == Vin. Deep
    // boost (Vo >> Vin) stays a hard error: no mode can realize that conversion ratio.
    bool simultaneous = (mode == FsbbMode::SIMULTANEOUS);
    if (mode == FsbbMode::BUCK_BOOST_AUTO) {
        if (outputVoltage == inputVoltage) {
            simultaneous = true;
        } else if (outputVoltage < inputVoltage) {
            simultaneous = (outputVoltage / (inputVoltage * efficiency) >= maximumDutyCycle - 0.01);
        }
    }
    if (simultaneous) {
        // 4-switch simultaneous buck-boost (the Kirchhoff deck's mode): all four switches commute
        // each cycle. Charge phase (Q1+Q4) applies +Vin across L for D·T; discharge phase (Q2+Q3)
        // applies −Vo for (1−D)·T. Gain M = D/(1−D) = Vo/Vin ⇒ D = Vo/(Vin+Vo). Regular at Vo==Vin.
        const double D = outputVoltage / (inputVoltage + outputVoltage);
        iL_avg = outputCurrent / (1.0 - D);            // buck-boost inductor average current
        dIL = inputVoltage * (D * period) / inductance;  // charge phase: Vin across L for D·T
        primaryVoltagePtp = inputVoltage + outputVoltage;  // +Vin (D) / −Vo (1−D), volt-second balanced
        dutyForWaveform = D;
    } else if (outputVoltage < inputVoltage) {  // BUCK (transition band already routed above)
        double D_buck = outputVoltage / inputVoltage;
        double tOn = D_buck * period;
        iL_avg = outputCurrent;
        dIL = (inputVoltage - outputVoltage) * tOn / inductance;
        primaryVoltagePtp = inputVoltage;
        dutyForWaveform = D_buck;
    } else if (outputVoltage > inputVoltage) {  // BOOST
        double D_boost = 1.0 - inputVoltage / outputVoltage;
        if (D_boost >= 1.0 || D_boost <= 0.0) throw std::invalid_argument("analytical_fsbb: boost D out of range");
        if (D_boost >= maximumDutyCycle - 0.01) throw std::invalid_argument("analytical_fsbb: boost D exceeds maximumDutyCycle");
        double tOn = D_boost * period;
        iL_avg = outputCurrent / ((1.0 - D_boost) * efficiency);
        dIL = inputVoltage * tOn / inductance;
        primaryVoltagePtp = outputVoltage;
        dutyForWaveform = D_boost;
    } else {
        throw std::invalid_argument("analytical_fsbb: a buck or a boost needs different input and output voltages");
    }

    MAS::OperatingPoint operatingPoint;
    MAS::Waveform currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, dIL, switchingFrequency, dutyForWaveform, iL_avg, 0);
    MAS::Waveform voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePtp, switchingFrequency, dutyForWaveform, 0, 0);
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Inductor"));
    // Buck mode reports the buck leg's duty, boost mode the boost leg's. In simultaneous buck-boost both legs
    // switch together at the same D, so the boost leg's duty is reported beside it (ABT #2134).
    if (simultaneous) return with_model_duty(std::move(operatingPoint), dutyForWaveform, dutyForWaveform);
    return with_model_duty(std::move(operatingPoint), dutyForWaveform);
}

IsolatedBuckRailCurrent::IsolatedBuckRailCurrent(const IsolatedBuckRailSwing& swing, size_t rail, double turnsRatio,
                                                 double loadCurrent, double period, double conductionTime)
    : load_(loadCurrent), deadTime_(swing.deadTime), blocksAt_(conductionTime) {
    const double leakage = swing.leakageInductance / (turnsRatio * turnsRatio);   // seen from the secondary
    damping_ = SAS::IDEAL_DIODE_VT / loadCurrent / (2.0 * leakage);
    frequency_ = std::sqrt(std::complex<double>(
        (1.0 / swing.secondaryCapacitances.at(rail) +
         1.0 / (turnsRatio * turnsRatio * swing.primaryCapacitance)) / leakage - damping_ * damping_));
    kick_ = deadTime_ > 0.0 ? swing.bodyDiodeVoltageDrop / turnsRatio / leakage : 0.0;
    // The current is even + A*odd: both tabulated once, A then found on the tables.
    constexpr int kSamples = 400;
    const double step = conductionTime / kSamples;
    std::vector<double> even(kSamples), odd(kSamples);
    amplitude_ = 0.0;
    for (int s = 0; s < kSamples; ++s) {
        even[s] = unblocked((s + 0.5) * step);
        odd[s] = free_swing((s + 0.5) * step);
    }
    int blocked = kSamples;
    const auto charge = [&](double amplitude) {
        double sum = 0.0;
        for (blocked = 0; blocked < kSamples; ++blocked) {
            const double i = even[blocked] + amplitude * odd[blocked];
            if (i < 0.0) break;
            sum += i;
        }
        return sum * step;
    };
    const double needed = loadCurrent * period;
    double low = -kick_, high = std::max(kick_, loadCurrent / period);   // the current cannot start downwards
    if (charge(low) < needed) {
        for (int it = 0; charge(high) < needed; ++it, high *= 2.0)
            if (it == 60)
                throw std::runtime_error("isolated_buck: isolated output " + std::to_string(rail + 1) +
                                         "'s current has no steady state in one off-time");
        for (int it = 0; it < 40; ++it) {
            const double middle = 0.5 * (low + high);
            (charge(middle) < needed ? low : high) = middle;
        }
    } else {
        high = low;   // the swing alone carries the charge
    }
    amplitude_ = high;
    charge(high);
    if (blocked < kSamples) blocksAt_ = (blocked + 0.5) * step;
}

double IsolatedBuckRailCurrent::free_swing(double t) const {   // cos and sin become cosh and i*sinh when overdamped
    if (t <= 0.0) return 0.0;
    return (frequency_ == 0.0 ? t : (std::sin(frequency_ * t) / frequency_).real()) * std::exp(-damping_ * t);
}

double IsolatedBuckRailCurrent::unblocked(double t) const {
    return load_ * (1.0 - std::cos(frequency_ * t).real() * std::exp(-damping_ * t)) + amplitude_ * free_swing(t) +
           kick_ * (free_swing(t) - free_swing(t - deadTime_));
}

double IsolatedBuckRailCurrent::at(double sinceTurnOff) const {
    if (sinceTurnOff < 0.0 || sinceTurnOff > blocksAt_) return 0.0;
    return std::max(0.0, unblocked(sinceTurnOff));
}

namespace {
constexpr int kRailSwingSamples = 100;   // of the off-time; with the corners the record stays within its 128 samples

// The winding currents of an isolated buck whose rails swing: `magnetizing` through its corner points (time, current),
// the rails conducting from `start` to `end`. [0] the primary, then one per rail.
std::vector<MAS::Waveform> swinging_currents(const std::vector<std::pair<double, double>>& magnetizing,
                                             const std::vector<IsolatedBuckRailCurrent>& rails,
                                             const std::vector<double>& turnsRatios, double start, double end) {
    const auto magnetizing_at = [&](double t) {
        for (size_t p = 1; p < magnetizing.size(); ++p) {
            const auto& [t0, i0] = magnetizing[p - 1];
            const auto& [t1, i1] = magnetizing[p];
            if (t <= t1 && t1 > t0) return i0 + (i1 - i0) * (t - t0) / (t1 - t0);
        }
        return magnetizing.back().second;
    };
    std::vector<double> times;
    for (const auto& point : magnetizing)
        if (point.first < start || point.first > end) times.push_back(point.first);
    times.push_back(end);   // twice: the rails stop there
    for (int s = 0; s < kRailSwingSamples; ++s) times.push_back(start + (end - start) * s / kRailSwingSamples);
    times.push_back(end);
    std::sort(times.begin(), times.end());
    std::vector<std::vector<double>> currents(1 + rails.size());
    for (size_t p = 0; p < times.size(); ++p) {
        const bool stopped = times[p] > end || (times[p] == end && p > 0 && times[p - 1] == end);
        double primary = magnetizing_at(times[p]);
        for (size_t k = 0; k < rails.size(); ++k) {
            const double i = times[p] < start || stopped ? 0.0 : rails[k].at(times[p] - start);
            currents[1 + k].push_back(i);
            primary -= i / turnsRatios[k];
        }
        currents[0].push_back(primary);
    }
    std::vector<MAS::Waveform> out;
    for (auto& data : currents) {
        MAS::Waveform w;
        w.set_data(data);
        w.set_time(times);
        w.set_ancillary_label(MAS::WaveformLabel::CUSTOM);
        out.push_back(std::move(w));
    }
    return out;
}

// analytical_isolated_buck with the two dead times of the complementary pair (isolated_buck_dead_times). The
// secondaries conduct while the winding voltage is negative: the low-side interval and every dead time the
// magnetizing current enters positive. Over that window each delivers its rail current Iout_k on average, rising
// linearly from Iout_k (the shape the model without dead times uses: it starts at Iout_k and averages Iout_k over
// the period). The primary carries the magnetizing current less the reflected secondary currents. When the
// magnetizing current reaches zero in the dead time before the on-time (dt.conduction[1] < td) both body diodes
// block for the rest of it: the winding idles at zero voltage and zero current from T - td + conduction[1] to T
// (entering that dead time positive, the secondary conducts until the idle starts).
MAS::OperatingPoint analytical_isolated_buck_with_dead_times(double inputVoltage, double primaryOutputVoltage,
                                                             double primaryOutputCurrent,
                                                             const std::vector<double>& secondaryOutputCurrents,
                                                             const std::vector<double>& turnsRatios, double period,
                                                             double inductance, double diodeVoltageDrop,
                                                             double baseDuty, double totalReflectedSecondaryCurrent,
                                                             double deadTime, double vf,
                                                             const std::optional<IsolatedBuckRailSwing>& swing) {
    using Lbl = MAS::WaveformLabel;
    const double fs = 1.0 / period, td = deadTime, Vin = inputVoltage, Vpri = primaryOutputVoltage;
    const double ImAvg = primaryOutputCurrent + totalReflectedSecondaryCurrent;
    const IsolatedBuckDeadTimes dt = isolated_buck_dead_times(baseDuty, Vin, Vpri, ImAvg, fs, inductance, td, vf);
    const double D = baseDuty + dt.dutyShift, tOn = D * period;
    const bool idle = dt.conduction[1] < td;
    double conduction[2] = {dt.conduction[0], dt.conduction[1]};
    const auto im = isolated_buck_magnetizing_points(D, Vin, Vpri, ImAvg, period, inductance, td, vf, dt.negative,
                                                     conduction, idle);
    if (idle && std::abs(conduction[1] - dt.conduction[1]) > 1e-9 * td)
        throw std::logic_error("analytical_isolated_buck: the idle of the dead time before the on-time moved between "
                               "the duty solve and the waveform");
    const bool neg1 = dt.negative[0], neg2 = dt.negative[1];
    const double tIdle = period - td + conduction[1];   // == T without an idle
    const double tcStart = neg1 ? tOn + td : tOn, tcEnd = neg2 ? period - td : tIdle, tc = tcEnd - tcStart;
    // Secondary k conducts from tcStart to tcEnd, from Iout_k up to (2T/tc - 1)·Iout_k (window average Iout_k·T/tc).
    double reflS = 0.0, reflE = 0.0;
    std::vector<double> secS(turnsRatios.size()), secE(turnsRatios.size());
    for (size_t k = 0; k < turnsRatios.size(); ++k) {
        secS[k] = secondaryOutputCurrents[k];
        secE[k] = (2.0 * period / tc - 1.0) * secondaryOutputCurrents[k];
        reflS += secS[k] / turnsRatios[k];
        reflE += secE[k] / turnsRatios[k];
    }
    const auto refl_at = [&](double t) { return reflS + (reflE - reflS) * (t - tcStart) / tc; };
    std::vector<MAS::Waveform> swinging;
    if (swing) {
        IsolatedBuckRailSwing pushed = *swing;
        if (neg1) pushed.deadTime = 0.0;   // the rails start after that dead time
        std::vector<IsolatedBuckRailCurrent> rails;
        for (size_t k = 0; k < turnsRatios.size(); ++k)
            rails.emplace_back(pushed, k, turnsRatios[k], secondaryOutputCurrents[k], period, tc);
        std::vector<std::pair<double, double>> corners{{0.0, im[0]}, {tOn, im[1]}, {tOn + td, im[2]},
                                                       {period - td, im[3]}, {tIdle, im[4]}};
        if (idle) corners.insert(corners.end(), {{tIdle, 0.0}, {period, 0.0}});
        swinging = swinging_currents(corners, rails, turnsRatios, tcStart, tcEnd);
    }

    MAS::OperatingPoint operatingPoint;
    {
        std::vector<double> t, i;
        auto push = [&](double tt, double ii) { t.push_back(tt); i.push_back(ii); };
        push(0.0, im[0]);
        push(tOn, im[1]);
        if (!neg1) {
            push(tOn, im[1] - reflS);
            push(tOn + td, im[2] - refl_at(tOn + td));
        } else {
            push(tOn + td, im[2]);
            push(tOn + td, im[2] - reflS);
        }
        push(period - td, im[3] - refl_at(period - td));
        if (!neg2) {
            push(tIdle, im[4] - reflE);
        } else {
            push(period - td, im[3]);
            push(tIdle, im[4]);
        }
        if (idle) {
            push(tIdle, 0.0);
            push(period, 0.0);
        }
        MAS::Waveform currentWaveform;
        currentWaveform.set_data(i);
        currentWaveform.set_time(t);
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        const double vOn = Vin - Vpri;
        const auto vDead = [&](bool neg) { return neg ? Vin + vf - Vpri : -(Vpri + vf); };
        std::vector<double> vData{vOn, vOn, vDead(neg1), vDead(neg1), -Vpri, -Vpri, vDead(neg2), vDead(neg2)};
        std::vector<double> vTime{0.0, tOn, tOn, tOn + td, tOn + td, period - td, period - td, tIdle};
        if (idle) {
            vData.insert(vData.end(), {0.0, 0.0});
            vTime.insert(vTime.end(), {tIdle, period});
        }
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(vData);
        voltageWaveform.set_time(vTime);
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(swing ? swinging[0] : currentWaveform, voltageWaveform, fs, "Primary"));
    }
    for (size_t k = 0; k < turnsRatios.size(); ++k) {
        const double n = turnsRatios[k];
        const double vOn = (Vin - Vpri) / n, vOff = -(Vpri / n - diodeVoltageDrop);
        const auto vDead = [&](bool neg) { return neg ? (Vin + vf - Vpri) / n : -((Vpri + vf) / n - diodeVoltageDrop); };
        std::vector<double> t{0.0, tcStart, tcStart, tcEnd}, i{0.0, 0.0, secS[k], secE[k]};   // into the dot (flyback output)
        if (tcEnd < period) {
            t.insert(t.end(), {tcEnd, period});
            i.insert(i.end(), {0.0, 0.0});
        }
        MAS::Waveform currentWaveform;
        currentWaveform.set_data(i);
        currentWaveform.set_time(t);
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        std::vector<double> vData{vOn, vOn, vDead(neg1), vDead(neg1), vOff, vOff, vDead(neg2), vDead(neg2)};
        std::vector<double> vTime{0.0, tOn, tOn, tOn + td, tOn + td, period - td, period - td, tIdle};
        if (idle) {
            vData.insert(vData.end(), {0.0, 0.0});
            vTime.insert(vTime.end(), {tIdle, period});
        }
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(vData);
        voltageWaveform.set_time(vTime);
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(swing ? swinging[k + 1] : currentWaveform, voltageWaveform, fs, "Secondary " + std::to_string(k)));
    }
    return with_model_duty(std::move(operatingPoint), D);
}
}  // namespace

// Ported from MKF converter_models/IsolatedBuck.cpp:41 (fly-buck; D = Vpri/Vin·η, calculate_duty_cycle:10).
// Multi-secondary form (ABT #86): every isolated secondary is coupled into the primary/magnetizing winding.
MAS::OperatingPoint analytical_isolated_buck(double inputVoltage, double primaryOutputVoltage,
                                             double primaryOutputCurrent,
                                             const std::vector<double>& secondaryOutputVoltages,
                                             const std::vector<double>& secondaryOutputCurrents,
                                             const std::vector<double>& turnsRatios,
                                             double switchingFrequency, double inductance,
                                             double diodeVoltageDrop, double /*efficiency: the winding carries the output currents*/,
                                             double deadTime, std::optional<double> bodyDiodeVoltageDrop,
                                             const std::optional<IsolatedBuckRailSwing>& swing) {
    using Lbl = MAS::WaveformLabel;
    const size_t nSec = secondaryOutputCurrents.size();
    if (nSec == 0)
        throw std::invalid_argument("analytical_isolated_buck: needs at least one isolated secondary");
    if (secondaryOutputVoltages.size() != nSec || turnsRatios.size() != nSec)
        throw std::invalid_argument("analytical_isolated_buck: secondary voltage/current/turnsRatio vectors "
                                    "must be the same length");
    if (swing && swing->secondaryCapacitances.size() != nSec)
        throw std::invalid_argument("analytical_isolated_buck: the rail swing needs one capacitance per isolated secondary");
    (void)secondaryOutputVoltages;  // structural; the flyback secondary winding voltage is set by Vpri/n.
    double dutyCycle = isolated_buck_duty_cycle(inputVoltage, primaryOutputVoltage, kRunningEfficiency);
    if (dutyCycle >= 1) throw std::invalid_argument("analytical_isolated_buck: duty cycle must be smaller than 1");
    const double period = 1.0 / switchingFrequency;

    // Σ Iout_sec_k / N_k reflected into the primary (average).
    double totalReflectedSecondaryCurrent = 0.0;
    for (size_t k = 0; k < nSec; ++k) totalReflectedSecondaryCurrent += secondaryOutputCurrents[k] / turnsRatios[k];
    if (!(deadTime >= 0.0))
        throw std::invalid_argument("analytical_isolated_buck: the dead time must be >= 0 s");
    if (deadTime > 0.0) {
        if (!bodyDiodeVoltageDrop)
            throw std::invalid_argument("analytical_isolated_buck: a dead time needs the body-diode voltage drop the "
                                        "primary current freewheels through");
        return analytical_isolated_buck_with_dead_times(inputVoltage, primaryOutputVoltage, primaryOutputCurrent,
                                                        secondaryOutputCurrents, turnsRatios, period, inductance,
                                                        diodeVoltageDrop, dutyCycle, totalReflectedSecondaryCurrent,
                                                        deadTime, *bodyDiodeVoltageDrop, swing);
    }
    double tOn = dutyCycle * period;
    double magnetizingCurrentRipple = (inputVoltage - primaryOutputVoltage) * tOn / inductance;
    double magnetizingCurrentAverage = primaryOutputCurrent + totalReflectedSecondaryCurrent;
    double magnetizingCurrentMax = magnetizingCurrentAverage + magnetizingCurrentRipple / 2;
    double magnetizingCurrentMin = magnetizingCurrentAverage - magnetizingCurrentRipple / 2;

    double primaryVoltageMaximum = inputVoltage - primaryOutputVoltage;
    double primaryVoltageMinimum = -primaryOutputVoltage;
    double primaryVoltagePeaktoPeak = primaryVoltageMaximum - primaryVoltageMinimum;  // = Vin

    // Secondary k conduction magnitude during the off-time: rising from Iout_k at t_on to
    // (1+D)/(1-D)·Iout_k at T (off-window average Iout_k/(1-D), full-period average Iout_k).
    std::vector<double> secondaryOffStart(nSec), secondaryOffEnd(nSec);
    double reflectedOffStart = 0.0, reflectedOffEnd = 0.0;
    for (size_t k = 0; k < nSec; ++k) {
        const double Iout = secondaryOutputCurrents[k];
        secondaryOffStart[k] = Iout;
        secondaryOffEnd[k] = (1 + dutyCycle) / (1 - dutyCycle) * Iout;
        reflectedOffStart += secondaryOffStart[k] / turnsRatios[k];
        reflectedOffEnd += secondaryOffEnd[k] / turnsRatios[k];
    }

    std::vector<MAS::Waveform> swinging;
    if (swing) {
        const std::vector<std::pair<double, double>> corners{
            {0.0, magnetizingCurrentMin}, {tOn, magnetizingCurrentMax}, {period, magnetizingCurrentMin}};
        const auto until = [&](double end) {
            std::vector<IsolatedBuckRailCurrent> rails;
            for (size_t k = 0; k < nSec; ++k)
                rails.emplace_back(*swing, k, turnsRatios[k], secondaryOutputCurrents[k], period, end - tOn);
            return swinging_currents(corners, rails, turnsRatios, tOn, end);
        };
        // In the dead time before the on-time a primary current flowing back turns the high-side body diode on, and the
        // input voltage stops the rails at once. Flowing forward it keeps them conducting.
        swinging = until(period - swing->deadTime);
        if (swing->deadTime > 0.0 && swinging[0].get_data().at(swinging[0].get_data().size() - 3) > 0.0)
            swinging = until(period);
    }

    MAS::OperatingPoint operatingPoint;
    // Primary (= the buck inductor winding, PASSIVE): the magnetizing current during t_on (the secondaries
    // block), then the magnetizing current MINUS the ACTUAL reflected secondary current at each instant of
    // the off-time, so i_m = i_p + Σ i_s,k/N_k is the continuous triangle ImMin -> ImMax -> ImMin (the old
    // constant off-time shift broke the flux continuity at t_on and T). Its average is the primary load.
    {
        MAS::Waveform currentWaveform;
        currentWaveform.set_data(std::vector<double>{magnetizingCurrentMin, magnetizingCurrentMax,
                                                     magnetizingCurrentMax - reflectedOffStart,
                                                     magnetizingCurrentMin - reflectedOffEnd});
        currentWaveform.set_time(std::vector<double>{0.0, tOn, tOn, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::Waveform voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, primaryVoltagePeaktoPeak, switchingFrequency, dutyCycle, 0, 0);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(swing ? swinging[0] : currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    // Secondaries (one coupled flyback winding per isolated output), in the MAS convention: DOT-reference
    // voltage (+(Vin-Vpri)/N_k while the flux rises during t_on, -(Vpri/N_k - Vd) while the rectifier
    // conducts) and, as a flyback output, a current positive INTO the dotted terminal: the rectifier
    // conducts while that voltage is negative, so the delivered current is POSITIVE.
    for (size_t k = 0; k < nSec; ++k) {
        const double turnsRatio = turnsRatios[k];
        double secondaryVoltageOn = (inputVoltage - primaryOutputVoltage) / turnsRatio;
        double secondaryVoltageOff = -(primaryOutputVoltage / turnsRatio - diodeVoltageDrop);

        MAS::Waveform currentWaveform;
        currentWaveform.set_data(std::vector<double>{0, 0, secondaryOffStart[k], secondaryOffEnd[k]});
        currentWaveform.set_time(std::vector<double>{0, tOn, tOn, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(std::vector<double>{secondaryVoltageOn, secondaryVoltageOn, secondaryVoltageOff, secondaryVoltageOff});
        voltageWaveform.set_time(std::vector<double>{0, tOn, tOn, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(swing ? swinging[k + 1] : currentWaveform, voltageWaveform, switchingFrequency,
                                    "Secondary " + std::to_string(k)));
    }
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}

// Scalar (single-secondary) overload — forwards a 1-element vector so single-output output is byte-identical.
MAS::OperatingPoint analytical_isolated_buck(double inputVoltage, double primaryOutputVoltage,
                                             double primaryOutputCurrent, double secondaryOutputVoltage,
                                             double secondaryOutputCurrent, double switchingFrequency,
                                             double inductance, double turnsRatio,
                                             double diodeVoltageDrop, double efficiency, double deadTime,
                                             std::optional<double> bodyDiodeVoltageDrop,
                                             const std::optional<IsolatedBuckRailSwing>& swing) {
    return analytical_isolated_buck(inputVoltage, primaryOutputVoltage, primaryOutputCurrent,
                                    std::vector<double>{secondaryOutputVoltage},
                                    std::vector<double>{secondaryOutputCurrent},
                                    std::vector<double>{turnsRatio}, switchingFrequency, inductance,
                                    diodeVoltageDrop, efficiency, deadTime, bodyDiodeVoltageDrop, swing);
}

// Ported from MKF converter_models/IsolatedBuckBoost.cpp:47 (fly-buck-boost; D = Vpri/(Vin+Vpri)·η, calculate_duty_cycle:16).
// N-secondary form (ABT #86): the primary reflects the SUM of every isolated rail's referred current
// (Σ Isec_i/n_i); each secondary i is an independent flyback rail with its own turns ratio n_i.
MAS::OperatingPoint analytical_isolated_buck_boost(double inputVoltage, double primaryOutputVoltage,
                                                   double primaryOutputCurrent,
                                                   const std::vector<double>& secondaryOutputVoltages,
                                                   const std::vector<double>& secondaryOutputCurrents,
                                                   double switchingFrequency, double inductance,
                                                   const std::vector<double>& turnsRatios,
                                                   double diodeVoltageDrop,
                                                   double /*efficiency: the windings carry the output currents*/) {
    using Lbl = MAS::WaveformLabel;
    if (secondaryOutputVoltages.empty() ||
        secondaryOutputVoltages.size() != secondaryOutputCurrents.size() ||
        secondaryOutputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_isolated_buck_boost: need one current and one turnsRatio per isolated secondary");
    (void)secondaryOutputVoltages;  // structural (per-rail); the secondary winding voltage follows Vpri.
    double dutyCycle = isolated_buck_boost_duty_cycle(inputVoltage, primaryOutputVoltage, diodeVoltageDrop, kRunningEfficiency);
    if (dutyCycle >= 1) throw std::invalid_argument("analytical_isolated_buck_boost: duty cycle must be smaller than 1");
    double tOn = dutyCycle / switchingFrequency;

    const double period = 1.0 / switchingFrequency;

    // One magnetizing triangle ImMin -> ImMax (t_on, +Vin across the primary) -> ImMin (off-time). Its
    // average follows from charge balance: during the off-time the magnetizing current is shared between
    // the primary (feeding its own inverting output through Dpri) and each isolated secondary, so
    // <i_m>·(1-D) = Ipri + Σ Isec_k/N_k.
    double totalReflectedSecondaryCurrent = 0.0;
    for (size_t i = 0; i < turnsRatios.size(); ++i) {
        if (!(turnsRatios[i] > 0))
            throw std::invalid_argument("analytical_isolated_buck_boost: turns ratio of secondary " +
                                        std::to_string(i) + " must be > 0");
        totalReflectedSecondaryCurrent += secondaryOutputCurrents[i] / turnsRatios[i];
    }
    const double totalReflectedLoad = primaryOutputCurrent + totalReflectedSecondaryCurrent;
    if (!(totalReflectedLoad > 0))
        throw std::invalid_argument("analytical_isolated_buck_boost: total load current must be > 0");
    const double magnetizingRipple = inputVoltage * tOn / inductance;   // dIm = Vin·t_on/L
    const double magnetizingAverage = totalReflectedLoad / (1.0 - dutyCycle);
    const double magnetizingMax = magnetizingAverage + magnetizingRipple / 2;
    const double magnetizingMin = magnetizingAverage - magnetizingRipple / 2;

    // Off-time sharing: output k takes the fraction share_k = (Isec_k/N_k) / (Ipri + Σ Isec/N) of the
    // magnetizing ampere-turns, the primary keeps (1 - S), S = Σ share_k. Then at EVERY instant
    // i_p + Σ i_s,k/N_k = i_m (exact ampere-turn identity), and the averages are exact:
    //   <i_s,k> = share_k·N_k·<i_m>·(1-D) = Isec_k,   off-time primary average = (1-S)·<i_m>·(1-D) = Ipri.
    std::vector<double> share(turnsRatios.size());
    double S = 0.0;
    for (size_t i = 0; i < turnsRatios.size(); ++i) {
        share[i] = (secondaryOutputCurrents[i] / turnsRatios[i]) / totalReflectedLoad;
        S += share[i];
    }

    double primaryVoltageMaximum = inputVoltage;
    double primaryVoltageMinimum = -(primaryOutputVoltage + diodeVoltageDrop);

    MAS::OperatingPoint operatingPoint;
    // Primary (PASSIVE): the switch current (= the magnetizing current) during t_on, then its (1-S) share
    // through the primary rectifier during the off-time. Voltage +Vin / -(Vpri + Vd).
    {
        MAS::Waveform currentWaveform;
        currentWaveform.set_data(std::vector<double>{magnetizingMin, magnetizingMax, (1.0 - S) * magnetizingMax,
                                                     (1.0 - S) * magnetizingMin});
        currentWaveform.set_time(std::vector<double>{0.0, tOn, tOn, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(std::vector<double>{primaryVoltageMaximum, primaryVoltageMaximum,
                                                     primaryVoltageMinimum, primaryVoltageMinimum});
        voltageWaveform.set_time(std::vector<double>{0.0, tOn, tOn, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    // Secondaries (one isolated flyback rail per output), MAS convention: DOT-reference voltage (+Vin/N_k
    // during t_on, -((Vpri + Vd)/N_k - Vd) while the rectifier conducts) and, as a flyback output, a current
    // positive INTO the dotted terminal: the rectifier conducts while that voltage is negative, so the delivered
    // current share_k·N_k·i_m is POSITIVE. It FALLS with the magnetizing current during the off-time.
    for (size_t i = 0; i < turnsRatios.size(); ++i) {
        const double turnsRatio = turnsRatios[i];
        const double scale = share[i] * turnsRatio;
        double secondaryVoltageOn = inputVoltage / turnsRatio;
        double secondaryVoltageOff = -((primaryOutputVoltage + diodeVoltageDrop) / turnsRatio - diodeVoltageDrop);

        MAS::Waveform currentWaveform;
        currentWaveform.set_data(std::vector<double>{0.0, 0.0, scale * magnetizingMax, scale * magnetizingMin});
        currentWaveform.set_time(std::vector<double>{0.0, tOn, tOn, period});
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(std::vector<double>{secondaryVoltageOn, secondaryVoltageOn, secondaryVoltageOff,
                                                     secondaryVoltageOff});
        voltageWaveform.set_time(std::vector<double>{0.0, tOn, tOn, period});
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Secondary " + std::to_string(i)));
    }
    return with_model_duty(std::move(operatingPoint), dutyCycle);
}

// Scalar (single isolated secondary) convenience overload — forwards a 1-element vector so the
// single-output deck path is byte-identical.
MAS::OperatingPoint analytical_isolated_buck_boost(double inputVoltage, double primaryOutputVoltage,
                                                   double primaryOutputCurrent, double secondaryOutputVoltage,
                                                   double secondaryOutputCurrent, double switchingFrequency,
                                                   double inductance, double turnsRatio,
                                                   double diodeVoltageDrop, double efficiency) {
    return analytical_isolated_buck_boost(inputVoltage, primaryOutputVoltage, primaryOutputCurrent,
                                          std::vector<double>{secondaryOutputVoltage},
                                          std::vector<double>{secondaryOutputCurrent}, switchingFrequency,
                                          inductance, std::vector<double>{turnsRatio}, diodeVoltageDrop, efficiency);
}

AcfTransitions acf_switching_transitions(double inputVoltage, double dutyCycle, double switchingFrequency,
                                         double magnetizingInductance, double reflectedLoadPeak,
                                         const AcfSwitchNode& node) {
    const double Vin = inputVoltage, D = dutyCycle, Lm = magnetizingInductance, C = node.nodeCapacitance;
    if (!(Vin > 0.0) || !(D > 0.0 && D < 1.0) || !(switchingFrequency > 0.0) || !(Lm > 0.0))
        throw std::invalid_argument("acf_switching_transitions: needs Vin > 0, 0 < D < 1, fsw > 0 and Lm > 0");
    if (!(C > 0.0))
        throw std::invalid_argument("acf_switching_transitions: the switching-node capacitance must be positive");
    if (!(reflectedLoadPeak >= 0.0))
        throw std::invalid_argument("acf_switching_transitions: the reflected load current must not be negative");
    const double T = 1.0 / switchingFrequency, offTime = (1.0 - D) * T, forwardVs = Vin * D * T;
    const double imHalf = 0.5 * (forwardVs - node.leakageVoltSeconds) / Lm;
    const double z = std::sqrt(Lm / C), w = 1.0 / std::sqrt(Lm * C), pi = std::acos(-1.0);
    std::ostringstream where;
    where << "Active clamp forward: at " << Vin << " V input";
    // Derived edges that do not fit the off-time hand over to the design dead time (when the design has one).
    bool derivedDoNotFit = false;
    if (node.statedDeadTime) {
        const double dead = *node.statedDeadTime;
        if (!(dead >= 0.0))
            throw std::invalid_argument("acf_switching_transitions: the stated dead time must not be negative");
        if (!(offTime - 2.0 * dead > 0.0)) {
            std::ostringstream m;
            m << where.str() << " the duty cycle " << D << " leaves no time for the clamp switch after two dead times "
              << "of " << dead << " s; lower Np/Ns, the Dead Time, or raise the input voltage.";
            throw std::invalid_argument(m.str());
        }
    }

    // The leakage's current, once it reaches the clamp, lowers the magnetizing current by its charge over the clamp interval
    // (the clamp capacitor carries no DC): the step before gives that interval.
    double clampIntervalBefore = offTime, magnetizingShift = 0.0;
    // One fixed-point step: the edges and their volt-seconds for a reset voltage vr, and the vr they balance to.
    auto step = [&](double vr) {
        AcfTransitions t{};
        const double peakCurrent = reflectedLoadPeak + imHalf - magnetizingShift;
        const double tFall = C * Vin / peakCurrent;   // +Vin -> 0, load current + Im/2
        t.fallTime = tFall;
        // Q1 off -> Sc on: the linear fall, then the arc of Lm and C from (0 V, Im/2): v = -Z·(Im/2)·sin(w·s),
        // i = (Im/2)·cos(w·s), until it reaches -Vr (Sc's body diode clamps it there) or Sc turns on hard.
        const bool reachable = z * imHalf > vr;
        const double arcFull = reachable ? std::asin(vr / (z * imHalf)) / w : 0.0;
        // When the magnetizing current holds too little energy to reach -Vr, the node's arc turns back at its
        // extreme, -Z·(Im/2), a quarter resonant period after the fall (TI SLUA303 eq. 77). A derived dead time then
        // turns Sc on there, at the closest approach (valley switching, as adaptive dead-time controllers do when
        // the swing cannot complete): the rest of the swing is a hard step, the same model as a short stated dead
        // time. Kirchhoff 8eb4f22 refused such designs instead (a 48 V -> 3.3 V, 30 W, 250 kHz ACF at 43.2 V).
        const double valley = tFall + pi / (2.0 * w);
        t.mainOffToClampOn = node.statedDeadTime ? *node.statedDeadTime : (reachable ? tFall + arcFull : valley);
        // With the transformer's leakage the secondary takes over the winding at 0 V and the load current the leakage
        // still carries swings the node on to -Vr, much faster than the magnetizing current.
        const double zk = std::sqrt(node.leakageInductance / C);
        const bool leakageReaches = node.leakageInductance > 0.0 && zk * peakCurrent > vr;
        const double leakageArc = leakageReaches ? std::asin(vr / (zk * peakCurrent)) * std::sqrt(node.leakageInductance * C) : 0.0;
        if (leakageReaches && !node.statedDeadTime) t.mainOffToClampOn = tFall + leakageArc;
        const double tOff = t.mainOffToClampOn;
        double clampCurrent;   // the magnetizing current when the primary reaches -Vr
        // The leakage current left when the clamp takes over flows into Cc on top of the magnetizing current.
        const auto leakage_into_clamp = [&](double totalCurrent) {
            if (!(node.leakageInductance > 0.0)) return imHalf;
            t.leakageCurrentAtClamp = std::max(0.0, totalCurrent - imHalf + magnetizingShift);
            t.magnetizingShift = 0.5 * node.leakageInductance * t.leakageCurrentAtClamp * t.leakageCurrentAtClamp / (vr * clampIntervalBefore);
            return imHalf + t.magnetizingShift;
        };
        if (tOff <= tFall) {   // Sc turns on hard during the fall: the node steps to -Vr
            t.offEdgePositiveVs = Vin * (tOff - tOff * tOff / (2.0 * tFall));
            t.offEdgeNegativeVs = 0.0;
            t.clampStart = tOff;
            clampCurrent = leakage_into_clamp(peakCurrent);
            t.offEdgeHardStep = Vin * (1.0 - tOff / tFall) + vr;
        } else {
            t.offEdgePositiveVs = Vin * tFall / 2.0;
            const double s = tOff - tFall;
            if (leakageReaches && s >= leakageArc * (1.0 - 1e-12)) {
                t.offEdgeNegativeVs = node.leakageInductance * peakCurrent * (1.0 - std::cos(std::asin(vr / (zk * peakCurrent))));
                t.clampStart = tFall + leakageArc;
                // the node's swing took part of the leakage's energy
                clampCurrent = leakage_into_clamp(std::sqrt(peakCurrent * peakCurrent - vr * vr / (zk * zk)));
                t.offEdgeHardStep = 0.0;
            } else if (leakageReaches) {   // Sc turns on hard while the leakage current still swings the node
                const double arc = s / std::sqrt(node.leakageInductance * C);
                t.offEdgeNegativeVs = node.leakageInductance * peakCurrent * (1.0 - std::cos(arc));
                t.clampStart = tOff;
                clampCurrent = leakage_into_clamp(peakCurrent * std::cos(arc));
                t.offEdgeHardStep = vr - zk * peakCurrent * std::sin(arc);
            } else if (reachable && s >= arcFull * (1.0 - 1e-12)) {   // the node reached -Vr inside the edge
                t.offEdgeNegativeVs = Lm * imHalf * (1.0 - std::cos(w * arcFull));
                t.clampStart = tFall + arcFull;
                clampCurrent = imHalf * std::cos(w * arcFull);
                t.offEdgeHardStep = 0.0;
            } else {                                           // Sc turns on hard during the arc (or at its valley)
                if (!(w * s <= (pi / 2.0) * (1.0 + 1e-12))) {
                    std::ostringstream m;
                    m << where.str() << " the stated dead time " << tOff << " s lets the switching node ring past its "
                      << "peak (" << z * imHalf << " V, short of the " << vr << " V reset voltage); that ring is not "
                         "modelled. Lower the Dead Time or the Magnetizing Inductance.";
                    throw std::invalid_argument(m.str());
                }
                const double arc = std::min(w * s, pi / 2.0);
                t.offEdgeNegativeVs = Lm * imHalf * (1.0 - std::cos(arc));
                t.clampStart = tOff;
                clampCurrent = imHalf * std::cos(arc);
                t.offEdgeHardStep = vr - z * imHalf * std::sin(arc);
            }
        }
        // Sc off -> Q1 on: the clamp ramp is symmetric (Cc carries no DC), so the magnetizing current at Sc turn-off
        // is -clampCurrent. From (-Vr, -clampCurrent) the node rings back: v = -Z·Ie·sin(phi0 - w·s), Ie the
        // amplitude its energy sets, reaching 0 V after phi0/w, then on towards +Vin, where Q1's body diode clamps
        // it, unless Q1 turns on hard first.
        const double ie = std::sqrt(clampCurrent * clampCurrent + C * vr * vr / Lm);
        const double phi0 = std::asin(std::min(1.0, vr / (z * ie)));
        const double returnArc = phi0 / w;
        t.clampOffToMainOn = node.statedDeadTime ? *node.statedDeadTime : returnArc;
        const double tOn = t.clampOffToMainOn;
        t.arcTime = returnArc;
        if (tOn <= returnArc * (1.0 + 1e-12)) {
            t.onEdgeNegativeVs = Lm * ie * (std::cos(phi0 - w * std::min(tOn, returnArc)) - std::cos(phi0));
            t.onEdgePositiveVs = 0.0;
        } else {
            t.onEdgeNegativeVs = Lm * ie * (1.0 - std::cos(phi0));
            const double s = tOn - returnArc;
            const bool clamps = z * ie >= Vin;
            const double sClamp = clamps ? std::asin(Vin / (z * ie)) / w : 0.0;
            if (clamps && s > sClamp) {
                t.onEdgePositiveVs = Lm * ie * (1.0 - std::cos(w * sClamp)) + Vin * (s - sClamp);
            } else {
                if (!(w * s <= pi)) {
                    std::ostringstream m;
                    m << where.str() << " the stated dead time " << tOn << " s lets the switching node ring back "
                      << "after its swing towards Q1 (" << z * ie << " V peak, short of the " << Vin << " V input); "
                         "that ring is not modelled. Lower the Dead Time.";
                    throw std::invalid_argument(m.str());
                }
                t.onEdgePositiveVs = Lm * ie * (1.0 - std::cos(w * s));
            }
        }
        t.clampGateInterval = offTime - tOff - tOn;
        t.clampInterval = offTime - tOn - t.clampStart;
        t.deadTimeSource = node.statedDeadTime ? AcfDeadTimeSource::STATED : AcfDeadTimeSource::DERIVED;
        if ((!(t.clampGateInterval > 0.0) || !(t.clampInterval > 0.0)) && !node.statedDeadTime && node.designDeadTime) {
            derivedDoNotFit = true;
            return t;
        }
        if (!(t.clampGateInterval > 0.0) || !(t.clampInterval > 0.0)) {
            std::ostringstream m;
            m << where.str() << " the switching node needs " << tOff << " s after the main switch turns off and "
              << tOn << " s before it turns on again, which does not fit the " << offTime << " s off-time; lower the "
                 "Magnetizing Inductance or the turns ratio.";
            throw std::invalid_argument(m.str());
        }
        // Vr·W = Vin·D·T + the edges' net volt-seconds (the fall adds, each arc takes Lm·ΔI).
        t.resetVoltage = (forwardVs + t.offEdgePositiveVs - t.offEdgeNegativeVs - t.onEdgeNegativeVs +
                          t.onEdgePositiveVs) / t.clampInterval;
        t.clampVoltage = Vin + t.resetVoltage;
        if (!(t.resetVoltage > 0.0)) {
            std::ostringstream m;
            m << where.str() << " the switching transitions leave no reset voltage (" << t.resetVoltage
              << " V); lower the Magnetizing Inductance or the turns ratio.";
            throw std::invalid_argument(m.str());
        }
        return t;
    };
    double vr = forwardVs / offTime;   // the ideal-switch reset voltage, D·Vin/(1-D)
    for (int it = 0; it < 200; ++it) {
        const AcfTransitions next = step(vr);
        if (derivedDoNotFit) {
            // The swing is too slow for this period (a large Lm on a large node capacitance): both edges take the
            // design dead time instead, the stated-dead-time model (hard steps where the swing has not finished,
            // counted in Vc), as before Kirchhoff 8eb4f22 derived them. Alf, 2026-12-03.
            AcfTransitions designed = acf_switching_transitions(inputVoltage, dutyCycle, switchingFrequency,
                                          magnetizingInductance, reflectedLoadPeak,
                                          AcfSwitchNode{node.nodeCapacitance, node.designDeadTime, std::nullopt, node.leakageVoltSeconds, node.leakageInductance});
            designed.deadTimeSource = AcfDeadTimeSource::DESIGN;
            return designed;
        }
        if (std::fabs(next.resetVoltage - vr) <= 1e-12 * vr) return next;
        clampIntervalBefore = next.clampInterval;
        magnetizingShift = next.magnetizingShift;
        vr = next.resetVoltage;
    }
    throw std::logic_error("acf_switching_transitions: the reset voltage and the transition times did not converge "
                           "in 200 iterations");
}

namespace {
// Ported from MKF converter_models/ActiveClampForward.cpp:41 (process_operating_points_for_input_voltage).
// turnsRatios = [sec0, sec1, …] (no demag winding — the active clamp resets the core during 1−D). The primary
// sees +Vin for t1 and −Vclamp for t2, with Vclamp = D/(1−D)·Vin (volt-second balanced; with the switching
// node's transitions, acf_switching_transitions).
AcfSolution active_clamp_forward_core(double inputVoltage,
                                      const std::vector<double>& outputVoltages,
                                      const std::vector<double>& outputCurrents,
                                      const std::vector<double>& turnsRatios,
                                      double switchingFrequency, double inductance,
                                      double mainOutputInductance, double currentRippleRatio,
                                      double diodeVoltageDrop, const std::optional<AcfSwitchNode>& node, double leakageInductance) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        turnsRatios.size() != outputVoltages.size())
        throw std::invalid_argument("analytical_active_clamp_forward: need one turnsRatio per output");

    const double mainOutputCurrent = outputCurrents[0];
    const double mainOutputVoltage = outputVoltages[0];
    const double mainSecondaryTurnsRatio = turnsRatios[0];
    const double period = 1.0 / switchingFrequency;

    // The active clamp resets the core through the clamp capacitor over the WHOLE off-time (Vclamp = D/(1-D)·Vin
    // balances the magnetizing volt-seconds for any D), so unlike the single-switch forward (whose 1:1 reset
    // winding needs a reset time equal to t1, hence D <= 0.5) the ACF runs at D > 0.5. Its only limit is D < 1:
    // the forward interval must leave a reset interval, and Vclamp diverges as D -> 1.
    auto requireDutyBelowOne = [&](double forwardTime) {
        const double duty = forwardTime / period;
        if (!(duty < 1.0)) {
            std::ostringstream msg;
            msg << "Active clamp forward: the duty cycle at " << inputVoltage << " V would be " << duty
                << " (>= 1); the turns ratio is too high for this input voltage: lower Np/Ns or raise the minimum "
                   "input voltage.";
            throw std::invalid_argument(msg.str());
        }
    };
    if (!(inputVoltage > 0))
        throw std::invalid_argument("analytical_active_clamp_forward: input voltage must be positive");
    const ForwardTiming timing = forward_timing(inputVoltage, outputVoltages, outputCurrents, turnsRatios,
                                                switchingFrequency, inductance, mainOutputInductance,
                                                currentRippleRatio, diodeVoltageDrop);
    double t1 = timing.t1Ccm;
    requireDutyBelowOne(t1);

    double magnetizationCurrent = inputVoltage * t1 / inductance;
    double minimumPrimaryCurrent = -magnetizationCurrent / 2;
    double maximumPrimaryCurrent = magnetizationCurrent / 2;

    std::vector<double> minimumSecondaryCurrents, maximumSecondaryCurrents;
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
        double minSec = outputCurrents[i] - outputCurrentRipple / 2;
        double maxSec = outputCurrents[i] + outputCurrentRipple / 2;
        minimumSecondaryCurrents.push_back(minSec);
        maximumSecondaryCurrents.push_back(maxSec);
        minimumPrimaryCurrent += minSec / turnsRatios[i];
        maximumPrimaryCurrent += maxSec / turnsRatios[i];
    }

    if (minimumPrimaryCurrent < 0) {  // DCM (the same discriminant forward_timing evaluates)
        if (timing.dcmRadicandNegative)
            throw std::invalid_argument("analytical_active_clamp_forward: negative value under sqrt in DCM t1 calculation");
        t1 = timing.t1;
        requireDutyBelowOne(t1);
        // DCM of the OUTPUT inductor only: the active clamp still resets the core with -Vclamp over the whole
        // off-time (Vclamp = D/(1-D)·Vin holds the magnetizing volt-seconds), so the magnetizing current stays
        // the symmetric ±m/2 triangle of the DCM on-time; the secondary current rises 0 -> ripple during t1.
        magnetizationCurrent = inputVoltage * t1 / inductance;
        minimumPrimaryCurrent = -magnetizationCurrent / 2;
        maximumPrimaryCurrent = magnetizationCurrent / 2;
        for (size_t i = 0; i < outputVoltages.size(); ++i) {
            double outputCurrentRipple = currentRippleRatio * outputCurrents[i];
            minimumSecondaryCurrents[i] = 0;
            maximumSecondaryCurrents[i] = outputCurrentRipple;
            minimumPrimaryCurrent += minimumSecondaryCurrents[i] / turnsRatios[i];
            maximumPrimaryCurrent += maximumSecondaryCurrents[i] / turnsRatios[i];
        }
    }

    // With the transformer's leakage (LeakageTiming) Q1 stays on longer; the clamp takes the volt-seconds back.
    LeakageTiming lk = leakage_timing(leakageInductance, inductance, inputVoltage, inputVoltage,
                                      {minimumSecondaryCurrents[0] / mainSecondaryTurnsRatio,
                                       maximumSecondaryCurrents[0] / mainSecondaryTurnsRatio}, t1, period, "analytical_active_clamp_forward: ");
    const double reflectedLoadPeak = maximumPrimaryCurrent - magnetizationCurrent / 2;
    // After Q1 turns off the winding keeps Vin while the switching node falls through it: half of that time counts.
    const double nodeFall = node ? node->nodeCapacitance * inputVoltage / maximumPrimaryCurrent : 0.0;
    lk.power -= 0.5 * nodeFall;
    if (!(lk.power > 0.0))
        throw std::invalid_argument("Active clamp forward: at " + std::to_string(inputVoltage) + " V input the switching node takes " +
                                    std::to_string(nodeFall) + " s to fall, longer than the output needs the input voltage");
    requireDutyBelowOne(lk.on());
    const double actualDutyCycle = lk.on() * switchingFrequency;
    std::optional<AcfSwitchNode> loadedNode = node;
    if (loadedNode) {
        loadedNode->leakageVoltSeconds = inputVoltage * (lk.on() - t1);
        loadedNode->leakageInductance = leakageInductance;
    }
    // The ideal switch resets over the whole off-time (Vr = D·Vin/(1-D)); with the switching node's transitions the
    // reset holds over what they leave of it (acf_switching_transitions, fed this solver's own primary peak).
    const AcfTransitions transitions = node
        ? acf_switching_transitions(inputVoltage, actualDutyCycle, switchingFrequency, inductance,
                                    reflectedLoadPeak, *loadedNode)
        : [&] {
              AcfTransitions ideal{};   // ideal switches: no edges, the clamp holds the whole off-time
              ideal.resetVoltage = actualDutyCycle / (1.0 - actualDutyCycle) * inputVoltage;
              ideal.clampVoltage = inputVoltage / (1.0 - actualDutyCycle);
              ideal.clampInterval = ideal.clampGateInterval = period - lk.on();
              return ideal;
          }();
    const double clampVoltage = transitions.resetVoltage;
    const double tOff = transitions.mainOffToClampOn, tOn = transitions.clampOffToMainOn;

    const double maxPriV = inputVoltage;
    const double minPriV = -clampVoltage;
    // Q1 off: the load current the leakage still carries runs into the clamp capacitor until Vr has taken it down
    // (lk.fall). The capacitor carries no DC, so the magnetizing current sits lower by that charge over the interval.
    const double clampInterval = transitions.clampInterval;
    const double leakageCurrent = node ? transitions.leakageCurrentAtClamp : reflectedLoadPeak;
    if (leakageInductance > 0.0) lk.fall = leakageInductance * leakageCurrent / clampVoltage;
    if (!(lk.fall < clampInterval)) {
        std::ostringstream m;
        m << "Active clamp forward: at " << inputVoltage << " V input the transformer's leakage current needs " << lk.fall
          << " s to fall, longer than the " << clampInterval << " s the clamp holds";
        throw KirchhoffError(KirchhoffErrorCode::LEAKAGE_INFEASIBLE, m.str(),
                             std::map<std::string, double>{{"leakageInductance", leakageInductance},
                                                           {"leakageLimit", clampInterval * clampVoltage / leakageCurrent}});
    }
    const double magnetizingShift = -0.5 * leakageCurrent * lk.fall / clampInterval;
    const double minPriIT2 = -magnetizationCurrent / 2 + magnetizingShift;
    const double maxPriIT2 = magnetizationCurrent / 2 + magnetizingShift;
    minimumPrimaryCurrent += magnetizingShift;
    maximumPrimaryCurrent += magnetizingShift;
    // The clamp's current: the leakage's triangle on top of the magnetizing ramp, two straight pieces.
    AcfClampCurrent clamp{};
    {
        const double start = maxPriIT2 + (lk.fall > 0.0 ? leakageCurrent : 0.0), rest = clampInterval - lk.fall;
        const double knee = maxPriIT2 - magnetizationCurrent * lk.fall / clampInterval, end = minPriIT2;
        const auto squares = [](double a, double b, double h) { return h * (a * a + a * b + b * b) / 3.0; };
        clamp.peak = std::max(start, -end);
        clamp.peakToPeak = start - end;
        clamp.rms = std::sqrt((squares(start, knee, lk.fall) + squares(knee, end, rest)) / period);
        const double kneeCharge = 0.5 * (start + knee) * lk.fall;
        const double top = knee > 0.0 ? kneeCharge + 0.5 * knee * knee * rest / (knee - end)
                                      : 0.5 * start * start * lk.fall / (start - knee);
        const double mean = (lk.fall * lk.fall * (2.0 * start + knee) / 6.0 + kneeCharge * rest +
                             rest * rest * (2.0 * knee + end) / 6.0) / clampInterval;
        clamp.chargeAboveMean = top - mean;
        clamp.chargeBelowMean = mean;
        clamp.magnetizingValley = end;
    }
    const double share = lk.ramp > 0.0 ? t1 / (lk.power + 0.5 * nodeFall) : 1.0;
    t1 = lk.on();   // from here on, the time Q1 is on

    // The primary voltage (scaled by 1/n for a secondary): +Vin for t1, -Vr while the clamp holds the reset, and
    // across each edge its own volt-seconds drawn as steps between the three levels (exact balance, the levels
    // exact): Q1-off edge +Vin for offEdgePositiveVs/Vin, 0 V, then -Vr for offEdgeNegativeVs/Vr up to the clamp
    // start; Sc-off edge -Vr for onEdgeNegativeVs/Vr, 0 V, then +Vin for onEdgePositiveVs/Vin up to Q1's turn-on.
    std::vector<double> primaryVoltageTime;
    double offHi = 0.0, offLo = 0.0, onLo = 0.0, onHi = 0.0, clampStart = 0.0;
    if (node) {
        offHi = transitions.offEdgePositiveVs / maxPriV;
        offLo = transitions.offEdgeNegativeVs / clampVoltage;
        onLo = transitions.onEdgeNegativeVs / clampVoltage;
        onHi = transitions.onEdgePositiveVs / maxPriV;
        clampStart = transitions.clampStart;
        if (!(offHi + offLo <= clampStart * (1.0 + 1e-12)) || !(onLo + onHi <= tOn * (1.0 + 1e-12)))
            throw std::logic_error("active clamp forward: an edge's volt-seconds do not fit inside the edge");
        primaryVoltageTime = {0, t1, t1 + offHi, t1 + offHi, t1 + clampStart - offLo, t1 + clampStart - offLo,
                              period - tOn + onLo, period - tOn + onLo, period - onHi, period - onHi, period, period};
    } else {
        primaryVoltageTime = {0, t1, t1, period, period};
    }
    auto primaryVoltage = [&](double scale) {
        const double hi = maxPriV * scale, lo = minPriV * scale;
        if (!node) return std::vector<double>{hi, hi, lo, lo, hi};
        return std::vector<double>{hi, hi, hi, 0.0, 0.0, lo, lo, 0.0, 0.0, hi, hi, hi};
    };
    // A secondary's: nothing while its rectifiers commutate (after turn-on, and while the leakage current falls).
    std::vector<double> secondaryVoltageTime = primaryVoltageTime;
    if (lk.ramp > 0.0) {
        for (size_t i = node ? 4 : 2; i < (node ? 6u : 3u); ++i) secondaryVoltageTime[i] += lk.fall;
        secondaryVoltageTime.insert(secondaryVoltageTime.begin() + 1, {lk.ramp, lk.ramp});
        if (!node) secondaryVoltageTime.insert(secondaryVoltageTime.begin() + 4, {t1, t1 + lk.fall});
    }
    auto secondaryVoltage = [&](double turnsRatio) {
        std::vector<double> v = primaryVoltage(1.0 / turnsRatio);
        if (lk.ramp > 0.0) {
            v[0] = 0.0;
            v[1] *= share;
            v.insert(v.begin() + 1, {0.0, v[1]});
            if (!node) v.insert(v.begin() + 4, {0.0, 0.0});
        }
        return v;
    };
    MAS::OperatingPoint operatingPoint;
    // Primary — CUSTOM: ramp up during t1 (forward), magnetizing ramp down during reset.
    {
        MAS::Waveform currentWaveform, voltageWaveform;
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        // The leading (0, minPriIT2) point makes the t = 0 edge read "before the step" (end of the reset), as
        // the secondary's FLYBACK_PRIMARY shape does (0 before it starts conducting) — so the resampled winding
        // currents stay ampere-turn consistent at t = 0.
        // With transitions the magnetizing current waits at its extremes while the node swings.
        if (lk.ramp > 0.0) {
            const double falls = t1 + transitions.fallTime, settled = falls + lk.fall, down = std::max(settled, t1 + transitions.clampStart);
            currentWaveform.set_data(std::vector<double>{minPriIT2, minimumPrimaryCurrent, maximumPrimaryCurrent, maximumPrimaryCurrent,
                                                         maxPriIT2, maxPriIT2, minPriIT2, minPriIT2});
            currentWaveform.set_time(std::vector<double>{0, lk.ramp, t1, falls, settled, down, period - tOn, period});
        } else if (node) {
            currentWaveform.set_data(std::vector<double>{minPriIT2, minimumPrimaryCurrent, maximumPrimaryCurrent,
                                                         maxPriIT2, maxPriIT2, minPriIT2, minPriIT2});
            currentWaveform.set_time(std::vector<double>{0, 0, t1, t1, t1 + tOff, period - tOn, period});
        } else {
            currentWaveform.set_data(std::vector<double>{minPriIT2, minimumPrimaryCurrent, maximumPrimaryCurrent, maxPriIT2, minPriIT2});
            currentWaveform.set_time(std::vector<double>{0, 0, t1, t1, period});
        }
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        voltageWaveform.set_data(primaryVoltage(1.0));
        voltageWaveform.set_time(primaryVoltageTime);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Primary"));
    }
    // Secondaries
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        // The secondary conducts over exactly the primary's t1 (D = t1/T), so N_p i_p - N_s i_s stays the
        // magnetizing triangle at every instant. Its dot-reference voltage is the primary's reflected by
        // N_s/N_p: +Vin/n during t1, -Vclamp/n for the rest (the RECTANGULAR_WITH_DEADTIME builder, fed a
        // separately supplied duty, did not reproduce these levels or edges).
        const double n_s = turnsRatios[i];
        const MAS::Waveform currentWaveform = forward_secondary_current(minimumSecondaryCurrents[i], maximumSecondaryCurrents[i],
                                                                        lk, switchingFrequency, transitions.fallTime);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_data(secondaryVoltage(n_s));
        voltageWaveform.set_time(secondaryVoltageTime);
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, switchingFrequency, "Secondary " + std::to_string(i)));
    }
    return AcfSolution{with_model_duty(std::move(operatingPoint), actualDutyCycle), transitions, actualDutyCycle, clamp};
}
}  // namespace

MAS::OperatingPoint analytical_active_clamp_forward(double inputVoltage,
                                                    const std::vector<double>& outputVoltages,
                                                    const std::vector<double>& outputCurrents,
                                                    const std::vector<double>& turnsRatios,
                                                    double switchingFrequency, double inductance,
                                                    double mainOutputInductance, double currentRippleRatio,
                                                    double diodeVoltageDrop) {
    return active_clamp_forward_core(inputVoltage, outputVoltages, outputCurrents, turnsRatios, switchingFrequency,
                                     inductance, mainOutputInductance, currentRippleRatio, diodeVoltageDrop,
                                     std::nullopt, 0.0).operatingPoint;
}

AcfSolution solve_active_clamp_forward(double inputVoltage, const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios, double switchingFrequency,
                                       double inductance, double mainOutputInductance, double currentRippleRatio,
                                       double diodeVoltageDrop, const AcfSwitchNode& node, double leakageInductance) {
    return active_clamp_forward_core(inputVoltage, outputVoltages, outputCurrents, turnsRatios, switchingFrequency,
                                     inductance, mainOutputInductance, currentRippleRatio, diodeVoltageDrop, node, leakageInductance);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 4: the phase-shifted bridge family (PSFB, 3-level PSHB, AHB). These reuse
// the shared header-only kernel OpenMagnetics::PwmBridgeSolver (duty-cycle loss +
// three-segment sub-interval breakdown) exactly as the MKF bridge solvers do.
// ─────────────────────────────────────────────────────────────────────────────

// Shared sub-interval core for the two phase-shifted bridges (PSFB and 3-level
// PSHB). `Vbus` is the primary bridge swing (Vin for PSFB, Vin/2 for PSHB);
// `freewheelTau` is the time constant of the exponential primary-current decay
// during the freewheel sub-interval (diode-dynamic-resistance-limited for PSFB,
// MOSFET-RON-limited for PSHB — the only two places the two MKF bodies differ).
// Ported from the bodies of MKF PhaseShiftedFullBridge.cpp:359 and
// PhaseShiftedHalfBridge.cpp:318, which are line-for-line identical save for the
// `Vbus` and `freewheelTau` substitutions. Pushes Primary + (per output) the two
// center-tapped half-windings "Secondary i a" / "Secondary i b". The ZVS / ngspice
// diagnostics MKF also computes do not shape any winding waveform and are omitted
// (per the port brief). Throws on non-positive Fs / Lm / Lr / duty cycle.
// The bridge voltage's fall when a switch turns off: Lr between the bridge node and the winding with their capacitances, the
// load and magnetizing currents constant. Each voltage stays at zero once there: the node on the other switch or its diode, the
// winding short-circuited by the rectifier.
struct BridgeFall { std::vector<double> time, current, voltage, voltSeconds; };
static BridgeFall bridge_fall(double bus, double current, double seriesInductance, const BridgeCapacitances& c, double longest, const char* who) {
    BridgeFall fall{{0.0}, {current}, {bus}, {0.0}};
    if (c.switchNode == 0.0 && c.winding == 0.0 && c.snubber == 0.0) { fall.voltage = {0.0}; return fall; }
    if (!(c.switchNode > 0.0) || !(c.winding > 0.0) || !(c.snubber >= 0.0) || (c.snubber > 0.0 && !(c.snubberResistance > 0.0)))
        throw std::invalid_argument(std::string(who) + ": the bridge node and the winding both need a capacitance above 0, and the "
                                    "snubber capacitor a resistance above 0");
    if (!(current > 0.0)) throw std::invalid_argument(std::string(who) + ": no primary current to bring the bridge voltage down");
    struct State { double i, node, winding, snubber; };
    const double series = c.switchNode * c.winding / (c.switchNode + c.winding);
    double step = std::min(0.05 * std::sqrt(seriesInductance * series), 0.02 * bus * (c.switchNode + c.winding) / current);
    if (c.snubber > 0.0) step = std::min(step, 0.2 * c.snubberResistance * c.snubber * c.winding / (c.snubber + c.winding));
    bool nodeDown = false, windingDown = false;
    const auto slope = [&](const State& s) {
        const double branch = c.snubber > 0.0 ? (s.winding - s.snubber) / c.snubberResistance : 0.0;
        return State{(s.node - s.winding) / seriesInductance, nodeDown ? 0.0 : -s.i / c.switchNode,
                     windingDown ? 0.0 : (s.i - current - branch) / c.winding, c.snubber > 0.0 ? branch / c.snubber : 0.0}; };
    const auto ahead = [](const State& s, const State& k, double h) {
        return State{s.i + h * k.i, s.node + h * k.node, s.winding + h * k.winding, s.snubber + h * k.snubber}; };
    State s{current, bus, bus, bus};
    double t = 0.0;
    while (!(nodeDown && windingDown) && t < longest) {
        const double h = std::min(step, longest - t);
        const State k1 = slope(s), k2 = slope(ahead(s, k1, h / 2.0)), k3 = slope(ahead(s, k2, h / 2.0)), k4 = slope(ahead(s, k3, h));
        const double before = s.winding;
        s = State{s.i + h / 6.0 * (k1.i + 2.0 * k2.i + 2.0 * k3.i + k4.i), s.node + h / 6.0 * (k1.node + 2.0 * k2.node + 2.0 * k3.node + k4.node),
                  s.winding + h / 6.0 * (k1.winding + 2.0 * k2.winding + 2.0 * k3.winding + k4.winding),
                  s.snubber + h / 6.0 * (k1.snubber + 2.0 * k2.snubber + 2.0 * k3.snubber + k4.snubber)};
        if (s.node <= 0.0) { s.node = 0.0; nodeDown = true; }
        if (s.winding <= 0.0) { s.winding = 0.0; windingDown = true; }
        t += h;
        fall.time.push_back(t); fall.current.push_back(s.i); fall.voltage.push_back(s.winding);
        fall.voltSeconds.push_back(fall.voltSeconds.back() + 0.5 * (before + s.winding) * h);
    }
    return fall;
}

static MAS::OperatingPoint pwm_bridge_phase_shifted_core(
    double Vbus, double Vo, double Io, double Fs,
    double Lm, double Lr, double Lo, double D_cmd, double freewheelTau,
    const std::vector<double>& turnsRatios, const char* who,
    SrcRectifier rectifier, double freewheelDrop, const BridgeCapacitances& capacitances) {
    using Lbl = MAS::WaveformLabel;
    namespace PBS = OpenMagnetics::PwmBridgeSolver;

    if (Fs <= 0) throw std::invalid_argument(std::string(who) + ": switching frequency must be positive");
    if (Lm <= 0) throw std::invalid_argument(std::string(who) + ": magnetizing inductance must be positive");
    if (Lr <= 0) throw std::invalid_argument(std::string(who) + ": series (resonant) inductance must be positive; "
                                             "it was not provided");
    if (D_cmd <= 0) throw std::invalid_argument(std::string(who) + ": effective duty cycle is non-positive; provide a "
                                                "positive phase shift (no default duty substituted)");

    // One output only: the kernel models ONE output inductor (Vo, Io of output 0); emitting further
    // secondaries from the same inductor current would add ampere-turns the primary does not carry.
    if (turnsRatios.size() != 1)
        throw std::invalid_argument(std::string(who) + ": the phase-shifted bridge model supports exactly one "
                                    "output (got " + std::to_string(turnsRatios.size()) + ")");
    const double n = turnsRatios[0];
    if (!(n > 0)) throw std::invalid_argument(std::string(who) + ": turns ratio must be > 0");

    // CURRENT_DOUBLER: the load current splits between the TWO output inductors; the winding carries one of them at a
    // time (Lo1 in the positive power interval, Lo2 in the negative one), centred at Io/2. Every other rectifier feeds
    // the whole Io through one inductor.
    const bool currentDoubler = (rectifier == SrcRectifier::CURRENT_DOUBLER);
    const double Io_in_inductor = currentDoubler ? Io / 2.0 : Io;

    // Sabate 1990 duty-cycle loss + effective duty (kernel calls — same as MKF): Lr reverses the reflected winding current.
    double dcl_duty = PBS::compute_duty_cycle_loss(Vbus, Lr, Io_in_inductor, n, Fs);
    double Deff = PBS::compute_effective_duty_cycle(D_cmd, dcl_duty);
    // Deff is the model duty diagnostics.dutyCycle reports (ABT #2134): the fraction of the period the primary
    // sees ±Vbus and power transfers (Vout = Vbus·Deff/n), the commanded phase fraction less the Sabate duty loss.

    const double period = 1.0 / Fs;
    const double Thalf = period / 2.0;

    // Im integrates +Vbus during BOTH commutation and active intervals (total +Vbus
    // time per half-cycle = D_cmd·Thalf), so use D_cmd.
    double Im_peak = Vbus * D_cmd / (4.0 * Fs * Lm);

    // Output-inductor ripple ΔILo = Vo·(1−Deff)/(Fs·Lo) (Deff = active fraction the
    // secondary sees). Lo ≤ 0 ⇒ zero ripple (matches MKF's (Lo>0)?…:0 guard).
    // The output inductor is fed at TWICE the switching frequency (both half cycles), so it falls for
    // (1−Deff)·Thalf per half cycle: ΔILo = Vo·(1−Deff)/(2·Fs·Lo). (The former Vo·(1−Deff)/(Fs·Lo) doubled
    // the ripple and made the ILo sawtooth discontinuous — the active-interval ramp only reached halfway to
    // ILo_max — so the winding current, and the power the secondary delivers, came out ~7 % low.)
    // A CURRENT_DOUBLER inductor is fed ONCE per period: it rises for Deff·Thalf and falls for the rest of the PERIOD,
    // ΔILo = Vo·(1 − Deff/2)/(Fs·Lo). (The full-wave formula understated it more than four times: simulated 49 A for 11 A.)
    double dILo = !(Lo > 0) ? 0.0 : currentDoubler ? Vo * (1.0 - 0.5 * Deff) / (Fs * Lo)
                                                   : Vo * (1.0 - Deff) / (2.0 * Fs * Lo);
    double ILo_min = Io_in_inductor - dILo / 2.0;
    double ILo_max = Io_in_inductor + dILo / 2.0;

    auto segs = PBS::build_first_half_cycle(period, Vbus, D_cmd, dcl_duty);

    // The bridge voltage falls after the power interval. Its volt-seconds belong to the magnetizing current, which is part of
    // the current that makes it fall: they settle in a few rounds.
    const double fullVoltSeconds = Vbus * std::min(D_cmd * Thalf, Thalf), longestFall = Thalf - std::min(D_cmd * Thalf, Thalf);
    BridgeFall fall;
    double fallVoltSeconds = 0.0;
    for (int round = 0;; ++round) {
        fall = bridge_fall(Vbus, ILo_max / n + (fullVoltSeconds - fallVoltSeconds) / (2.0 * Lm), Lr, capacitances, longestFall, who);
        const double change = std::abs(fall.voltSeconds.back() - fallVoltSeconds);
        fallVoltSeconds = fall.voltSeconds.back();
        if (change <= 1e-6 * fullVoltSeconds) break;
        if (round == 50) throw std::runtime_error(std::string(who) + ": the bridge voltage's fall does not settle");
    }
    const double fallTime = fall.time.back();
    Im_peak += fallVoltSeconds / (2.0 * Lm);
    const auto during_fall = [&](const std::vector<double>& values, double t) {
        const size_t k = static_cast<size_t>(std::upper_bound(fall.time.begin(), fall.time.end(), t) - fall.time.begin());
        if (k >= fall.time.size()) return values.back();
        const double share = (t - fall.time[k - 1]) / (fall.time[k] - fall.time[k - 1]);
        return values[k - 1] + share * (values[k] - values[k - 1]); };

    double t_dcl    = std::min(dcl_duty * Thalf, Thalf);
    double t_active = std::min(D_cmd * Thalf,    Thalf);
    if (t_active < t_dcl) t_active = t_dcl;
    const double Vsec_pk = Vbus / n;

    // What the primary carries beyond the magnetizing current after t of the freewheel, which starts where the fall ends. Through the switches alone the
    // reflected load current decays with the path's resistance. A diode in the path (freewheelDrop, the three-level bridge's
    // clamp diode) opposes the WHOLE primary current with a constant voltage and blocks at zero: the magnetizing current then
    // flows in the secondary (ABT #4312).
    const double dropCurrent = freewheelDrop * freewheelTau / Lr;
    const double loadCurrentLeft = fallTime > 0.0 ? fall.current.back() - Im_peak : ILo_max / n;
    const auto freewheeling = [&](double t) {
        const double decay = std::exp(-t / freewheelTau);
        if (!(freewheelDrop > 0.0)) return loadCurrentLeft * decay;
        return std::max(0.0, (loadCurrentLeft + Im_peak + dropCurrent) * decay - dropCurrent) - Im_peak; };

    const int N_samples = 256;
    const double dt = Thalf / N_samples;
    const int totalSamples = 2 * N_samples + 1;

    std::vector<double> time_full(totalSamples), Vpri_full(totalSamples),
        Ipri_full(totalSamples), Im_full(totalSamples), ILo_full(totalSamples), VLo_full(totalSamples);

    // Antisymmetric-magnetizing initial condition: Im(0) = −Im_peak.
    const double Im0 = -Im_peak;
    std::vector<double> Im_at_seg_start(segs.size());
    double Im_running = Im0;
    for (size_t si = 0; si < segs.size(); ++si) {
        Im_at_seg_start[si] = Im_running;
        double dur = segs[si].t_end - segs[si].t_start;
        Im_running += segs[si].Vp * dur / Lm;
    }
    auto seg_index_at = [&](double t) -> size_t {
        for (size_t si = 0; si < segs.size(); ++si)
            if (t < segs[si].t_end - 1e-15) return si;
        return segs.size() - 1;
    };

    for (int k = 0; k <= N_samples; ++k) {
        double t = k * dt;
        time_full[k] = t;
        size_t si = seg_index_at(t);
        const auto& s = segs[si];
        double Vp = s.Vp;
        Vpri_full[k] = Vp;

        Im_full[k] = Im_at_seg_start[si] + Vp * (t - s.t_start) / Lm;
        if (Im_full[k] >  Im_peak) Im_full[k] =  Im_peak;
        if (Im_full[k] < -Im_peak) Im_full[k] = -Im_peak;

        // Output-inductor: trough at t_dcl, peak at t_active (exact piecewise-linear).
        double slope_neg = (Lo > 0) ? -Vo / Lo : 0.0;
        double slope_pos = (Lo > 0) ?  (Vsec_pk - Vo) / Lo : 0.0;
        double ILo_at_zero = ILo_min - slope_neg * t_dcl;
        if (t < t_dcl) {
            ILo_full[k] = ILo_at_zero + slope_neg * t;
            VLo_full[k] = -Vo;
        } else if (t < t_active) {
            ILo_full[k] = ILo_min + slope_pos * (t - t_dcl);
            VLo_full[k] = Vsec_pk - Vo;
        } else {
            ILo_full[k] = ILo_max + slope_neg * (t - t_active);
            VLo_full[k] = -Vo;
        }

        // Primary current: reflected output-inductor current + commutation ramp +
        // magnetizing; freewheel uses the exponential decay (freewheelTau).
        if (s.is_commutation && (s.t_end - s.t_start) > 1e-15) {
            double cfrac = (t - s.t_start) / (s.t_end - s.t_start);
            // The reversal starts from what the freewheel left of the previous half cycle's current.
            double ipri_start = -freewheeling(std::max(0.0, Thalf - t_active - fallTime));
            double ipri_end   =  ILo_min / n;
            Ipri_full[k] = ipri_start + (ipri_end - ipri_start) * cfrac + Im_full[k];
        } else if (s.is_active) {
            Ipri_full[k] = ILo_full[k] / n + Im_full[k];
        } else {
            double t_fw = t - t_active;
            if (t_fw < fallTime) {
                Vpri_full[k] = during_fall(fall.voltage, t_fw);
                Im_full[k] = Im_at_seg_start[si] + during_fall(fall.voltSeconds, t_fw) / Lm;
                Ipri_full[k] = during_fall(fall.current, t_fw);
            } else {
                Im_full[k] = Im_peak;
                Ipri_full[k] = Im_peak + freewheeling(t_fw - fallTime);
            }
        }
    }

    // Negative half-cycle by antisymmetry; the output inductor is unipolar (rectified).
    for (int k = 1; k <= N_samples; ++k) {
        time_full[N_samples + k] = Thalf + k * dt;
        Ipri_full[N_samples + k] = -Ipri_full[k];
        Vpri_full[N_samples + k] = -Vpri_full[k];
        Im_full[N_samples + k]   = -Im_full[k];
        ILo_full[N_samples + k]  = ILo_full[k];
        VLo_full[N_samples + k]  = VLo_full[k];
    }

    MAS::OperatingPoint operatingPoint;
    // ---- Primary winding excitation ----
    {
        MAS::Waveform currentWaveform;
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        currentWaveform.set_data(Ipri_full);
        currentWaveform.set_time(time_full);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        voltageWaveform.set_data(Vpri_full);
        voltageWaveform.set_time(time_full);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, Fs, "Primary"));
    }
    // ---- Secondary winding(s), per the rectifier topology, in the MAS convention ----
    // The secondary ampere-turns are exactly what the primary current carries beyond the magnetizing current,
    // i_sec,net = n·(Ipri − Im) (dot reference, SOURCE), so i_m = Ipri − i_sec,net/n holds at every instant —
    // including the commutation (duty-cycle-loss) and freewheel intervals, where the rectifier diodes share
    // the output-inductor current and the old gated ±ILo shapes broke the ampere-turn balance.
    // FULL_BRIDGE / CURRENT_DOUBLER: ONE bipolar winding carrying i_sec,net at the ±Vsec square.
    // CENTER_TAPPED: two half-windings, both in the dot reference. Half a conducts the positive polarity,
    //   half b the negative one (b's current is NEGATIVE in the dot reference); the diodes share the inductor
    //   current, i_a − i_b = ILo, while their sum carries the net ampere-turns, i_a + i_b = i_sec,net:
    //   i_a = (ILo + i_sec,net)/2, i_b = (i_sec,net − ILo)/2. During the active interval this is (ILo, 0) /
    //   (0, −ILo); during the freewheel/commutation both halves conduct.
    std::vector<double> netSecondary(totalSamples), vSec(totalSamples);
    for (int k = 0; k < totalSamples; ++k) {
        netSecondary[k] = n * (Ipri_full[k] - Im_full[k]);
        vSec[k] = Vpri_full[k] / n;
    }
    auto wfm = [&](const std::vector<double>& d) {
        MAS::Waveform w; w.set_ancillary_label(Lbl::CUSTOM); w.set_data(d); w.set_time(time_full); return w; };
    if (rectifier == SrcRectifier::FULL_BRIDGE || rectifier == SrcRectifier::CURRENT_DOUBLER) {
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(wfm(netSecondary), wfm(vSec), Fs, "Secondary 0"));
        return with_model_duty(std::move(operatingPoint), Deff);
    }
    std::vector<double> iA(totalSamples), iB(totalSamples);
    for (int k = 0; k < totalSamples; ++k) {
        iA[k] = 0.5 * (ILo_full[k] + netSecondary[k]);
        iB[k] = 0.5 * (netSecondary[k] - ILo_full[k]);
    }
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iA), wfm(vSec), Fs, "Secondary 0a"));
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iB), wfm(vSec), Fs, "Secondary 0b"));
    return with_model_duty(std::move(operatingPoint), Deff);
}

MAS::OperatingPoint analytical_series_inductor(const MAS::OperatingPoint& transformer, double inductance) {
    if (!(inductance > 0)) throw std::invalid_argument("analytical_series_inductor: inductance must be > 0");
    if (transformer.get_excitations_per_winding().empty())
        throw std::invalid_argument("analytical_series_inductor: the transformer has no windings");
    const MAS::OperatingPointExcitation primary = transformer.get_excitations_per_winding().front();
    const auto signal = primary.get_current();
    if (!signal || !signal->get_waveform() || !signal->get_waveform()->get_time())
        throw std::invalid_argument("analytical_series_inductor: the primary current has no timed waveform");
    const MAS::Waveform source = *signal->get_waveform();
    const std::vector<double> time = *source.get_time(), current = source.get_data();
    const size_t n = current.size();
    if (n < 3 || time.size() != n)
        throw std::invalid_argument("analytical_series_inductor: the primary current needs one time per sample, three or more");
    // The grid either repeats the period's first instant at the end or stops one step before it.
    const double period = 1.0 / primary.get_frequency();
    const bool closed = std::abs(time.back() - time.front() - period) < 0.5 * (time[1] - time[0]);
    std::vector<double> voltage(n);
    for (size_t k = 0; k + 1 < n; ++k) voltage[k] = inductance * (current[k + 1] - current[k]) / (time[k + 1] - time[k]);
    voltage[n - 1] = closed ? voltage[0]
                            : inductance * (current[0] - current[n - 1]) / (time.front() + period - time[n - 1]);
    auto waveform = [&](const std::vector<double>& data) {
        MAS::Waveform w; w.set_ancillary_label(MAS::WaveformLabel::CUSTOM); w.set_data(data); w.set_time(time); return w; };
    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(waveform(current), waveform(voltage), primary.get_frequency(), "Series inductor"));
    return operatingPoint;
}

// Ported from MKF converter_models/PhaseShiftedFullBridge.cpp:359
// (Psfb::process_operating_point_for_input_voltage). Center-tapped rectifier.
MAS::OperatingPoint analytical_psfb(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double seriesInductance, double outputInductance,
                                    double phaseShiftDegrees, double diodeVoltageDrop,
                                    SrcRectifier rectifier, const BridgeCapacitances& capacitances, double switchOnResistance) {
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_psfb: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    if (inputVoltage <= 0) throw std::invalid_argument("analytical_psfb: input voltage must be > 0");
    if (!(switchOnResistance > 0)) throw std::invalid_argument("analytical_psfb: the switch on-resistance must be > 0");
    if (turnsRatios[0] <= 0) throw std::invalid_argument("analytical_psfb: primary turns ratio must be > 0");
    (void)diodeVoltageDrop;  // not used in PSFB waveform generation (only in the design-side Vo/turns-ratio)

    double D_cmd = std::abs(phaseShiftDegrees) / 180.0;   // effective commanded duty from phase shift
    // PSFB freewheel: two switches short the primary (as the PSHB) and the rectifier shorts the secondary with all its diodes
    // conducting. Between the diodes that carry more and those that carry less stays kT/q*ln((1 + x)/(1 - x)), about
    // 2*kT/q*x, with x the winding's share of the most it can carry: Io; Io/2 in a current doubler. A centre-tapped half
    // winding sees half of that voltage. A fixed 5 mΩ per diode, whatever its current, emptied the winding of a 225 A
    // output within the freewheel, where the simulated current stays (ABT #4386).
    constexpr double THERMAL_VOLTAGE = 0.02585;   // kT/q at 27 degC
    const double share = rectifier == SrcRectifier::CENTER_TAPPED ? 1.0 : rectifier == SrcRectifier::CURRENT_DOUBLER ? 4.0 : 2.0;
    const double junctionResistance = outputCurrents[0] > 0
        ? share * turnsRatios[0] * turnsRatios[0] * THERMAL_VOLTAGE / outputCurrents[0] : 0.0;
    double freewheelTau = (seriesInductance > 0) ? seriesInductance / (2.0 * switchOnResistance + junctionResistance) : 1.0;
    return pwm_bridge_phase_shifted_core(inputVoltage, outputVoltages[0], outputCurrents[0],
                                         switchingFrequency, magnetizingInductance, seriesInductance,
                                         outputInductance, D_cmd, freewheelTau, turnsRatios, "analytical_psfb",
                                         rectifier, 0.0, capacitances);
}

// Ported from MKF converter_models/PhaseShiftedHalfBridge.cpp:318
// (Pshb::process_operating_point_for_input_voltage). 3-level NPC bridge: the primary
// swings ±Vin/2 (BRIDGE_VOLTAGE_FACTOR = 0.5). Center-tapped rectifier.
MAS::OperatingPoint analytical_pshb(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double seriesInductance, double outputInductance,
                                    double phaseShiftDegrees, double diodeVoltageDrop,
                                    SrcRectifier rectifier, const BridgeCapacitances& capacitances, double switchOnResistance) {
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_pshb: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    if (inputVoltage <= 0) throw std::invalid_argument("analytical_pshb: input voltage must be > 0");
    if (!(switchOnResistance > 0)) throw std::invalid_argument("analytical_pshb: the switch on-resistance must be > 0");
    if (turnsRatios[0] <= 0) throw std::invalid_argument("analytical_pshb: primary turns ratio must be > 0");

    constexpr double BRIDGE_VOLTAGE_FACTOR = 0.5;
    double Vhb = inputVoltage * BRIDGE_VOLTAGE_FACTOR;
    double D_cmd = std::abs(phaseShiftDegrees) / 180.0;
    // PSHB freewheel: a clamp diode (diodeVoltageDrop) and the switches short the primary, τ = Lr/(2·RON),
    // RON that of the simulated switch.
    double freewheelTau = (seriesInductance > 0) ? seriesInductance / (2.0 * switchOnResistance) : 1.0;
    return pwm_bridge_phase_shifted_core(Vhb, outputVoltages[0], outputCurrents[0],
                                         switchingFrequency, magnetizingInductance, seriesInductance,
                                         outputInductance, D_cmd, freewheelTau, turnsRatios, "analytical_pshb",
                                         rectifier, diodeVoltageDrop, capacitances);
}

// Ported from MKF converter_models/AsymmetricHalfBridge.cpp:460
// (AsymmetricHalfBridge::process_operating_point_for_input_voltage), CENTER_TAPPED
// (the default) standard path. The dedicated AHB-Flyback (V5) storage path and the
// FULL_BRIDGE / CURRENT_DOUBLER rectifier variants are NOT ported (rectifier fixed to
// center-tapped per the port brief). The output inductance is derived from
// `currentRippleRatio` via the same compute_lo_min sizing MKF uses for raw calls
// (Lo = Vo·(1−2D(1−D))/(ripple·Io·Fs)); note that, by the AHB secondary-voltage
// geometry, the resulting *physical* output-inductor ripple is smaller than ripple·Io.
MAS::OperatingPoint analytical_asymmetric_half_bridge(double inputVoltage,
                                                      const std::vector<double>& outputVoltages,
                                                      const std::vector<double>& outputCurrents,
                                                      const std::vector<double>& turnsRatios,
                                                      double switchingFrequency, double magnetizingInductance,
                                                      double dutyCycle, double currentRippleRatio,
                                                      double diodeVoltageDrop, SrcRectifier rectifier) {
    using Lbl = MAS::WaveformLabel;
    // ---- Input validation (no defaults, no fallbacks: throw loud, mirroring MKF) ----
    if (!(inputVoltage > 0.0) || !std::isfinite(inputVoltage))
        throw std::invalid_argument("analytical_asymmetric_half_bridge: inputVoltage must be > 0");
    if (turnsRatios.empty())
        throw std::invalid_argument("analytical_asymmetric_half_bridge: turnsRatios must contain at least one entry");
    for (double tr : turnsRatios)
        if (!(tr > 0.0) || !std::isfinite(tr))
            throw std::invalid_argument("analytical_asymmetric_half_bridge: all turnsRatios must be > 0");
    if (!(magnetizingInductance > 0.0) || !std::isfinite(magnetizingInductance))
        throw std::invalid_argument("analytical_asymmetric_half_bridge: magnetizingInductance must be > 0");
    const size_t numOutputs = outputVoltages.size();
    if (numOutputs == 0 || outputCurrents.size() != numOutputs || turnsRatios.size() != numOutputs)
        throw std::invalid_argument("analytical_asymmetric_half_bridge: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    const double D = dutyCycle;
    if (!(D > 0.0 && D < 1.0))
        throw std::invalid_argument("analytical_asymmetric_half_bridge: dutyCycle must lie in (0, 1)");
    const double fsw = switchingFrequency;
    if (!(fsw > 0.0))
        throw std::invalid_argument("analytical_asymmetric_half_bridge: switchingFrequency must be > 0");
    (void)diodeVoltageDrop;  // not used in AHB waveform generation (only in the design-side turns-ratio)

    const double Vin = inputVoltage;
    // Multi-output: primary sees the total reflected power (project to output #0).
    const double Vo = outputVoltages[0];
    double IoEff = outputCurrents[0];
    double totalPower = 0.0;
    for (size_t k = 0; k < numOutputs; ++k) totalPower += outputVoltages[k] * outputCurrents[k];
    if (numOutputs > 1 && Vo > 0.0) IoEff = totalPower / Vo;
    const double Io = IoEff;
    const double n = turnsRatios[0];
    const double Lm = magnetizingInductance;
    const double Tsw = 1.0 / fsw;
    const double tA = D * Tsw;
    const double tC = (1.0 - D) * Tsw;

    const double Vpri_pos = +(1.0 - D) * Vin;
    const double Vpri_neg = -D * Vin;
    const double Vsec_pos = +(1.0 - D) * Vin / n;
    const double Vsec_neg = +D * Vin / n;

    // One output inductor carries Io. A current doubler's two share it: the winding carries Lout's current for D and Lo2's
    // back for 1-D, and its resistance settles them at (1-D)*Io and D*Io, where the winding has no DC current.
    const bool currentDoubler = rectifier == SrcRectifier::CURRENT_DOUBLER;
    if (currentDoubler && numOutputs > 1)
        throw std::invalid_argument("analytical_asymmetric_half_bridge: a current doubler has one output");
    const double Io_per_inductor = Io;

    // AHB DC magnetizing bias: the series Cb forces mean(i_pri)=0, so i_Lm carries the
    // offset mean(i_Lm) = (Io/n)·(1−2D) (Imbertson-Mohan 1993; TI SLUP223 fig.3).
    const double iLm_dc_bias = currentDoubler ? 0.0 : (Io_per_inductor / n) * (1.0 - 2.0 * D);
    const double dILm_pp = (1.0 - D) * Vin * D * Tsw / Lm;
    const double Im0 = iLm_dc_bias - dILm_pp / 2.0;

    // Output inductor sized from the requested ripple via compute_lo_min, then the
    // physical interval-A ripple recovered from the secondary-voltage geometry.
    const double dILo_target = std::max(currentRippleRatio * Io_per_inductor, 1e-6);
    if (!(Vo > 0.0)) throw std::invalid_argument("analytical_asymmetric_half_bridge: outputVoltage must be > 0");
    const double Lo1 = Vo * (1.0 - 2.0 * D * (1.0 - D)) / (dILo_target * fsw);   // compute_lo_min
    const double dILo1_pp = (Vsec_pos - Vo) * tA / Lo1;
    const double ILo1_min = Io_per_inductor - dILo1_pp / 2.0;
    const double ILo1_max = Io_per_inductor + dILo1_pp / 2.0;
    // The current doubler's inductors: Lout charges from the winding during D, Lo2 during 1-D; both balance at
    // D*(1-D)*Vin/n, the output with the rectifier drop.
    const double balance = D * (1.0 - D) * Vin / n;
    const double dDoublerA = (Vsec_pos - balance) * tA / Lo1, dDoublerC = (Vsec_neg - balance) * tC / Lo1;

    const int N = 128;
    std::vector<double> time, vPri, iPri, iLm, vSec_a, iSec_a, vSec_b, iSec_b;
    const size_t cap = 2 * N + 1;
    for (auto* v : {&time, &vPri, &iPri, &iLm, &vSec_a, &iSec_a, &vSec_b, &iSec_b}) v->reserve(cap);

    // emit one sample to the primary + center-tapped half-winding arrays.
    auto emit = [&](double t, double v_pri_k, double i_lm_k, double i_lo1_k) {
        time.push_back(t);
        vPri.push_back(v_pri_k);
        iLm.push_back(i_lm_k);
        const bool inA = (v_pri_k > 0.0);
        const bool inC = (v_pri_k < 0.0);
        iPri.push_back(inA ? (i_lo1_k / n + i_lm_k) : (inC ? (-i_lo1_k / n + i_lm_k) : i_lm_k));
        if (inA) {
            vSec_a.push_back(+Vsec_pos); iSec_a.push_back(i_lo1_k);
            vSec_b.push_back(-Vsec_pos); iSec_b.push_back(0.0);
        } else if (inC) {
            vSec_a.push_back(-Vsec_neg); iSec_a.push_back(0.0);
            vSec_b.push_back(+Vsec_neg); iSec_b.push_back(i_lo1_k);
        } else {
            vSec_a.push_back(0.0); iSec_a.push_back(0.0);
            vSec_b.push_back(0.0); iSec_b.push_back(0.0);
        }
    };

    // Sample on a UNIFORM time grid over [0, Tsw]. Interval A (Q1 ON, Lo1 charges, +slope) spans [0, tA];
    // interval C (Q2 ON, Lo1 discharges, −slope) spans [tA, Tsw]. The grid MUST be uniform: the downstream
    // MKF WaveformProcessor derives the winding RMS as an equal-weight mean of squares over the sample
    // vector (WaveformProcessor.cpp calculate_processed_data), which equals the true time-weighted RMS only
    // when the samples are equally spaced in time. The prior per-interval fractional sampling put N points
    // across tA=D·Tsw and N across tC=(1−D)·Tsw, over-weighting the shorter interval whenever D≠0.5 and
    // over-reading the primary RMS by ~18% at D=0.3 (1.777 A vs the closed-form 1.511 A). Every other
    // analytical converter here (DAB, PSFB, PSHB) already samples uniformly; this brings AHB in line. The
    // ±Vpri/current discontinuity at tA is captured as a single-sample jump between adjacent grid points
    // (same as the resampled stored waveform), so no zero-width duplicate is emitted. (ABT #152.)
    const int M = 2 * N;                       // number of uniform grid intervals over the period
    const double dtGrid = Tsw / M;
    for (int k = 0; k <= M; ++k) {
        const double t = (k == M) ? Tsw : k * dtGrid;
        if (t < tA) {                          // interval A
            const double frac = t / tA;
            emit(t, Vpri_pos, Im0 + frac * dILm_pp,
                 currentDoubler ? (1.0 - D) * Io + (frac - 0.5) * dDoublerA : ILo1_min + frac * dILo1_pp);
        } else {                               // interval C
            const double frac = (t - tA) / tC;
            emit(t, Vpri_neg, (Im0 + dILm_pp) - frac * dILm_pp,
                 currentDoubler ? D * Io + (frac - 0.5) * dDoublerC : ILo1_max - frac * dILo1_pp);
        }
    }

    // Orientation: the dots are the TAS "start" pins build_ahb_tas wires — the primary starts at the DC-blocking
    // capacitor Cb and ends at the switch node, so during interval A (switch node at Vin) the dot-reference
    // primary voltage is −(1−D)·Vin. The shapes above are written interval-A-positive, so every winding is
    // emitted NEGATED (all together, which keeps the ampere-turn identity; iLm with them).
    for (auto* v : {&vPri, &iPri, &iLm, &vSec_a, &iSec_a, &vSec_b, &iSec_b}) *v = negated(*v);

    auto wfm = [](const std::vector<double>& d, const std::vector<double>& t) {
        MAS::Waveform w;
        w.set_ancillary_label(Lbl::CUSTOM);
        w.set_data(d);
        w.set_time(t);
        return w;
    };

    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iPri, time), wfm(vPri, time), fsw, "Primary"));

    if (numOutputs > 1 && totalPower > 0.0) {
        // V6 multi-output: per-output load-share secondaries (share_k = Vo_k·Io_k/ΣVo·Io;
        // i_sec_k = share_k·n_k·iPri) — ONE winding per output regardless of rectifier.
        for (size_t k = 0; k < numOutputs; ++k) {
            const double Vo_k = outputVoltages[k];
            const double Io_k = outputCurrents[k];
            const double n_k = turnsRatios[k];
            if (n_k <= 0.0) continue;
            const double share = (Vo_k * Io_k) / totalPower;
            std::vector<double> iSec_k(iPri.size()), vSec_k(vPri.size());
            // The secondary carries only the LOAD part of the primary current (iPri - iLm): putting the
            // magnetizing current on the secondaries too cancelled it out of the ampere-turns.
            for (size_t i = 0; i < iPri.size(); ++i) {
                iSec_k[i] = share * n_k * (iPri[i] - iLm[i]);
                vSec_k[i] = (vPri[i] > 0.0) ? +Vo_k : -Vo_k;
            }
            operatingPoint.get_mutable_excitations_per_winding().push_back(
                WP::complete_excitation(wfm(iSec_k, time), wfm(vSec_k, time), fsw,
                                        "Secondary " + std::to_string(k)));
        }
    } else if (rectifier == SrcRectifier::FULL_BRIDGE || currentDoubler) {
        // One secondary winding; a current doubler's carries Lout's current one way and Lo2's the other.
        // Full-bridge rectifier: ONE secondary winding. The bridge routes the full output-inductor
        // current through the winding at all times (2 diodes conduct), with the winding current sign
        // following the primary polarity: i_sec = sign(v_pri)·i_Lo = iSec_a − iSec_b, at the full ±Vsec
        // square (= vSec_a). AHB has NO freewheel interval (complementary duty), so the winding conducts
        // the whole period ⇒ RMS ≈ Io, and the ASYMMETRIC duty gives a real DC bias Io·(2D−1) that the
        // gapped AHB (energy-transfer) transformer carries — confirmed against the ngspice deck
        // (secondary avg = Io·(2D−1), rms ≈ Io). The zero-offset inline model understated this bias.
        std::vector<double> iSecFB(iSec_a.size()), vSecFB(vSec_a.size());
        for (size_t k = 0; k < iSec_a.size(); ++k) { iSecFB[k] = iSec_a[k] - iSec_b[k]; vSecFB[k] = vSec_a[k]; }
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(wfm(iSecFB, time), wfm(vSecFB, time), fsw, "Secondary 0"));
    } else {
        // Center-tapped rectifier: two polarity-split half-windings. Half b is built in its own "positive
        // while conducting" reference; the MAS convention emits it in the dot reference (voltage in phase
        // with the primary), which negates both its voltage and its (SOURCE) current.
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(wfm(iSec_a, time), wfm(vSec_a, time), fsw, "Secondary 0a"));
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(wfm(negated(iSec_b), time), wfm(negated(vSec_b), time), fsw, "Secondary 0b"));
    }
    return with_model_duty(std::move(operatingPoint), D);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 4: Dual Active Bridge (DAB) — triple-phase-shift (SPS/EPS/DPS/TPS).
// The closed-form 8-segment sub-interval propagator below is a faithful port of
// MKF Dab.cpp:156-349: both bridge voltages Vab(θ)/Vcd(θ) are piecewise-constant,
// so the tank current iL(θ) and magnetizing current Im(θ) are exactly piecewise-
// linear; iL(0)/Im(0) are fixed by half-wave antisymmetry x(π)=−x(0). The MKF
// ZVS/modulation-type diagnostics do not shape a winding waveform and are omitted.
// ─────────────────────────────────────────────────────────────────────────────
namespace {

double dab_Vab_at(double theta, double V1, double D1) {
    theta = std::fmod(theta, 2.0 * M_PI);
    if (theta < 0) theta += 2.0 * M_PI;
    if (theta < D1)        return 0.0;
    if (theta < M_PI)      return  V1;
    if (theta < M_PI + D1) return 0.0;
    return -V1;
}
double dab_Vcd_at(double theta, double V2, double D2, double D3) {
    double ts = std::fmod(theta - D3, 2.0 * M_PI);
    if (ts < 0) ts += 2.0 * M_PI;
    if (ts < D2)        return 0.0;
    if (ts < M_PI)      return  V2;
    if (ts < M_PI + D2) return 0.0;
    return -V2;
}
struct DabSubInterval { double theta_start, theta_end, Vab, Vcd; };

std::vector<double> dab_boundary_angles(double D1, double D2, double D3) {
    auto wrap = [](double a) { a = std::fmod(a, 2.0 * M_PI); if (a < 0) a += 2.0 * M_PI; return a; };
    std::vector<double> raw = {0.0, wrap(D1), wrap(M_PI), wrap(M_PI + D1),
                               wrap(D3), wrap(D3 + D2), wrap(D3 + M_PI), wrap(D3 + M_PI + D2)};
    std::sort(raw.begin(), raw.end());
    std::vector<double> out;
    out.reserve(raw.size() + 1);
    constexpr double EPS = 1e-9;
    for (double a : raw) if (out.empty() || a - out.back() > EPS) out.push_back(a);
    if (out.empty() || out.back() < 2.0 * M_PI - EPS) out.push_back(2.0 * M_PI);
    return out;
}
std::vector<DabSubInterval> dab_build_subintervals(double V1, double V2, double D1, double D2, double D3) {
    auto angles = dab_boundary_angles(D1, D2, D3);
    std::vector<DabSubInterval> segs;
    segs.reserve(angles.size());
    for (size_t k = 0; k + 1 < angles.size(); ++k) {
        double a0 = angles[k], a1 = angles[k + 1], mid = 0.5 * (a0 + a1);
        segs.push_back({a0, a1, dab_Vab_at(mid, V1, D1), dab_Vcd_at(mid, V2, D2, D3)});
    }
    return segs;
}
// iL(0)/Im(0) from half-wave antisymmetry x(π) = −x(0): x(0) = −½·∫₀^π (dx/dt) dt.
void dab_initial_conditions(const std::vector<DabSubInterval>& segs, double N, double L, double Lm,
                            double Fs, double& iL0, double& Im0) {
    double inv_iL = 1.0 / (L * 2.0 * M_PI * Fs);
    double inv_Im = 1.0 / (Lm * 2.0 * M_PI * Fs);
    double sum_iL = 0.0, sum_Im = 0.0;
    for (const auto& s : segs) {
        if (s.theta_start >= M_PI) break;
        double end = std::min(s.theta_end, M_PI);
        double dtheta = end - s.theta_start;
        if (dtheta <= 0) continue;
        double vL = s.Vab - N * s.Vcd;
        sum_iL += vL * inv_iL * dtheta;
        sum_Im += N * s.Vcd * inv_Im * dtheta;   // Lm sits across the transformer primary = N·Vcd
    }
    iL0 = -0.5 * sum_iL;
    Im0 = -0.5 * sum_Im;
}
void dab_propagate_period(const std::vector<DabSubInterval>& segs, double N, double L, double Lm, double Fs,
                          double iL0, double Im0, std::vector<double>& bt, std::vector<double>& bi,
                          std::vector<double>& bm) {
    double inv_iL = 1.0 / (L * 2.0 * M_PI * Fs);
    double inv_Im = 1.0 / (Lm * 2.0 * M_PI * Fs);
    bt.clear(); bi.clear(); bm.clear();
    bt.reserve(segs.size() + 1); bi.reserve(segs.size() + 1); bm.reserve(segs.size() + 1);
    double iL = iL0, Im = Im0;
    bt.push_back(0.0); bi.push_back(iL); bm.push_back(Im);
    for (const auto& s : segs) {
        double dtheta = s.theta_end - s.theta_start;
        double vL = s.Vab - N * s.Vcd;
        iL += vL * inv_iL * dtheta;
        Im += N * s.Vcd * inv_Im * dtheta;
        bt.push_back(s.theta_end); bi.push_back(iL); bm.push_back(Im);
    }
}
double dab_sample(double theta, const std::vector<double>& bt, const std::vector<double>& by) {
    if (bt.empty()) return 0.0;
    if (theta <= bt.front()) return by.front();
    if (theta >= bt.back())  return by.back();
    auto it = std::upper_bound(bt.begin(), bt.end(), theta);
    size_t hi = static_cast<size_t>(it - bt.begin()), lo = hi - 1;
    double t = (theta - bt[lo]) / (bt[hi] - bt[lo]);
    return by[lo] + t * (by[hi] - by[lo]);
}

}  // anonymous namespace

// General DAB average power transfer for ANY modulation (SPS/EPS/DPS/TPS): averages Vab·iL over the period,
// reusing the exact subinterval/propagation kernel analytical_dab emits — so this power equals the power the
// emitted waveforms carry (no separate closed form to drift out of sync). D1/D2/D3 in RADIANS. Ported from
// MKF Dab::compute_power_general.
double dab_power_transfer(double V1, double V2, double N, double D3rad, double D1rad, double D2rad,
                          double Fs, double L) {
    auto segs = dab_build_subintervals(V1, V2, D1rad, D2rad, D3rad);
    constexpr double Lm_dummy = 1.0;   // power depends on iL only; Im (needs Lm) is irrelevant here
    double iL0, Im0;
    dab_initial_conditions(segs, N, L, Lm_dummy, Fs, iL0, Im0);
    std::vector<double> bt, bi, bm;
    dab_propagate_period(segs, N, L, Lm_dummy, Fs, iL0, Im0, bt, bi, bm);
    double power = 0.0;
    for (size_t k = 0; k < segs.size(); ++k)
        power += segs[k].Vab * 0.5 * (bi[k] + bi[k + 1]) * (segs[k].theta_end - segs[k].theta_start);
    return power / (2.0 * M_PI);
}

DabOutputCurrent dab_output_current(double V1, double V2, double N, double D3rad, double D1rad, double D2rad,
                              double Fs, double L, double Lm) {
    auto segs = dab_build_subintervals(V1, V2, D1rad, D2rad, D3rad);
    double iL0, Im0;
    dab_initial_conditions(segs, N, L, Lm, Fs, iL0, Im0);
    std::vector<double> bt, bi, bm;
    dab_propagate_period(segs, N, L, Lm, Fs, iL0, Im0, bt, bi, bm);
    // The current into the output at both ends of each segment (referred to the primary): it jumps where the
    // secondary bridge switches.
    auto into = [&](size_t k, size_t end) { return (bi[end] - bm[end]) * segs[k].Vcd / V2; };
    double mean = 0.0;
    for (size_t k = 0; k < segs.size(); ++k)
        mean += 0.5 * (into(k, k) + into(k, k + 1)) * (segs[k].theta_end - segs[k].theta_start) / (2.0 * M_PI);
    if (!(mean > 0.0)) throw std::invalid_argument("dab_output_current: this modulation delivers no power");
    double q = 0.0, low = 0.0, high = 0.0, square = 0.0, lowest = 0.0, highest = 0.0;
    auto visit = [&](double value) { low = std::min(low, value); high = std::max(high, value); };
    for (size_t k = 0; k < segs.size(); ++k) {
        const double a = into(k, k) - mean, b = into(k, k + 1) - mean, width = segs[k].theta_end - segs[k].theta_start;
        if ((a < 0.0) != (b < 0.0)) visit(q + 0.5 * a * width * a / (a - b));   // where it crosses the load current
        q += 0.5 * (a + b) * width;
        visit(q);
        square += (a * a + a * b + b * b) / 3.0 * width / (2.0 * M_PI);
        lowest = std::min({lowest, a, b});
        highest = std::max({highest, a, b});
    }
    return {(high - low) / mean / (2.0 * M_PI * Fs), std::sqrt(square) / mean, (highest - lowest) / mean};
}

// Series inductance L that delivers `P` at the given modulation (D1/D2/D3 in RADIANS). Power is monotonically
// decreasing in L, so geometric-bisect. Throws if P is unreachable even at minimal L (the modulation cannot
// deliver the requested power — no silent saturation, per the no-fallback rule). Used to size L for
// EPS/DPS/TPS designs so they still deliver the target power; SPS keeps its exact closed form.
double dab_series_inductance_for_power(double V1, double V2, double N, double D3rad, double D1rad,
                                       double D2rad, double Fs, double P) {
    if (P <= 0) throw std::invalid_argument("dab_series_inductance_for_power: power must be positive");
    double lo = 1e-12, hi = 1.0;   // L bounds spanning any realistic tank
    if (dab_power_transfer(V1, V2, N, D3rad, D1rad, D2rad, Fs, lo) < P)
        throw std::runtime_error("analytical_dab: requested power exceeds the achievable maximum at this "
                                 "modulation (D1/D2/D3) — cannot size the series inductance");
    for (int i = 0; i < 200; ++i) {
        double mid = std::sqrt(lo * hi);
        if (dab_power_transfer(V1, V2, N, D3rad, D1rad, D2rad, Fs, mid) > P) lo = mid; else hi = mid;
        if (hi / lo < 1.0 + 1e-10) break;
    }
    return std::sqrt(lo * hi);
}

// Ported from MKF converter_models/Dab.cpp:701 (process_operating_point_for_input_voltage).
MAS::OperatingPoint analytical_dab(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency, double magnetizingInductance,
                                   double seriesInductance,
                                   double innerPhaseShiftD1Degrees,
                                   double innerPhaseShiftD2Degrees,
                                   double outerPhaseShiftD3Degrees) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_dab: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    const double Fs = switchingFrequency;
    if (Fs <= 0) throw std::invalid_argument("analytical_dab: switching frequency must be positive");
    const double Lm = magnetizingInductance;
    if (Lm <= 0) throw std::invalid_argument("analytical_dab: magnetizing inductance must be positive");
    const double L = seriesInductance;
    if (L <= 0) throw std::invalid_argument("analytical_dab: series inductance must be positive");

    const double V1 = inputVoltage;
    const double N_main = turnsRatios[0];
    const double V2_main = outputVoltages[0];
    const double D1_rad = innerPhaseShiftD1Degrees * M_PI / 180.0;
    const double D2_rad = innerPhaseShiftD2Degrees * M_PI / 180.0;
    const double D3_rad = outerPhaseShiftD3Degrees * M_PI / 180.0;

    const double period = 1.0 / Fs;
    const double Thalf = period / 2.0;

    auto segs = dab_build_subintervals(V1, V2_main, D1_rad, D2_rad, D3_rad);
    double iL_start = 0.0, Im_start = 0.0;
    dab_initial_conditions(segs, N_main, L, Lm, Fs, iL_start, Im_start);
    std::vector<double> bnd_theta, bnd_iL, bnd_Im;
    dab_propagate_period(segs, N_main, L, Lm, Fs, iL_start, Im_start, bnd_theta, bnd_iL, bnd_Im);

    const int N_samples = 256;
    const int totalSamples = 2 * N_samples + 1;
    const double dt = Thalf / N_samples;
    const double angle_per_time = 2.0 * M_PI * Fs;

    // Circuit: bridge A -> series Lr -> transformer primary (Lm across it) -> ideal N:1 -> bridge B. The
    // transformer's primary TERMINAL voltage is therefore N·Vcd (the secondary is clamped by its bridge), not
    // the bridge voltage Vab (that includes the Lr drop, and put the primary 30+ deg out of phase with the
    // secondary at a typical outer phase shift). Lr carries the whole primary current iL (vLr = Vab − N·Vcd),
    // Lm integrates N·Vcd, and the ideal transformer passes the rest, iL − Im, to the secondaries.
    std::vector<double> time_full(totalSamples), iL_full(totalSamples),
        Vpri_full(totalSamples), Im_full(totalSamples);
    for (int k = 0; k < totalSamples; ++k) {
        double t = k * dt;
        double theta = std::fmod(t * angle_per_time, 2.0 * M_PI);
        if (theta < 0) theta += 2.0 * M_PI;
        time_full[k] = t;
        Vpri_full[k] = N_main * dab_Vcd_at(theta, V2_main, D2_rad, D3_rad);
        iL_full[k]  = dab_sample(theta, bnd_theta, bnd_iL);
        Im_full[k]  = dab_sample(theta, bnd_theta, bnd_Im);
    }

    MAS::OperatingPoint operatingPoint;
    // Primary (PASSIVE): the series-inductor current iL (load + magnetizing); voltage N·Vcd (dot reference).
    {
        MAS::Waveform currentWaveform;
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        currentWaveform.set_data(iL_full);
        currentWaveform.set_time(time_full);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_ancillary_label(Lbl::BIPOLAR_RECTANGULAR);
        voltageWaveform.set_data(Vpri_full);
        voltageWaveform.set_time(time_full);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, Fs, "Primary"));
    }
    // Secondaries (SOURCE): load-share projection of the transformer's LOAD current iL − Im onto each output.
    double total_g = 0.0;
    for (size_t i = 0; i < turnsRatios.size(); ++i)
        if (outputVoltages[i] > 0 && outputCurrents[i] > 0) total_g += outputCurrents[i] / outputVoltages[i];
    if (total_g <= 0) total_g = 1.0;
    for (size_t secIdx = 0; secIdx < turnsRatios.size(); ++secIdx) {
        double n_i = turnsRatios[secIdx];
        if (n_i <= 0) continue;
        double V2_i = outputVoltages[secIdx];
        double Io_i = outputCurrents[secIdx];
        double share = (V2_i > 0 && Io_i > 0) ? (Io_i / V2_i) / total_g : (secIdx == 0 ? 1.0 : 0.0);
        std::vector<double> iSecData(totalSamples), vSecData(totalSamples);
        for (int k = 0; k < totalSamples; ++k) {
            iSecData[k] = n_i * (iL_full[k] - Im_full[k]) * share;
            double theta = time_full[k] * angle_per_time;   // Vcd_at wraps internally (matches MKF)
            vSecData[k] = dab_Vcd_at(theta, V2_i, D2_rad, D3_rad);
        }
        MAS::Waveform secCurrentWfm;
        secCurrentWfm.set_ancillary_label(Lbl::CUSTOM);
        secCurrentWfm.set_data(iSecData);
        secCurrentWfm.set_time(time_full);
        MAS::Waveform secVoltageWfm;
        secVoltageWfm.set_ancillary_label(Lbl::BIPOLAR_RECTANGULAR);
        secVoltageWfm.set_data(vSecData);
        secVoltageWfm.set_time(time_full);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(secCurrentWfm, secVoltageWfm, Fs, "Secondary " + std::to_string(secIdx)));
    }
    // The square-wave bridge drives every switch at half the period: the model's switch duty is 0.5.
    return with_model_duty(std::move(operatingPoint), 0.5);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 5: resonant converter family (First-Harmonic Approximation).
// ─────────────────────────────────────────────────────────────────────────────

// ── SRC exact tank (state plane), see ConverterAnalytical.hpp ──
namespace {
// θ1, θ2 of the two state-plane arcs of a half period for gain M (0 <= M <= 1) and capacitor peak Vc >= 0.
// The acos arguments are clamped to [-1, 1] against rounding only: mathematically they lie inside for these ranges.
std::pair<double, double> src_arcs(double M, double Vc) {
    auto acosc = [](double x) { return std::acos(std::max(-1.0, std::min(1.0, x))); };
    return {acosc((1.0 + M + M * Vc) / (1.0 + M + Vc)), acosc((1.0 - M - M * Vc) / (1.0 - M + Vc))};
}
constexpr double kSrcResonanceTolerance = 1e-6;   // F within this below 1 is the resonance (fr from Lr·Cr rounding)
}  // namespace

// ── SRC tank through its circuit (ABT #2179): the exact piecewise-linear periodic steady state ──
// State z = (i, v, im, w, 1, q, iL1, iL2): tank current, Cr-series voltage, magnetizing current, rectifier-side winding
// voltage (all normalised as the tank), the constant 1 (the affine inputs), q = ∫ output current dτ (exact average) and
// the current doubler's two output-inductor currents (0 for the other rectifiers). Each
// conduction mode is linear, so a mode advances exactly by the matrix exponential of its 8×8 system; a mode ends when a
// diode current or a winding voltage crosses its bound (located to the double resolution). The steady state is the
// period-periodic state (shooting, Newton) at which the average output current equals the output voltage over the
// load. Nothing is fitted: the deck's elements, ideal switching diodes with a constant drop.
namespace {
constexpr int kZ = 8;
using SrcZ = std::array<double, kZ>;
using SrcA = std::array<std::array<double, kZ>, kZ>;
// iL1 / iL2: the current doubler's two output-inductor currents (referred to the primary, normalised as the tank);
// identically 0 for the other rectifiers.
enum SrcIdx { kI = 0, kV = 1, kIm = 2, kW = 3, kOne = 4, kQ = 5, kL1 = 6, kL2 = 7 };
// Centre-tapped / full bridge: CP / CN: a diode (pair) clamps w at +M / −M; FREE0: no diode conducts, the winding
// current is 0.
// Current doubler: CP: D1 off, D2 on, the winding carries Lo1's current (i − im = iL1); CN: D2 off, D1 on (i − im =
// −iL2); SHORT: both diodes conduct and short the winding (w = 0) while both inductors freewheel; DCM: an inductor
// current would have to reverse through its off diode (the output current fell to zero inside the period), which
// the model does not cover: entering it throws.
// Synchronous rectifier: in CP / CN its switches conduct (no drop); DP / DN: its body diodes, at +-(M + 2 drops).
// The CLLC's second resonant capacitor takes iL1's place in the state (referred voltage v2; only the doubler has iL1).
constexpr int kV2 = kL1;
enum SrcMode { kCP = 0, kCN, kFree0, kShort, kDcm, kDP, kDN, kSrcModes };
int src_opposite_mode(int m) {
    switch (m) { case kCP: return kCN; case kCN: return kCP; case kDP: return kDN; case kDN: return kDP; default: return m; }
}
const char* src_mode_name(int m) {
    switch (m) {
        case kCP: return "+ clamp"; case kCN: return "- clamp";
        case kShort: return "both doubler diodes conducting";
        case kDcm: return "doubler output current at zero";
        case kDP: return "+ body diodes"; case kDN: return "- body diodes";
        default: return "no diode conducting";
    }
}

SrcA src_mat_mul(const SrcA& a, const SrcA& b) {
    SrcA c{};
    for (int r = 0; r < kZ; ++r)
        for (int k = 0; k < kZ; ++k) {
            const double ark = a[r][k];
            if (ark == 0.0) continue;
            for (int col = 0; col < kZ; ++col) c[r][col] += ark * b[k][col];
        }
    return c;
}
SrcZ src_mat_vec(const SrcA& a, const SrcZ& x) {
    SrcZ y{};
    for (int r = 0; r < kZ; ++r) { double s = 0.0; for (int k = 0; k < kZ; ++k) s += a[r][k] * x[k]; y[r] = s; }
    return y;
}
// exp(A·t): scaling and squaring of the Taylor series (‖A·t/2^s‖∞ <= 1/2, terms to the double resolution).
SrcA src_expm(const SrcA& A, double t) {
    double nrm = 0.0;
    for (int r = 0; r < kZ; ++r) { double s = 0.0; for (int k = 0; k < kZ; ++k) s += std::abs(A[r][k] * t); nrm = std::max(nrm, s); }
    int sq = 0;
    if (nrm > 0.5) sq = static_cast<int>(std::ceil(std::log2(nrm / 0.5)));
    const double scale = t / std::ldexp(1.0, sq);
    SrcA X{}, E{}, term{};
    for (int r = 0; r < kZ; ++r) for (int k = 0; k < kZ; ++k) X[r][k] = A[r][k] * scale;
    for (int r = 0; r < kZ; ++r) { E[r][r] = 1.0; term[r][r] = 1.0; }
    for (int n = 1; n <= 40; ++n) {
        term = src_mat_mul(term, X);
        double big = 0.0;
        for (int r = 0; r < kZ; ++r) for (int k = 0; k < kZ; ++k) { term[r][k] /= n; E[r][k] += term[r][k]; big = std::max(big, std::abs(term[r][k])); }
        if (big < 1e-18) break;
    }
    for (int k = 0; k < sq; ++k) E = src_mat_mul(E, E);
    return E;
}
// exp(A·t)·z without forming the matrix: the Taylor series on the vector, in pieces of ‖A·t‖∞ <= 1/2.
SrcZ src_exp_apply(const SrcA& A, double t, SrcZ z) {
    double nrm = 0.0;
    for (int r = 0; r < kZ; ++r) { double s = 0.0; for (int k = 0; k < kZ; ++k) s += std::abs(A[r][k] * t); nrm = std::max(nrm, s); }
    const int pieces = std::max(1, static_cast<int>(std::ceil(nrm / 0.5)));
    for (int piece = 0; piece < pieces; ++piece) {
        SrcZ term = z;
        for (int n = 1; n <= 40; ++n) {
            term = src_mat_vec(A, term);
            double big = 0.0, size = 0.0;
            for (int k = 0; k < kZ; ++k) {
                term[k] *= t / pieces / n; z[k] += term[k];
                big = std::max(big, std::abs(term[k])); size = std::max(size, std::abs(z[k]));
            }
            if (big <= 1e-18 * size) break;
        }
    }
    return z;
}
double src_dot(const SrcZ& g, const SrcZ& z) { double s = 0.0; for (int k = 0; k < kZ; ++k) s += g[k] * z[k]; return s; }

struct SrcGuard { SrcZ g; int next; };
struct SrcGuards {   // at most two per mode (no allocation in the stepping loop)
    std::array<SrcGuard, 2> g{};
    int n = 0;
    SrcGuards(std::initializer_list<SrcGuard> l) { for (const auto& x : l) g[n++] = x; }
    const SrcGuard* begin() const { return g.data(); }
    const SrcGuard* end() const { return g.data() + n; }
    int size() const { return n; }
    const SrcGuard& operator[](int k) const { return g[k]; }
};

// The tank + network at clamp M: each mode's system matrix and the guards that end it.
struct SrcPwl {
    double M, lam, sigma, a, l, Ed, eo, beta, lam2 = 0.0, rho, Mdiode, on = 0.0, off = 0.0;
    bool hasLm, fb, cd, c2, sr;
    SrcPwl(const SrcTankNetwork& n, double gain) : M(gain) {
        lam = n.capacitanceRatio;
        sigma = n.seriesRatio;
        hasLm = n.magnetizingRatio.has_value();
        a = hasLm ? *n.magnetizingRatio : 0.0;
        l = n.leakageRatio;
        fb = n.rectifier == SrcRectifier::FULL_BRIDGE;
        cd = n.rectifier == SrcRectifier::CURRENT_DOUBLER;
        beta = n.outputInductanceRatio;
        if (cd && !(beta > 0.0))
            throw std::invalid_argument("SRC tank: a current-doubler rectifier needs its output inductance (n²·Lo/Lr > 0)");
        Ed = n.diodeDrop;
        sr = n.synchronous.has_value();
        eo = sr ? M : M - (fb ? 2.0 : 1.0) * Ed;
        Mdiode = sr ? M + 2.0 * Ed : M;
        if (sr) { on = n.synchronous->on; off = n.synchronous->off; }
        c2 = n.secondaryCapacitanceRatio.has_value();
        if (c2) lam2 = *n.secondaryCapacitanceRatio;
        rho = n.secondaryResistance;
        if (cd && (c2 || sr || rho != 0.0))
            throw std::invalid_argument("SRC tank: a current doubler with a secondary resonant capacitor, resistance or "
                                        "synchronous rectifier is not modelled");
    }
    double clamp(int mode) const { return mode == kCP ? M : mode == kCN ? -M : mode == kDP ? Mdiode : -Mdiode; }
    // FREE0's winding voltage (the magnetizing share of the tank drive; the whole drive without Lm).
    double free0_w(double s, const SrcZ& z) const {
        return (hasLm ? a * (s - z[kV]) / (sigma + a) : (s - z[kV])) - (c2 ? z[kV2] : 0.0);
    }
    // Current doubler, CP (sg = +1) / CN (sg = −1): the conducting inductor (referred β = n²·Lo/Lr) sits in series
    // with the secondary leakage l, and the rectifier node it does not feed is held at −Ed by its diode, so that
    // series branch sees the clamp sg·(eo + Ed) = sg·M:  (l + β)·d(i − im)/dτ = vP − sg·M. With the tank
    // (σ·di/dτ = s − v − vP, Lm: a·dim/dτ = vP) the magnetizing node is vP = pV·v + pOne. The winding voltage is what
    // the leakage leaves of vP: w = vP − l·d(i − im)/dτ.
    struct CdBranch { double Lp, pV, pOne; };
    CdBranch cd_branch(double sg, double s) const {
        const double Lp = l + beta;
        const double den = sigma + Lp + (hasLm ? Lp * sigma / a : 0.0);
        return {Lp, -Lp / den, (Lp * s + sigma * sg * M) / den};
    }
    double cd_w(int mode, double s, double v) const {
        if (mode == kShort) return 0.0;
        const double sg = mode == kCP ? 1.0 : -1.0;
        const CdBranch b = cd_branch(sg, s);
        const double vP = b.pV * v + b.pOne;
        return vP - l * (vP - sg * M) / b.Lp;
    }
    SrcA matrix(int mode, double s) const {
        SrcA A{};
        A[kV][kI] = 1.0 / lam;
        if (cd) {
            if (mode == kShort) {
                // Both diodes short the winding: the clamp rows below at w = 0; both inductors freewheel into eo + Ed.
                const double den = sigma + l + (hasLm ? l * sigma / a : 0.0);
                const double pV = -l / den, pOne = l * s / den;
                A[kI][kV] = (-1.0 - pV) / sigma; A[kI][kOne] = (s - pOne) / sigma;
                if (hasLm) { A[kIm][kV] = pV / a; A[kIm][kOne] = pOne / a; }
                A[kL1][kOne] = -M / beta; A[kL2][kOne] = -M / beta;
            } else {
                const double sg = mode == kCP ? 1.0 : -1.0;
                const CdBranch b = cd_branch(sg, s);
                A[kI][kV] = (-1.0 - b.pV) / sigma; A[kI][kOne] = (s - b.pOne) / sigma;
                if (hasLm) { A[kIm][kV] = b.pV / a; A[kIm][kOne] = b.pOne / a; }
                // The conducting inductor carries the winding current sg·(i − im); the other freewheels.
                const int on = mode == kCP ? kL1 : kL2, off = mode == kCP ? kL2 : kL1;
                A[on][kV] = sg * b.pV / b.Lp; A[on][kOne] = sg * (b.pOne - sg * M) / b.Lp;
                A[off][kOne] = -M / beta;
                A[kW][kI] = (beta / b.Lp) * b.pV / lam;   // w = (β/Lp)·vP + l·sg·M/Lp
            }
            // Both inductors deliver the output current in every mode.
            A[kQ][kL1] = 1.0; A[kQ][kL2] = 1.0;
            return A;
        }
        if (mode == kFree0) {
            if (hasLm) {
                const double L = sigma + a;   // Lr + Lm in series (the leakage carries no current)
                A[kI][kV] = -1.0 / L; A[kI][kOne] = s / L;
                A[kIm][kV] = -1.0 / L; A[kIm][kOne] = s / L;
                A[kW][kI] = -a / (lam * L);
            } else {
                A[kW][kI] = -1.0 / lam;   // i stays 0: w follows the drive minus the capacitor
            }
            return A;
        }
        // Lr carries i, Lm carries im, the leakage carries i − im: the magnetizing node voltage vP.
        const double den = sigma + l + (hasLm ? l * sigma / a : 0.0);
        const double pV = -l / den, pW = sigma / den, pOne = l * s / den;   // vP = pV·v + pW·w + pOne
        A[kI][kV] = (-1.0 - pV) / sigma; A[kI][kW] = -pW / sigma; A[kI][kOne] = (s - pOne) / sigma;
        if (hasLm) { A[kIm][kV] = pV / a; A[kIm][kW] = pW / a; A[kIm][kOne] = pOne / a; }
        // Beyond the leakage the branch holds w plus the second capacitor's voltage and the resistance's drop.
        auto inBranch = [&](int state, double volts) {
            A[kI][state] -= pW * volts / sigma;
            if (hasLm) A[kIm][state] += pW * volts / a;
        };
        if (rho != 0.0) { inBranch(kI, rho); inBranch(kIm, -rho); }
        if (c2) { inBranch(kV2, 1.0); A[kV2][kI] = 1.0 / lam2; A[kV2][kIm] = -1.0 / lam2; }
        // The output current is the clamping diode's, |i − im| (w is held at the clamp: its row stays 0).
        const double sign = mode == kCP || mode == kDP ? 1.0 : -1.0;
        A[kQ][kI] = sign; A[kQ][kIm] = -sign;
        return A;
    }
    SrcGuards guards(int mode) const {
        // A guard g·z >= 0 holds in the mode; its crossing leads to `next`.
        auto it = [](double ki) { SrcZ z{}; z[kI] = ki; z[kIm] = -ki; return z; };              // the diode current
        auto wg = [&](double kw) { SrcZ z{}; z[kW] = kw; z[kOne] = Mdiode; return z; };         // M ∓ w
        auto level = [](double ki, double bound) { SrcZ z{}; z[kI] = ki; z[kIm] = -ki; z[kOne] = bound; return z; };
        if (cd) {
            // D1's current iL1 − (i − im), D2's iL2 + (i − im); the off diode's voltage sg·w; the output current.
            SrcZ d1{}; d1[kL1] = 1.0; d1[kI] = -1.0; d1[kIm] = 1.0;
            SrcZ d2{}; d2[kL2] = 1.0; d2[kI] = 1.0; d2[kIm] = -1.0;
            SrcZ wp{}; wp[kW] = 1.0;
            SrcZ wn{}; wn[kW] = -1.0;
            SrcZ io{}; io[kL1] = 1.0; io[kL2] = 1.0;
            switch (mode) {
                case kShort: return {{d1, kCP}, {d2, kCN}};
                case kCP: return {{wp, kShort}, {io, kDcm}};
                case kCN: return {{wn, kShort}, {io, kDcm}};
            }
            throw std::logic_error("SRC tank: unknown current-doubler conduction mode");
        }
        if (sr) switch (mode) {
            case kCP: return {{level(1.0, -off), kDP}};
            case kCN: return {{level(-1.0, -off), kDN}};
            case kDP: return {{it(1.0), kFree0}, {level(-1.0, on), kCP}};
            case kDN: return {{it(-1.0), kFree0}, {level(1.0, on), kCN}};
            case kFree0: return {{wg(-1.0), kDP}, {wg(1.0), kDN}};
        }
        switch (mode) {
            case kCP: return {{it(1.0), kFree0}};
            case kCN: return {{it(-1.0), kFree0}};
            case kFree0: return {{wg(-1.0), kCP}, {wg(1.0), kCN}};
        }
        throw std::logic_error("SRC tank: unknown conduction mode");
    }
    // Entering `mode` at state z (the bridge drive s): the clamped / algebraic winding voltage.
    void enter(int mode, double s, SrcZ& z) const {
        if (cd) {
            if (mode == kDcm)
                throw std::invalid_argument("SRC tank: the current doubler's output current falls to zero inside the "
                                            "switching period (discontinuous conduction of its output inductors), which "
                                            "the model does not cover");
            // One diode off: its inductor carries exactly the winding current.
            if (mode == kCP) z[kL1] = z[kI] - z[kIm];
            else if (mode == kCN) z[kL2] = -(z[kI] - z[kIm]);
            z[kW] = cd_w(mode, s, z[kV]);
            return;
        }
        z[kW] = mode == kFree0 ? free0_w(s, z) : clamp(mode);
    }
    // Across a bridge transition (s flips): every algebraic winding voltage follows the drive (FREE0; the current
    // doubler's every mode), a diode clamp holds.
    void edge(int mode, double s, SrcZ& z) const {
        if (cd || mode == kFree0) enter(mode, s, z);
    }
};

struct SrcSegment { double t0, t1; int mode; double s; SrcZ z0; };
struct SrcPeriod { SrcZ z; int mode; std::vector<SrcSegment> segments; };

// One period from (z0, mode0) at the positive bridge transition: τ ∈ [0, γ) at s = +1, [γ, 2γ) at s = −1 (only the
// first half with halfOnly: the state just before the negative transition).
SrcPeriod src_propagate(const SrcPwl& P, double gamma, SrcZ z, int mode, bool record, bool halfOnly = false) {
    constexpr int kStepsPerHalf = 128;   // event bracketing only: every event is located exactly inside its step
    constexpr double kGuardZero = 1e-12;   // a guard this close to 0 is at 0 (rounding of states of order 1)
    constexpr int kMaxChangesPerStep = 64; // far above any circuit's: only a search that creeps without advancing gets there
    const double h = gamma / kStepsPerHalf;
    SrcPeriod out;
    std::array<SrcA, 2 * kSrcModes> phiCache{};   // exp(A·h) per (mode, s)
    std::array<bool, 2 * kSrcModes> cached{};
    auto phi = [&](int m, double s) -> const SrcA& {
        const int key = m * 2 + (s > 0 ? 0 : 1);
        if (!cached[key]) { phiCache[key] = src_expm(P.matrix(m, s), h); cached[key] = true; }
        return phiCache[key];
    };
    double tSeg = 0.0;
    SrcZ zSeg = z;
    auto close = [&](double t, double s) {
        if (record) out.segments.push_back({tSeg, t, mode, s, zSeg});
    };
    // Takes the transitions a just-entered mode violates at once (zero-length modes), then opens the segment. A clamp
    // entered with winding current of the other sign is the other diode's: it conducts until that current is gone.
    auto settle = [&](double t, double s) {
        for (int k = 0; k < 16; ++k) {
            bool moved = false;
            for (const auto& gd : P.guards(mode)) {
                if (src_dot(gd.g, z) < -kGuardZero) {
                    mode = P.cd || mode == kFree0 || gd.next != kFree0 ? gd.next : src_opposite_mode(mode);
                    P.enter(mode, s, z); moved = true; break;
                }
            }
            if (!moved) { tSeg = t; zSeg = z; return; }
        }
        throw std::runtime_error(std::string("SRC tank: the rectifier chatters between modes at ") + src_mode_name(mode) +
                                    " (t " + std::to_string(t) + ", i " + std::to_string(z[kI]) + ", im " + std::to_string(z[kIm]) +
                                    ", w " + std::to_string(z[kW]) + ", v " + std::to_string(z[kV]) + ", M " + std::to_string(P.M) + ")");
    };
    for (int half = 0; half < 2; ++half) {
        const double s = half == 0 ? 1.0 : -1.0;
        if (half == 1) {
            close(gamma, 1.0);
            if (halfOnly) { out.z = z; out.mode = mode; return out; }
        }
        P.edge(mode, s, z);   // an algebraic w follows the drive across the bridge edge
        settle(half * gamma, s);
        for (int step = 0; step < kStepsPerHalf; ++step) {
            double t = half * gamma + step * h;
            const double tEnd = half * gamma + (step + 1) * h;
            int changes = 0;
            bool full = true;   // no event inside this step yet: it advances by the cached exp(A·h)
            while (t < tEnd) {
                const double dt = full ? h : tEnd - t;
                SrcA A = P.matrix(mode, s);
                SrcZ z1 = full ? src_mat_vec(phi(mode, s), z) : src_exp_apply(A, dt, z);
                // The earliest guard this sub-step violates.
                const auto gs = P.guards(mode);
                double best = dt; int bestK = -1;
                for (int k = 0; k < gs.size(); ++k) {
                    const double g1 = src_dot(gs[k].g, z1);
                    if (!(g1 < 0.0)) continue;
                    // Safeguarded Newton on the crossing time (dG/dτ = G·A·z), bracketed by [lo, hi].
                    double lo = 0.0, hi = dt;
                    const double flo = std::max(0.0, src_dot(gs[k].g, z));
                    double x = (flo > 0.0) ? dt * flo / (flo - g1) : 0.5 * dt, xHit = hi;
                    for (int it = 0; it < 100; ++it) {
                        const SrcZ zx = src_exp_apply(A, x, z);
                        const double fx = src_dot(gs[k].g, zx);
                        const double dfx = src_dot(gs[k].g, src_mat_vec(A, zx));
                        // A zero the guard rises through is the one this mode was entered at, not the one that ends it.
                        const bool entry = std::abs(fx) < kGuardZero && dfx > 0.0;
                        if (fx < 0.0 && !entry) { hi = x; xHit = x; } else { lo = x; }
                        if ((std::abs(fx) < 1e-15 && !entry) || hi - lo < 1e-15 * std::max(1.0, gamma)) { xHit = x; break; }
                        double xn = (dfx != 0.0) ? x - fx / dfx : 0.5 * (lo + hi);
                        if (!(xn > lo && xn < hi)) xn = 0.5 * (lo + hi);
                        x = xn;
                    }
                    if (xHit < best || bestK < 0) { best = xHit; bestK = k; }
                }
                if (bestK < 0) { z = z1; t = tEnd; continue; }
                full = false;
                z = src_exp_apply(A, best, z);
                t += best;
                close(t, s);
                if (++changes > kMaxChangesPerStep)
                    throw std::runtime_error(std::string("SRC tank: the rectifier changes mode without end at ") +
                                             src_mode_name(mode) + " (t " + std::to_string(t) + ", M " + std::to_string(P.M) + ")");
                mode = gs[bestK].next; P.enter(mode, s, z);
                settle(t, s);
                if (t >= tEnd) break;
            }
        }
    }
    close(2.0 * gamma, -1.0);
    out.z = z; out.mode = mode;
    return out;
}

// Gaussian elimination with partial pivoting (the Newton step); throws on a singular Jacobian.
std::vector<double> src_solve_linear(std::vector<std::vector<double>> A, std::vector<double> b) {
    const size_t n = b.size();
    for (size_t col = 0; col < n; ++col) {
        size_t piv = col;
        for (size_t r = col + 1; r < n; ++r) if (std::abs(A[r][col]) > std::abs(A[piv][col])) piv = r;
        if (!(std::abs(A[piv][col]) > 1e-300)) throw std::runtime_error("SRC tank: singular steady-state Jacobian");
        std::swap(A[piv], A[col]); std::swap(b[piv], b[col]);
        for (size_t r = col + 1; r < n; ++r) {
            const double f = A[r][col] / A[col][col];
            for (size_t k = col; k < n; ++k) A[r][k] -= f * A[col][k];
            b[r] -= f * b[col];
        }
    }
    std::vector<double> x(n);
    for (size_t r = n; r-- > 0;) {
        double s = b[r];
        for (size_t k = r + 1; k < n; ++k) s -= A[r][k] * x[k];
        x[r] = s / A[r][r];
    }
    return x;
}
}  // namespace

struct SrcTankSolution {
    SrcTankNetwork net;
    double M = 0.0, gamma = 0.0, r = 0.0, rms = 0.0, peak = 0.0;
    std::vector<SrcSegment> segments;
    SrcExactTank::State state(double tau) const {
        double t = std::fmod(tau, 2.0 * gamma);
        if (t < 0) t += 2.0 * gamma;
        const SrcPwl P(net, M);
        for (const auto& sg : segments) {
            if (t <= sg.t1 || &sg == &segments.back()) {
                const SrcA A = P.matrix(sg.mode, sg.s);
                const SrcZ z = src_exp_apply(A, std::max(0.0, t - sg.t0), sg.z0);
                const SrcZ dz = src_mat_vec(A, z);
                const int clamp = sg.mode == kCP || sg.mode == kDP ? 1 : (sg.mode == kCN || sg.mode == kDN ? -1 : 0);
                // The magnetizing node (the primary terminal) is Lm's voltage a·dim/dτ; without Lm it is w.
                return {z[kI], z[kV], z[kIm], z[kW], P.hasLm ? P.a * dz[kIm] : z[kW], clamp, P.c2 ? z[kV2] : 0.0};
            }
        }
        throw std::logic_error("SRC tank: empty steady-state solution");
    }
};

namespace {
// The periodic steady state at (M, γ) for load r, solving either M (γ given) or γ (M given) with it: Newton on the
// state at the positive bridge transition (i, v, im, and the current doubler's iL1 / iL2; see unpack) plus the unknown
// parameter, residuals = periodicity and the output current balance. Starts from the bare tank's solution.
// `startFrom`: a neighbouring solution of the same network to start from instead (continuation in frequency).
std::shared_ptr<SrcTankSolution> src_network_steady_state(const SrcTankNetwork& net, double r, double M, double gamma,
                                                          bool solveGain, const SrcTankSolution* startFrom = nullptr) {
    const bool cd = net.rectifier == SrcRectifier::CURRENT_DOUBLER;
    const bool hasC2 = net.secondaryCapacitanceRatio.has_value();
    SrcZ z{}; z[kOne] = 1.0;
    {
        // Start: the bare tank's arcs, the magnetizing current at its negative peak, the − clamp.
        const double Mb = cd ? 2.0 * M : M;
        z[kIm] = net.magnetizingRatio ? -Mb * gamma / (2.0 * *net.magnetizingRatio) : 0.0;
        if (cd) {
            // A current doubler's output inductors hold their currents near half the output current each (eo·r/2), so
            // its winding current is close to a square wave of that amplitude (CN: i − im = −iL2) and its winding
            // swings about ±2·M; the series capacitor is then at the negative end of its ramp, −γ·iL/(2·λ).
            const double iL = std::max(0.0, M - net.diodeDrop) * r / 2.0;
            z[kL1] = z[kL2] = iL;
            z[kI] = z[kIm] - iL;
            z[kV] = -gamma * iL / (2.0 * net.capacitanceRatio);
        } else {
            const double Vc = std::min(1.0, Mb) * r * gamma / 2.0;
            z[kI] = -std::sqrt(std::max(0.0, Vc * (1.0 - std::min(1.0, Mb * Mb)) * (2.0 + Vc)));
            z[kV] = -std::min(1.0, Mb) * Vc;
        }
        z[kW] = -M;
        if (hasC2) z[kV2] = z[kV] / *net.secondaryCapacitanceRatio;   // the same charge, less Lm's
    }
    // Solved over half a period and its mirror: the current doubler (see below) and every continued solution (half the work).
    const bool halfWave = cd || startFrom || hasC2;
    int mode0 = kCN;
    if (startFrom) {
        z = startFrom->segments.front().z0; z[kQ] = 0.0;
        mode0 = startFrom->segments.front().mode;
    }
    double p = solveGain ? M : gamma;
    // Unknowns: the tank current (unless FREE0 without Lm, where it is 0), the Cr-series voltage, the magnetizing
    // current (with Lm, outside FREE0: in FREE0 the winding current is 0, so im = i), the parameter (w is ±M or
    // algebraic).
    const bool hasLm = net.magnetizingRatio.has_value();
    auto iFree = [&]() { return !(mode0 == kFree0 && !hasLm); };
    auto imFree = [&]() { return hasLm && mode0 != kFree0; };
    // Current doubler: the inductor that carries the winding current is tied to it (CP: iL1 = i − im, CN: iL2 =
    // −(i − im)); the other (both in SHORT) is free.
    auto l1Free = [&]() { return cd && mode0 != kCP; };
    auto l2Free = [&]() { return cd && mode0 != kCN; };
    auto unpack = [&](const std::vector<double>& u, SrcZ& zz, double& MM, double& gg) {
        zz = SrcZ{}; zz[kOne] = 1.0;
        size_t k = 0;
        if (iFree()) zz[kI] = u[k++];
        zz[kV] = u[k++];
        if (imFree()) zz[kIm] = u[k++];
        else if (mode0 == kFree0) zz[kIm] = zz[kI];
        if (l1Free() || hasC2) zz[kL1] = u[k++];
        if (l2Free()) zz[kL2] = u[k++];
        if (cd && mode0 == kCP) zz[kL1] = zz[kI] - zz[kIm];
        if (cd && mode0 == kCN) zz[kL2] = -(zz[kI] - zz[kIm]);
        const double pp = u.back();
        MM = solveGain ? pp : M; gg = solveGain ? gamma : pp;
        if (cd) zz[kW] = SrcPwl(net, MM).cd_w(mode0, 1.0, zz[kV]);   // algebraic in every doubler mode
        else if (mode0 == kFree0) zz[kW] = SrcPwl(net, MM).free0_w(1.0, zz);   // algebraic in FREE0
        else zz[kW] = SrcPwl(net, MM).clamp(mode0);
    };
    auto pack = [&](const SrcZ& zz, double pp) {
        std::vector<double> u;
        if (iFree()) u.push_back(zz[kI]);
        u.push_back(zz[kV]);
        if (imFree()) u.push_back(zz[kIm]);
        if (l1Free() || hasC2) u.push_back(zz[kL1]);
        if (l2Free()) u.push_back(zz[kL2]);
        u.push_back(pp);
        return u;
    };
    // Current doubler: the period is solved as its half-wave symmetry, the state just before the negative bridge
    // transition being the mirror of the start (i, v, im, w negated, Lo1 and Lo2 exchanged, the clamps exchanged).
    // The full-period periodicity alone does not fix the solution there: a DC current circulating Lm → winding →
    // Lo1 → Lo2 changes no diode current and no winding voltage, so every such offset is periodic too (a singular
    // Jacobian). What fixes it in the circuit is the loop's resistance, which damps the circulating current away:
    // the symmetric solution, the one the half-wave condition selects.
    auto mirrorMode = [](int m) { return src_opposite_mode(m); };
    auto mirrorZ = [cd](SrcZ zz) {
        zz[kI] = -zz[kI]; zz[kV] = -zz[kV]; zz[kIm] = -zz[kIm]; zz[kW] = -zz[kW];
        if (cd) std::swap(zz[kL1], zz[kL2]); else zz[kV2] = -zz[kV2];
        zz[kQ] = 0.0;
        return zz;
    };
    // The mode the solved stretch must end in: the start's (a period), its mirror (the doubler's half period).
    auto endTarget = [&]() { return halfWave ? mirrorMode(mode0) : mode0; };
    // residual: periodicity of the free state components + output current balance; also returns the end mode.
    auto residual = [&](const std::vector<double>& u, int& endMode) {
        SrcZ zz; double MM, gg;
        unpack(u, zz, MM, gg);
        if (!(MM > 0.0) || !(gg > 0.0)) throw std::runtime_error("SRC tank: the steady-state solve left the physical "
                                                                   "range (gain or half period <= 0)");
        const SrcPwl P(net, MM);
        if (halfWave) {
            const SrcPeriod hp = src_propagate(P, gg, zz, mode0, false, true);
            endMode = hp.mode;
            const SrcZ zm = mirrorZ(hp.z);
            std::vector<double> R;
            R.push_back(zm[kI] - zz[kI]);
            R.push_back(zm[kV] - zz[kV]);
            if (imFree()) R.push_back(zm[kIm] - zz[kIm]);
            if (l1Free() || hasC2) R.push_back(zm[kL1] - zz[kL1]);
            if (l2Free()) R.push_back(zm[kL2] - zz[kL2]);
            R.push_back(hp.z[kQ] / gg - P.eo * r);
            return R;
        }
        const SrcPeriod per = src_propagate(P, gg, zz, mode0, false);
        endMode = per.mode;
        std::vector<double> R;
        if (iFree()) R.push_back(per.z[kI] - zz[kI]);
        R.push_back(per.z[kV] - zz[kV]);
        if (imFree()) R.push_back(per.z[kIm] - zz[kIm]);
        if (l1Free()) R.push_back(per.z[kL1] - zz[kL1]);
        if (l2Free()) R.push_back(per.z[kL2] - zz[kL2]);
        R.push_back(per.z[kQ] / (2.0 * gg) - P.eo * r);
        return R;
    };
    auto norm = [](const std::vector<double>& R) { double m = 0.0; for (double x : R) m = std::max(m, std::abs(x)); return m; };
    std::vector<double> u = pack(z, p);
    int endMode = mode0;
    std::vector<double> R = residual(u, endMode);
    for (int iter = 0; iter < 80; ++iter) {
        if (endMode != endTarget()) {
            // The period ends in another mode than it started: restart from that mode (the state is continuous; the
            // doubler's half period: from the mirror of its end).
            SrcZ zz; double MM, gg; unpack(u, zz, MM, gg);
            const SrcPwl P(net, MM);
            if (halfWave) {
                const SrcPeriod hp = src_propagate(P, gg, zz, mode0, false, true);
                const double pp = u.back();
                mode0 = mirrorMode(hp.mode);
                u = pack(mirrorZ(hp.z), pp);
                R = residual(u, endMode);
                continue;
            }
            const SrcPeriod per = src_propagate(P, gg, zz, mode0, false);
            const double pp = u.back();
            mode0 = per.mode;
            u = pack(per.z, pp);
            R = residual(u, endMode);
            continue;
        }
        if (norm(R) < 1e-12) break;
        const size_t n = u.size();
        std::vector<std::vector<double>> J(R.size(), std::vector<double>(n));
        for (size_t k = 0; k < n; ++k) {
            std::vector<double> up = u;
            const double du = 1e-7 * std::max(1.0, std::abs(u[k]));
            up[k] += du;
            int em = 0;
            const std::vector<double> Rp = residual(up, em);
            for (size_t rr = 0; rr < R.size(); ++rr) J[rr][k] = (Rp[rr] - R[rr]) / du;
        }
        std::vector<double> negR(R.size());
        for (size_t k = 0; k < R.size(); ++k) negR[k] = -R[k];
        const std::vector<double> step = src_solve_linear(J, negR);
        double lambda = 1.0;
        bool accepted = false;
        for (int ls = 0; ls < 30; ++ls, lambda *= 0.5) {
            std::vector<double> un = u;
            for (size_t k = 0; k < n; ++k) un[k] += lambda * step[k];
            if (!(un.back() > 0.0)) continue;
            int em = 0;
            std::vector<double> Rn;
            try { Rn = residual(un, em); } catch (const std::invalid_argument&) { continue; } catch (const std::runtime_error&) { continue; }
            if (norm(Rn) < norm(R) || em != endTarget()) { u = un; R = Rn; endMode = em; accepted = true; break; }
        }
        if (!accepted) break;
    }
    if (endMode != endTarget() || !(norm(R) < 1e-10))
        throw std::runtime_error("SRC tank: the periodic steady state through the converter circuit did not converge "
                                 "(F = " + std::to_string(M_PI / (solveGain ? gamma : u.back())) + ", M = " +
                                 std::to_string(solveGain ? u.back() : M) + ", residual " + std::to_string(norm(R)) + ")");
    auto sol = std::make_shared<SrcTankSolution>();
    sol->net = net; sol->r = r;
    SrcZ zz; double MM, gg; unpack(u, zz, MM, gg);
    sol->M = MM; sol->gamma = gg;
    const SrcPwl P(net, MM);
    sol->segments = src_propagate(P, gg, zz, mode0, true).segments;
    // rms and peak of the tank current: Simpson over every segment at <= γ/1024 (smooth inside a segment).
    double s2 = 0.0, pk = 0.0;
    for (const auto& sg : sol->segments) {
        const double len = sg.t1 - sg.t0;
        if (!(len > 0.0)) continue;
        int nsub = std::max(2, static_cast<int>(std::ceil(len / (gg / 1024.0))));
        if (nsub % 2) ++nsub;
        const double dt = len / nsub;
        const SrcA Phi = src_expm(P.matrix(sg.mode, sg.s), dt);
        SrcZ zk = sg.z0;
        double acc = 0.0;
        for (int k = 0; k <= nsub; ++k) {
            const double w = (k == 0 || k == nsub) ? 1.0 : (k % 2 ? 4.0 : 2.0);
            acc += w * zk[kI] * zk[kI];
            pk = std::max(pk, std::abs(zk[kI]));
            zk = src_mat_vec(Phi, zk);
        }
        s2 += acc * dt / 3.0;
    }
    sol->rms = std::sqrt(s2 / (2.0 * gg));
    sol->peak = pk;
    return sol;
}

SrcExactTank src_network_tank(const std::shared_ptr<SrcTankSolution>& sol) {
    SrcExactTank t{};
    t.frequencyRatio = M_PI / sol->gamma;
    t.halfPeriod = sol->gamma;
    t.gain = sol->M;
    t.network = sol;
    t.initialCurrent = sol->state(0.0).i;
    // The first upward zero of the tank current in the positive half period (bisection on the exact state).
    double lo = 0.0, hi = sol->gamma;
    if (sol->state(lo).i < 0.0 && sol->state(hi).i > 0.0) {
        for (int it = 0; it < 200 && hi - lo > 1e-15 * sol->gamma; ++it) {
            const double mid = 0.5 * (lo + hi);
            if (sol->state(mid).i < 0.0) lo = mid; else hi = mid;
        }
        t.firstArc = 0.5 * (lo + hi);
    } else {
        t.firstArc = 0.0;   // the current is not negative at the transition: it starts its positive arc there
    }
    t.capacitorPeak = std::abs(sol->state(t.firstArc).v);
    return t;
}
}  // namespace

SrcTankNetwork src_tank_network(const SrcCircuit& circuit, double resonantInductance, double resonantCapacitance,
                                double bridgeVoltage, const std::vector<double>& turnsRatios) {
    const double Lr = resonantInductance, Cr = resonantCapacitance, Vg = bridgeVoltage;
    if (!(Lr > 0.0) || !(Cr > 0.0) || !(Vg > 0.0) || turnsRatios.empty())
        throw std::invalid_argument("src_tank_network: Lr, Cr, the bridge voltage and the turns ratios must be given and > 0");
    for (double n : turnsRatios)
        if (!(n > 0.0)) throw std::invalid_argument("src_tank_network: every turns ratio must be > 0");
    SrcTankNetwork net;
    net.rectifier = circuit.rectifier;
    if (circuit.bridgeSeriesCapacitance) {
        const double Cb = *circuit.bridgeSeriesCapacitance;
        if (!(Cb > 0.0)) throw std::invalid_argument("src_tank_network: the bridge series capacitance must be > 0");
        net.capacitanceRatio = Cb / (Cr + Cb);   // Cr in series with Cb, over Cr
    }
    const double k = circuit.transformerCoupling;
    if (!(k > 0.0 && k <= 1.0))
        throw std::invalid_argument("src_tank_network: the transformer coupling must lie in (0, 1]; got " + std::to_string(k));
    if (circuit.magnetizingInductance) {
        const double Lm = *circuit.magnetizingInductance;
        if (!(Lm > 0.0)) throw std::invalid_argument("src_tank_network: the magnetizing inductance must be > 0");
        net.magnetizingRatio = Lm / Lr;
        // The deck couples the primary (L = Lm) to each secondary at k (and the secondaries to each other at k²):
        // all the leakage sits on the secondary side, Lm·(1/k² − 1) referred to the primary.
        net.leakageRatio = Lm * (1.0 / (k * k) - 1.0) / Lr;
        if (circuit.leakageWithinSeriesInductance) {
            net.seriesRatio = 1.0 - (1.0 - k * k) * Lm / Lr;
            if (!(net.seriesRatio > 0.0))
                throw std::invalid_argument("src_tank_network: the transformer's leakage reaches the whole resonant inductance");
        }
    } else if (k < 1.0) {
        throw std::invalid_argument("src_tank_network: a transformer coupling below 1 needs its magnetizing inductance");
    }
    if (!(circuit.diodeDrop >= 0.0)) throw std::invalid_argument("src_tank_network: the diode drop must be >= 0");
    net.diodeDrop = turnsRatios[0] * circuit.diodeDrop / Vg;
    // The current doubler's output inductors, referred to the primary through the main rail's ratio. Only that
    // rectifier has them; any other with one stated is a caller error, not a value to drop.
    if (circuit.rectifier == SrcRectifier::CURRENT_DOUBLER) {
        if (!circuit.outputInductance || !(*circuit.outputInductance > 0.0))
            throw std::invalid_argument("src_tank_network: a current-doubler rectifier needs its output inductance (> 0)");
        net.outputInductanceRatio = turnsRatios[0] * turnsRatios[0] * *circuit.outputInductance / Lr;
    } else if (circuit.outputInductance) {
        throw std::invalid_argument("src_tank_network: an output inductance is only part of the current-doubler rectifier");
    }
    return net;
}

double SrcExactTank::current(double tau) const {
    if (network) return network->state(tau).i;
    // Half-wave antisymmetry: the second half period is the first, negated.
    double t = std::fmod(tau, 2.0 * halfPeriod);
    if (t < 0) t += 2.0 * halfPeriod;
    double sign = 1.0;
    if (t >= halfPeriod) { t -= halfPeriod; sign = -1.0; }
    const double M = gain, Vc = capacitorPeak;
    if (t < firstArc) {
        // Arc 1: the tank sees 1 + M; it reaches i = 0 at θ1 with radius 1 + M + Vc.
        return sign * (1.0 + M + Vc) * std::sin(t - firstArc);
    }
    // Arc 2: the tank sees 1 − M, starting from i = 0 with radius 1 − M + Vc.
    return sign * (1.0 - M + Vc) * std::sin(t - firstArc);
}

double SrcExactTank::currentRms() const {
    if (network) return network->rms;
    const double M = gain, Vc = capacitorPeak;
    const double r1 = 1.0 + M + Vc, r2 = 1.0 - M + Vc;
    const double a1 = firstArc, a2 = halfPeriod - firstArc;
    const double s1 = r1 * r1 * (a1 / 2.0 - std::sin(2.0 * a1) / 4.0);   // ∫ r1²·sin²(τ − θ1) over arc 1
    const double s2 = r2 * r2 * (a2 / 2.0 - std::sin(2.0 * a2) / 4.0);   // ∫ r2²·sin²(τ') over arc 2
    return std::sqrt((s1 + s2) / halfPeriod);
}

SrcExactTank::State SrcExactTank::state(double tau) const {
    if (network) return network->state(tau);
    const double i = current(tau);
    const double w = i >= 0.0 ? gain : -gain;
    return {i, 0.0, 0.0, w, w, i >= 0.0 ? 1 : -1, 0.0};   // v is not tracked by the closed form
}

double SrcExactTank::currentPeak() const {
    if (network) return network->peak;
    // Arc 1's |i| falls from |i(0)| to 0 (θ1 < π/2); arc 2 peaks at r2 if it reaches π/2, else ends at |i(0)|.
    const double r2 = 1.0 - gain + capacitorPeak, a2 = halfPeriod - firstArc;
    return std::max(std::abs(initialCurrent), a2 >= M_PI / 2.0 ? r2 : r2 * std::sin(a2));
}

namespace {
SrcExactTank src_bare_tank(double frequencyRatio, double loadConductance) {
    if (!(frequencyRatio > 0.0) || !(loadConductance > 0.0))
        throw std::invalid_argument("src_exact_tank: the frequency ratio and the load conductance must be > 0");
    if (frequencyRatio < 1.0 - kSrcResonanceTolerance)
        throw std::invalid_argument("src_exact_tank: below-resonance operation (fs/f0 = " + std::to_string(frequencyRatio) +
                                    " < 1) is not modelled (discontinuous / capacitive modes, no ZVS)");
    SrcExactTank t{};
    t.frequencyRatio = std::max(frequencyRatio, 1.0);   // within the tolerance below 1: the resonance itself
    t.halfPeriod = M_PI / t.frequencyRatio;
    const double g = t.halfPeriod, r = loadConductance;
    if (t.frequencyRatio == 1.0) {
        t.gain = 1.0;   // at resonance M = 1 for every load; the current is a half sine
    } else {
        // θ1 + θ2 − γ rises monotonically with M (both arcs grow with M and with Vc = M·r·γ/2): −γ at M = 0,
        // π − γ > 0 at M = 1. Bisection to the double resolution.
        auto excess = [&](double M) { const auto a = src_arcs(M, M * r * g / 2.0); return a.first + a.second - g; };
        double lo = 0.0, hi = 1.0;
        for (int it = 0; it < 200 && hi - lo > 1e-15; ++it) {
            const double mid = 0.5 * (lo + hi);
            if (excess(mid) < 0.0) lo = mid; else hi = mid;
        }
        t.gain = 0.5 * (lo + hi);
    }
    const double M = t.gain;
    t.capacitorPeak = M * r * g / 2.0;
    t.firstArc = src_arcs(M, t.capacitorPeak).first;
    t.initialCurrent = -std::sqrt(std::max(0.0, t.capacitorPeak * (1.0 - M * M) * (2.0 + t.capacitorPeak)));
    return t;
}

double src_bare_frequency_ratio(double gain, double loadConductance) {
    if (!(gain > 0.0) || gain > 1.0)
        throw std::invalid_argument("src_exact_frequency_ratio: the series tank's gain lies in (0, 1]; asked for " +
                                    std::to_string(gain));
    if (!(loadConductance > 0.0))
        throw std::invalid_argument("src_exact_frequency_ratio: the load conductance must be > 0");
    if (gain == 1.0) return 1.0;
    const double M = gain, r = loadConductance;
    // θ1 + θ2 − γ over γ ∈ (0, π]: positive for small γ (the arcs grow as √γ), π·(...) − π < 0 at γ = π for M < 1;
    // one crossing (checked over the gain/load plane). Bisection to the double resolution.
    auto excess = [&](double g) { const auto a = src_arcs(M, M * r * g / 2.0); return a.first + a.second - g; };
    double lo = 0.0, hi = M_PI;
    if (!(excess(hi) < 0.0))
        throw std::invalid_argument("src_exact_frequency_ratio: gain " + std::to_string(M) +
                                    " is not reached above the resonance");
    for (int it = 0; it < 200 && hi - lo > 1e-15 * hi; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (excess(mid) > 0.0) lo = mid; else hi = mid;
    }
    return M_PI / (0.5 * (lo + hi));
}
}  // namespace

SrcExactTank src_exact_tank(double frequencyRatio, double loadConductance, const SrcTankNetwork& network) {
    if (network.bare()) return src_bare_tank(frequencyRatio, loadConductance);
    // The same guards and resonance tolerance as the bare tank; its gain is the Newton start (a current doubler: half
    // the bare tank's gain into a quarter of the load, its winding swinging ±2·M at half the output current).
    if (network.rectifier == SrcRectifier::CURRENT_DOUBLER) {
        const SrcExactTank bare = src_bare_tank(frequencyRatio, loadConductance / 4.0);
        return src_network_tank(src_network_steady_state(network, loadConductance, bare.gain / 2.0, bare.halfPeriod, true));
    }
    const SrcExactTank bare = src_bare_tank(frequencyRatio, loadConductance);
    return src_network_tank(src_network_steady_state(network, loadConductance, bare.gain, bare.halfPeriod, true));
}

namespace {
// The first frequency ratio above the resonance with that gain: bracketed upwards from the resonance, then bisected.
double src_frequency_ratio_above_resonance(double gain, double loadConductance, const SrcTankNetwork& network) {
    constexpr double kStep = 1.1, kHighest = 100.0;
    auto excess = [&](double F) { return src_exact_tank(F, loadConductance, network).gain - gain; };
    double lo = 1.0, hi = kStep;
    while (excess(hi) > 0.0) {
        lo = hi; hi *= kStep;
        if (hi > kHighest)
            throw std::runtime_error("src_exact_frequency_ratio: gain " + std::to_string(gain) + " is not reached up to " +
                                     std::to_string(kHighest) + " times the resonance");
    }
    while (hi - lo > 1e-14 * hi) {
        const double mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) break;
        (excess(mid) > 0.0 ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}
}  // namespace

double src_exact_frequency_ratio(double gain, double loadConductance, const SrcTankNetwork& network) {
    if (network.bare()) return src_bare_frequency_ratio(gain, loadConductance);
    if (!(gain > 0.0)) throw std::invalid_argument("src_exact_frequency_ratio: the gain must be > 0; asked for " +
                                                   std::to_string(gain));
    if (!(loadConductance > 0.0))
        throw std::invalid_argument("src_exact_frequency_ratio: the load conductance must be > 0");
    // Through the circuit the gain at the series resonance is not 1 (src_exact_tank(1, r, network).gain): a gain above
    // it is solved below the resonance, which throws.
    // The Newton start: the bare tank's frequency for that gain (a current doubler: gain 2·M into a quarter of the load).
    const bool cd = network.rectifier == SrcRectifier::CURRENT_DOUBLER;
    const double gBare = cd ? 2.0 * gain : gain, rBare = cd ? loadConductance / 4.0 : loadConductance;
    const double start = gBare < 1.0 ? src_bare_frequency_ratio(gBare, rBare) : 1.0;
    // Close to the peak the gain is flat in frequency, so the solve for a given gain may find nothing, or step over to the
    // same gain below the resonance. The solve at a given frequency has neither problem: when the gain at the resonance
    // shows that the branch above it holds the answer, it is bracketed there (ABT #4397).
    auto above_resonance = [&] {
        return gain <= src_exact_tank(1.0, loadConductance, network).gain;
    };
    double F = 0.0;
    try {
        F = M_PI / src_network_steady_state(network, loadConductance, gain, M_PI / start, false)->gamma;
    } catch (const std::runtime_error&) {
        if (!above_resonance()) throw;
        return src_frequency_ratio_above_resonance(gain, loadConductance, network);
    }
    if (F < 1.0 - kSrcResonanceTolerance && above_resonance())
        return src_frequency_ratio_above_resonance(gain, loadConductance, network);
    if (F < 1.0 - kSrcResonanceTolerance)
        throw std::invalid_argument("src_exact_frequency_ratio: gain " + std::to_string(gain) +
                                    " is not reached above the resonance (the solve lands at fs/f0 = " +
                                    std::to_string(F) + "; through the converter circuit the tank delivers " +
                                    std::to_string(src_exact_tank(1.0, loadConductance, network).gain) + " there)");
    return F;
}

// ── LLC: the same tank on both sides of its resonance (ABT #4084) ──
namespace {
constexpr double kLlcFrequencyStep = 1.1;   // ratio between continuation steps: the Newton start of the next one only
SrcExactTank llc_from(const SrcExactTank& start, double r, double frequencyRatio, const SrcTankNetwork& network) {
    SrcExactTank tank = start;
    double largest = kLlcFrequencyStep;
    while (tank.frequencyRatio != frequencyRatio) {
        const double step = frequencyRatio / tank.frequencyRatio;
        const double next = step > largest ? tank.frequencyRatio * largest
                          : step < 1.0 / largest ? tank.frequencyRatio / largest : frequencyRatio;
        try {
            tank = src_network_tank(src_network_steady_state(network, r, tank.gain, M_PI / next, true, tank.network.get()));
        } catch (const std::runtime_error&) {   // not found from this far: from nearer
            largest = std::sqrt(largest);
            if (largest <= 1.0 + 1e-4) throw;
            continue;
        }
        tank.frequencyRatio = next;
    }
    return tank;
}
}  // namespace

SrcExactTank llc_exact_tank(double frequencyRatio, double loadConductance, const SrcTankNetwork& network) {
    if (!network.magnetizingRatio) throw std::invalid_argument("llc_exact_tank: the LLC tank needs its magnetizing inductance");
    if (!(frequencyRatio > 0.0)) throw std::invalid_argument("llc_exact_tank: the frequency ratio must be > 0");
    return llc_from(src_exact_tank(1.0, loadConductance, network), loadConductance, frequencyRatio, network);
}

LlcRegulationBranch::LlcRegulationBranch(double minimumRatio, double maximumRatio, double loadConductance,
                                         const SrcTankNetwork& network) : r(loadConductance), net(network) {
    if (!(minimumRatio > 0.0) || !(maximumRatio >= minimumRatio))
        throw std::invalid_argument("LLC tank: the switching band must satisfy 0 < fmin <= fmax");
    // From the band's point nearest the resonance up to its top, then down.
    points.push_back(llc_exact_tank(std::clamp(1.0, minimumRatio, maximumRatio), r, net));
    while (points.back().frequencyRatio < maximumRatio)
        points.push_back(llc_from(points.back(), r, std::min(maximumRatio, points.back().frequencyRatio * kLlcFrequencyStep), net));
    std::reverse(points.begin(), points.end());
    for (size_t k = 0; k < points.size(); ++k)
        if (!(points[k].initialCurrent < 0.0) || (k > 0 && !(points[k].gain > points[k - 1].gain))) {   // it ends above the resonance
            points.resize(k);
            return;
        }
    double step = kLlcFrequencyStep;
    while (points.back().frequencyRatio > minimumRatio && step > 1.0 + 1e-4) {
        const SrcExactTank last = points.back();
        const SrcExactTank tank = llc_from(last, r, std::max(minimumRatio, last.frequencyRatio / step), net);
        if (tank.initialCurrent < 0.0 && tank.gain > last.gain) points.push_back(tank);
        else step = std::sqrt(step);
    }
}

std::optional<FhaGainRange> LlcRegulationBranch::gains() const {
    if (points.empty()) return std::nullopt;
    return FhaGainRange{points.front().gain, points.back().gain};
}

std::optional<SrcExactTank> LlcRegulationBranch::at_gain(double gain) const {
    if (points.empty() || gain < points.front().gain || gain > points.back().gain) return std::nullopt;
    // The frequency is the unknown; from the branch's point just below that gain: the curve flattens towards its peak, where
    // a frequency step from above would have no slope to follow.
    const SrcExactTank& below = *std::prev(std::upper_bound(points.begin(), points.end(), gain,
        [](double g, const SrcExactTank& p) { return g < p.gain; }));
    SrcExactTank tank = below;
    for (double part = 1.0; tank.gain != gain;) {   // of the way left: all of it, or less where that is not found
        const double next = part == 1.0 ? gain : tank.gain + part * (gain - tank.gain);
        try {
            tank = src_network_tank(src_network_steady_state(net, r, next, tank.halfPeriod, false, tank.network.get()));
            part = 1.0;
        } catch (const std::runtime_error&) {
            part /= 2.0;
            if (part < 1e-3) throw;
        }
    }
    return tank;
}

namespace {
// analytical_src's waveforms from a tank solved through its circuit (ABT #2179): the primary carries the tank current
// (Lm's current included), the windings follow the clamp through each commutation (±n·Vout while a diode conducts,
// the convention of the bare tank's ±n·Vout square), and each secondary carries its share of the transformer current
// (centre-tapped: the conducting half's diode; full bridge: the rail's single winding).
// `outputGain` is the gain the stated output voltages stand for in the windings' swing, `delivered` the part of the
// tank's rectified current the outputs take. `leakageOutside`: the inductance beyond Lm is a part of its own (the CLLC's
// Lr2), so the secondary winding swings with Lm's voltage and not with the rectifier's.
MAS::OperatingPoint analytical_src_through_circuit(const SrcExactTank& tank, double outputGain, double delivered,
                                                   const std::vector<double>& outputVoltages,
                                                   const std::vector<double>& outputCurrents,
                                                   const std::vector<double>& turnsRatios, double fsw, double w0,
                                                   double R0, double Vg, SrcRectifier rectifier, double efficiency,
                                                   bool leakageOutside = false) {
    using Lbl = MAS::WaveformLabel;
    const int N = 256, totalSamples = N + 1;
    const double dt = 1.0 / fsw / N, M = outputGain;
    const size_t nOutputs = outputVoltages.size();
    std::vector<double> time(totalSamples);
    std::vector<SrcExactTank::State> st(totalSamples);
    for (int k = 0; k < totalSamples; ++k) { time[k] = k * dt; st[k] = tank.state(w0 * time[k]); }
    auto push = [&](MAS::OperatingPoint& op, const std::vector<double>& i, const std::vector<double>& v,
                    const std::string& name) {
        MAS::Waveform iW; iW.set_ancillary_label(Lbl::CUSTOM); iW.set_data(i); iW.set_time(time);
        MAS::Waveform vW; vW.set_ancillary_label(Lbl::CUSTOM); vW.set_data(v); vW.set_time(time);
        op.get_mutable_excitations_per_winding().push_back(WP::complete_excitation(iW, vW, fsw, name));
    };
    MAS::OperatingPoint operatingPoint;
    {
        std::vector<double> iP(totalSamples), vP(totalSamples);
        for (int k = 0; k < totalSamples; ++k) {
            iP[k] = st[k].i * Vg / R0 / efficiency;   // the input current, with the stated efficiency's margin
            vP[k] = turnsRatios[0] * outputVoltages[0] * st[k].vp / M;   // the primary terminal: Lm's voltage
        }
        push(operatingPoint, iP, vP, "Primary");
    }
    double total_g = 0.0;
    for (size_t i = 0; i < nOutputs; ++i) total_g += outputCurrents[i] / outputVoltages[i];
    for (size_t j = 0; j < nOutputs; ++j) {
        const double n = turnsRatios[j], Vout = outputVoltages[j];
        const double share = (outputCurrents[j] / outputVoltages[j]) / total_g;
        if (rectifier == SrcRectifier::CENTER_TAPPED) {
            std::vector<double> i1(totalSamples), i2(totalSamples), v1(totalSamples), v2(totalSamples);
            for (int k = 0; k < totalSamples; ++k) {
                const auto& x = st[k];
                const double ideal = (x.i - x.im) * Vg / R0 * n * share * delivered;        // this rail's transformer current
                i1[k] = x.clamp > 0 ? ideal : 0.0;
                i2[k] = x.clamp < 0 ? ideal : 0.0;   // the second half's SOURCE current (dot reference, as the bare tank's)
                v1[k] = v2[k] = Vout * (leakageOutside ? x.vp : x.w) / M;
            }
            push(operatingPoint, i1, v1, "Secondary " + std::to_string(j) + " Half 1");
            push(operatingPoint, i2, v2, "Secondary " + std::to_string(j) + " Half 2");
        } else {
            std::vector<double> iS(totalSamples), vS(totalSamples);
            for (int k = 0; k < totalSamples; ++k) {
                iS[k] = (st[k].i - st[k].im) * Vg / R0 * n * share * delivered;
                vS[k] = Vout * (leakageOutside ? st[k].vp : st[k].w) / M;
            }
            push(operatingPoint, iS, vS, "Secondary " + std::to_string(j));
        }
    }
    return with_model_duty(std::move(operatingPoint), 0.5);
}
}  // namespace

// Ported from MKF converter_models/Src.cpp:338 (process_operating_point_for_input_voltage); the tank is now the
// exact state-plane solution (ABT #2173), not the FHA divider.
MAS::OperatingPoint analytical_src(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency,
                                   double resonantInductance, double resonantCapacitance,
                                   double bridgeVoltageFactor, SrcRectifier rectifier,
                                   const std::optional<SrcCircuit>& circuit, double efficiency) {
    using Lbl = MAS::WaveformLabel;
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_src: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    const double fsw = switchingFrequency;
    if (fsw <= 0) throw std::invalid_argument("analytical_src: switching frequency must be > 0");
    const double Lr = resonantInductance, Cr = resonantCapacitance;
    if (Lr <= 0 || Cr <= 0) throw std::invalid_argument("analytical_src: resonant Lr/Cr must be > 0");
    const double k_bridge = bridgeVoltageFactor;
    if (!(k_bridge > 0) || !(inputVoltage > 0))
        throw std::invalid_argument("analytical_src: the input voltage and the bridge factor must be > 0");

    const double fr = 1.0 / (2.0 * M_PI * std::sqrt(Lr * Cr));
    const double Lambda = fsw / fr;
    if (Lambda < 1.0 - kSrcResonanceTolerance)
        throw std::invalid_argument("analytical_src: below-resonance operation (Lambda = " +
                                    std::to_string(Lambda) + " < 1) not supported (capacitive / hard-switching)");

    const size_t nOutputs = outputVoltages.size();
    const double n_main = turnsRatios[0];
    if (n_main <= 0) throw std::invalid_argument("analytical_src: turns ratio must be > 0");
    // The reflected load: every rail's rectifier DC resistance referred through its ratio, in parallel.
    double reflectedConductance = 0.0;
    for (size_t i = 0; i < nOutputs; ++i) {
        if (!(outputVoltages[i] > 0) || !(outputCurrents[i] > 0) || !(turnsRatios[i] > 0))
            throw std::invalid_argument("analytical_src: output " + std::to_string(i) +
                                        " needs a positive voltage, current and turns ratio");
        reflectedConductance += outputCurrents[i] / (outputVoltages[i] * turnsRatios[i] * turnsRatios[i]);
    }
    const double R0 = std::sqrt(Lr / Cr), Vg = k_bridge * inputVoltage;
    const double w0 = 2.0 * M_PI * fr;
    // As the LLC's: each secondary carries its stated output current, and the windings swing the output voltage and its
    // diodes' drop. A stated efficiency is margin in the primary's current only.
    if (circuit) {
        const SrcTankNetwork network = src_tank_network(*circuit, Lr, Cr, Vg, turnsRatios);
        const SrcExactTank tank = src_exact_tank(Lambda, R0 * reflectedConductance, network);
        const double outputGain = tank.gain - (network.rectifier == SrcRectifier::FULL_BRIDGE ? 2.0 : 1.0) * network.diodeDrop;
        return analytical_src_through_circuit(tank, outputGain, n_main * outputVoltages[0] / (outputGain * Vg), outputVoltages,
                                              outputCurrents, turnsRatios, fsw, w0, R0, Vg, rectifier, efficiency);
    }
    const SrcExactTank tank = src_exact_tank(Lambda, R0 * reflectedConductance);
    const double delivered = n_main * outputVoltages[0] / (tank.gain * Vg);

    const int N = 256;
    const int totalSamples = N + 1;              // closed period (last == first)
    const double period = 1.0 / fsw;
    const double dt = period / N;
    std::vector<double> time_full(totalSamples), ILr_full(totalSamples), Vpri_full(totalSamples);
    for (int k = 0; k < totalSamples; ++k) {
        double t = k * dt;
        time_full[k] = t;
        // t = 0 is the positive bridge transition; the tank current there is still negative (lagging, ZVS).
        ILr_full[k] = tank.current(w0 * t) * Vg / R0;
        // The transformer primary TERMINAL voltage (dot reference): the rectifier clamps every secondary at
        // ±Vout in phase with the tank current, so the ideal transformer's primary sees ±n·Vout with the SAME
        // phase. The bridge square ±k·Vin is not the winding voltage — it includes the Lr/Cr tank drop.
        Vpri_full[k] = (ILr_full[k] >= 0.0) ? +n_main * outputVoltages[0] : -n_main * outputVoltages[0];
    }

    MAS::OperatingPoint operatingPoint;
    // Primary: the exact tank current, ±n·Vout transformer voltage in phase with it.
    {
        std::vector<double> iPrimary = ILr_full;
        for (double& i : iPrimary) i /= efficiency;   // the input current, with the stated efficiency's margin
        MAS::Waveform iW; iW.set_ancillary_label(Lbl::CUSTOM); iW.set_data(iPrimary); iW.set_time(time_full);
        MAS::Waveform vW; vW.set_ancillary_label(Lbl::CUSTOM); vW.set_data(Vpri_full); vW.set_time(time_full);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(iW, vW, fsw, "Primary"));
    }

    // Every output's voltage, current and ratio is positive (checked above).
    double total_g = 0.0;
    for (size_t i = 0; i < nOutputs; ++i) total_g += outputCurrents[i] / outputVoltages[i];

    for (size_t outputIdx = 0; outputIdx < nOutputs; ++outputIdx) {
        const double n_i = turnsRatios[outputIdx];
        const double Vout_i = outputVoltages[outputIdx];
        const double Iout_i = outputCurrents[outputIdx];
        const double share = (Iout_i / Vout_i) / total_g;

        if (rectifier == SrcRectifier::CENTER_TAPPED) {
            for (size_t halfIdx = 0; halfIdx < 2; ++halfIdx) {
                std::vector<double> iSecData(totalSamples, 0.0), vSecData(totalSamples, 0.0);
                for (int k = 0; k < totalSamples; ++k) {
                    double iPri = ILr_full[k];
                    double i_share = iPri * n_i * share * delivered;
                    // MAS convention: both halves in the dot reference (voltage in phase with the primary);
                    // half 2 conducts the negative polarity, so its SOURCE current is negative.
                    double i_half = (halfIdx == 0) ? std::max(0.0, i_share) : std::min(0.0, i_share);
                    double v_half = (iPri >= 0.0) ? +Vout_i : -Vout_i;
                    iSecData[k] = i_half;
                    vSecData[k] = v_half;
                }
                MAS::Waveform iW; iW.set_ancillary_label(Lbl::CUSTOM); iW.set_data(iSecData); iW.set_time(time_full);
                MAS::Waveform vW; vW.set_ancillary_label(Lbl::CUSTOM); vW.set_data(vSecData); vW.set_time(time_full);
                operatingPoint.get_mutable_excitations_per_winding().push_back(
                    WP::complete_excitation(iW, vW, fsw, "Secondary " + std::to_string(outputIdx) +
                                                         " Half " + std::to_string(halfIdx + 1)));
            }
        } else {  // FULL_BRIDGE: single secondary winding sees the full sinusoid.
            std::vector<double> iSecData(totalSamples, 0.0), vSecData(totalSamples, 0.0);
            for (int k = 0; k < totalSamples; ++k) {
                iSecData[k] = ILr_full[k] * n_i * share * delivered;
                vSecData[k] = (ILr_full[k] >= 0.0) ? +Vout_i : -Vout_i;
            }
            MAS::Waveform iW; iW.set_ancillary_label(Lbl::CUSTOM); iW.set_data(iSecData); iW.set_time(time_full);
            MAS::Waveform vW; vW.set_ancillary_label(Lbl::CUSTOM); vW.set_data(vSecData); vW.set_time(time_full);
            operatingPoint.get_mutable_excitations_per_winding().push_back(
                WP::complete_excitation(iW, vW, fsw, "Secondary " + std::to_string(outputIdx)));
        }
    }
    // The square-wave bridge drives every switch at half the period: the model's switch duty is 0.5.
    return with_model_duty(std::move(operatingPoint), 0.5);
}

// ─────────────────────────────────────────────────────────────────────────────
// LLC resonant converter — load-aware First-Harmonic Approximation (FHA).
// REPLACES the earlier faithful port of MKF's lossless event-driven Nielsen TDA, which models an
// infinite-Q, LOAD-BLIND tank: the emitted tank current was independent of Iout (proven: identical rms
// across a 7x load sweep) and ~5x the SPICE tank current, diverging toward fr. FHA folds the load into
// the tank via the AC-equivalent resistance Rac = (8/pi^2)*n^2*Rload, so the primary tank current scales
// with load and matches SPICE (validated by the [nrmse][llc] gate, like analytical_src). Tank: series
// Ls-Cr feeding Lm in parallel with the reflected load Rac.
//   Zin = j(wLs - 1/(wCr)) + (jwLm)||Rac,   ILs_pk = (4/pi)*k_bridge*Vin / |Zin|,  phi = arg(Zin).
// The primary winding carries the resonant current ILs; the magnetizing current ILm is the Lm triangle
// (Lm is clamped to +/-Vo = +/-n*Vout by the secondary rectifier); the secondary carries n*(ILs - ILm)
// rectified. FHA is NOT singular at fr (Ls-Cr cancel, Zin -> Lm||Rac), so it is valid at/above/below fr.
// ─────────────────────────────────────────────────────────────────────────────
double LlcFhaTank::gain() const {
    return std::hypot(zpRe, zpIm) / std::hypot(zinRe, zinIm);
}

LlcFhaTank llc_fha_tank(double frequency, double magnetizingInductance, double seriesResonantInductance,
                        double resonantCapacitance, double reflectedLoadResistance) {
    if (!(frequency > 0) || !(magnetizingInductance > 0) || !(seriesResonantInductance > 0) ||
        !(resonantCapacitance > 0) || !(reflectedLoadResistance > 0))
        throw std::invalid_argument("llc_fha_tank: frequency, Lm, Ls, Cr and Rac must all be > 0");
    const double w = 2.0 * M_PI * frequency;
    const double XLs = w * seriesResonantInductance, XCr = 1.0 / (w * resonantCapacitance);
    const double XLm = w * magnetizingInductance, Rac = reflectedLoadResistance;
    // Lm || Rac (complex): Zp = (jXLm.Rac)/(Rac + jXLm) = Rac.XLm^2/D + j.Rac^2.XLm/D,  D = Rac^2 + XLm^2.
    const double D = Rac * Rac + XLm * XLm;
    LlcFhaTank t{};
    t.zpRe = Rac * XLm * XLm / D;
    t.zpIm = Rac * Rac * XLm / D;
    t.zinRe = t.zpRe;
    t.zinIm = (XLs - XCr) + t.zpIm;
    return t;
}

// Numbers in the tank messages: 6 significant digits (std::to_string prints 1.294e-07 F as 0.000000).
static std::string fha_num(double v) { std::ostringstream o; o << v; return o.str(); }

MAS::OperatingPoint analytical_llc(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency,
                                   double magnetizingInductance,
                                   double seriesResonantInductance,
                                   double resonantCapacitance,
                                   double bridgeVoltageFactor,
                                   SrcRectifier rectifier,
                                   const std::optional<SrcCircuit>& circuit, double efficiency) {
    if (outputVoltages.empty() || outputVoltages.size() != outputCurrents.size() ||
        outputVoltages.size() != turnsRatios.size())
        throw std::invalid_argument("analytical_llc: outputVoltages/outputCurrents/turnsRatios "
                                    "must be non-empty and equal length");
    if (!(switchingFrequency > 0)) throw std::invalid_argument("analytical_llc: switching frequency must be > 0");
    const double Ls = seriesResonantInductance, Cr = resonantCapacitance;
    if (!(magnetizingInductance > 0)) throw std::invalid_argument("analytical_llc: magnetizing inductance must be > 0");
    if (!(Ls > 0) || !(Cr > 0)) throw std::invalid_argument("analytical_llc: resonant Ls/Cr must be > 0");
    if (!(bridgeVoltageFactor > 0) || !(inputVoltage > 0))
        throw std::invalid_argument("analytical_llc: the input voltage and the bridge factor must be > 0");
    double reflectedConductance = 0.0;   // every rail's DC resistance referred through its ratio, in parallel
    for (size_t i = 0; i < outputVoltages.size(); ++i) {
        if (!(outputVoltages[i] > 0) || !(outputCurrents[i] > 0) || !(turnsRatios[i] > 0))
            throw std::invalid_argument("analytical_llc: output " + std::to_string(i) +
                                        " needs a positive voltage, current and turns ratio");
        reflectedConductance += outputCurrents[i] / (outputVoltages[i] * turnsRatios[i] * turnsRatios[i]);
    }
    // Without a stated circuit: the ideal one (the magnetizing inductance, no leakage, no diode drop).
    SrcCircuit tankCircuit;
    if (circuit) tankCircuit = *circuit;
    else { tankCircuit.magnetizingInductance = magnetizingInductance; tankCircuit.rectifier = rectifier; }
    const double R0 = std::sqrt(Ls / Cr), Vg = bridgeVoltageFactor * inputVoltage, w0 = 1.0 / std::sqrt(Ls * Cr);
    const SrcTankNetwork network = src_tank_network(tankCircuit, Ls, Cr, Vg, turnsRatios);
    const SrcExactTank tank = llc_exact_tank(2.0 * M_PI * switchingFrequency / w0, R0 * reflectedConductance, network);
    // Driven at the full bridge voltage: with a stated efficiency the tank takes in more than the outputs do. The primary
    // carries that, each secondary its stated output current; the windings swing the output voltage and its diodes' drop.
    const double outputGain = tank.gain - (network.rectifier == SrcRectifier::FULL_BRIDGE ? 2.0 : 1.0) * network.diodeDrop;
    return analytical_src_through_circuit(tank, outputGain, turnsRatios[0] * outputVoltages[0] / (outputGain * Vg), outputVoltages, outputCurrents, turnsRatios, switchingFrequency, w0, R0, Vg,
                                          rectifier, efficiency);
}

// ── CLLC / CLLLC: the same circuit, the exact tank with a resonant capacitor on each side (ABT #4084) ──
namespace {
MAS::OperatingPoint analytical_two_sided(const std::string& who, double inputVoltage, const std::vector<double>& outputVoltages,
                                         const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                                         double switchingFrequency, double magnetizingInductance, double Lr1, double Cr1,
                                         double Lr2, double Cr2, double bridgeVoltageFactor, SrcRectifier rectifier,
                                         const std::optional<SrcTankNetwork>& network, double efficiency) {
    if (outputVoltages.size() != 1 || outputCurrents.size() != 1 || turnsRatios.size() != 1)
        throw std::invalid_argument(who + ": one output, with its voltage, current and turns ratio");
    const double Vout = outputVoltages[0], Iout = outputCurrents[0], n = turnsRatios[0], Lm = magnetizingInductance;
    if (!(switchingFrequency > 0)) throw std::invalid_argument(who + ": switching frequency must be > 0");
    if (!(n > 0) || !(Lm > 0)) throw std::invalid_argument(who + ": invalid turns ratio or magnetizing inductance");
    if (!(Vout > 0) || !(Iout > 0)) throw std::invalid_argument(who + ": output voltage and current must be > 0");
    if (!(Lr1 > 0) || !(Cr1 > 0) || !(Lr2 > 0) || !(Cr2 > 0))
        throw std::invalid_argument(who + ": resonant tank values invalid (Lr1/Cr1/Lr2/Cr2 > 0)");
    if (!(inputVoltage > 0) || !(bridgeVoltageFactor > 0))
        throw std::invalid_argument(who + ": the input voltage and the bridge factor must be > 0");
    SrcTankNetwork ideal;
    ideal.rectifier = rectifier;
    ideal.magnetizingRatio = Lm / Lr1;
    ideal.leakageRatio = n * n * Lr2 / Lr1;
    ideal.secondaryCapacitanceRatio = Cr2 / (n * n) / Cr1;
    const double R0 = std::sqrt(Lr1 / Cr1), w0 = 1.0 / std::sqrt(Lr1 * Cr1), Vg = bridgeVoltageFactor * inputVoltage;
    const SrcExactTank tank = llc_exact_tank(2.0 * M_PI * switchingFrequency / w0, R0 * Iout / (Vout * n * n), network.value_or(ideal));
    if (!(tank.initialCurrent < 0.0))
        throw std::invalid_argument(who + ": the tank input is capacitive at " + fha_num(switchingFrequency) + " Hz");
    // As the LLC's: the primary carries what the tank takes in, the secondary the stated output current.
    return analytical_src_through_circuit(tank, tank.gain, n * Vout / (tank.gain * Vg), outputVoltages, outputCurrents, turnsRatios,
                                          switchingFrequency, w0, R0, Vg, rectifier, efficiency, true);
}
}  // namespace

MAS::OperatingPoint analytical_cllc(double inputVoltage, const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double primaryResonantInductance, double primaryResonantCapacitance,
                                    double secondaryResonantInductance, double secondaryResonantCapacitance,
                                    double bridgeVoltageFactor, SrcRectifier rectifier,
                                    const std::optional<SrcTankNetwork>& network, double efficiency) {
    return analytical_two_sided("analytical_cllc", inputVoltage, outputVoltages, outputCurrents, turnsRatios, switchingFrequency,
                                magnetizingInductance, primaryResonantInductance, primaryResonantCapacitance,
                                secondaryResonantInductance, secondaryResonantCapacitance, bridgeVoltageFactor, rectifier, network, efficiency);
}
MAS::OperatingPoint analytical_clllc(double inputVoltage, const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double primaryResonantInductance, double primaryResonantCapacitance,
                                    double secondaryResonantInductance, double secondaryResonantCapacitance,
                                    double bridgeVoltageFactor, SrcRectifier rectifier,
                                    const std::optional<SrcTankNetwork>& network, double efficiency) {
    return analytical_two_sided("analytical_clllc", inputVoltage, outputVoltages, outputCurrents, turnsRatios, switchingFrequency,
                                magnetizingInductance, primaryResonantInductance, primaryResonantCapacitance,
                                secondaryResonantInductance, secondaryResonantCapacitance, bridgeVoltageFactor, rectifier, network, efficiency);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 6: three-phase AC-input PFC — Vienna rectifier.
// Ported from MKF converter_models/Vienna.cpp:556 (process_operating_point_for_input_voltage)
// plus the helpers it calls (compute_phase_peak_voltage :105, compute_modulation_index :111,
// compute_line_peak_current :117, build_line_cycle_waveform :282). Diagnostics-only members are
// omitted (see header). Interleaving (numberOfChannels, MKF's phaseCount) splits each phase's current
// across N_ch channel inductors; peakOfLinePlusSectors adds the six DPWM sector operating points.
// ─────────────────────────────────────────────────────────────────────────────

// MKF Vienna::compute_phase_peak_voltage (Vienna.cpp:105). Expressed with the per-phase
// line-to-NEUTRAL RMS: V_phase_peak = √2·V_phase_rms. Equals MKF's √2·V_LL/√3 since V_LL = √3·V_phase_rms.
static double vienna_phase_peak_voltage(double linePhaseVoltageRms) {
    if (linePhaseVoltageRms <= 0)
        throw std::invalid_argument("analytical_vienna: linePhaseVoltageRms must be > 0");
    return std::sqrt(2.0) * linePhaseVoltageRms;
}

// MKF Vienna::compute_modulation_index (Vienna.cpp:111): M = V_phase_peak / (Vdc/2).
static double vienna_modulation_index(double vPhasePeak, double vdc) {
    if (vdc <= 0)
        throw std::invalid_argument("analytical_vienna: outputDcVoltage must be > 0");
    return vPhasePeak / (vdc / 2.0);
}

// MKF Vienna::compute_line_peak_current (Vienna.cpp:117): I_pk = √2·P / (3·V_phase_rms·η·pf).
static double vienna_line_peak_current(double power, double vPhaseRms, double eff, double pf) {
    if (power <= 0)
        throw std::invalid_argument("analytical_vienna: outputPower must be > 0");
    if (vPhaseRms <= 0)
        throw std::invalid_argument("analytical_vienna: phase RMS voltage must be > 0");
    if (eff <= 0 || eff > 1.0)
        throw std::invalid_argument("analytical_vienna: efficiency must be in (0, 1]");
    if (pf <= 0 || pf > 1.0)
        throw std::invalid_argument("analytical_vienna: powerFactor must be in (0, 1]");
    return std::sqrt(2.0) * power / (3.0 * vPhaseRms * eff * pf);
}

// ── Line-cycle switched boost-inductor waveforms (single-phase PFC, Vienna fullLineCycle) ─────────────
// One switching cycle of a line-modulated two-level boost cell: the inductor sees `vOn` for duty·Tsw, then
// `vOff` for the rest of the cycle. The converter equations pick the duty so that
// vOn·duty + vOff·(1 − duty) = 0 (steady-state volt-second balance of every switching cycle).
//
// A boost cell with a diode cannot carry reverse current, so its inductor current cannot always ride the
// line envelope as a zero-mean triangle: when the ripple exceeds twice the local average the diode turns
// off at i = 0 and the cycle conducts DISCONTINUOUSLY. Such a cycle starts from zero current: ON for
// duty·Tc at vOn, the diode conducts for offDuty·Tc at vOff until the current is back at zero, and the rest
// of the cycle the inductor idles at zero current and zero volts. Volt-second balance is then
// vOn·duty + vOff·offDuty = 0. A critical-conduction (boundary) cycle is the discontinuous one with no idle
// interval (duty + offDuty = 1); a variable-frequency controller (CrM) also sets each cycle's own period.
struct SwitchingCycleLevels {
    double vOn;
    double vOff;
    double duty;
    double offDuty;                  // fraction of the cycle at vOff; exactly 1 − duty when continuous
    bool discontinuous;              // the cycle starts and ends at zero inductor current
    std::optional<double> period;    // this cycle's own period (variable frequency); unset = 1/switchingFrequency
    // A continuous cycle whose ripple rides this constant average instead of the moving line envelope: the
    // cycle at a line zero crossing, where the envelope starts from zero inside the cycle and the triangle
    // around it would dip below zero although the cycle average still carries the ripple.
    std::optional<double> heldAverage;
};

// A continuous-conduction cycle of a fixed-frequency cell: ON for duty, OFF for the rest.
static SwitchingCycleLevels continuous_cycle(double vOn, double vOff, double duty) {
    return SwitchingCycleLevels{vOn, vOff, duty, 1.0 - duty, false, std::nullopt, std::nullopt};
}

// Lower bound on the emitted samples per switching period. The voltage samples are exact cell averages,
// so the volt-seconds they carry do not depend on it; it sets how finely the current ripple (and its peak)
// is resolved. The sample count is rounded up to a power of two, which MKF's WaveformProcessor keeps
// as-is (it resamples any other count up to the next power of two).
constexpr double kLineCycleMinimumSamplesPerSwitchingPeriod = 8.0;

// Builds ONE line period [0, 1/lineFrequency] of the boost-inductor current and voltage on a uniform grid
// of N points (N a power of two, endpoint included, h = T/(N−1)).
//
// Fixed frequency: switching cycle k spans [k·Tsw, (k+1)·Tsw) with Tsw = 1/switchingFrequency (exact, not
// rounded to the grid) and holds the levels `levelsAtCycleMidpoint((k+½)·Tsw)`: the line voltage is taken
// constant over one switching cycle. Its edges are exact times (k·Tsw, k·Tsw + duty·Tsw and, when it is
// discontinuous, k·Tsw + (duty + offDuty)·Tsw), never snapped to the grid.
// Variable frequency (every cycle sets `period`, as a critical-conduction controller does): each cycle starts
// where the previous one ended and lasts its own period Tc; its levels are those at its own midpoint, found
// by evaluating at tStart + ½·Tc of the previous cycle and then once more at tStart + ½·Tc of the result
// (the period follows the slowly varying line voltage, so the second evaluation is the midpoint to well
// within a switching cycle). The sample density stays the nominal one (switchingFrequency).
//
// VOLTAGE sample j = the exact average of that switched voltage over [t_j, t_j + h) (a cell average), so the
// running volt-second integral of the samples equals the exact one at every grid point and every switching
// cycle is volt-second balanced to rounding. The emitted period holds the line period's switching cycles;
// the last one is cut by the line period, so the period mean is the cut cycle's volt-seconds over T (bounded
// by one switching cycle's ON volt-seconds, not growing with the line period).
//
// CURRENT sample j:
//   * continuous cycle: envelopeAt(t_j) (or the cycle's heldAverage) + ripple(t_j), where ripple is the running volt-second integral of
//     the SAME switched voltage divided by L, shifted to zero mean over its switching cycle (it ramps between
//     −ΔI/2 and +ΔI/2, ΔI = vOn·duty·Tsw/L). The envelope is the line-frequency current the control imposes;
//     the L·di/dt it needs (≤ ω·L·I_pk, a few volts) is not added to the switched voltage, which stays
//     balanced cycle by cycle.
//   * discontinuous / critical cycle: the running volt-second integral divided by L, from zero at the cycle
//     start (the diode stops conducting at i = 0, so the current is never negative). The caller's on-time
//     sets the cycle's average current; the envelope is not used.
//
// THROWS on lineFrequency ≤ 0, switchingFrequency ≤ lineFrequency, L ≤ 0, a duty or offDuty outside [0, 1],
// duty + offDuty > 1, a continuous cycle with an idle interval or a variable period, a mix of fixed and
// variable-period cycles, a non-positive cycle period, or a cycle whose levels are not volt-second balanced
// (|vOn·duty + vOff·offDuty| > 1e-9·(|vOn| + |vOff|), a rounding-level bound: the converter equations make the
// balance exact, so a larger residual means the caller's equations are wrong).
static std::pair<MAS::Waveform, MAS::Waveform> build_line_cycle_switched_waveforms(
    const std::string& who, double lineFrequency, double switchingFrequency, double L,
    const std::function<SwitchingCycleLevels(double)>& levelsAtCycleMidpoint,
    const std::function<double(double)>& envelopeAt) {
    if (lineFrequency <= 0)
        throw std::invalid_argument(who + ": lineFrequency must be > 0");
    if (switchingFrequency <= lineFrequency)
        throw std::invalid_argument(who + ": switchingFrequency must be > lineFrequency");
    if (L <= 0)
        throw std::invalid_argument(who + ": boostInductance must be > 0");

    const double T   = 1.0 / lineFrequency;
    const double Tsw = 1.0 / switchingFrequency;
    const double minimumIntervals = kLineCycleMinimumSamplesPerSwitchingPeriod * T / Tsw;
    size_t N = 2;
    while (static_cast<double>(N - 1) < minimumIntervals) N *= 2;
    const double h = T / static_cast<double>(N - 1);

    auto checked = [&](const SwitchingCycleLevels& lv, double tMid) {
        const std::string at = " at t = " + std::to_string(tMid) + " s";
        if (!(lv.duty >= 0.0 && lv.duty <= 1.0))
            throw std::logic_error(who + ": switching-cycle duty " + std::to_string(lv.duty) + " outside [0, 1]" + at);
        if (!(lv.offDuty >= 0.0 && lv.offDuty <= 1.0))
            throw std::logic_error(who + ": switching-cycle off duty " + std::to_string(lv.offDuty) +
                                   " outside [0, 1]" + at);
        if (lv.duty + lv.offDuty > 1.0 + 1e-12)
            throw std::logic_error(who + ": switching cycle" + at + " is ON " + std::to_string(lv.duty) +
                                   " and OFF " + std::to_string(lv.offDuty) + " of its period, more than all of it");
        if (!lv.discontinuous && (lv.period || lv.offDuty != 1.0 - lv.duty))
            throw std::logic_error(who + ": continuous switching cycle" + at +
                                   " must be fixed-frequency and OFF for the whole rest of the cycle");
        if (lv.discontinuous && lv.heldAverage)
            throw std::logic_error(who + ": discontinuous switching cycle" + at +
                                   " starts from zero current and cannot hold an average");
        if (lv.period && !(*lv.period > 0.0))
            throw std::logic_error(who + ": switching-cycle period " + std::to_string(*lv.period) + " s" + at);
        const double imbalance = lv.vOn * lv.duty + lv.vOff * lv.offDuty;
        if (std::abs(imbalance) > 1e-9 * (std::abs(lv.vOn) + std::abs(lv.vOff)))
            throw std::logic_error(who + ": switching cycle" + at + " is not volt-second balanced (vOn=" +
                                   std::to_string(lv.vOn) + " V, vOff=" + std::to_string(lv.vOff) +
                                   " V, duty=" + std::to_string(lv.duty) + ", offDuty=" +
                                   std::to_string(lv.offDuty) + ", mean " + std::to_string(imbalance) + " V)");
        return lv;
    };

    // The checked levels of every switching cycle the grid touches (the last cell ends at T + h), with the
    // start time and period of each.
    std::vector<SwitchingCycleLevels> cycles;
    std::vector<double> starts, periods;
    const SwitchingCycleLevels first = checked(levelsAtCycleMidpoint(0.5 * Tsw), 0.5 * Tsw);
    const bool variablePeriod = first.period.has_value();
    if (!variablePeriod) {
        const size_t cycleCount = static_cast<size_t>(std::floor((T + h) / Tsw)) + 2;
        cycles.reserve(cycleCount);
        for (size_t k = 0; k < cycleCount; ++k) {
            const double tMid = (static_cast<double>(k) + 0.5) * Tsw;
            const SwitchingCycleLevels lv = (k == 0) ? first : checked(levelsAtCycleMidpoint(tMid), tMid);
            if (lv.period)
                throw std::logic_error(who + ": switching cycle at t = " + std::to_string(tMid) +
                                       " s sets its own period inside a fixed-frequency line cycle");
            cycles.push_back(lv);
        }
    } else {
        double tStart = 0.0, previousPeriod = Tsw;
        while (tStart <= T + h) {
            SwitchingCycleLevels lv = levelsAtCycleMidpoint(tStart + 0.5 * previousPeriod);
            if (!lv.period)
                throw std::logic_error(who + ": switching cycle at t = " + std::to_string(tStart) +
                                       " s has no period inside a variable-frequency line cycle");
            const double tMid = tStart + 0.5 * *lv.period;
            lv = checked(levelsAtCycleMidpoint(tMid), tMid);
            if (!lv.period)
                throw std::logic_error(who + ": switching cycle at t = " + std::to_string(tMid) +
                                       " s has no period inside a variable-frequency line cycle");
            cycles.push_back(lv);
            starts.push_back(tStart);
            periods.push_back(*lv.period);
            previousPeriod = *lv.period;
            tStart += *lv.period;
        }
        starts.push_back(tStart);   // end of the last cycle
    }
    // The levels of the switching cycle holding t, t's offset `tau` into that cycle, and its period `Tc`.
    auto cycle_at = [&](double t, double& tau, double& Tc) -> const SwitchingCycleLevels& {
        if (!variablePeriod) {
            const double k = std::floor(t / Tsw);
            tau = t - k * Tsw;
            Tc = Tsw;
            const size_t index = static_cast<size_t>(k);
            if (k < 0.0 || index >= cycles.size())
                throw std::logic_error(who + ": t = " + std::to_string(t) + " s is outside the built switching cycles");
            return cycles[index];
        }
        const size_t after = static_cast<size_t>(std::upper_bound(starts.begin(), starts.end(), t) - starts.begin());
        if (after == 0 || after >= starts.size())
            throw std::logic_error(who + ": t = " + std::to_string(t) + " s is outside the built switching cycles");
        tau = t - starts[after - 1];
        Tc = periods[after - 1];
        return cycles[after - 1];
    };
    // Volt-seconds from the start of the cycle to `tau` into it. Every cycle is balanced, so this is zero at
    // each cycle boundary and therefore IS the running volt-second integral from t = 0.
    auto volt_seconds = [&](const SwitchingCycleLevels& lv, double tau, double Tc) {
        const double tOn = lv.duty * Tc;
        if (tau <= tOn) return lv.vOn * tau;
        if (!lv.discontinuous) return lv.vOn * tOn + lv.vOff * (tau - tOn);
        // Discontinuous: balanced (vOn·tOn = −vOff·tOff), so while the diode conducts the integral is
        // −vOff·(time left until the current is back at zero) — written that way it cannot round to the
        // wrong sign — and it is exactly zero over the idle interval.
        const double tZero = tOn + lv.offDuty * Tc;
        return (tau < tZero) ? -lv.vOff * (tZero - tau) : 0.0;
    };

    std::vector<double> time(N), current(N), voltage(N);
    for (size_t j = 0; j < N; ++j) {
        const double t = static_cast<double>(j) * h;
        double tau = 0.0, tauNext = 0.0, Tc = 0.0, TcNext = 0.0;
        const SwitchingCycleLevels& lv     = cycle_at(t, tau, Tc);
        const SwitchingCycleLevels& lvNext = cycle_at(t + h, tauNext, TcNext);
        const double phi = volt_seconds(lv, tau, Tc);
        time[j]    = t;
        voltage[j] = (volt_seconds(lvNext, tauNext, TcNext) - phi) / h;
        current[j] = lv.discontinuous
            ? phi / L
            : (lv.heldAverage ? *lv.heldAverage : envelopeAt(t)) + (phi - 0.5 * lv.vOn * lv.duty * Tsw) / L;
    }

    MAS::Waveform currentWaveform, voltageWaveform;
    currentWaveform.set_data(current);
    currentWaveform.set_time(time);
    voltageWaveform.set_data(voltage);
    voltageWaveform.set_time(time);
    return {currentWaveform, voltageWaveform};
}

// Ported from MKF converter_models/Vienna.cpp:556 (process_operating_point_for_input_voltage).
MAS::OperatingPoint analytical_vienna(double linePhaseVoltageRms,
                                      double outputDcVoltage,
                                      double outputPower,
                                      double lineFrequency,
                                      double switchingFrequency,
                                      double boostInductance,
                                      double efficiency,
                                      double powerFactor,
                                      bool fullLineCycle,
                                      int numberOfChannels,
                                      bool peakOfLinePlusSectors) {
    using Lbl = MAS::WaveformLabel;

    const double Fsw = switchingFrequency;
    if (Fsw <= 0)
        throw std::invalid_argument("analytical_vienna: switchingFrequency must be > 0");   // MKF Vienna.cpp:566
    if (numberOfChannels < 1)   // MKF Vienna.cpp:420 (phaseCount >= 1); no silent clamp to 1
        throw std::invalid_argument("analytical_vienna: numberOfChannels must be >= 1");
    const double Vdc = outputDcVoltage;

    // MKF Vienna.cpp:573-579: phase peak, modulation index, over-modulation gate.
    const double V_phase_peak = vienna_phase_peak_voltage(linePhaseVoltageRms);
    const double V_phase_rms  = V_phase_peak / std::sqrt(2.0);
    const double M            = vienna_modulation_index(V_phase_peak, Vdc);
    if (M > 1.0)
        throw std::invalid_argument(
            "analytical_vienna: modulation index M=" + std::to_string(M) +
            " > 1 (over-modulation); outputDcVoltage must exceed 2·V_phase_peak");

    // MKF Vienna.cpp:584-593: P = Vout·Iout (here supplied directly as outputPower), I_pk, L.
    const double P    = outputPower;
    const double I_pk = vienna_line_peak_current(P, V_phase_rms, efficiency, powerFactor);
    const double L    = boostInductance;
    if (L <= 0)
        throw std::invalid_argument("analytical_vienna: boostInductance must be > 0");

    // MKF Vienna.cpp:595-600: peak-of-line duty, inductor-voltage levels, switching-ripple pk-pk.
    const double duty_at_peak = 1.0 - M;
    const double V_L_on  = V_phase_peak;             // switch closed: full phase voltage across L
    const double V_L_off = V_phase_peak - Vdc / 2.0; // switch open: rectifier conducts to bus (negative)
    const double V_L_pp  = V_L_on - V_L_off;         // = Vdc/2
    const double Tsw     = 1.0 / Fsw;
    const double DeltaI_pp = V_L_on * duty_at_peak * Tsw / L;

    // MKF Vienna.cpp:655-665: three phase-inductor windings, shifted ±120°.
    static const char*  phaseNames[3]   = {"Phase A", "Phase B", "Phase C"};
    static const double phaseOffsets[3] = {0.0, -2.0 * M_PI / 3.0, +2.0 * M_PI / 3.0};

    // Interleaving (MKF Vienna.cpp:420,646,677): split the per-phase current across N_ch parallel channel
    // inductors. Each channel carries 1/N_ch of the phase's DC/envelope current (its peak scales by 1/N_ch);
    // the per-channel switching ripple ΔI_pp = V_L·D·Tsw/L is UNCHANGED (set by the per-channel inductance L,
    // not by the current the channel carries), so it is not divided down.
    const double I_pk_ch = I_pk / static_cast<double>(numberOfChannels);
    const double Vhalf   = Vdc / 2.0;

    // MKF's 6-sector DPWM operating points (Vienna.cpp:488-522,733): the line angles are the sector centres,
    // 30° + k·60° (k = 0..5). At each we take a switching-period snapshot evaluated at that angle's phase
    // voltage/current — capturing the inductor stress across the whole line cycle, not just at its peak.
    static const int kViennaSectorCount = 6;

    MAS::OperatingPoint operatingPoint;
    for (int ph = 0; ph < 3; ++ph) {
        for (int ch = 0; ch < numberOfChannels; ++ch) {
            std::string baseName = phaseNames[ph];
            if (numberOfChannels > 1) baseName += " ch" + std::to_string(ch);

            MAS::Waveform currentWaveform, voltageWaveform;
            double opFreq = Fsw;

            if (fullLineCycle) {
                // Full line-cycle envelope (MKF Vienna.cpp:677-685), complete_excitation at the LINE frequency.
                // Each switching cycle holds the phase voltage at its midpoint angle: switch closed (duty
                // D = 1 − |V_phase|/(Vdc/2)) the inductor sees V_phase, open it sees V_phase ∓ Vdc/2 (the
                // half-bus of the phase's polarity) — volt-second balanced cycle by cycle. The current is the
                // phase's sine envelope plus the ripple integrated from that same voltage. (MKF's
                // build_line_cycle_waveform held V_on for half of every switching period whatever the duty and
                // point-sampled 4096 points per line period, aliasing the switching edges.)
                const double phaseOffset = phaseOffsets[ph];
                const double omegaLine   = 2.0 * M_PI * lineFrequency;
                auto waveforms = build_line_cycle_switched_waveforms(
                    "analytical_vienna", lineFrequency, Fsw, L,
                    [&](double tc) {
                        const double vPhase = V_phase_peak * std::sin(omegaLine * tc + phaseOffset);
                        const double halfBus = (vPhase >= 0.0) ? Vhalf : -Vhalf;
                        return continuous_cycle(vPhase, vPhase - halfBus, 1.0 - std::abs(vPhase) / Vhalf);
                    },
                    [&](double t) { return I_pk_ch * std::sin(omegaLine * t + phaseOffset); });
                currentWaveform = waveforms.first;
                voltageWaveform = waveforms.second;
                opFreq = lineFrequency;
            } else {
                // MKF Vienna.cpp:687-703: peak-of-line switching-period snapshot. RECTANGULAR voltage with
                // offset=0 yields V_on = pp·(1−D) = V_phase_peak and V_off = −pp·D = V_phase_peak − Vdc/2
                // (volt-second balanced, zero mean) — see the MKF comment at Vienna.cpp:690.
                currentWaveform = WP::create_waveform(Lbl::TRIANGULAR, DeltaI_pp, Fsw, duty_at_peak, I_pk_ch, 0);
                voltageWaveform = WP::create_waveform(Lbl::RECTANGULAR, V_L_pp, Fsw, duty_at_peak, 0.0, 0);
            }

            operatingPoint.get_mutable_excitations_per_winding().push_back(
                WP::complete_excitation(currentWaveform, voltageWaveform, opFreq, baseName));

            // MKF Vienna.cpp:488-522: the additional DPWM sector operating points. Only for the peak-of-line
            // family (fullLineCycle=false); each sector is its own switching-period snapshot at a sector-centre
            // line angle, with the duty/ripple/current re-evaluated from that angle's phase voltage.
            if (!fullLineCycle && peakOfLinePlusSectors) {
                for (int s = 0; s < kViennaSectorCount; ++s) {
                    const double lineAngle  = (M_PI / 6.0) + s * (M_PI / 3.0);   // 30° + s·60°
                    const double localAngle = lineAngle + phaseOffsets[ph];
                    const double Vphase_s   = V_phase_peak * std::sin(localAngle);
                    const double Iavg_s     = I_pk_ch * std::sin(localAngle);

                    double dutyAbs = 1.0 - std::abs(Vphase_s) / Vhalf;   // per-angle boost duty
                    if (dutyAbs < 0.0) dutyAbs = 0.0;
                    if (dutyAbs > 1.0) dutyAbs = 1.0;
                    const double dIpp_s = std::abs(Vphase_s) * dutyAbs * (1.0 / Fsw) / L;

                    MAS::Waveform curS = WP::create_waveform(Lbl::TRIANGULAR, dIpp_s, Fsw, dutyAbs, Iavg_s, 0);
                    MAS::Waveform volS = WP::create_waveform(Lbl::RECTANGULAR, V_L_pp, Fsw, dutyAbs, 0.0, 0);
                    operatingPoint.get_mutable_excitations_per_winding().push_back(
                        WP::complete_excitation(curS, volS, Fsw, baseName + " sector " + std::to_string(s)));
                }
            }
        }
    }

    // diagnostics.dutyCycle is the duty at the line-voltage peak (ABT #2134), the design point: phase A's boost
    // duty there by the model's own law, D = 1 − |V_phase|/(Vdc/2) = 1 − M. The duty varies along the line, so a
    // full line-cycle envelope reports the same peak value, never the duty at whatever instant it was sampled.
    return with_model_duty(std::move(operatingPoint), duty_at_peak);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 7: single-phase AC-input PFC — boost front end.
// Ported from MKF converter_models/PowerFactorCorrection.cpp:425
// (PowerFactorCorrection::process_operating_points), the BOOST topologyVariant branch
// (bipolar=false, buckBoostClass=false). The boost-path helpers it delegates to are inlined:
//   per_phase_power (:238)          → outputPower (single phase, no interleaving split)
//   calculate_duty_cycle (:218-229) → boost ratio D = 1 − Vin/(Vout+Vd)
//   effective_diode_voltage_drop    → diodeVoltageDrop param
// See ConverterAnalytical.hpp for the full omitted/throws contract.
// ─────────────────────────────────────────────────────────────────────────────
PfcConductionMode pfc_conduction_mode(const std::string& mode) {
    if (mode == "ccm") return PfcConductionMode::CONTINUOUS;
    if (mode == "dcm") return PfcConductionMode::DISCONTINUOUS;
    if (mode == "crm" || mode == "transition") return PfcConductionMode::CRITICAL;
    throw std::invalid_argument("pfc_conduction_mode: unknown PFC conduction mode '" + mode +
                                "' (expected ccm | dcm | crm | transition)");
}

// The mean over a line cycle of Vin^2*(Vout+Vd)/(Vout+Vd-|Vin|): with one on-time tOn, a discontinuous cycle averages
// |Vin|*tOn^2*(Vout+Vd)/(2*L*Tsw*(Vout+Vd-|Vin|)), so the line-cycle input power is tOn^2/(2*L*Tsw) times this mean. Taken
// over the switching-cycle midpoints (the line voltage of a cycle is the one at its midpoint, floored at 5 % of the
// peak for the bipolar cell as in analytical_pfc).
static double pfc_discontinuous_power_shape(double vinPeak, double vOutPlusDrop, double lineFrequency, double Tsw,
                                            bool bipolar) {
    const double omegaLine = 2.0 * M_PI * lineFrequency;
    double shapeSum = 0.0;
    size_t shapeCount = 0;
    for (size_t k = 0; (static_cast<double>(k) + 0.5) * Tsw < 1.0 / lineFrequency; ++k, ++shapeCount) {
        const double s = std::sin(omegaLine * ((static_cast<double>(k) + 0.5) * Tsw));
        double vinAbsInst = vinPeak * std::abs(bipolar ? s : std::abs(s));
        if (bipolar && vinAbsInst < vinPeak * 0.05) vinAbsInst = vinPeak * 0.05;
        shapeSum += vinAbsInst * vinAbsInst * vOutPlusDrop / (vOutPlusDrop - vinAbsInst);
    }
    if (shapeCount == 0 || !(shapeSum > 0.0))
        throw std::logic_error("pfc_discontinuous_power_shape: no switching cycle inside the line period");
    return shapeSum / static_cast<double>(shapeCount);
}

double pfc_discontinuous_inductance_limit(double inputVoltageRms,
                                          double outputVoltage,
                                          double outputPower,
                                          double lineFrequency,
                                          double switchingFrequency,
                                          double efficiency,
                                          double diodeVoltageDrop,
                                          bool bipolar) {
    if (!(inputVoltageRms > 0) || !(outputPower > 0) || !(lineFrequency > 0) || !(switchingFrequency > lineFrequency) ||
        !(efficiency > 0 && efficiency <= 1.0))
        throw std::invalid_argument("pfc_discontinuous_inductance_limit: inputVoltageRms, outputPower, lineFrequency "
                                    "must be > 0, switchingFrequency > lineFrequency, efficiency in (0, 1]");
    const double vinPeak = inputVoltageRms * std::sqrt(2.0), vOutPlusDrop = outputVoltage + diodeVoltageDrop;
    if (!(vOutPlusDrop > vinPeak))
        throw std::invalid_argument("pfc_discontinuous_inductance_limit: an output of " + std::to_string(outputVoltage) +
                                    " V is not above the " + std::to_string(vinPeak) + " V peak of a " +
                                    std::to_string(inputVoltageRms) + " V RMS line");
    // The longest cycle is at the line peak: tOn*(Vout+Vd)/(Vout+Vd-Vpk) = Tsw, with tOn^2 = 2*L*Tsw*Pin/shape.
    const double Tsw = 1.0 / switchingFrequency, dutyPeak = (vOutPlusDrop - vinPeak) / vOutPlusDrop;
    return Tsw * dutyPeak * dutyPeak * pfc_discontinuous_power_shape(vinPeak, vOutPlusDrop, lineFrequency, Tsw, bipolar)
           * efficiency / (2.0 * outputPower);
}

double pfc_discontinuous_on_time(double inputVoltageRms,
                                 double outputVoltage,
                                 double outputPower,
                                 double lineFrequency,
                                 double switchingFrequency,
                                 double boostInductance,
                                 double efficiency,
                                 double diodeVoltageDrop,
                                 bool bipolar) {
    if (!(inputVoltageRms > 0) || !(outputPower > 0) || !(lineFrequency > 0) || !(switchingFrequency > lineFrequency) ||
        !(boostInductance > 0) || !(efficiency > 0 && efficiency <= 1.0))
        throw std::invalid_argument("pfc_discontinuous_on_time: inputVoltageRms, outputPower, lineFrequency, "
                                    "boostInductance must be > 0, switchingFrequency > lineFrequency, efficiency in (0, 1]");
    const double vinPeakMin   = inputVoltageRms * std::sqrt(2.0);
    const double vOutPlusDrop = outputVoltage + diodeVoltageDrop;
    if (!(vOutPlusDrop > vinPeakMin))
        throw std::invalid_argument("pfc_discontinuous_on_time: outputVoltage must exceed the peak input voltage");
    const double L      = boostInductance;
    const double pinAvg = outputPower / efficiency;
    const double Tsw    = 1.0 / switchingFrequency;
    const double shape  = pfc_discontinuous_power_shape(vinPeakMin, vOutPlusDrop, lineFrequency, Tsw, bipolar);
    const double tOn = std::sqrt(2.0 * L * Tsw * pinAvg / shape);
    // The longest cycle is at the line peak, where the diode conducts longest.
    const double longestCycle = tOn * vOutPlusDrop / (vOutPlusDrop - vinPeakMin);
    if (longestCycle > Tsw)
        throw std::invalid_argument(
            "analytical_pfc: discontinuous conduction is impossible with L = " + std::to_string(L * 1e6) +
            " uH: delivering " + std::to_string(pinAvg) + " W needs an on-time of " + std::to_string(tOn * 1e6) +
            " us, and at the line peak the current then takes " + std::to_string(longestCycle * 1e6) +
            " us to return to zero, longer than the " + std::to_string(Tsw * 1e6) +
            " us switching period (the inductance is too large for DCM at this operating point)");
    return tOn;
}

MAS::OperatingPoint analytical_pfc(double inputVoltageRms,
                                   double outputVoltage,
                                   double outputPower,
                                   double lineFrequency,
                                   double switchingFrequency,
                                   double boostInductance,
                                   PfcConductionMode mode,
                                   double efficiency,
                                   double diodeVoltageDrop,
                                   bool bipolar,
                                   PfcPowerStage stage) {
    using Lbl = MAS::WaveformLabel;
    const bool buckBoost = (stage == PfcPowerStage::BUCK_BOOST);
    if (buckBoost && bipolar)
        throw std::invalid_argument("analytical_pfc: the buck-boost (SEPIC/Cuk) power stage is unipolar (bridged)");
    if (buckBoost && mode != PfcConductionMode::CONTINUOUS)
        throw std::invalid_argument("analytical_pfc: the buck-boost (SEPIC/Cuk) power stage is modelled in "
                                    "continuous conduction only");

    // Guards — mirror MKF's own (PowerFactorCorrection::run_checks :175-216,
    // calculate_inductance_ccm :263); no fabricated defaults.
    if (inputVoltageRms <= 0)
        throw std::invalid_argument("analytical_pfc: inputVoltageRms must be > 0");
    if (outputVoltage <= 0)
        throw std::invalid_argument("analytical_pfc: outputVoltage must be > 0");
    if (outputPower <= 0)
        throw std::invalid_argument("analytical_pfc: outputPower must be > 0");
    if (lineFrequency <= 0)
        throw std::invalid_argument("analytical_pfc: lineFrequency must be > 0");
    if (switchingFrequency <= 0)
        throw std::invalid_argument("analytical_pfc: switchingFrequency must be > 0");
    if (boostInductance <= 0)
        throw std::invalid_argument("analytical_pfc: boostInductance must be > 0");
    if (efficiency <= 0 || efficiency > 1.0)   // MKF run_checks :207
        throw std::invalid_argument("analytical_pfc: efficiency must be in (0, 1]");
    // Boost can only step UP: Vout must exceed the peak line voltage (MKF run_checks :194-204). A buck-boost
    // stage may sit either side of it.
    const double vinPeakForCheck = inputVoltageRms * std::sqrt(2.0);
    if (!buckBoost && outputVoltage + diodeVoltageDrop <= vinPeakForCheck)
        throw std::invalid_argument(
            "analytical_pfc: outputVoltage must exceed peak input voltage sqrt(2)*inputVoltageRms "
            "(a boost PFC can only step up)");

    // MKF :454-468 — worst-case at the (single) supplied RMS line voltage.
    const double vinRmsMin  = inputVoltageRms;
    const double vinPeakMin = vinRmsMin * std::sqrt(2.0);
    const double L          = boostInductance;
    const double pinAvg     = outputPower / efficiency;
    const double iinRmsAvg  = pinAvg / vinRmsMin;
    const double iLinePeak  = iinRmsAvg * std::sqrt(2.0);

    // ONE line period, each switching cycle built from its exact on/off edge times (see
    // build_line_cycle_switched_waveforms). MKF :500-586 sampled 4 points per switching period (timeStep =
    // Tsw/4, ON while the integer phase i%4/4 < D), which rounds the duty UP to the next quarter: the
    // inductor voltage then averaged tens of volts away from zero (+35.7 V on an 85 V / 370 V / 65 kHz
    // design), and anything integrating it drifted by amperes per line cycle. It also emitted two line
    // periods stamped with the line frequency.
    const double vOutPlusDrop = outputVoltage + diodeVoltageDrop;
    const double omegaLine    = 2.0 * M_PI * lineFrequency;
    // Bridged boost → rectified |sin| (unipolar inductor current/voltage).  MKF :523-526
    // Bridgeless TOTEM-POLE (bipolar=true) → the inductor sits on the AC line with no rectifier, so it
    // sees a TRUE bipolar sine: signed current envelope and signed off-time bus polarity.  MKF :393-432
    auto lineShape = [&](double t) {
        const double s = std::sin(omegaLine * t);
        return bipolar ? s : std::abs(s);
    };
    const double Tsw = 1.0 / switchingFrequency;
    // The instantaneous line voltage of the cycle centred on tc: signed (Vin) and its magnitude (|Vin|).
    auto lineVoltageAt = [&](double tc, double& vinInst, double& vinAbsInst) {
        const double vinShape = lineShape(tc);
        vinInst    = vinPeakMin * vinShape;
        vinAbsInst = vinPeakMin * std::abs(vinShape);
        // Floor |Vin| near the line zero-crossing so the boost duty stays bounded.  MKF :399-404
        if (bipolar && vinAbsInst < vinPeakMin * 0.05) {
            vinAbsInst = vinPeakMin * 0.05;
            vinInst    = std::copysign(vinAbsInst, vinShape);
        }
    };
    // ON: L sees +Vin (MKF :570-572). OFF: L discharges into the bus through the diode, Vin − (Vout+Vd);
    // for totem-pole the bus AND the diode drop take the half-cycle's polarity (MKF :579-585 signed only
    // Vout, leaving the drop unsigned, which unbalances the negative half-cycle by 2·Vd·(1−D)).
    // Buck-boost (SEPIC/Ćuk L1): the energy-transfer capacitor holds |Vin|, so OFF is −(Vout+Vd) at any |Vin|.
    auto offLevel = [&](double vinInst) {
        if (buckBoost) return -vOutPlusDrop;
        return vinInst - (bipolar ? std::copysign(vOutPlusDrop, vinInst) : vOutPlusDrop);
    };
    // The magnitude of the OFF level of a unipolar cycle at line voltage |Vin|.
    auto offMagnitude = [&](double vinAbsInst) { return buckBoost ? vOutPlusDrop : vOutPlusDrop - vinAbsInst; };
    // A cycle that starts from zero current: ON for tOn, then the diode conducts until the current is back at
    // zero (tOn·|Vin|/(Vout+Vd−|Vin|)), within a cycle of period Tc (the rest idles at zero current).
    auto fromZeroCycle = [&](double vinInst, double vinAbsInst, double tOn, double Tc, std::optional<double> period) {
        const double tOff = tOn * vinAbsInst / offMagnitude(vinAbsInst);
        return SwitchingCycleLevels{vinInst, offLevel(vinInst), tOn / Tc, tOff / Tc, true, period, std::nullopt};
    };

    std::function<SwitchingCycleLevels(double)> levelsAt;
    if (mode == PfcConductionMode::CONTINUOUS) {
        // Average-current control at fixed frequency: each cycle averages the line envelope at its midpoint.
        // The continuous triangle where its valley stays at or above zero, else a discontinuous cycle with
        // the on-time that gives the same average (the |sin| line shape cancels from it: I_avg/|Vin| is
        // iLinePeak/Vpk all along the line cycle).
        // A continuous cycle keeps the moving envelope (the waveform this model always emitted) where the
        // envelope stays above the half ripple over the whole cycle; at a line zero crossing it holds the
        // cycle's average instead, so its valley stays at or above zero.
        const double conductance = iLinePeak / vinPeakMin;
        const double halfLine    = 0.5 / lineFrequency;
        auto lowestEnvelope = [&](double from, double to) {   // min of iLinePeak·|sin| over [from, to]
            if (std::floor(from / halfLine) != std::floor(to / halfLine)) return 0.0;   // a zero crossing inside
            return iLinePeak * std::min(std::abs(lineShape(from)), std::abs(lineShape(to)));
        };
        levelsAt = [&, conductance, lowestEnvelope](double tc) {
            double vinInst = 0.0, vinAbsInst = 0.0;
            lineVoltageAt(tc, vinInst, vinAbsInst);
            // Boost duty D = 1 − |Vin|/(Vout+Vd)  (MKF :543-547). It lies in (0, 1] without clipping: the
            // step-up guard above makes Vout+Vd exceed every |Vin|. Buck-boost: D = (Vout+Vd)/(Vout+Vd+|Vin|).
            // Both are the volt-second balance |Vin|·D = offMagnitude·(1 − D).
            const double D = buckBoost ? vOutPlusDrop / (vOutPlusDrop + vinAbsInst) : 1.0 - vinAbsInst / vOutPlusDrop;
            if (bipolar) return continuous_cycle(vinInst, offLevel(vinInst), D);
            const double averageCurrent = iLinePeak * std::abs(lineShape(tc));
            const double halfRipple = 0.5 * vinAbsInst * D * Tsw / L;
            if (lowestEnvelope(tc - 0.5 * Tsw, tc + 0.5 * Tsw) >= halfRipple)
                return continuous_cycle(vinInst, offLevel(vinInst), D);
            if (averageCurrent >= halfRipple) {
                SwitchingCycleLevels held = continuous_cycle(vinInst, offLevel(vinInst), D);
                held.heldAverage = averageCurrent;
                return held;
            }
            // Same cycle average I_avg = G·|Vin| from zero: t_on² = 2·L·Tsw·G·offMagnitude/(|Vin| + offMagnitude).
            const double tOn = buckBoost
                ? std::sqrt(2.0 * L * Tsw * conductance * vOutPlusDrop / (vOutPlusDrop + vinAbsInst))
                : std::sqrt(2.0 * L * Tsw * conductance * (vOutPlusDrop - vinAbsInst) / vOutPlusDrop);
            return fromZeroCycle(vinInst, vinAbsInst, tOn, Tsw, std::nullopt);
        };
    } else if (mode == PfcConductionMode::DISCONTINUOUS) {
        // One on-time over the line cycle (fixed frequency), from the power balance.
        const double tOn = pfc_discontinuous_on_time(inputVoltageRms, outputVoltage, outputPower, lineFrequency,
                                                     switchingFrequency, boostInductance, efficiency,
                                                     diodeVoltageDrop, bipolar);
        levelsAt = [&, tOn](double tc) {
            double vinInst = 0.0, vinAbsInst = 0.0;
            lineVoltageAt(tc, vinInst, vinAbsInst);
            return fromZeroCycle(vinInst, vinAbsInst, tOn, Tsw, std::nullopt);
        };
    } else {
        // Critical conduction: one on-time, the next cycle starting at zero current. The cycle peak
        // |Vin|·tOn/L is twice the line current iLinePeak·|sin|, so tOn = 2·L·iLinePeak/Vpk.
        const double tOn = 2.0 * L * iLinePeak / vinPeakMin;
        levelsAt = [&, tOn](double tc) {
            double vinInst = 0.0, vinAbsInst = 0.0;
            lineVoltageAt(tc, vinInst, vinAbsInst);
            const double period = tOn * vOutPlusDrop / (vOutPlusDrop - vinAbsInst);
            return fromZeroCycle(vinInst, vinAbsInst, tOn, period, period);
        };
    }
    // Current envelope: the line current the PFC control imposes, signed for totem-pole.  MKF :549
    auto envelopeAt = [&](double t) { return iLinePeak * lineShape(t); };

    auto waveforms = build_line_cycle_switched_waveforms("analytical_pfc", lineFrequency, switchingFrequency, L,
                                                         levelsAt, envelopeAt);

    // MKF :588-624 — one CUSTOM current + voltage waveform (the single boost-inductor winding),
    // completed at the LINE frequency over exactly one line period. WP::complete_excitation supplies the DSP
    // MKF runs inline (calculate_sampled_waveform / _harmonics_data / _processed_data).
    MAS::Waveform currentWaveform = waveforms.first;
    currentWaveform.set_ancillary_label(Lbl::CUSTOM);
    MAS::Waveform voltageWaveform = waveforms.second;
    voltageWaveform.set_ancillary_label(Lbl::CUSTOM);

    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(currentWaveform, voltageWaveform, lineFrequency, "Boost inductor"));
    // diagnostics.dutyCycle is the duty at the line-voltage peak (ABT #2134), the design point (for a CCM boost
    // the cycle's minimum, 1 − Vin,pk/(Vout+Vd)): the on-fraction of the switching cycle the model's own law
    // builds at the peak of the line (t = T_line/4), whatever the conduction mode.
    const double dutyAtLinePeak = levelsAt(0.25 / lineFrequency).duty;
    return with_model_duty(std::move(operatingPoint), dutyAtLinePeak);
}

// ─────────────────────────────────────────────────────────────────────────────
// Phase 8: magnetic-COMPONENT operating-point models (CT / DMC / CMC). Each ports
// one MKF converter_models process_operating_points faithfully; the component's
// per-winding excitation is computed from explicit electrical params (no Magnetic /
// core geometry), and all DSP comes from WaveformProcessor.
// ─────────────────────────────────────────────────────────────────────────────

// Element-wise data ops used by the CT reflection chain (MKF Inputs::multiply_waveform /
// sum_waveform, Inputs.cpp:106/114 — trivial scalar transforms of the data vector, not DSP; the
// time grid is preserved so the result is still samplable).
static MAS::Waveform ca_scale_waveform(MAS::Waveform waveform, double scalar) {
    for (auto& datum : waveform.get_mutable_data()) datum *= scalar;
    return waveform;
}
static MAS::Waveform ca_offset_waveform(MAS::Waveform waveform, double scalar) {
    for (auto& datum : waveform.get_mutable_data()) datum += scalar;
    return waveform;
}

// Ported from MKF converter_models/CurrentTransformer.cpp:42 (process_operating_points(turnsRatio,
// secondaryDcResistance)).
MAS::OperatingPoint analytical_current_transformer(MAS::WaveformLabel primaryCurrentWaveformLabel,
                                                   double maximumPrimaryCurrentPeak,
                                                   double frequency,
                                                   double turnsRatio,
                                                   double burdenResistor,
                                                   double secondaryDcResistance,
                                                   double dutyCycle,
                                                   double diodeVoltageDrop) {
    using Lbl = MAS::WaveformLabel;

    // Guards: reject non-positive required inputs (no fabricated defaults). complete_excitation itself
    // also rejects frequency <= 0.
    if (maximumPrimaryCurrentPeak <= 0)
        throw std::invalid_argument("analytical_current_transformer: maximumPrimaryCurrentPeak must be > 0");
    if (frequency <= 0)
        throw std::invalid_argument("analytical_current_transformer: frequency must be > 0");
    if (turnsRatio <= 0)
        throw std::invalid_argument("analytical_current_transformer: turnsRatio must be > 0");

    // MKF CurrentTransformer.cpp:45-56 — primary-current peak-to-peak per waveform shape (and the
    // unsupported-label guard MKF throws).
    double peakToPeak;
    switch (primaryCurrentWaveformLabel) {
        case Lbl::SINUSOIDAL:
            peakToPeak = maximumPrimaryCurrentPeak * 2;
            break;
        case Lbl::UNIPOLAR_RECTANGULAR:
        case Lbl::UNIPOLAR_TRIANGULAR:
            peakToPeak = maximumPrimaryCurrentPeak;
            break;
        default:
            throw std::invalid_argument(
                "analytical_current_transformer: only SINUSOIDAL, UNIPOLAR_RECTANGULAR, "
                "UNIPOLAR_TRIANGULAR are allowed for current transformers");
    }

    // MKF :59 — the primary (sensed line) current waveform.
    MAS::Waveform primaryCurrentWaveform =
        WP::create_waveform(primaryCurrentWaveformLabel, peakToPeak, frequency, dutyCycle);

    // MKF :66-68 — secondary current = primary × turnsRatio (Ip·Np = Is·Ns); secondary voltage =
    // Is·(burden + Rsec_dc) + Vdiode. MKF derives the secondary current via reflect_waveform (2-arg,
    // Inputs.cpp:1222) which likewise multiplies the data by the ratio.
    // NOTE: the burden AND the secondary DC resistance are both OHMS in series with Is, so both scale the
    // current (i·R); only the rectifier drop is a true DC volt offset. The ported form added Rsec_dc as a
    // volt offset (ohms + volts), which inflated the DC average by i·0 → Rsec_dc regardless of current.
    MAS::Waveform secondaryCurrentWaveform = ca_scale_waveform(primaryCurrentWaveform, turnsRatio);
    MAS::Waveform secondaryVoltageWaveform =
        ca_offset_waveform(ca_scale_waveform(secondaryCurrentWaveform, burdenResistor + secondaryDcResistance),
                           diodeVoltageDrop);

    // MKF :73 — the primary winding voltage is the secondary voltage reflected back: V_pri = V_sec × turnsRatio.
    MAS::Waveform primaryVoltageWaveform = ca_scale_waveform(secondaryVoltageWaveform, turnsRatio);

    // MKF :79-90 — two winding excitations (Primary + Secondary). complete_excitation runs the same DSP
    // (sampled waveform + harmonics + processed) MKF applies to each SignalDescriptor inline (:60-78).
    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(primaryCurrentWaveform, primaryVoltageWaveform, frequency, "Primary"));
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(secondaryCurrentWaveform, secondaryVoltageWaveform, frequency, "Secondary"));
    return operatingPoint;
}

// Winding/phase count for a DMC configuration. MKF DifferentialModeChoke.h:96 (get_number_of_windings).
static int dmc_number_of_windings(DmcConfiguration configuration) {
    switch (configuration) {
        case DmcConfiguration::SINGLE_PHASE:             return 1;
        case DmcConfiguration::SINGLE_PHASE_BALANCED:    return 2;
        case DmcConfiguration::THREE_PHASE:              return 3;
        case DmcConfiguration::THREE_PHASE_WITH_NEUTRAL: return 4;
    }
    return 1;
}

// Ported from MKF converter_models/DifferentialModeChoke.cpp:145 (process_operating_points) +
// resolve_peak_current (:128).
MAS::OperatingPoint analytical_differential_mode_choke(double magnetizingInductance,
                                                       double operatingCurrent,
                                                       double lineFrequency,
                                                       double switchingFrequency,
                                                       DmcConfiguration configuration,
                                                       double peakCurrent,
                                                       double ambientTemperature,
                                                       double rippleRatio,
                                                       double neutralCurrent) {
    using Lbl = MAS::WaveformLabel;
    if (!(magnetizingInductance > 0))
        throw std::invalid_argument("analytical_differential_mode_choke: magnetizingInductance must be > 0");

    // MKF :150-151 — operating (loss) frequency is the line frequency; ripple is at the switching frequency
    // (MKF require_input throws if it is missing/non-positive).
    if (switchingFrequency <= 0)
        throw std::invalid_argument("analytical_differential_mode_choke: switchingFrequency must be > 0");
    if (lineFrequency <= 0)
        throw std::invalid_argument("analytical_differential_mode_choke: lineFrequency must be > 0");
    const double operatingFrequency = lineFrequency;
    const double rippleFrequency    = switchingFrequency;

    // The ripple (amplitude) rides on the line current's own peak, sqrt(2)·operatingCurrent. A stated winding peak sets
    // it: what the peak has above the line's. Otherwise it is rippleRatio of the line current (ABT #3976).
    const double linePeak = operatingCurrent * std::sqrt(2.0);
    double currentRipple;
    if (std::isfinite(peakCurrent)) {
        currentRipple = peakCurrent - linePeak;
        if (currentRipple < 0)
            throw std::invalid_argument("analytical_differential_mode_choke: peakCurrent " + std::to_string(peakCurrent) +
                                        " A is below the line current's own peak, sqrt(2) x " +
                                        std::to_string(operatingCurrent) + " A");
    } else {
        if (!(rippleRatio >= 0))
            throw std::invalid_argument("analytical_differential_mode_choke: rippleRatio must be >= 0");
        if (!(operatingCurrent > 0))
            throw std::invalid_argument(
                "analytical_differential_mode_choke: neither peakCurrent nor a positive operatingCurrent "
                "was provided — cannot size the choke");
        currentRipple = operatingCurrent * rippleRatio;
    }
    // The neutral: as stated, else as much as a phase (the third harmonics of rectifier loads add up in it).
    if (std::isfinite(neutralCurrent) && neutralCurrent < 0)
        throw std::invalid_argument("analytical_differential_mode_choke: neutralCurrent must be >= 0");
    const double neutralPeak = std::isfinite(neutralCurrent) ? neutralCurrent * std::sqrt(2.0) : linePeak;

    const int numWindings = dmc_number_of_windings(configuration);

    // MKF :185-194 — per-winding phase angles (0 / ±120° for 3-phase; the neutral shares 0°).
    std::vector<double> phaseAngles;
    if (configuration == DmcConfiguration::SINGLE_PHASE) {
        phaseAngles = {0.0};
    } else if (configuration == DmcConfiguration::SINGLE_PHASE_BALANCED) {
        phaseAngles = {0.0, 0.0};
    } else if (configuration == DmcConfiguration::THREE_PHASE) {
        phaseAngles = {0.0, 2.0 * M_PI / 3.0, 4.0 * M_PI / 3.0};
    } else {  // THREE_PHASE_WITH_NEUTRAL
        phaseAngles = {0.0, 2.0 * M_PI / 3.0, 4.0 * M_PI / 3.0, 0.0};
    }

    // MKF :207-231 — each winding: a line-frequency sinusoid of amplitude √2·operatingCurrent (RMS→peak) + a
    // triangular switching-frequency ripple of amplitude currentRipple, over one line period (10000 points;
    // MKF's grid, so the magnetizing current Σ I_k is summed where MKF sums it).
    const int numPoints = 10000;
    const double period = 1.0 / operatingFrequency;
    const double wLine = 2.0 * M_PI * operatingFrequency;
    std::vector<double> timeData(numPoints);
    for (int i = 0; i < numPoints; i++) timeData[i] = i * period / numPoints;
    std::vector<std::vector<double>> currents(numWindings, std::vector<double>(numPoints));
    std::vector<double> sumCurrent(numPoints, 0.0);
    for (int windingIdx = 0; windingIdx < numWindings; windingIdx++) {
        const double phaseAngle = phaseAngles[windingIdx];
        const bool isNeutral =
            (configuration == DmcConfiguration::THREE_PHASE_WITH_NEUTRAL && windingIdx == 3);
        const double currentAmplitude = isNeutral ? neutralPeak : linePeak;
        for (int i = 0; i < numPoints; i++) {
            const double t = timeData[i];
            const double ripplePhase = std::fmod(t * rippleFrequency, 1.0);
            const double ripple = (ripplePhase < 0.5) ? (4.0 * ripplePhase - 1.0) : (3.0 - 4.0 * ripplePhase);
            currents[windingIdx][i] = currentAmplitude * std::sin(wLine * t + phaseAngle) + currentRipple * ripple;
            sumCurrent[i] += currents[windingIdx][i];
        }
    }
    // MAS excitation convention: every DMC winding is primary-side (PASSIVE) and dotted so its line current
    // drives the shared flux the same way, i_m = Σ_k i_k (the magnetizing current set below). Every winding
    // voltage is therefore v = L·d(Σ i)/dt (fully coupled windings, L the magnetizing inductance) — derived
    // from the currents, not the former fixed 5 %-of-Vin line-frequency sine, which obeyed no Faraday law. The
    // derivative is taken on the SAME samples the current is emitted with (a central difference: the point
    // derivative of the sampled current, no half-sample phase shift): the grid has only 5 samples per switching-ripple
    // period, and evaluating the analytic ±4·ΔI·fsw slope at those instants flips sign on floating-point
    // rounding of the ripple phase — ±160 V of noise at 200 µH that swamps the ~1 V line-frequency term.
    // The waveform is periodic over the line period (an integer number of ripple periods), so it wraps.
    const double dt = period / numPoints;
    std::vector<double> voltageData(numPoints);
    for (int i = 0; i < numPoints; i++)
        voltageData[i] = magnetizingInductance
                         * (sumCurrent[(i + 1) % numPoints] - sumCurrent[(i + numPoints - 1) % numPoints]) / (2.0 * dt);

    // Close every waveform on t = T with its t = 0 value: without the closing sample the resampler bridges the
    // last grid step by extrapolation, a one-step glitch that — on a ±hundreds-of-volts ripple square — leaks
    // into the line-frequency fundamental as much as the ~1 V line term itself.
    timeData.push_back(period);
    for (auto& c : currents) c.push_back(c.front());
    voltageData.push_back(voltageData.front());

    std::vector<MAS::Waveform> rawCurrentWaveforms;
    std::vector<MAS::OperatingPointExcitation> excitations;
    for (int windingIdx = 0; windingIdx < numWindings; windingIdx++) {
        MAS::Waveform currentWaveform;
        currentWaveform.set_ancillary_label(Lbl::CUSTOM);
        currentWaveform.set_data(currents[windingIdx]);
        currentWaveform.set_time(timeData);
        rawCurrentWaveforms.push_back(currentWaveform);
        MAS::Waveform voltageWaveform;
        voltageWaveform.set_ancillary_label(Lbl::CUSTOM);
        voltageWaveform.set_data(voltageData);
        voltageWaveform.set_time(timeData);
        // MKF :237-274 builds the current + voltage SignalDescriptors (processed + sampled + harmonics) then
        // the excitation; complete_excitation runs exactly that DSP at the line frequency.
        excitations.push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, operatingFrequency,
                                    "Winding " + std::to_string(windingIdx + 1)));
    }

    MAS::OperatingPoint operatingPoint;
    operatingPoint.set_excitations_per_winding(excitations);
    operatingPoint.get_mutable_conditions().set_ambient_temperature(ambientTemperature);

    // MKF :281-315 — magnetizing current = point-by-point sum of all winding currents (in a DMC every winding
    // drives the flux the same way, so MMF ∝ Σ I_k). Set on the first winding's excitation.
    {
        std::vector<double> sumData = rawCurrentWaveforms[0].get_data();
        const auto timeData = rawCurrentWaveforms[0].get_time().value();
        for (size_t w = 1; w < rawCurrentWaveforms.size(); ++w) {
            const auto& wData = rawCurrentWaveforms[w].get_data();
            for (size_t j = 0; j < sumData.size() && j < wData.size(); ++j)
                sumData[j] += wData[j];
        }

        MAS::Waveform magnetizingWaveform;
        magnetizingWaveform.set_ancillary_label(Lbl::CUSTOM);
        magnetizingWaveform.set_data(sumData);
        magnetizingWaveform.set_time(timeData);

        MAS::SignalDescriptor magnetizingCurrent;
        auto sampledWaveform = WP::calculate_sampled_waveform(magnetizingWaveform, operatingFrequency);
        magnetizingCurrent.set_waveform(sampledWaveform);
        magnetizingCurrent.set_harmonics(WP::calculate_harmonics_data(sampledWaveform, operatingFrequency));
        magnetizingCurrent.set_processed(WP::calculate_processed_data(magnetizingCurrent, sampledWaveform, true));

        operatingPoint.get_mutable_excitations_per_winding()[0].set_magnetizing_current(magnetizingCurrent);
    }

    return operatingPoint;
}

// CMC winding names by count. Ported from MKF CommonModeChoke::windingNames (CommonModeChoke.cpp:35).
static std::vector<std::string> cmc_winding_names(int numWindings) {
    switch (numWindings) {
        case 2:  return {"Line", "Neutral"};
        case 3:  return {"Phase A", "Phase B", "Phase C"};
        case 4:  return {"Phase A", "Phase B", "Phase C", "Neutral"};
        default: {
            std::vector<std::string> names;
            for (int i = 0; i < numWindings; ++i)
                names.push_back("Winding " + std::to_string(i + 1));
            return names;
        }
    }
}

double cmc_common_mode_current_peak(double parasiticCapacitancePf, double dvdtVPerNs,
                                    double operatingVoltage, double frequency) {
    if (!(parasiticCapacitancePf > 0) || !(dvdtVPerNs > 0) || !(operatingVoltage > 0) || !(frequency > 0))
        throw std::invalid_argument("cmc_common_mode_current_peak: parasiticCapacitancePf, dvdtVPerNs, "
                                    "operatingVoltage and frequency must all be > 0");
    const double capacitance = parasiticCapacitancePf * 1e-12;      // F
    const double busVoltage = std::sqrt(2.0) * operatingVoltage;    // rectified mains peak, V
    const double riseTime = busVoltage / (dvdtVPerNs * 1e9);        // s
    const double x = M_PI * frequency * riseTime;
    const double sinc = std::abs(std::sin(x) / x);
    const double switchNodeFundamental = (2.0 / M_PI) * busVoltage * sinc;
    return 2.0 * M_PI * frequency * capacitance * switchNodeFundamental;
}

// Ported from MKF converter_models/CommonModeChoke.cpp:327 (the scalar-arg
// process_operating_points(turnsRatios, magnetizingInductance)); the all-1:1 turnsRatios arg shapes no
// excitation and is dropped.
MAS::OperatingPoint analytical_common_mode_choke(double magnetizingInductance,
                                                 double operatingCurrent,
                                                 double operatingVoltage,
                                                 double excitationFrequency,
                                                 int numberOfWindings,
                                                 double parasiticCapacitancePf,
                                                 double dvdtVPerNs,
                                                 double ambientTemperature) {
    using Lbl = MAS::WaveformLabel;

    // Guards mirror MKF run_checks (CommonModeChoke.cpp:228-262): numberOfWindings 2-4, positive operating
    // current, positive excitation (line/dominant) frequency; plus the magnetizing inductance MKF derives
    // from the Magnetic and the operating voltage the CM scaling needs — all required, no fabricated defaults.
    if (numberOfWindings < 2 || numberOfWindings > 4)
        throw std::invalid_argument("analytical_common_mode_choke: numberOfWindings must be 2, 3, or 4");
    if (magnetizingInductance <= 0)
        throw std::invalid_argument("analytical_common_mode_choke: magnetizingInductance must be > 0");
    if (operatingCurrent <= 0)
        throw std::invalid_argument("analytical_common_mode_choke: operatingCurrent must be > 0");
    if (operatingVoltage <= 0)
        throw std::invalid_argument("analytical_common_mode_choke: operatingVoltage must be > 0");
    if (excitationFrequency <= 0)
        throw std::invalid_argument("analytical_common_mode_choke: excitationFrequency must be > 0");

    const double excFreq = excitationFrequency;

    // CM current per winding. With the noise source supplied (C_par and dV/dt), the TOTAL CM current at the
    // excitation frequency is the switch-node displacement current cmc_common_mode_current_peak (see the
    // header: the frequency-domain component, not the ns-long edge current C·dV/dt, which as a continuous
    // sinusoid put 500 V across each winding of a 500 Ω choke and drove its core to ~0.7 T). That one CM
    // current returns through ALL the line conductors, so it divides equally among the n windings.
    //
    // Without a noise source there is no current to give: refused (ABT #3976).
    if (!(parasiticCapacitancePf > 0.0) || !(dvdtVPerNs > 0.0))
        throw std::invalid_argument("analytical_common_mode_choke: the common-mode current needs the noise source: the "
                                    "switch node's parasitic capacitance (parasiticCap_pF) and dV/dt (dvdt_V_ns), both > 0");
    const double iCmTotalPeak = cmc_common_mode_current_peak(parasiticCapacitancePf, dvdtVPerNs, operatingVoltage, excFreq);
    const double iCmPeak = iCmTotalPeak / numberOfWindings;

    // MAS excitation convention (docs/inputs.md "Sign convention of the excitations"): every CMC winding is on
    // the primary side (PASSIVE current, positive into the dotted terminal) and the windings are dotted so the
    // COMMON-mode currents add: i_m = Σ_k i_k. The winding voltage is then v_k = L·d(Σ i)/dt with L the
    // magnetizing (per-winding, fully coupled) inductance: L·ω·I_cm,total = |Z_cm|·I_cm,total — the CM voltage
    // drop on the choke's own CM impedance, the same on every winding.
    const double omega   = 2.0 * M_PI * excFreq;
    const double vCmPeak = magnetizingInductance * omega * iCmTotalPeak;
    // Differential-mode (line) current over the short excitation period: the instantaneous line current, a DC
    // level per winding. Line and return flow in OPPOSITE directions through the dotted windings, so their DM
    // ampere-turns cancel in the core: 2 windings +I / −I; three-phase (snapshot at phase A's peak)
    // +I, −I/2, −I/2; three-phase + neutral the same with 0 in the (balanced) neutral. Σ DM = 0 always.
    std::vector<double> dmLevels;
    switch (numberOfWindings) {
        case 2:  dmLevels = {operatingCurrent, -operatingCurrent}; break;
        case 3:  dmLevels = {operatingCurrent, -operatingCurrent / 2.0, -operatingCurrent / 2.0}; break;
        default: dmLevels = {operatingCurrent, -operatingCurrent / 2.0, -operatingCurrent / 2.0, 0.0}; break;
    }
    const auto names = cmc_winding_names(numberOfWindings);
    MAS::OperatingPoint operatingPoint;
    for (int w = 0; w < numberOfWindings; ++w) {
        // Every winding gets the SAME CM current (peak-to-peak 2·I_cm) on its own DM level, and the same CM
        // voltage leading the CM current by 90° (ideal coupled inductor v = L·d(Σ i)/dt).
        MAS::Waveform currentWaveform = WP::create_waveform(
            Lbl::SINUSOIDAL, iCmPeak * 2.0, excFreq, 0.5, dmLevels[w], 0, 0, 0);
        MAS::Waveform voltageWaveform = WP::create_waveform(
            Lbl::SINUSOIDAL, vCmPeak * 2.0, excFreq, 0.5, 0.0, 0, 0, M_PI / 2.0);

        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(currentWaveform, voltageWaveform, excFreq, names[w]));
    }

    // MKF :414-418 — conditions + name.
    operatingPoint.get_mutable_conditions().set_ambient_temperature(ambientTemperature);
    operatingPoint.set_name("Nominal");
    return operatingPoint;
}

// The line-frequency (differential-mode) operating point of a common-mode choke: each winding carries its line
// current √2·I·sin(2π·f_line·t + φ_k) — line/return in antiphase (2 windings), three phases 120° apart (3),
// three phases plus a balanced neutral at zero (4) — in the MAS convention (all windings primary-side, dotted so
// common-mode currents add). The line currents sum to zero, so the core flux and every winding voltage
// L·d(Σ i)/dt are zero: this operating point carries the copper (line-current) stress only.
MAS::OperatingPoint analytical_common_mode_choke_line(double operatingCurrent, double lineFrequency,
                                                      int numberOfWindings, double ambientTemperature) {
    using Lbl = MAS::WaveformLabel;
    if (numberOfWindings < 2 || numberOfWindings > 4)
        throw std::invalid_argument("analytical_common_mode_choke_line: numberOfWindings must be 2, 3, or 4");
    if (!(operatingCurrent > 0)) throw std::invalid_argument("analytical_common_mode_choke_line: operatingCurrent must be > 0");
    if (!(lineFrequency > 0)) throw std::invalid_argument("analytical_common_mode_choke_line: lineFrequency must be > 0");
    std::vector<double> phase, amplitude;
    const double a = std::sqrt(2.0) * operatingCurrent;
    switch (numberOfWindings) {
        case 2:  phase = {0.0, M_PI}; amplitude = {a, a}; break;
        case 3:  phase = {0.0, -2.0 * M_PI / 3.0, -4.0 * M_PI / 3.0}; amplitude = {a, a, a}; break;
        default: phase = {0.0, -2.0 * M_PI / 3.0, -4.0 * M_PI / 3.0, 0.0}; amplitude = {a, a, a, 0.0}; break;
    }
    const int n = 256;
    const double T = 1.0 / lineFrequency;
    std::vector<double> t(n + 1), zero(n + 1, 0.0);
    for (int j = 0; j <= n; ++j) t[j] = T * j / n;
    const auto names = cmc_winding_names(numberOfWindings);
    MAS::OperatingPoint operatingPoint;
    for (int w = 0; w < numberOfWindings; ++w) {
        std::vector<double> i(n + 1);
        for (int j = 0; j <= n; ++j) i[j] = amplitude[w] * std::sin(2.0 * M_PI * lineFrequency * t[j] + phase[w]);
        MAS::Waveform iw; iw.set_ancillary_label(Lbl::CUSTOM); iw.set_data(i); iw.set_time(t);
        MAS::Waveform vw; vw.set_ancillary_label(Lbl::CUSTOM); vw.set_data(zero); vw.set_time(t);
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(iw, vw, lineFrequency, names[w]));
    }
    operatingPoint.get_mutable_conditions().set_ambient_temperature(ambientTemperature);
    operatingPoint.set_name("Line frequency (differential mode)");
    return operatingPoint;
}


// Hard-switched (symmetric PWM) half / full bridge — see the header. Breakpoints only: every waveform is
// piecewise linear, so the four interval ends (with doubled time stamps at the primary-current steps) are exact.
MAS::OperatingPoint analytical_hard_switched_bridge(double inputVoltage, double bridgeVoltageFactor,
                                                    double outputVoltage, double outputCurrent,
                                                    double turnsRatio, double switchingFrequency,
                                                    double magnetizingInductance, double outputInductance,
                                                    double diodeVoltageDrop, SrcRectifier rectifier, double leakageInductance) {
    using Lbl = MAS::WaveformLabel;
    const std::string fn = "analytical_hard_switched_bridge: ";
    if (!(inputVoltage > 0) || !(outputVoltage > 0) || !(outputCurrent > 0) || !(turnsRatio > 0) ||
        !(switchingFrequency > 0) || !(magnetizingInductance > 0) || !(outputInductance > 0))
        throw std::invalid_argument(fn + "Vin, Vo, Io, n, fs, Lm and Lo must all be > 0");
    if (!(bridgeVoltageFactor == 0.5 || bridgeVoltageFactor == 1.0))
        throw std::invalid_argument(fn + "bridgeVoltageFactor must be 0.5 (half bridge) or 1 (full bridge), got " +
                                    std::to_string(bridgeVoltageFactor));
    if (diodeVoltageDrop < 0) throw std::invalid_argument(fn + "diode drop must be >= 0");
    const double T = 1.0 / switchingFrequency, n = turnsRatio;
    const double Vb = bridgeVoltageFactor * inputVoltage, Vs = Vb / n;
    const bool cd = (rectifier == SrcRectifier::CURRENT_DOUBLER);
    const double Vdp = (rectifier == SrcRectifier::FULL_BRIDGE ? 2.0 : 1.0) * diodeVoltageDrop;
    const double D = cd ? (outputVoltage + Vdp) / Vs : (outputVoltage + Vdp) / (2.0 * Vs);
    if (!(D < 0.5))
        throw std::invalid_argument(fn + "infeasible at Vin = " + std::to_string(inputVoltage) + " V: the output needs "
                                    "a per-switch duty " + std::to_string(D) + " >= 0.5 with n = " + std::to_string(n));
    const double t1 = D * T, th = 0.5 * T;
    // Output inductor(s). FB/CT: one Lo at 2·fs, rising D·T, falling (½−D)·T. CD: Lo1 rising D·T from 0, falling
    // the rest of the period; Lo2 the same shifted by T/2. Each carries its share of Io as its mean.
    const double iShare = cd ? 0.5 * outputCurrent : outputCurrent;
    const double dILo = (Vs - Vdp - outputVoltage) * t1 / outputInductance;
    const double iLoMin = iShare - 0.5 * dILo, iLoMax = iShare + 0.5 * dILo;
    if (!(iLoMin > 0))
        throw std::invalid_argument(fn + "the output inductor runs discontinuous (ripple " + std::to_string(dILo) +
                                    " A pk-pk over a mean of " + std::to_string(iShare) + " A); DCM is not modelled");
    // Magnetizing current: −ΔIm/2 → +ΔIm/2 over the +Vb interval, held while the transformer is clamped.
    const double dIm = Vb * t1 / magnetizingInductance;
    // During the dead interval the rectifier carries n·im on top of the inductor current; every diode stays on
    // only while n·ΔIm/2 is below the smallest freewheeling inductor current. That is iLoMin for every
    // rectifier: FB/CT at the end of the dead interval; CD in the diode feeding the inductor whose power
    // interval comes next (it is at its minimum right before it).
    const double iFreewheelMin = iLoMin;
    if (!(n * 0.5 * dIm < iFreewheelMin))
        throw std::invalid_argument(fn + "the reflected magnetizing current n·ΔIm/2 = " + std::to_string(n * 0.5 * dIm) +
                                    " A exceeds the freewheeling inductor current " + std::to_string(iFreewheelMin) +
                                    " A: a rectifier diode would turn off in the dead time (raise Lm)");
    // Secondary (dot-reference) current carried by the winding during each power interval: the inductor
    // that the active polarity feeds (FB/CT: the single Lo; CD: Lo1 on the + half, Lo2 on the − half — and
    // Lo2 at t is Lo1 at t − T/2, so on the − half it ramps up exactly as Lo1 did on the + half).
    const double iLoAtT1 = iLoMax;   // every rectifier: the power interval starts at the minimum and ends at the max
    // With leakage (LeakageTiming) each half starts with the primary current ramping up while the rectifier still
    // freewheels, and its body diodes take the current back down against Vb after turn-off; the next switch does if it
    // turns on first, so the fall ends there at the latest. Without leakage both are steps.
    LeakageTiming lk = leakage_timing(leakageInductance, magnetizingInductance, Vb, Vb,
        commutation::winding_swing(iShare, dILo, rectifier == SrcRectifier::CENTER_TAPPED ? 0.5 * (iLoMin + n * 0.5 * dIm)
                                                                                       : n * 0.5 * dIm, n), t1, T, fn);
    if (!(lk.on() < th))
        throw std::invalid_argument(fn + "infeasible at Vin = " + std::to_string(inputVoltage) + " V: with the transformer's "
                                    "leakage a switch has to stay on for " + std::to_string(lk.on() / T) + " of the period, 0.5 or more");
    lk.fall = std::min(lk.fall, th - lk.on());
    const double off = lk.on(), quiet = off + lk.fall, idle = 0.5 * dIm;   // idle: the magnetizing current while clamped
    const double freewheelSlope = dILo / (cd ? T - lk.power : th - lk.power);
    // One half period: start, end of the ramp, turn-off, end of the fall, end; the other half is its negative.
    const std::vector<double> half{0.0, lk.ramp, off, quiet, th};
    const std::vector<double> halfPri{0.0, iLoMin / n - idle, iLoAtT1 / n + idle, 0.0, 0.0};
    const std::vector<double> halfSec{n * idle, iLoMin, iLoAtT1, -n * idle, -n * idle};
    const std::vector<double> halfLo{iLoMin + freewheelSlope * lk.ramp, iLoMin, iLoMax, iLoMax - freewheelSlope * lk.fall,
                                     iLoMin + freewheelSlope * lk.ramp};
    std::vector<double> time, iPri, iSecNet, iLo;
    for (int h = 0; h < 2; ++h)
        for (size_t k = 0; k < half.size(); ++k) {
            const double sign = h == 0 ? 1.0 : -1.0;
            time.push_back(h * th + half[k]);
            iPri.push_back(sign * halfPri[k]);
            iSecNet.push_back(sign * halfSec[k]);
            iLo.push_back(halfLo[k]);
        }
    const double Vsk = lk.share(t1) * Vs;
    const std::vector<double> timeV{0.0, off, off, quiet, quiet, th, th, th + off, th + off, th + quiet, th + quiet, T};
    const std::vector<double> vPri{Vb, Vb, -Vb, -Vb, 0.0, 0.0, -Vb, -Vb, Vb, Vb, 0.0, 0.0};
    const std::vector<double> timeVs{0.0, lk.ramp, lk.ramp, off, off, th, th, th + lk.ramp, th + lk.ramp, th + off, th + off, T};
    const std::vector<double> vSec{0.0, 0.0, Vsk, Vsk, 0.0, 0.0, 0.0, 0.0, -Vsk, -Vsk, 0.0, 0.0};
    auto shape = [&](const std::vector<double>& d, const std::vector<double>& t) {
        MAS::Waveform w; w.set_ancillary_label(Lbl::CUSTOM); w.set_data(d); w.set_time(t); return w; };
    auto wfm = [&](const std::vector<double>& d) { return shape(d, time); };
    MAS::OperatingPoint operatingPoint;
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iPri), shape(vPri, timeV), switchingFrequency, "Primary"));
    if (rectifier != SrcRectifier::CENTER_TAPPED) {
        operatingPoint.get_mutable_excitations_per_winding().push_back(
            WP::complete_excitation(wfm(iSecNet), shape(vSec, timeVs), switchingFrequency, "Secondary 0"));
        return with_model_duty(std::move(operatingPoint), lk.on() / T);
    }
    // Centre tap: i_a − i_b = iLo and i_a + i_b = net (same split as analytical_pshb). The inductor current
    // repeats at T/2: it rises over each power interval and falls over each dead interval.
    std::vector<double> iA(time.size()), iB(time.size());
    for (size_t k = 0; k < time.size(); ++k) {
        iA[k] = 0.5 * (iLo[k] + iSecNet[k]);
        iB[k] = 0.5 * (iSecNet[k] - iLo[k]);
    }
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iA), shape(vSec, timeVs), switchingFrequency, "Secondary 0a"));
    operatingPoint.get_mutable_excitations_per_winding().push_back(
        WP::complete_excitation(wfm(iB), shape(vSec, timeVs), switchingFrequency, "Secondary 0b"));
    return with_model_duty(std::move(operatingPoint), lk.on() / T);
}

} // namespace analytical
} // namespace Kirchhoff

