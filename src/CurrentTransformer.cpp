#include "CurrentTransformer.hpp"
#include "ChokeDesign.hpp"            // make_inputs + round_to (shared assembly seam)
#include "ConverterAnalytical.hpp"    // analytical_current_transformer — the excitation half

#include <cmath>
#include <stdexcept>

namespace Kirchhoff {
using nlohmann::json;

namespace {

// The part of the sensed current that may go into magnetizing the core when the spec states no
// maximumMagnetizingError: 1 % (a class 1 current transformer; Alf, 2026-12-28, ABT #3977).
constexpr double kMaximumMagnetizingError = 0.01;

// The magnetizing current is the primary voltage's volt-seconds over Lm: n·((R_burden + R_dc)·n·i + V_diode) for the
// time the current flows. A sinusoid swings the flux both ways, so its peak is half the half cycle's volt-seconds; a
// unipolar pulse builds it from zero. Lm keeps that peak at `error` of the primary current's.
double minimum_magnetizing_inductance(MAS::WaveformLabel label, double primaryPeak, double frequency, double turnsRatio,
                                      double seriesResistance, double dutyCycle, double diodeVoltageDrop, double error) {
    const bool sinusoidal = label == MAS::WaveformLabel::SINUSOIDAL;
    const double conduction = sinusoidal ? 0.5 / frequency : dutyCycle / frequency;
    const double meanOverPeak = sinusoidal ? 2.0 / M_PI : label == MAS::WaveformLabel::UNIPOLAR_TRIANGULAR ? 0.5 : 1.0;
    const double voltSeconds = conduction * turnsRatio *
        (turnsRatio * seriesResistance * primaryPeak * meanOverPeak + diodeVoltageDrop);
    return (sinusoidal ? 0.5 : 1.0) * voltSeconds / (error * primaryPeak);
}

} // namespace

// ═══ design_current_transformer — ported from MKF CurrentTransformer::process_design_requirements(:21) +
// process(:104). The excitation half is analytical_current_transformer; the requirements are a real
// 2-winding transformer (turns ratio, Lm floor, primary/secondary isolation, CT topology). ════════════

MAS::Inputs design_current_transformer(const json& spec) {
    for (const char* k : {"waveformLabel", "maximumPrimaryCurrentPeak", "frequency", "turnsRatio",
                          "burdenResistor", "ambientTemperature"})
        if (!spec.contains(k))
            throw std::invalid_argument(std::string("design_current_transformer: '") + k + "' is required");

    const auto label = spec.at("waveformLabel").get<MAS::WaveformLabel>();  // MAS from_json maps the string
    const double primaryPeak = spec.at("maximumPrimaryCurrentPeak").get<double>();
    const double frequency = spec.at("frequency").get<double>();
    const double turnsRatio = spec.at("turnsRatio").get<double>();
    const double burdenResistor = spec.at("burdenResistor").get<double>();
    const double ambientTemperature = spec.at("ambientTemperature").get<double>();
    const double secondaryDcResistance = spec.value("secondaryDcResistance", 0.0);
    // MAS currentTransformer.maximumDutyCycle: the duty of the (unipolar) sensed current waveform. The legacy
    // "dutyCycle" key is still read; both given must agree.
    if (spec.contains("maximumDutyCycle") && spec.contains("dutyCycle") &&
        spec.at("maximumDutyCycle").get<double>() != spec.at("dutyCycle").get<double>())
        throw std::invalid_argument("design_current_transformer: maximumDutyCycle and dutyCycle disagree");
    const double dutyCycle = spec.contains("maximumDutyCycle") ? spec.at("maximumDutyCycle").get<double>()
                                                              : spec.value("dutyCycle", 0.5);
    const double diodeVoltageDrop = spec.value("diodeVoltageDrop", 0.0);

    const double maximumMagnetizingError = spec.value("maximumMagnetizingError", kMaximumMagnetizingError);
    if (!(maximumMagnetizingError > 0 && maximumMagnetizingError < 1))
        throw std::invalid_argument("design_current_transformer: maximumMagnetizingError must be between 0 and 1");
    if (!(burdenResistor + secondaryDcResistance > 0) || !(dutyCycle > 0 && dutyCycle <= 1))
        throw std::invalid_argument("design_current_transformer: the burden must be > 0 ohm and the duty cycle in (0, 1]");

    if (turnsRatio <= 0)
        throw std::invalid_argument("design_current_transformer: turnsRatio must be > 0");

    // ── DesignRequirements (MKF :21-40) — a 2-winding transformer, NOT a filter choke ──
    MAS::DesignRequirements dr;
    MAS::DimensionWithTolerance ratio;
    // Trim float noise at 10 decimals (like the Lm bound). Deliberately NOT MKF's roundFloat(2):
    // step-down sensing ratios are ≤ 0.01 (1:100), so 2 decimals turned a 1:250 CT (0.004) into a
    // 0.0 turns-ratio requirement and distorted 1:150 (0.00667 → 0.01) by 50%.
    ratio.set_nominal(round_to(turnsRatio, 10));
    dr.get_mutable_turns_ratios().push_back(ratio);
    dr.set_isolation_sides(std::vector<MAS::IsolationSide>{
        MAS::IsolationSide::PRIMARY, MAS::IsolationSide::SECONDARY});
    dr.set_topology(MAS::Topology::CURRENT_TRANSFORMER);

    // ── Operating point (the analytical excitation model; throws on an unsupported waveform label) ──
    MAS::OperatingPoint op = analytical::analytical_current_transformer(
        label, primaryPeak, frequency, turnsRatio, burdenResistor,
        secondaryDcResistance, dutyCycle, diodeVoltageDrop);
    op.get_mutable_conditions().set_ambient_temperature(ambientTemperature);

    MAS::DimensionWithTolerance lmSpec;   // after the model, which refuses a waveform or a value it does not take
    lmSpec.set_minimum(minimum_magnetizing_inductance(label, primaryPeak, frequency, turnsRatio,
                                                      burdenResistor + secondaryDcResistance, dutyCycle, diodeVoltageDrop,
                                                      maximumMagnetizingError));
    dr.set_magnetizing_inductance(lmSpec);

    return make_inputs(std::move(dr), std::move(op));
}

} // namespace Kirchhoff
