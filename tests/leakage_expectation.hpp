#pragma once

// What the transformer's leakage does to a forward-family converter, worked out from the parts its TAS states (ABT #4227).
//
// Duty: the winding's voltage divides by the coupling k = sqrt(1 - Lk/Lm), and at every turn-on the primary current first
// has to rise through Lk to the reflected inductor current while the output gets nothing. The active clamp's switching node
// gives a little back: it falls from Vin to 0 V after turn-off, half of that time at the winding.
// Clamp: at turn-off the primary's whole peak runs into the clamp capacitor and falls through Lk at the reset voltage down to
// the magnetizing ramp. The capacitor carries no DC, so that ramp sits lower by the triangle's charge.

#include "DimensionJson.hpp"
#include "conduction.hpp"
#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace leakage_expectation {

inline const nlohmann::json& requirements(const nlohmann::json& tas, const std::string& name) {
    for (const auto& stage : tas.at("topology").at("stages"))
        if (stage.contains("circuit") && stage.at("circuit").contains("components"))
            for (const auto& c : stage.at("circuit").at("components"))
                if (c.at("name") == name) return c.at("data").at("inputs").at("designRequirements");
    throw std::invalid_argument("leakage_expectation: no component " + name);
}
inline double value(const nlohmann::json& tas, const std::string& name, const char* quantity) {
    return PEAS::resolve_dimensional_values(requirements(tas, name).at(quantity));
}

struct Forward {
    double vin, fsw, n, leakage, magnetizing, filter;
    double nodeCapacitance = 0.0;   // the active clamp's switching node
};

// `winding`: the main output's place in T1's turns ratios and leakages (1 behind a demagnetizing winding).
inline Forward forward(const nlohmann::json& tas, double vin, double fsw, size_t winding = 0) {
    const auto& t1 = requirements(tas, "T1");
    return {vin, fsw, PEAS::resolve_dimensional_values(t1.at("turnsRatios").at(winding)),
            t1.at("leakageInductance").at(winding).at("maximum").get<double>(), value(tas, "T1", "magnetizingInductance"),
            value(tas, "Lout", "magnetizingInductance")};
}
inline Forward active_clamp(const nlohmann::json& tas, double vin, double fsw) {
    Forward f = forward(tas, vin, fsw);
    const double csn = value(tas, "Csn", "capacitance"), csn2 = value(tas, "Csn2", "capacitance"), cc = value(tas, "Cc", "capacitance");
    f.nodeCapacitance = csn + csn2 * cc / (csn2 + cc);
    return f;
}

// `volts`: the output's plus its rectifier's drop; continuous conduction.
inline double ideal_duty(const Forward& f, double volts) { return f.n * volts / f.vin; }
inline double reflected_peak(const Forward& f, double volts, double load) {
    return (load + 0.5 * volts * (1.0 - ideal_duty(f, volts)) / (f.fsw * f.filter)) / f.n;
}
inline double magnetizing_swing(const Forward& f, double volts) { return f.n * volts / (f.fsw * f.magnetizing); }
inline double duty(const Forward& f, double volts, double load) {
    const double peak = reflected_peak(f, volts, load);
    return ideal_duty(f, volts) / std::sqrt(1.0 - f.leakage / f.magnetizing) + f.leakage * peak * f.fsw / f.vin -
           0.5 * f.nodeCapacitance * f.vin / (peak + 0.5 * magnetizing_swing(f, volts)) * f.fsw;
}

struct Clamp {
    double peak, rms;              // of the clamp's current, A (rms over the period)
    double aboveMean, belowMean;   // the clamp capacitor's voltage over / under its mean over the clamp interval, V
    double interval, swingTime;    // s, Vr at the primary; turn-off to the node reaching -Vr
};
// `resetVoltage`: at the primary; the dead times are the TAS's own.
inline Clamp clamp(const nlohmann::json& tas, const Forward& f, double volts, double load, double resetVoltage) {
    const double T = 1.0 / f.fsw, swing = magnetizing_swing(f, volts), reflected = reflected_peak(f, volts, load);
    const Conduction main = stimulus_conduction(tas, "Q1"), sc = stimulus_conduction(tas, "Sc");
    const double deadOff = (sc.startFraction - main.onFraction) * T, clampOff = (sc.startFraction + sc.onFraction) * T;
    Clamp c{};
    double top = 0.5 * swing;   // of the magnetizing ramp
    for (int i = 0; i < 100; ++i) {
        const double turnOff = reflected + top, fall = f.nodeCapacitance * f.vin / turnOff;
        const double z = std::sqrt(f.leakage / f.nodeCapacitance), w = 1.0 / std::sqrt(f.leakage * f.nodeCapacitance);
        if (!(z * turnOff > resetVoltage)) throw std::invalid_argument("leakage_expectation: the leakage does not swing the node to -Vr");
        const double arc = std::asin(resetVoltage / (z * turnOff));
        c.swingTime = fall + arc / w;
        // The clamp takes over when the node gets there, or when Sc closes before that.
        const double start = std::min(c.swingTime, deadOff);
        c.peak = turnOff * std::cos(std::clamp(w * (start - fall), 0.0, arc));
        c.interval = clampOff - main.onFraction * T - start;
        const double triangle = c.peak - top;
        top = 0.5 * swing - 0.5 * f.leakage * triangle * triangle / (resetVoltage * c.interval);
    }
    // The current's square and the capacitor's charge, step by step over the clamp interval.
    const int steps = 200000;
    const double h = c.interval / steps, slope = f.leakage > 0.0 ? resetVoltage / f.leakage : 0.0;
    double square = 0.0, charge = 0.0, mean = 0.0, highest = 0.0, lowest = 0.0;
    for (int i = 0; i < steps; ++i) {
        const double t = (i + 0.5) * h;
        const double current = top - swing * t / c.interval + std::max(0.0, c.peak - top - slope * t);
        square += current * current * h;
        charge += current * h;
        mean += charge / steps;
        highest = std::max(highest, charge);
        lowest = std::min(lowest, charge);
    }
    const double capacitance = value(tas, "Cc", "capacitance");
    c.rms = std::sqrt(square / T);
    c.aboveMean = (highest - mean) / capacitance;
    c.belowMean = (mean - lowest) / capacitance;
    return c;
}

}  // namespace leakage_expectation
