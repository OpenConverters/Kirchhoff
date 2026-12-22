#pragma once

// What a pwm stimulus makes its switch conduct, read the way TasAssembler pwm_card lowers it into the deck.
//
// A TAS pwmWaveform is a COMMANDED interval [phase/360, phase/360 + dutyCycle) of the period whose turn-on edge is
// delayed by deadTime (Shannon WP0 B6, DriveTiming.hpp): the switch conducts onFraction = dutyCycle - deadTime*f of
// the period, starting at startFraction = (phase/360 + deadTime*f) mod 1. An absent deadTime or phase states none,
// the schema's reading and pwm_card's. Tests that check what a switch conducts (a pinned duty, a dead time between
// two switches, the edge at which to sample the deck) read it here, not from dutyCycle/phase.

#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

struct Conduction {
    double onFraction;      // of the period
    double startFraction;   // of the period, in [0, 1)
};

inline Conduction conduction(const nlohmann::json& waveform) {
    if (waveform.at("type") != "pwm") throw std::invalid_argument("conduction: not a pwm waveform");
    const double f = waveform.at("frequency").get<double>();
    const double dead = waveform.contains("deadTime") ? waveform.at("deadTime").get<double>() * f : 0.0;
    const double phase = waveform.contains("phase") ? waveform.at("phase").get<double>() / 360.0 : 0.0;
    double start = std::fmod(phase + dead, 1.0);
    if (start < 0.0) start += 1.0;
    if (1.0 - start <= 1e-12) start = 0.0;   // pwm_card: a sum that is 1 up to rounding is the period boundary
    return {waveform.at("dutyCycle").get<double>() - dead, start};
}

// The conduction of `component`'s stimulus in a TAS document's simulation.stimulus.
inline Conduction stimulus_conduction(const nlohmann::json& tas, const std::string& component) {
    for (const auto& st : tas.at("simulation").at("stimulus"))
        if (st.at("component") == component) return conduction(st.at("waveform"));
    throw std::invalid_argument("stimulus_conduction: no stimulus for " + component);
}
