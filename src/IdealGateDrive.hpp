#pragma once

// The gate drive Kirchhoff's own topology builders state on every pwm stimulus they write.
//
// A TAS pwmWaveform states its two drive levels and the node they are measured from (onLevel, offLevel,
// reference are schema-required; nothing is implied). The builders drive their ideal power switches, whose
// model is Ron/Vth only, with a 0 V -> 5 V pulse from ground: the levels every builder-made deck has been
// simulated with. This writes those levels explicitly; it is a design choice of the builders' simulation,
// not a fact about any part.

#include <nlohmann/json.hpp>

namespace Kirchhoff {

inline constexpr double kIdealGateOnLevel = 5.0;    // V, from ground, while the switch is commanded on
inline constexpr double kIdealGateOffLevel = 0.0;   // V, from ground, for the rest of the period

inline void set_ideal_gate_drive(nlohmann::json& waveform) {
    waveform["onLevel"] = kIdealGateOnLevel;
    waveform["offLevel"] = kIdealGateOffLevel;
    waveform["reference"] = nlohmann::json{{"kind", "ground"}};
}

} // namespace Kirchhoff
