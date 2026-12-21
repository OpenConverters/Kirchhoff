#pragma once

// The timing of a builder's pwm gate drive with a stated dead time (TAS pwmWaveform.deadTime, Shannon WP0 B6).
//
// TAS reads a pwm drive as a COMMANDED interval [phase/360, phase/360 + dutyCycle) of the period whose turn-on edge
// is delayed by deadTime: the switch conducts over [phase/360 + deadTime*f, phase/360 + dutyCycle). The builders
// work in what the switch conducts: onFraction of the period starting at onStartDeg, after a dead time of
// deadFraction of the period before its turn-on. set_pwm_timing writes that as the commanded interval:
//   dutyCycle = onFraction + deadFraction, phase = onStartDeg - deadFraction*360 (taken into [0, 360)),
//   deadTime = deadFraction / f.
// So a complementary pair (main on [0, D), complement on [D + dt, 1 - dt)) becomes two exact complements, the main
// commanded over [-dt, D) and the complement over [D, 1 - dt), each with deadTime dt/f, and the assembler emits the
// same gate edges as before the move (TasAssembler pwm_card).

#include "KirchhoffError.hpp"
#include <cmath>
#include <nlohmann/json.hpp>
#include <string>

namespace Kirchhoff::drive_timing {

struct PwmTiming {
    double dutyCycle;   // commanded fraction of the period, in (0, 1)
    double phase;       // degrees, in [0, 360)
    double deadTime;    // s
};

// Refuses (KirchhoffErrorCode::DEAD_TIME_INFEASIBLE) before anything is written, so no waveform ever holds a duty
// outside 0..1.
inline PwmTiming pwm_timing(double onFraction, double onStartDeg, double deadFraction, double frequency) {
    if (!(frequency > 0.0)) throw std::logic_error("pwm_timing: the frequency must be > 0");
    if (!(deadFraction >= 0.0) || !(onFraction > 0.0) || !(onFraction + deadFraction < 1.0))
        throw KirchhoffError(KirchhoffErrorCode::DEAD_TIME_INFEASIBLE,
                             "Dead Time: a switch would conduct " + std::to_string(onFraction) +
                                 " of the period after a dead time of " + std::to_string(deadFraction) +
                                 " of it; a dead time must be at least 0 and leave an on-time shorter than the "
                                 "period. Change the Dead Time or the Duty Cycle.",
                             {{"onFraction", onFraction}, {"deadFraction", deadFraction},
                              {"switchingFrequency", frequency}});
    double phase = std::fmod(onStartDeg - deadFraction * 360.0, 360.0);
    if (phase < 0.0) phase += 360.0;
    return {onFraction + deadFraction, phase, deadFraction / frequency};
}

// Writes the three timing fields of a pwm waveform (its type, frequency, levels and reference are the caller's).
inline void set_pwm_timing(nlohmann::json& waveform, double onFraction, double onStartDeg, double deadFraction,
                           double frequency) {
    const PwmTiming t = pwm_timing(onFraction, onStartDeg, deadFraction, frequency);
    waveform["dutyCycle"] = t.dutyCycle;
    waveform["phase"] = t.phase;
    waveform["deadTime"] = t.deadTime;
}

}  // namespace Kirchhoff::drive_timing
