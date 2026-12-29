#pragma once

// The transformer leakage a converter accepts (ABT #4227). In a hard-switched one, when a switch turns on, its winding voltage
// first has to bring the primary current through the leakage from zero to the reflected load current; until then the
// rectifier freewheels and the output gets nothing. The largest leakage is the one whose ramps to the mean load current
// take config.commutationDutyLoss (2 %) of the period at the lowest input voltage. It is the transformer's leakage
// requirement (a maximum) and the coupling its deck runs at, k = sqrt(1 - Lleak/Lm). The switch stays on longer by what
// the two cost: the ramp, and the open-circuit ratio k/n instead of 1/n.

#include "KirchhoffConfig.hpp"
#include "KirchhoffError.hpp"
#include <cmath>
#include <map>
#include <stdexcept>
#include <optional>
#include <string>
#include <vector>

namespace Kirchhoff::commutation {

// Leakage seen at the primary, H. `windingVoltage`: across the primary at the lowest input; `reflectedCurrent`: the
// load current at the primary; `turnOns`: how many times per period the primary takes it up. config.leakageInductance
// states it instead (a chosen transformer's own).
inline double largest_leakage(const nlohmann::json& config, double windingVoltage, double reflectedCurrent, int turnOns,
                              double switchingFrequency, const std::string& who) {
    const double leakage = cfg::has(config, "leakageInductance")
        ? cfg::get(config, "leakageInductance", 0.0)
        : cfg::commutation_duty_loss(config) * windingVoltage / (turnOns * reflectedCurrent * switchingFrequency);
    if (!(leakage > 0.0) || !std::isfinite(leakage))
        throw KirchhoffError(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, who + "the transformer's leakage inductance must be above 0 H, got " +
                             std::to_string(leakage), std::string("leakageInductance"));
    return leakage;
}

inline double coupling(double leakage, double magnetizingInductance, const std::string& who) {
    if (!(leakage < magnetizingInductance))
        throw KirchhoffError(KirchhoffErrorCode::LEAKAGE_INFEASIBLE, who + "the transformer's leakage inductance (" + std::to_string(leakage * 1e6) +
                                    " uH) is not below its magnetizing inductance (" +
                                    std::to_string(magnetizingInductance * 1e6) + " uH)",
                             std::map<std::string, double>{{"leakageInductance", leakage}, {"leakageLimit", magnetizingInductance}});
    return std::sqrt(1.0 - leakage / magnetizingInductance);
}

// The part of the period the switch spends taking a current through the leakage.
inline double lost_duty(double leakage, double windingVoltage, double primaryCurrent, double switchingFrequency) {
    return leakage * primaryCurrent * switchingFrequency / windingVoltage;
}

// What the main output's winding takes up through the leakage in one on-time, A at the primary: from the current it
// already freewheels with to the output inductor's valley (`toValley`, while the output gets nothing) and to its peak
// (`toPeak`, what the output loses in all).
struct Swing { double toValley, toPeak; };
// `load`: the output's mean current; `ripple`: its inductor's, peak to peak; `freewheeling`: the winding's own current
// when the switch turns on (0 behind a series rectifier; a centre tap's halves share the inductor's valley).
inline Swing winding_swing(double load, double ripple, double freewheeling, double turnsRatio) {
    return {(load - 0.5 * ripple - freewheeling) / turnsRatio, (load + 0.5 * ripple - freewheeling) / turnsRatio};
}
// The same for the forward family's main output; `volts` includes its rectifier's drop, `pulses` is 2 for the push-pull.
inline Swing forward_swing(double load, double reflectedLoad, double volts, double turnsRatio, double inputVoltage,
                           double outputInductance, double magnetizingInductance, double switchingFrequency, int pulses) {
    const double duty = turnsRatio * volts / (pulses * inputVoltage);
    const double ripple = volts * (1.0 / pulses - duty) / (switchingFrequency * outputInductance);
    const double magnetizingHalf = 0.5 * inputVoltage * duty / (switchingFrequency * magnetizingInductance);
    if (pulses == 2)
        return winding_swing(load, ripple, 0.5 * (load - 0.5 * ripple + turnsRatio * magnetizingHalf), turnsRatio);
    if (reflectedLoad * (1.0 - 0.5 * ripple / load) < magnetizingHalf)   // the solvers' discontinuous conduction
        return {0.0, ripple / turnsRatio};
    return winding_swing(load, ripple, 0.0, turnsRatio);
}

// The duty a switch is driven at, for the duty the output has to see.
inline double driven_duty(double dutyCycle, double coupling, double lostDuty) { return dutyCycle / coupling + lostDuty; }

// The turns ratio whose driven duty is `limit`, from `start`, the one without leakage. Both callables take a ratio, at
// the lowest input voltage.
template <class Driven, class Effective>
double ratio_for_duty(double start, double limit, Driven driven, Effective effective, const std::string& who) {
    double n = start;
    for (int i = 0; i < 200; ++i) {
        // Halfway to the new estimate: near the largest leakage the coupling allows, the full step overshoots.
        const double next = n * (1.0 - 0.5 * (driven(n) - limit) / effective(n));
        if (!(next > 0.0) || !std::isfinite(next))
            throw std::invalid_argument(who + "the leakage's current ramp leaves no duty for the output at the lowest input voltage");
        if (std::fabs(next - n) <= 1e-12 * n) return next;
        n = next;
    }
    throw std::runtime_error(who + "the turns ratio did not settle around the transformer's leakage");
}

// One output of the forward family. Every rail sees the same volt-seconds, so its ratio is the main one times
// main.voltage/voltage unless the spec pins it. `voltage` includes the rectifier's drop.
struct ForwardRail { double voltage, current; std::optional<double> pinnedRatio; };

inline double forward_reflected_current(const std::vector<ForwardRail>& rails, double mainRatio) {
    double sum = 0.0;
    for (size_t i = 0; i < rails.size(); ++i)
        sum += rails[i].current / (i == 0 ? mainRatio : rails[i].pinnedRatio.value_or(mainRatio * rails[0].voltage / rails[i].voltage));
    return sum;
}

// The forward family's main turns ratio: the one whose driven duty at the lowest input is `limit`. `magnetizing` gives
// the magnetizing inductance the design uses at a ratio, `filter` the main output inductor; `pulses` is 2 for the
// push-pull, whose switches share a period.
template <class Magnetizing, class Filter>
double forward_ratio(const nlohmann::json& config, const std::vector<ForwardRail>& rails, double lowestInput, double limit,
                     double switchingFrequency, Magnetizing magnetizing, Filter filter, const std::string& who, int pulses = 1) {
    const double volts = rails.at(0).voltage;
    auto effective = [&](double n) { return n * volts / (pulses * lowestInput); };
    auto driven = [&](double n) {
        const double current = forward_reflected_current(rails, n);
        const double leakage = largest_leakage(config, lowestInput, current, pulses, switchingFrequency, who);
        const Swing swing = forward_swing(rails[0].current, current, volts, n, lowestInput, filter(n), magnetizing(n),
                                          switchingFrequency, pulses);
        return driven_duty(effective(n), coupling(leakage, magnetizing(n), who),
                           lost_duty(leakage, lowestInput, swing.toPeak, switchingFrequency)); };
    return ratio_for_duty(limit * pulses * lowestInput / volts, limit, driven, effective, who);
}

// Load current of a finished design's outputs at the primary (a delivered rail's own current when the duty is pinned).
template <class Design>
double reflected_current(const Design& d) {
    double sum = 0.0;
    for (const auto& leg : d.outputs) sum += leg.power / leg.voltage / leg.turnsRatio;
    return sum;
}

// What a finished forward-family design's switch loses to the leakage at its operating point.
template <class Design>
double forward_lost_duty(const Design& d, int pulses) {
    const auto& main = d.outputs.at(0);
    const Swing swing = forward_swing(main.power / main.voltage, reflected_current(d), main.voltage + main.diodeDrop,
                                      main.turnsRatio, d.inputVoltage, main.outputInductance, d.magnetizingInductance,
                                      d.switchingFrequency, pulses);
    return lost_duty(d.leakageInductance, d.inputVoltage, swing.toPeak, d.switchingFrequency);
}

// A forward-family design's leakage and driven duty, once its ratios and magnetizing inductance are known. `gained`:
// the duty the output still gets after the switch turns off (the active clamp's switching node takes time to swing).
struct NothingGained { template <class Design> double operator()(const Design&) const { return 0.0; } };
template <class Design, class Gained = NothingGained>
void finish_forward(Design& d, const std::string& who, int pulses = 1, Gained gained = {}) {
    const double current = reflected_current(d);
    d.leakageInductance = largest_leakage(d.config, d.inputVoltageMin, current, pulses, d.switchingFrequency, who);
    d.drivenDutyCycle = driven_duty(d.dutyCycle, coupling(d.leakageInductance, d.magnetizingInductance, who),
                                    forward_lost_duty(d, pulses)) - gained(d);
}

// A forced duty (config.forcedDutyCycle) is the one the switch is driven at: the outputs see less of it, by what the
// leakage costs at the current they then deliver. `pin(design, duty)` sets the outputs for the duty they see; the first
// pass runs at the forced duty itself, so its limits apply to that. Each pass keeps about the lost duty's share of the error.
template <class Design, class Pin, class Gained = NothingGained>
void pin_forward_drive(Design& d, double driven, Pin pin, const std::string& who, int pulses = 1, Gained gained = {}) {
    const Design asked = d;
    const double k = coupling(d.leakageInductance, d.magnetizingInductance, who);
    double seen = driven;
    for (int i = 0; i < 100; ++i) {
        d = asked;
        pin(d, seen);
        const double next = k * (driven + gained(d) - forward_lost_duty(d, pulses));
        if (std::fabs(next - seen) <= 1e-12) { d.drivenDutyCycle = driven; return; }
        seen = next;
    }
    throw std::runtime_error(who + "the forced duty cycle did not settle around the transformer's leakage");
}

// The transformer of a series-resonant tank (LLC, SRC). Its leakage is part of the resonant inductance, so it may be as
// large as that; the separate inductor is what it leaves. Until the transformer is chosen its leakage is the one of
// config.transformerCoupling; config.leakageInductance states a chosen transformer's own.
struct ResonantTransformer { double coupling, leakage, separateInductance; };
inline ResonantTransformer resonant_transformer(const nlohmann::json& config, double magnetizingInductance,
                                                double resonantInductance, double defaultCoupling, const std::string& who) {
    ResonantTransformer t{};
    if (cfg::has(config, "leakageInductance")) {
        if (cfg::has(config, "transformerCoupling"))
            throw KirchhoffError(KirchhoffErrorCode::SETTINGS_CONFLICT, who + "leakageInductance and transformerCoupling both state the "
                                 "transformer's leakage; give one", std::string("transformerCoupling"));
        t.leakage = cfg::get(config, "leakageInductance", 0.0);
        t.coupling = coupling(t.leakage, magnetizingInductance, who);
    } else {
        t.coupling = cfg::get(config, "transformerCoupling", defaultCoupling);
        if (!(t.coupling > 0.0) || !(t.coupling <= 1.0))
            throw KirchhoffError(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, who + "transformerCoupling must be in (0, 1]",
                                 std::string("transformerCoupling"));
        t.leakage = (1.0 - t.coupling * t.coupling) * magnetizingInductance;
    }
    t.separateInductance = resonantInductance - t.leakage;
    if (!(t.separateInductance > 0.0))
        throw KirchhoffError(KirchhoffErrorCode::LEAKAGE_INFEASIBLE, who + "the transformer's leakage (" + std::to_string(t.leakage * 1e6) +
                                    " uH) reaches the resonant inductance (" + std::to_string(resonantInductance * 1e6) +
                                    " uH) and leaves nothing for the separate inductor",
                             std::map<std::string, double>{{"leakageInductance", t.leakage}, {"leakageLimit", resonantInductance}});
    return t;
}

} // namespace Kirchhoff::commutation
