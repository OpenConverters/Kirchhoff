#pragma once

// The capacitance a switching node has from the parts on it. Until a part is chosen it is that of a typical one: the charge
// the output capacitance of a switch takes follows from its voltage rating and on-resistance, a rectifier's from its voltage
// and current ratings. Medians of the TAS catalogue, 2026-12-30:
//   Qoss·R_DS(on) of n-channel MOSFETs that state both, silicon up to 250 V, silicon carbide above (650 V gallium nitride:
//   4.3 ohm·nC, silicon superjunction: 17.7). SiC of 1200 V and 1700 V rarely states Qoss: 2·Coss·V at Coss's test voltage.
//   Zero-bias junction capacitance per ampere of Schottky diodes, silicon up to 200 V, silicon carbide above.
// Half of the parts lie within about 0.7 to 1.5 times these values. config.nodeSnubberCap states the capacitance instead.
#include "KirchhoffConfig.hpp"

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace Kirchhoff::node {

// Straight lines between the points on logarithmic axes; the first and last line go on beyond them.
template <size_t N>
double typical(const std::array<std::pair<double, double>, N>& points, double rating) {
    size_t i = 0;
    while (i + 2 < N && rating > points[i + 1].first) ++i;
    const auto [v0, y0] = points[i];
    const auto [v1, y1] = points[i + 1];
    return y0 * std::pow(y1 / y0, std::log(rating / v0) / std::log(v1 / v0));
}

// [C] that the output capacitance of a switch rated `ratedVoltage` [V] with `onResistance` [ohm] takes.
inline double switch_charge(double ratedVoltage, double onResistance) {
    if (!(ratedVoltage > 0.0) || !(onResistance > 0.0) || !std::isfinite(ratedVoltage) || !std::isfinite(onResistance))
        throw std::invalid_argument("node::switch_charge: a switch needs a voltage rating and an on-resistance above 0, got " +
                                    std::to_string(ratedVoltage) + " V, " + std::to_string(onResistance) + " ohm");
    static constexpr std::array<std::pair<double, double>, 14> kChargeResistance{{   // [V], [ohm·nC]
        {25, 0.040}, {30, 0.063}, {40, 0.073}, {60, 0.143}, {80, 0.244}, {100, 0.382}, {150, 0.880}, {200, 1.66}, {250, 2.70},
        {400, 1.92}, {650, 2.66}, {750, 2.75}, {1200, 6.00}, {1700, 17.5}}};
    return typical(kChargeResistance, ratedVoltage) * 1e-9 / onResistance;
}

// [C] that the junction of a rectifier rated `ratedVoltage` [V], `ratedCurrent` [A] takes up to `voltage` [V]: an abrupt
// junction, C = C0 / sqrt(1 + v / 0.7 V).
inline double rectifier_charge(double ratedVoltage, double ratedCurrent, double voltage) {
    if (!(ratedVoltage > 0.0) || !(ratedCurrent > 0.0) || !(voltage > 0.0))
        throw std::invalid_argument("node::rectifier_charge: a rectifier needs ratings and a voltage above 0, got " +
                                    std::to_string(ratedVoltage) + " V, " + std::to_string(ratedCurrent) + " A, " + std::to_string(voltage) + " V");
    static constexpr std::array<std::pair<double, double>, 9> kZeroBias{{            // [V], [pF/A]
        {20, 201}, {30, 201}, {40, 171}, {60, 187}, {100, 138}, {150, 121}, {200, 52}, {650, 111}, {1200, 123}}};
    constexpr double kBuiltIn = 0.7;
    return typical(kZeroBias, ratedVoltage) * 1e-12 * ratedCurrent * 2.0 * kBuiltIn * (std::sqrt(1.0 + voltage / kBuiltIn) - 1.0);
}

// [F] of a node whose parts take `charge` [C] in all over its swing [V], or the one config.nodeSnubberCap states.
inline double capacitance(const nlohmann::json& config, double charge, double swing) {
    if (cfg::has(config, "nodeSnubberCap")) {
        const double stated = cfg::get(config, "nodeSnubberCap", 0.0);
        if (!(stated > 0.0) || !std::isfinite(stated))
            throw std::invalid_argument("config.nodeSnubberCap must be a positive, finite capacitance in F, got " + std::to_string(stated));
        return stated;
    }
    if (!(charge > 0.0) || !(swing > 0.0))
        throw std::invalid_argument("node::capacitance: the node needs a charge and a swing above 0, got " + std::to_string(charge) +
                                    " C, " + std::to_string(swing) + " V");
    return charge / swing;
}

}  // namespace Kirchhoff::node
