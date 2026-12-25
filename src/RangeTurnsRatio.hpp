#pragma once

// One turns ratio for the whole input range of a frequency-regulated resonant converter (ABT #2160 for the CLLLC, #4006
// for the LLC and CLLC). The converter is one design at every input voltage, so its ratio must let the tank regulate the
// output at all of them inside the switching band.

#include <functional>
#include <string>
#include <vector>
#include "Cllc.hpp"   // TwoSidedRegulationCheck

namespace Kirchhoff {

struct RangeTurnsRatioRequest {
    std::string who;                 // "design_llc"
    double outputVoltage;            // for the messages
    double inputVoltageMin, inputVoltageNominal, inputVoltageMax;
    double preferred;                // the ratio wanted at the nominal input
    std::string preferredMeaning;    // "unity gain at the nominal 48 V"
    bool reverse = false;            // power flows to the input side: the required gain goes with 1/N instead of N
};

// The ratio nearest request.preferred that regulates every input of the range with cfg::kClllcRatioGainMargin of gain in
// hand. `regulationAt(N, vin)` is the gain needed and the gains reached with the tank built around N.
// @throws std::invalid_argument naming the first input the preferred ratio cannot regulate when no ratio covers the range.
double range_turns_ratio(const RangeTurnsRatioRequest& request,
                         const std::function<TwoSidedRegulationCheck(double, double)>& regulationAt);

}  // namespace Kirchhoff
