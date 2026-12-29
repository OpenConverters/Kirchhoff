#pragma once
#include <nlohmann/json.hpp>

namespace Kirchhoff {

/**
 * The DC range behind a single-phase bridge rectifier with a bulk capacitor: what an off-line converter is designed for
 * when its input is specified in volts AC (ABT #3879).
 *
 * spec:
 *   lineVoltage     {minimum, nominal?, maximum}, V rms
 *   lineFrequency   Hz
 *   outputPower     W, efficiency (0..1]: the converter draws outputPower / efficiency, constant over the line cycle
 *   and exactly one of
 *   bulkCapacitance F
 *   busRippleRatio  the ripple allowed at the lowest line voltage, peak to valley over the peak, in (0, 1)
 *
 * returns {busVoltage: {minimum, nominal?, maximum}, bulkCapacitance, busRippleRatio}. The minimum is the valley of the
 * ripple at the lowest line voltage, the maximum the peak of the highest line voltage, the nominal halfway through the
 * ripple at the nominal line voltage. The rectifier's own drop is not subtracted.
 */
nlohmann::json design_offline_input(const nlohmann::json& spec);

}  // namespace Kirchhoff
