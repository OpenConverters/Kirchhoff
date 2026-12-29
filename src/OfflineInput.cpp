#include "OfflineInput.hpp"

#include <cmath>
#include <set>
#include <string>

#include "KirchhoffError.hpp"

namespace Kirchhoff {
namespace {

using json = nlohmann::json;

[[noreturn]] void refuse(KirchhoffErrorCode code, const std::string& message, const std::string& setting) {
    throw KirchhoffError(code, "design_offline_input: " + message, setting);
}

double number(const json& from, const std::string& name) {
    if (!from.contains(name) || !from.at(name).is_number())
        refuse(KirchhoffErrorCode::SETTING_WRONG_TYPE, "'" + name + "' must be stated as a number", name);
    const double value = from.at(name).get<double>();
    if (!(value > 0) || !std::isfinite(value))
        refuse(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, "'" + name + "' must be above 0", name);
    return value;
}

/**
 * The lowest voltage of the bus over a line cycle, 0 when the capacitor cannot hold the load between two peaks.
 * After its peak the rectified line falls slowly at first and the bridge still feeds the load; the capacitor takes over
 * where the line starts to fall faster than the load empties it, and delivers constant power from there until the next
 * half cycle of the line meets it.
 */
double valley(double peak, double omega, double power, double capacitance) {
    // d(V^2)/dt: peak^2 * omega * sin(2 omega t) for the line, 2 P / C for the capacitor.
    const double ratio = 2.0 * power / (capacitance * peak * peak * omega);
    if (ratio >= 1.0) return 0.0;
    const double start = std::asin(ratio) / (2.0 * omega);
    const double startSquared = std::pow(peak * std::cos(omega * start), 2);
    const auto capacitorSquared = [&](double t) { return startSquared - 2.0 * power * (t - start) / capacitance; };
    const auto lineSquared = [&](double t) { return std::pow(peak * std::cos(omega * t), 2); };
    // The line rises again between its zero (a quarter of its period after the peak) and its next peak.
    double low = M_PI / (2.0 * omega);
    double high = M_PI / omega;
    if (capacitorSquared(low) <= 0.0) return 0.0;
    for (int i = 0; i < 100; ++i) {
        const double middle = 0.5 * (low + high);
        (capacitorSquared(middle) > lineSquared(middle) ? low : high) = middle;
    }
    return std::sqrt(lineSquared(high));
}

}  // namespace

json design_offline_input(const json& spec) {
    static const std::set<std::string> read = {"lineVoltage",     "lineFrequency",  "outputPower", "efficiency",
                                               "bulkCapacitance", "busRippleRatio"};
    if (!spec.is_object()) refuse(KirchhoffErrorCode::SETTING_WRONG_TYPE, "the spec must be an object", "spec");
    for (const auto& [name, value] : spec.items())
        if (!read.count(name)) refuse(KirchhoffErrorCode::UNKNOWN_SETTING, "'" + name + "' is not read", name);
    if (!spec.contains("lineVoltage") || !spec.at("lineVoltage").is_object())
        refuse(KirchhoffErrorCode::SETTING_WRONG_TYPE, "'lineVoltage' must be stated as {minimum, nominal, maximum}", "lineVoltage");
    const json& line = spec.at("lineVoltage");
    const double lowest = number(line, "minimum");
    const double highest = number(line, "maximum");
    const bool hasNominal = line.contains("nominal") && !line.at("nominal").is_null();
    const double nominal = hasNominal ? number(line, "nominal") : 0.0;
    if (lowest > highest || (hasNominal && (nominal < lowest || nominal > highest)))
        refuse(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, "'lineVoltage' must be in the order minimum, nominal, maximum", "lineVoltage");
    const double omega = 2.0 * M_PI * number(spec, "lineFrequency");
    const double efficiency = number(spec, "efficiency");
    if (efficiency > 1.0) refuse(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, "'efficiency' must be at most 1", "efficiency");
    const double power = number(spec, "outputPower") / efficiency;

    const bool hasCapacitance = spec.contains("bulkCapacitance") && !spec.at("bulkCapacitance").is_null();
    const bool hasRipple = spec.contains("busRippleRatio") && !spec.at("busRippleRatio").is_null();
    if (hasCapacitance == hasRipple)
        refuse(KirchhoffErrorCode::SETTINGS_CONFLICT, "state either 'bulkCapacitance' or 'busRippleRatio'", "bulkCapacitance");

    const double lowestPeak = M_SQRT2 * lowest;
    double capacitance = 0.0;
    if (hasCapacitance) {
        capacitance = number(spec, "bulkCapacitance");
    }
    else {
        const double ripple = number(spec, "busRippleRatio");
        if (ripple >= 1.0) refuse(KirchhoffErrorCode::SETTING_OUT_OF_RANGE, "'busRippleRatio' must be below 1", "busRippleRatio");
        // The valley rises with the capacitor. The upper end holds the load for the whole half cycle, longer than it has to.
        const double wanted = (1.0 - ripple) * lowestPeak;
        double low = 0.0;
        double high = 2.0 * power * (M_PI / omega) / (lowestPeak * lowestPeak - wanted * wanted);
        for (int i = 0; i < 100; ++i) {
            const double middle = 0.5 * (low + high);
            (valley(lowestPeak, omega, power, middle) < wanted ? low : high) = middle;
        }
        capacitance = high;
    }
    const double lowestValley = valley(lowestPeak, omega, power, capacitance);
    if (!(lowestValley > 0.0))
        refuse(KirchhoffErrorCode::SETTING_OUT_OF_RANGE,
               "a bulk capacitor of " + std::to_string(capacitance * 1e6) + " uF cannot hold " + std::to_string(power) +
                   " W between two peaks of the lowest line voltage", "bulkCapacitance");

    json bus = {{"minimum", lowestValley}, {"maximum", M_SQRT2 * highest}};
    if (hasNominal) {
        const double peak = M_SQRT2 * nominal;
        bus["nominal"] = 0.5 * (peak + valley(peak, omega, power, capacitance));
    }
    return {{"busVoltage", bus}, {"bulkCapacitance", capacitance}, {"busRippleRatio", 1.0 - lowestValley / lowestPeak}};
}

}  // namespace Kirchhoff
