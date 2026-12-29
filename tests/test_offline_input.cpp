// design_offline_input: the DC range behind a bridge rectifier and its bulk capacitor (ABT #3879).
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <string>

#include "KirchhoffApi.hpp"
#include "KirchhoffError.hpp"
#include "OfflineInput.hpp"

using json = nlohmann::json;
using Catch::Approx;
using Kirchhoff::KirchhoffErrorCode;

namespace {

json universal() {
    return {{"lineVoltage", {{"minimum", 85}, {"nominal", 230}, {"maximum", 265}}},
            {"lineFrequency", 50}, {"outputPower", 60}, {"efficiency", 0.9}, {"busRippleRatio", 0.25}};
}

// The bus stepped through three line cycles: the bridge holds it at the line or the load empties the capacitor.
struct Bus { double valley, peak; };
Bus step_bus(double lineRms, double frequency, double power, double capacitance) {
    const double dt = 1.0 / frequency / 200000;
    double squared = 2.0 * lineRms * lineRms, valley = 1e9, peak = 0.0;
    for (int i = 0; i < 600000; ++i) {
        const double line = M_SQRT2 * lineRms * std::cos(2.0 * M_PI * frequency * i * dt);
        squared = std::max(line * line, squared - 2.0 * power * dt / capacitance);
        if (i > 200000) { valley = std::min(valley, std::sqrt(squared)); peak = std::max(peak, std::sqrt(squared)); }
    }
    return {valley, peak};
}

KirchhoffErrorCode refusal(const json& spec, std::string* setting = nullptr) {
    try { Kirchhoff::design_offline_input(spec); }
    catch (const Kirchhoff::KirchhoffError& e) { if (setting) *setting = e.setting(); return e.code(); }
    return KirchhoffErrorCode::UNCLASSIFIED;
}

}  // namespace

TEST_CASE("Offline input: the bus range agrees with the bus stepped in time", "[offline-input]") {
    const json out = Kirchhoff::design_offline_input(universal());
    const double capacitance = out.at("bulkCapacitance").get<double>();
    const double power = 60 / 0.9;
    const Bus low = step_bus(85, 50, power, capacitance);
    const Bus nominal = step_bus(230, 50, power, capacitance);
    CHECK(out.at("busVoltage").at("minimum").get<double>() == Approx(low.valley).epsilon(1e-3));
    CHECK(out.at("busVoltage").at("minimum").get<double>() == Approx(0.75 * M_SQRT2 * 85).epsilon(1e-6));
    CHECK(out.at("busVoltage").at("nominal").get<double>() == Approx(0.5 * (nominal.valley + nominal.peak)).epsilon(1e-3));
    CHECK(out.at("busVoltage").at("maximum").get<double>() == Approx(M_SQRT2 * 265));
    CHECK(out.at("busRippleRatio").get<double>() == Approx(0.25).epsilon(1e-6));
    // The usual 2 to 3 uF per input watt of a universal input (onsemi AN-4137).
    CHECK(capacitance / power > 2e-6);
    CHECK(capacitance / power < 3e-6);
}

TEST_CASE("Offline input: a stated capacitor gives back the ripple it was sized for", "[offline-input]") {
    for (double ripple : {0.02, 0.1, 0.25, 0.5}) {
        json spec = universal();
        spec["busRippleRatio"] = ripple;
        const json sized = Kirchhoff::design_offline_input(spec);
        spec.erase("busRippleRatio");
        spec["bulkCapacitance"] = sized.at("bulkCapacitance");
        const json stated = Kirchhoff::design_offline_input(spec);
        CHECK(stated.at("busRippleRatio").get<double>() == Approx(ripple).epsilon(1e-6));
        const Bus bus = step_bus(85, 50, 60 / 0.9, sized.at("bulkCapacitance").get<double>());
        CHECK(stated.at("busVoltage").at("minimum").get<double>() == Approx(bus.valley).epsilon(1e-3));
    }
}

TEST_CASE("Offline input: without a nominal line voltage there is no nominal bus voltage", "[offline-input]") {
    json spec = universal();
    spec["lineVoltage"].erase("nominal");
    CHECK_FALSE(Kirchhoff::design_offline_input(spec).at("busVoltage").contains("nominal"));
}

TEST_CASE("Offline input: what it cannot use is refused by name", "[offline-input]") {
    std::string setting;
    json spec = universal();
    spec["bulkCapacitance"] = 1e-4;
    CHECK(refusal(spec) == KirchhoffErrorCode::SETTINGS_CONFLICT);
    spec.erase("bulkCapacitance"); spec.erase("busRippleRatio");
    CHECK(refusal(spec) == KirchhoffErrorCode::SETTINGS_CONFLICT);
    spec["bulkCapacitance"] = 1e-6;   // empties long before the next peak
    CHECK(refusal(spec, &setting) == KirchhoffErrorCode::SETTING_OUT_OF_RANGE);
    CHECK(setting == "bulkCapacitance");
    spec = universal(); spec["busRippleRatio"] = 1.0;
    CHECK(refusal(spec) == KirchhoffErrorCode::SETTING_OUT_OF_RANGE);
    spec = universal(); spec["efficiency"] = 90;
    CHECK(refusal(spec) == KirchhoffErrorCode::SETTING_OUT_OF_RANGE);
    spec = universal(); spec["lineVoltage"]["minimum"] = 300;
    CHECK(refusal(spec) == KirchhoffErrorCode::SETTING_OUT_OF_RANGE);
    spec = universal(); spec["lineVoltage"].erase("maximum");
    CHECK(refusal(spec, &setting) == KirchhoffErrorCode::SETTING_WRONG_TYPE);
    CHECK(setting == "maximum");
    spec = universal(); spec["ripple"] = 0.2;
    CHECK(refusal(spec, &setting) == KirchhoffErrorCode::UNKNOWN_SETTING);
    CHECK(setting == "ripple");
}

TEST_CASE("Offline input: the api returns the same range, and a refusal as its envelope", "[offline-input]") {
    CHECK(json::parse(Kirchhoff::api::design_offline_input(universal().dump())) == Kirchhoff::design_offline_input(universal()));
    CHECK(Kirchhoff::api::design_offline_input("{}").rfind("Exception: ", 0) == 0);
}
