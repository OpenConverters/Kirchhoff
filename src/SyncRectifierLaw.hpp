#pragma once

// The synchronous-rectifier law of the CLLC / CLLLC builders (Alf 2026-12-05, Session 13 fix C).
//
// The builders model their SR controller on TI UCC24612-2 (datasheet SLUSCM5A, Rev. A, Feb 2018, pp. 6-7, 7.3.3).
// Its law, as CTAS a6c6deb states it (electrical.syncRectifier of the TAS catalogue record UCC24612-2):
//   - the SR turns ON when its body diode pulls V_DS below turnOnThreshold (VTHVGON, -240 mV typ);
//   - it stays on for at least minimumOnTime (tON(min), 540 ns typ for -2) whatever V_DS does;
//   - it turns OFF when V_DS rises through turnOffThreshold (VTHVGOFF, -9 mV typ), before its current reverses;
//   - it may turn on again only once re-armed: the off-blanking timer (tOFF_ABSMIN, minimumOffTime, 360 ns typ for -2)
//     starts after V_DS has risen above rearmThreshold (VTHARM, +0.5 V: the switch has stopped conducting).
//
// The builders sense the SR current through an in-line resistor (sensing "current"), so the controller stage is the
// CTAS behavioral two-level law, stated ON THE SENSE SIGNAL; this header maps the part's V_DS levels onto it. Each
// level is mapped through the device state it is measured in:
//   - turnOffThreshold is crossed while the SR is ON: V_DS = -i * R_DS(on), so i_off = -V_off / R_DS(on);
//   - turnOnThreshold is crossed while the SR is OFF and its body diode conducts: V_DS = -V_f(i), and the deck's body
//     diode is SAS's ideal diode, V_f(i) = Vf_ref + Vt * ln(i / I_ref) (SAS::ideal_diode_drop, the single source of
//     that model), so i_on = I_ref * exp((-V_on - Vf_ref) / Vt);
//   - rearmThreshold (V_DS > 0) is crossed while the switch blocks: its body diode is reverse biased, so the current
//     has stopped: i_arm = I_ref * exp(-Vf_ref / Vt) * (exp(-V_arm / Vt) - 1), about -1e-14 A.
// The CTAS lowering re-arms when the turn-on comparator releases (the current falls back below i_on, ~1e-10 A); the
// part re-arms at i_arm. The two differ by i_on - i_arm (~1e-10 A, ~1e-12 V on a 10 mOhm sense), far below what the
// solver resolves (vntol 1e-6 V), so the deck's re-arm instant is the part's.
// On the drain-source-like sensed signal the CTAS lowering reads (diagonal A: v(senseM, senseP) = -i * Rsense):
//   turnOnThreshold (sense) = -i_on * Rsense, turnOffThreshold (sense) = -i_off * Rsense.
//
// Every value is read from the record and resolved with PEAS::resolve_dimensional_values (nominal first); a field
// the law needs that the record does not state throws SrLawException(MissingRecordField), a value that cannot be
// realised throws SrLawException(InvalidValue). Nothing is defaulted.

#include <nlohmann/json.hpp>
#include <cmath>
#include <stdexcept>
#include <string>

#include "DimensionJson.hpp"
#include "SasConverter.hpp"   // SAS::IDEAL_DIODE_* — the body diode the deck simulates

namespace Kirchhoff {

enum class SrLawError {
    MissingRecordField,  // the SR controller record does not state a field the law needs; field() names it
    InvalidValue,        // a value cannot be realised (a non-positive resistance, a turn-off level >= 0, ...)
};

class SrLawException : public std::invalid_argument {
public:
    SrLawException(SrLawError reason, std::string field, const std::string& message)
        : std::invalid_argument(message), reason_(reason), field_(std::move(field)) {}
    SrLawError reason() const noexcept { return reason_; }
    const std::string& field() const noexcept { return field_; }
private:
    SrLawError reason_;
    std::string field_;
};

// electrical.syncRectifier of the TAS catalogue record UCC24612-2 (TAS/data/controllers.ndjson, filled 2026-12-05
// from SLUSCM5A pp. 6-7; the same block is CTAS examples/ucc24612-2-sync-rectifier.json). test_sr_law checks this copy
// against the catalogue record field by field, so the two cannot drift.
inline const char* kUcc24612_2PartNumber = "UCC24612-2";
inline nlohmann::json ucc24612_2_sync_rectifier() {
    return nlohmann::json::parse(R"({
        "turnOnThreshold": { "minimum": -0.3, "nominal": -0.24, "maximum": -0.175 },
        "turnOffThreshold": { "minimum": -0.02, "nominal": -0.009, "maximum": -0.002 },
        "rearmThreshold": { "minimum": 0.4, "nominal": 0.5, "maximum": 0.6 },
        "minimumOnTime": { "minimum": 3.5e-07, "nominal": 5.4e-07, "maximum": 6.7e-07 },
        "minimumOffTime": { "minimum": 1.6e-07, "nominal": 3.6e-07, "maximum": 5.45e-07 },
        "maximumOffBlankingTime": { "minimum": 2.65e-06, "nominal": 3.68e-06, "maximum": 4.65e-06 },
        "turnOnDelay": { "minimum": 1.2e-07, "nominal": 1.7e-07, "maximum": 2.25e-07 },
        "turnOffDelay": { "nominal": 1.6e-08, "maximum": 3.5e-08 }
    })");
}

// The current-sensed levels and timers of a part's SR law (the mapping above).
struct CurrentSensedSrLaw {
    double turnOnCurrent;    // i_on [A]
    double turnOffCurrent;   // i_off [A]
    double rearmCurrent;     // i_arm [A] (documentation and tests: the lowering re-arms on the turn-on comparator)
    double minimumOnTime;    // [s]
    double minimumOffTime;   // [s]
};

inline double sr_record_value(const nlohmann::json& syncRectifier, const char* key) {
    if (!syncRectifier.contains(key))
        throw SrLawException(SrLawError::MissingRecordField, std::string("electrical.syncRectifier.") + key,
                             std::string("SR controller record states no electrical.syncRectifier.") + key);
    return PEAS::resolve_dimensional_values(syncRectifier.at(key));
}

inline CurrentSensedSrLaw current_sensed_sr_law(const nlohmann::json& syncRectifier, double onResistance) {
    if (!(onResistance > 0.0))
        throw SrLawException(SrLawError::InvalidValue, "onResistance",
                             "SR switch R_DS(on) must be > 0 to map the turn-off level, got " + std::to_string(onResistance));
    const double vOn = sr_record_value(syncRectifier, "turnOnThreshold");
    const double vOff = sr_record_value(syncRectifier, "turnOffThreshold");
    const double vArm = sr_record_value(syncRectifier, "rearmThreshold");
    if (!(vOff < 0.0))
        throw SrLawException(SrLawError::InvalidValue, "electrical.syncRectifier.turnOffThreshold",
                             "SR turn-off V_DS must be < 0 (the SR turns off before its current reverses)");
    if (!(vOn < 0.0))
        throw SrLawException(SrLawError::InvalidValue, "electrical.syncRectifier.turnOnThreshold",
                             "SR turn-on V_DS must be < 0 (a forward-biased body diode)");
    if (!(vArm > 0.0))
        throw SrLawException(SrLawError::InvalidValue, "electrical.syncRectifier.rearmThreshold",
                             "SR re-arm V_DS must be > 0 (the switch blocks)");
    const double iRef = SAS::IDEAL_DIODE_I_REF, vfRef = SAS::IDEAL_DIODE_VF_REF, vt = SAS::IDEAL_DIODE_VT;
    CurrentSensedSrLaw law{};
    law.turnOffCurrent = -vOff / onResistance;
    law.turnOnCurrent = iRef * std::exp((-vOn - vfRef) / vt);
    law.rearmCurrent = iRef * std::exp(-vfRef / vt) * (std::exp(-vArm / vt) - 1.0);
    law.minimumOnTime = sr_record_value(syncRectifier, "minimumOnTime");
    law.minimumOffTime = sr_record_value(syncRectifier, "minimumOffTime");
    if (!(law.minimumOnTime > 0.0) || !(law.minimumOffTime > 0.0))
        throw SrLawException(SrLawError::InvalidValue, "electrical.syncRectifier.minimumOnTime/minimumOffTime",
                             "SR minimum on / off times must be > 0");
    return law;
}

// The CTAS behavioral block of a current-sensed full-bridge SR controller running `law` on a sense resistor of
// `senseResistance`, gate rails driveHigh / driveLow.
inline nlohmann::json current_sensed_sr_behavioral(const CurrentSensedSrLaw& law, double senseResistance,
                                                   double driveHigh, double driveLow) {
    if (!(senseResistance > 0.0))
        throw SrLawException(SrLawError::InvalidValue, "senseResistance",
                             "SR sense resistance must be > 0, got " + std::to_string(senseResistance));
    nlohmann::json b;
    b["controlScheme"] = "synchronousRectifier";
    b["topology"] = "fullBridge";
    b["sensing"] = "current";
    b["driveHigh"] = driveHigh;
    b["driveLow"] = driveLow;
    b["turnOnThreshold"] = -law.turnOnCurrent * senseResistance;
    b["turnOffThreshold"] = -law.turnOffCurrent * senseResistance;
    b["minimumOnTime"] = law.minimumOnTime;
    b["minimumOffTime"] = law.minimumOffTime;
    return b;
}

}  // namespace Kirchhoff
