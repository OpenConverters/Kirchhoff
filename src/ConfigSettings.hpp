#pragma once

// The names tasInputs["config"] may carry, and which of them a design read (ABT #3971).
//
// A name that is not in kSettings, or a value of the wrong type, is refused where a design takes its config in
// (cfg::object_of). A known name the chosen converter never reads is not refused: it is reported (SettingReads), so a
// caller that sends one ripple figure under two names still gets its design, and is told which one had no effect.
//
// Every read of a setting goes through find() below. It records the name and throws std::logic_error for a name that is
// not listed, so the list cannot fall behind the code; tests/test_config_settings.cpp also scans the sources for reads
// that bypass it.

#include "KirchhoffError.hpp"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {
namespace cfg {

using nlohmann::json;

enum class SettingKind {
    NUMBER,
    TEXT,
    FLAG,                // a JSON boolean
    CHECKED_BY_READER,   // a list, an object, or a value whose reader has its own message for a malformed one
};

struct Setting {
    const char* name;
    SettingKind kind;
    bool assembledDeckOnly = false;   // read when a real deck is written, not by a design: never reported as unread
};

inline constexpr Setting kSettings[] = {
    {"balanceModulation", SettingKind::NUMBER},
    {"biasLossFrac", SettingKind::NUMBER},
    {"biasRes", SettingKind::NUMBER},
    {"bidirectional", SettingKind::FLAG},
    {"boostDutyTarget", SettingKind::NUMBER},
    {"bridgeFactor", SettingKind::NUMBER},
    {"bridgeTurnsScale", SettingKind::NUMBER},
    {"bridgeType", SettingKind::TEXT},
    {"bridgeTypePrimary", SettingKind::TEXT},
    {"bridgeTypeSecondary", SettingKind::TEXT},
    {"busCapacitance", SettingKind::CHECKED_BY_READER},
    {"busSplitCap", SettingKind::NUMBER},
    {"capacitanceRatio", SettingKind::NUMBER},
    {"cdOutputFactor", SettingKind::NUMBER},
    {"clampCapacitance", SettingKind::CHECKED_BY_READER},
    {"clampCapacitorRipple", SettingKind::NUMBER},
    {"clampLossFraction", SettingKind::NUMBER},
    {"clampOvershoot", SettingKind::NUMBER},
    {"clampSide", SettingKind::TEXT},
    {"clampVoltageRatio", SettingKind::NUMBER},
    {"commandedDuty", SettingKind::NUMBER},
    {"commonModeBleed", SettingKind::NUMBER},
    {"commutationDutyLoss", SettingKind::NUMBER},
    {"controlMode", SettingKind::TEXT},
    {"controlStrategy", SettingKind::TEXT},
    {"coupledInductor", SettingKind::FLAG},
    {"couplingCapRipple", SettingKind::NUMBER},
    {"couplingCapacitance", SettingKind::CHECKED_BY_READER},
    {"couplingCapacitanceSecondary", SettingKind::NUMBER},
    {"couplingCoefficient", SettingKind::NUMBER},
    {"couplingCoefficientInput", SettingKind::NUMBER},
    {"couplingCoefficientMain", SettingKind::NUMBER},
    {"currentRippleFraction", SettingKind::NUMBER},
    {"dabInnerPhaseShift1Deg", SettingKind::NUMBER},
    {"dabInnerPhaseShift2Deg", SettingKind::NUMBER},
    {"dabModulationType", SettingKind::TEXT},
    {"dabPhaseShiftDeg", SettingKind::NUMBER},
    {"dcBlockingCapacitance", SettingKind::NUMBER},
    {"deadTime", SettingKind::NUMBER},
    {"deadTimeFraction", SettingKind::NUMBER},
    {"diodeSnubberCap", SettingKind::NUMBER},
    {"diodeVoltageDrop", SettingKind::CHECKED_BY_READER},
    {"driveAtSwitchingFrequency", SettingKind::FLAG},
    {"esrRippleFraction", SettingKind::NUMBER},
    {"flyingCapacitorRipple", SettingKind::NUMBER},
    {"forcedDeadTime", SettingKind::CHECKED_BY_READER},
    {"forcedDutyCycle", SettingKind::CHECKED_BY_READER},
    {"fsbbSplitRatio", SettingKind::NUMBER},
    {"fsbbTransitionBand", SettingKind::NUMBER},
    {"gainHeadroom", SettingKind::NUMBER},
    {"holdUpTime", SettingKind::CHECKED_BY_READER},
    {"iDerateDiode", SettingKind::NUMBER},
    {"inductanceL2", SettingKind::CHECKED_BY_READER},
    {"inductanceRatio", SettingKind::NUMBER},
    {"inductorRippleRatio", SettingKind::NUMBER},
    {"inputCapacitance", SettingKind::CHECKED_BY_READER},
    {"inputInductance", SettingKind::CHECKED_BY_READER},
    {"inputRippleFraction", SettingKind::NUMBER},
    {"inputVoltageStepRange", SettingKind::NUMBER},
    {"insulationAltitude", SettingKind::NUMBER},
    {"insulationCti", SettingKind::TEXT},
    {"insulationOvervoltageCategory", SettingKind::TEXT},
    {"insulationPollutionDegree", SettingKind::TEXT},
    {"insulationStandards", SettingKind::CHECKED_BY_READER},
    {"insulationType", SettingKind::TEXT},
    {"integratedResonantInductor", SettingKind::FLAG},
    {"integratedResonantInductor1", SettingKind::FLAG},
    {"integratedResonantInductor2", SettingKind::FLAG},
    {"integratedResonantInductors", SettingKind::FLAG},
    {"isolated", SettingKind::FLAG},
    {"l1RippleRatio", SettingKind::NUMBER},
    {"l2RippleRatio", SettingKind::NUMBER},
    {"leakDampC", SettingKind::NUMBER},
    {"leakDampR", SettingKind::NUMBER},
    {"leakageInductance", SettingKind::NUMBER},
    {"leakageRatio", SettingKind::NUMBER},
    {"levels", SettingKind::CHECKED_BY_READER},
    {"loopBreakerFrac", SettingKind::NUMBER},
    {"loopBreakerRes", SettingKind::NUMBER},
    {"magnetizingCurrentFraction", SettingKind::NUMBER},
    {"magnetizingRippleRatio", SettingKind::NUMBER},
    {"maxDutyCycle", SettingKind::NUMBER},
    {"maxSwitchingFrequency", SettingKind::NUMBER},
    {"maximumDrainSourceVoltage", SettingKind::NUMBER},
    {"maximumDutyCycle", SettingKind::NUMBER},
    {"maximumPhaseShift", SettingKind::NUMBER},
    {"maximumSwitchCurrent", SettingKind::NUMBER},
    {"minSwitchingFrequency", SettingKind::NUMBER},
    {"minimumHoldUpVoltage", SettingKind::CHECKED_BY_READER},
    {"minimumSwitchingFrequency", SettingKind::CHECKED_BY_READER},
    {"mode", SettingKind::TEXT},
    {"nodeShuntRes", SettingKind::NUMBER, true},
    {"nodeSnubberCap", SettingKind::NUMBER},
    {"numberOfChannels", SettingKind::NUMBER},
    {"numberOfPhases", SettingKind::NUMBER},
    {"operatingDutyCycle", SettingKind::NUMBER},
    {"outerTrim", SettingKind::NUMBER},
    {"outputCapRipple", SettingKind::NUMBER},
    {"outputCapacitance", SettingKind::CHECKED_BY_READER},
    {"outputDividerGain", SettingKind::NUMBER},
    {"outputInductance", SettingKind::CHECKED_BY_READER},
    {"outputRippleFraction", SettingKind::NUMBER},
    {"outputVoltageRipple", SettingKind::NUMBER},
    {"outputVoltageRippleRatio", SettingKind::NUMBER},
    {"parallelCapacitorSide", SettingKind::TEXT},
    {"perSecondaryLeakage", SettingKind::CHECKED_BY_READER},
    {"phaseCount", SettingKind::NUMBER},
    {"phaseShiftDegrees", SettingKind::NUMBER},
    {"powerFactor", SettingKind::NUMBER},
    {"powerFlowDirection", SettingKind::TEXT},
    {"primaryResonantCapacitance", SettingKind::NUMBER},
    {"primaryResonantFrequency", SettingKind::NUMBER},
    {"primarySeriesInductance", SettingKind::NUMBER},
    {"qualityFactor", SettingKind::NUMBER},
    {"rdsOnLossFraction", SettingKind::NUMBER},
    {"rectifier", SettingKind::TEXT},
    {"rectifierDiode", SettingKind::CHECKED_BY_READER},
    {"rectifierJunctionCapacitance", SettingKind::CHECKED_BY_READER},
    {"rectifierLegCap", SettingKind::NUMBER},
    {"rectifierNodeCap", SettingKind::NUMBER},
    {"rectifierSnubberCap", SettingKind::NUMBER},
    {"rectifierType", SettingKind::TEXT},
    {"resonanceRatio", SettingKind::NUMBER},
    {"resonantBandMax", SettingKind::NUMBER},
    {"resonantBandMin", SettingKind::NUMBER},
    {"resonantCapacitance", SettingKind::NUMBER},
    {"resonantCapacitorRatio", SettingKind::NUMBER},
    {"resonantFrequency", SettingKind::NUMBER},
    {"resonantInductorRatio", SettingKind::NUMBER},
    {"rippleRatio", SettingKind::NUMBER},
    {"samplingStrategy", SettingKind::TEXT},
    {"secondaryNodeCap", SettingKind::NUMBER},
    {"senseResistance", SettingKind::NUMBER},
    {"seriesInductance", SettingKind::NUMBER},
    {"snubberCap", SettingKind::CHECKED_BY_READER},
    {"snubberEnergyFrac", SettingKind::NUMBER},
    {"snubberRes", SettingKind::NUMBER},
    {"splitCapacitance", SettingKind::CHECKED_BY_READER},
    {"splitCapacitorRipple", SettingKind::NUMBER},
    {"srPhaseSwap", SettingKind::FLAG},
    {"switchDutyFraction", SettingKind::NUMBER},
    {"switchType", SettingKind::TEXT},
    {"symmetricDesign", SettingKind::FLAG},
    {"synchronousRectifier", SettingKind::FLAG},
    {"tankSymmetryRatio", SettingKind::NUMBER},
    {"topologyVariant", SettingKind::TEXT},
    {"tranIterLimit", SettingKind::NUMBER, true},
    {"tranMaxTimeStep", SettingKind::NUMBER},
    {"tranStopTime", SettingKind::NUMBER},
    {"transformerCoupling", SettingKind::NUMBER},
    {"transitionMode", SettingKind::TEXT},
    {"turnsRatio", SettingKind::NUMBER},
    {"useLeakageInductance", SettingKind::FLAG},
    {"useSynchronousRectifier", SettingKind::FLAG},
    {"vDerate", SettingKind::NUMBER},
    {"vDerateCapacitor", SettingKind::NUMBER},
    {"vDerateDiode", SettingKind::NUMBER},
    {"vDerateMosfet", SettingKind::NUMBER},
    {"variant", SettingKind::TEXT},
    {"viennaVariant", SettingKind::TEXT},
    {"wideBandgapSwitch", SettingKind::FLAG},
};

inline const Setting* setting(const std::string& name) {
    for (const auto& s : kSettings) if (name == s.name) return &s;
    return nullptr;
}

// The settings read on this thread while it is alive. Nested recorders each see the reads made during their own life.
class SettingReads {
public:
    SettingReads() : outer(innermost()) { innermost() = this; }
    ~SettingReads() { innermost() = outer; }
    SettingReads(const SettingReads&) = delete;
    SettingReads& operator=(const SettingReads&) = delete;
    static void record(const char* name) { for (SettingReads* r = innermost(); r; r = r->outer) r->names.insert(name); }
    // The settings of `config` this design never read, by name.
    std::vector<std::string> unread(const json& config) const {
        std::vector<std::string> list;
        for (const auto& item : config.items()) {
            const Setting* s = setting(item.key());
            if (s && !s->assembledDeckOnly && !names.count(item.key())) list.push_back(item.key());
        }
        return list;
    }
private:
    static SettingReads*& innermost() { thread_local SettingReads* r = nullptr; return r; }
    SettingReads* outer;
    std::set<std::string> names;
};

inline const char* expected(SettingKind kind) {
    switch (kind) {
        case SettingKind::NUMBER: return "a number";
        case SettingKind::TEXT: return "a text";
        case SettingKind::FLAG: return "true or false";
        case SettingKind::CHECKED_BY_READER: break;
    }
    throw std::logic_error("cfg::expected: this kind of setting has its own check");
}
inline bool has_kind(const json& value, SettingKind kind) {
    return kind == SettingKind::NUMBER ? value.is_number() : kind == SettingKind::TEXT ? value.is_string()
         : kind == SettingKind::FLAG ? value.is_boolean() : true;
}
inline void check_kind(const std::string& name, const json& value, SettingKind kind) {
    if (!has_kind(value, kind))
        throw KirchhoffError(KirchhoffErrorCode::SETTING_WRONG_TYPE, "config." + name + " must be " + expected(kind) + ", got "
                             + value.dump(), name);
}

// config[name], or nullptr when it is absent.
inline const json* find(const json& config, const char* name) {
    if (!setting(name)) throw std::logic_error(std::string("cfg::find: '") + name + "' is not in cfg::kSettings");
    SettingReads::record(name);
    if (!config.is_object()) return nullptr;
    const auto it = config.find(name);
    return it == config.end() ? nullptr : &*it;
}
inline bool has(const json& config, const char* name) { return find(config, name) != nullptr; }
// config[name] of a setting the caller has checked with has().
inline const json& at(const json& config, const char* name) {
    const json* v = find(config, name);
    if (!v) throw std::logic_error(std::string("cfg::at: config.") + name + " is absent");
    return *v;
}

// The listed name with the fewest single-letter edits from `name` (for the message only).
inline std::string closest_setting(const std::string& name) {
    std::string best;
    size_t fewest = std::string::npos;
    for (const auto& s : kSettings) {
        const std::string other = s.name;
        std::vector<size_t> row(other.size() + 1);
        for (size_t j = 0; j <= other.size(); ++j) row[j] = j;
        for (size_t i = 1; i <= name.size(); ++i) {
            size_t diagonal = row[0];
            row[0] = i;
            for (size_t j = 1; j <= other.size(); ++j) {
                const size_t above = row[j];
                row[j] = std::min({above + 1, row[j - 1] + 1, diagonal + (name[i - 1] == other[j - 1] ? 0 : 1)});
                diagonal = above;
            }
        }
        if (row.back() < fewest) { fewest = row.back(); best = other; }
    }
    return best;
}

inline void check_settings(const json& config) {
    if (!config.is_object())
        throw std::invalid_argument("config must be an object of settings, got " + config.dump());
    for (const auto& item : config.items()) {
        const Setting* s = setting(item.key());
        if (!s)
            throw KirchhoffError(KirchhoffErrorCode::UNKNOWN_SETTING, "config." + item.key() + " is not a Kirchhoff setting; the "
                                 "closest name is " + closest_setting(item.key()), item.key());
        check_kind(s->name, item.value(), s->kind);
    }
}

}  // namespace cfg
}  // namespace Kirchhoff
