#pragma once

// Kirchhoff::api error envelope — how a refusal crosses the string api (WASM/embind, PyKirchhoff, MKF's bridge).
//
// Every api entry point returns a JSON string on success and, on ANY exception, the error string
//
//     Exception: {"error":{"code":"<KirchhoffErrorCode name>","codeNumber":<int>,"message":"<what()>","data":{...}}}
//
// The "Exception: " prefix is unchanged, so every caller that tells success from failure by that prefix keeps
// working; the rest is one JSON object of the same shape for every error:
//   * code / codeNumber — the fixed KirchhoffErrorCode (name and number). A caller decides on THESE, never on the
//     message. An exception that is not a KirchhoffError (a malformed spec, a std::invalid_argument refusal, ...)
//     carries UNCLASSIFIED / 0.
//   * message           — what() for people; free to be reworded.
//   * data              — the code's numeric fields (FORWARD_DUTY_ABOVE_RESET_LIMIT: required, limit,
//                         maximumTurnsRatio; NOT_STEADY_STATE: capacitorPower, inputPower, storedFraction,
//                         storedLimit, windingStep, windingStepLimit, outputDrift, driftLimit, driftPeriods,
//                         simulatedTime; STEADY_STATE_NOT_REACHED: windingChange, windingChangeLimit,
//                         winding, simulatedTime; DEAD_TIME_INFEASIBLE: onFraction, deadFraction,
//                         switchingFrequency; LEAKAGE_INFEASIBLE: leakageInductance, leakageLimit; UNKNOWN_SETTING,
//                         SETTING_WRONG_TYPE, SETTING_OUT_OF_RANGE, SETTINGS_CONFLICT: setting; WAVEFORM_MISSING:
//                         winding, operatingPoint; SWITCHING_FREQUENCY_OUTSIDE_BAND: switchingFrequency, bandMinimum,
//                         bandMaximum, an unstated end left out; SWITCHING_FREQUENCY_OFF_TANK_RESONANCE:
//                         switchingFrequency, tankResonance, differenceLimit); {} for UNCLASSIFIED, DESIGN_REFUSED and WAVEFORM_EXTRACTION_FAILED.
//                         A family's typed refusal (*_REFUSAL codes, ABT #2730) carries {"reason": the family's
//                         reason enumerator name, "fields": [document paths]}; CATALOGUE_URI_REFUSAL adds
//                         "failures": [{component, uri, reason, matches}]. Switch on code + data.reason.
//                         A refusal raised while the assembler lowered one TAS component also carries
//                         "component" (its ref, as fidelity.components keys it) and "stage" (ABT #3539).
//
// Building the report never throws. Every name table below is a switch over the whole enum, compiled with -Wswitch as
// an ERROR (pragma below): a family that adds a reason enumerator this file does not list breaks the Kirchhoff build,
// it does not reach a caller unnamed. The only value a switch can miss is one that is not an enumerator at all (an
// integer cast into the enum); that crosses as "reason": null plus "reasonNumber": <the integer> (and a code with no
// name as "code": null), with the family's *_REFUSAL code and the message intact.

#include "KirchhoffError.hpp"
#include "TasAssembler.hpp"
#include "CatalogueResolver.hpp"
#include "CtasConverter.hpp"
#include "CasConverter.hpp"
#include "SasConverter.hpp"
#include "RasConverter.hpp"
#include "MasConverter.hpp"
#include "CiasCircuitConverter.hpp"
#include "AasConverter.hpp"

#include <optional>
#include <type_traits>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include <exception>
#include <stdexcept>
#include <string>

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
#elif defined(_MSC_VER)
#pragma warning(push)
#pragma warning(error : 4062)   // enumerator not handled in a switch without default
#endif

namespace Kirchhoff {
namespace api {

inline constexpr const char* kErrorPrefix = "Exception: ";

// The api's names of the family reason enums (fixed: they are what a caller switches on). Each list is the complete
// enumerator set of the pinned family; a missing one is a compile error in reason_name (see the top of the file).
#define KH_ASSEMBLER_REASONS(X) X(CatalogueDirectoryRequired) X(MissingField) X(UnsupportedFamily) \
    X(AmbiguousTimingComponent) X(ProgrammingComponentNotFound) X(CurrentSenseShuntNotFound) \
    X(CurrentSenseShuntAmbiguous) X(ControllerGroundAmbiguous) X(ConflictingPinWiring) X(NoReferencePeriod) \
    X(PinNotExposed) X(CurrentSenseShuntNotOnPowerInput) X(CurrentSenseShuntNotInMainSwitch) X(GateSupplyNotDriven) \
    X(ErrorAmplifierOutputUnclamped) \
    X(StimulusReferenceNotFound) X(InvalidStimulus) X(DeadTimeExceedsOnTime) X(UnsupportedStimulus) X(StimulusTargetNotFound) \
    X(InitialConditionNodeNotFound) \
    X(AmbiguousSwitchingFrequency) \
    X(ModeSelectLevelUnknown) \
    X(PowerGoodNetLoaded) \
    X(RegulatedOutputNotFound) X(RegulatedOutputAmbiguous) X(RegulatedRailVoltageUnknown) \
    X(RegulatedVoltageNotPositive) \
    X(SynchronizationSourceAmbiguous) X(SynchronizationLoop) X(SynchronizationSourceClockless) \
    X(SynchronizationFrequencyUnknown) X(SlaveErrorAmplifierNotModelled) \
    X(ErrorAmplifierDisableUndetermined) X(DeviceCurrentsUnknown) X(InvalidAssemblyOption) \
    X(ComponentNotSchemaConformant) X(RegulatedOutputVoltageUnknown) X(UnsupportedStrap) X(StrapLevelUnknown) \
    X(ClamplessSoftStartNeedsInitialConditions)
#define KH_CTAS_REASONS(X) X(MissingBehavioralModel) X(MissingDatasheetField) X(InvalidDatasheetValue) \
    X(MissingCircuitValue) X(OutOfCurveRange) X(Unsupported) X(InvalidCircuitValue) X(DesignValueOnPart) \
    X(MissingBehavioralField) X(MissingSimulationSetting) X(InvalidSimulationSetting) \
    X(InvalidBehavioralValue) X(UnmodelledOperatingRegion) X(VendorModelValueNotStored) \
    X(NoFrequencySolution) X(AmbiguousFrequencySolution) X(UnprintedBehaviour) X(StrapNotListed) X(AmbiguousStrap)
#define KH_AAS_REASONS(X) X(UnsupportedAnalogFunction) X(MissingBehavioralModel) X(NoAnalogFunction)
#define KH_CAS_REASONS(X) X(MissingField) X(OriginNotSupported) X(EsrMissing) X(InvalidValue) \
    X(EsrFrequencyOutsideCurve) X(InvalidRequest) X(EsrBelowDissipationFactorShare) \
    X(EsrAboveDissipationFactorLimit)
// Where CAS read a DATASHEET capacitor's ESR: not a refusal, the label of AssemblyReport::capacitorEsr (ABT #3049).
#define KH_CAS_ESR_SOURCES(X) X(STORED_MODEL_PARAMS) X(ESR_POINTS) X(ESR_FROM_DF) X(SCALAR_ESR) \
    X(CONSTANT_DF) X(ESR_SERIES_PLUS_DF) X(SCALAR_ESR_UNDER_DF_LIMIT) X(ESR_FROM_IMPEDANCE)
// Where a controller's computed frequency lies in its sheet's range: not a refusal, the label of
// DerivedControllerValues::frequencyRangeStatus (ABT #3049, ruling 50).
// The slope ramp a peak-current part adds: the label of DerivedControllerValues::slopeRamp.
#define KH_CTAS_SLOPE_RAMP_KINDS(X) X(None) X(PerCycle) X(PerCycleFromPin) X(Slope) X(ProgrammedByResistor) X(CurrentRampByResistor) \
    X(PinCurrentPerCycle)
// A wired pin the deck does not simulate: the label of DerivedControllerValues::unsimulatedPins.
#define KH_CTAS_UNSIMULATED_FUNCTIONS(X) X(OverloadRestart) X(SyncOutput) X(InrushCurrentLimit) \
    X(DisconnectCircuitBreaker) X(DisconnectSwitchOnDetection)
#define KH_CTAS_FREQUENCY_RANGE_STATUSES(X) X(Within) X(OutsideRecommendedRange) X(FrequencyRangeNotPrinted)
// The circuit context ruling 216 reads around a catalogue controller (derivedControllerValues[].oscillatorSelectTie /
// .modePinLevel): not refusals, the labels of what the circuit ties a selection / mode pin to.
#define KH_CTAS_STRAP_TIES(X) X(AnalogGround) X(BiasSupply)
#define KH_CTAS_MODE_PIN_LEVELS(X) X(Low) X(High) X(Open)
// The strap the circuit puts on a configuration pin (derivedControllerValues[].configurationStraps[].kind, ruling 218).
#define KH_CTAS_CONFIGURATION_STRAP_KINDS(X) X(TiedLow) X(TiedHigh) X(ResistorToGround) X(Open)
#define KH_SAS_REASONS(X) X(MissingField) X(PerDieElectricalNotLowerable) X(UnsupportedConfiguration) \
    X(PinoutRequired) X(PinoutInconsistent) X(UnknownPin) X(OriginNotSupported) X(CossCurveMissing) \
    X(CossCurveStartsAbove1V) X(CossCurveInvalid) X(BodyDiodeCurveMissing) X(BodyDiodeCurveInvalid) X(DiodeCurveMissing) \
    X(DiodeCurveInvalid) X(DiodeFitNotPhysical) X(DiodeCardFitNotPhysical) X(CurveFamilyTemperatureNotStated) X(CurveFamilyMembersAmbiguous) \
    X(CurveFamilyTemperatureOutsideRange) X(CurveFamilyMembersDoNotOverlap) X(FitRangeNotCovered) \
    X(PiecewiseLinearDiodeNotAvailable) X(InvalidRequest) X(JunctionTemperatureNotStated) X(InvalidValue) \
    X(CossModelNotStated) X(CossCapacitanceNotPositive) X(IntegratedDriverNoGate)
// What set a DATASHEET semiconductor's diode fit range: not a refusal, the label of AssemblyReport::semiconductorModels
// (bodyDiode / diode .currentSource; BODY_DIODE_CURVE_LAST_POINT: ruling 146, Alf 2026-12-14).
#define KH_SAS_FIT_CURRENT_SOURCES(X) X(BODY_DIODE_CONTINUOUS_CURRENT) X(BODY_DIODE_CURVE_LAST_POINT) X(FORWARD_CURRENT) \
    X(RECTIFIED_OUTPUT_CURRENT)
// The stand-in a part was simulated with (AssemblyReport::semiconductorModels[].standIn; ruling 141, Alf 2026-12-14).
#define KH_SAS_STAND_INS(X) X(DIODE_FORWARD_POINT) X(MOSFET_PRINTED_VALUES)
// How a deck with initial conditions starts its transient (AssemblyOptions / AssemblyReport::initialStateMode; ruling 165).
#define KH_INITIAL_STATE_MODES(X) X(SKIP_OPERATING_POINT) X(OPERATING_POINT_HELD)
#define KH_RAS_REASONS(X) X(MissingField) X(SeedNotRealizable) X(NotRisingCharacteristic) X(AmbientRequired) \
    X(UnsupportedTechnology) X(PerElementElectricalNotLowerable) X(OriginNotSupported)
#define KH_MAS_REASONS(X) X(MissingField) X(WindingMismatch) X(AmbiguousConfiguration) X(LeakageUnavailable) \
    X(LeakageInvalid) X(MultiLineLeakageUnmapped) X(DcResistanceCountMismatch) X(DcResistanceMissing) X(LeakageMissing) \
    X(DmImpedanceCurveInvalid) X(DmImpedanceNotInductive) X(BeadSingleImpedancePoint) X(BeadImpedanceMagnitudeOnly) \
    X(BeadImpedanceCurveInvalid)
// How a chip bead's model treats its DC current: not a refusal, the label of AssemblyReport::chipBeads.
#define KH_MAS_BEAD_DC_CURRENT_EFFECTS(X) X(NO_DC_CURRENT_EFFECT)
// Where that model's capacitor sits, and where its DC resistance comes from (also in AssemblyReport::chipBeads).
#define KH_MAS_BEAD_CAPACITOR_PLACES(X) X(NONE) X(ACROSS_BOTH_SECTIONS) X(ACROSS_FIRST_SECTION)
#define KH_MAS_BEAD_DC_RESISTANCE_SOURCES(X) X(STATED) X(MEASURED_AT_LOWEST_FREQUENCY)
#define KH_CIAS_REASONS(X) X(MissingField) X(InvalidValue) X(UnknownPin) X(UnknownDiscriminator) X(UnknownNature) \
    X(UnsupportedDevice) X(UnresolvedReference) X(NetAtTwoPorts) X(UnsupportedSimulator) X(BreakpointsNotMonotonic) \
    X(VariableRangeNotStated) X(IntegratedDriverNoGate)
#define KH_CATALOGUE_REASONS(X) X(Malformed) X(UnknownCatalogue) X(NotFound) X(Ambiguous)
// The api's error codes themselves (KirchhoffErrorCode), bound to Python as PyKirchhoff.KirchhoffErrorCode so a script
// compares e.code with KirchhoffErrorCode.X.name, never with message text.
#define KH_ERROR_CODES(X) X(UNCLASSIFIED) X(FORWARD_DUTY_ABOVE_RESET_LIMIT) X(NOT_STEADY_STATE) X(ASSEMBLER_REFUSAL) \
    X(CONTROLLER_CONVERSION_REFUSAL) X(CATALOGUE_URI_REFUSAL) X(SEMICONDUCTOR_CONVERSION_REFUSAL) \
    X(RESISTOR_CONVERSION_REFUSAL) X(MAGNETIC_CONVERSION_REFUSAL) X(CIRCUIT_CONVERSION_REFUSAL) X(CAPACITOR_CONVERSION_REFUSAL) \
    X(STEADY_STATE_NOT_REACHED) X(DEAD_TIME_INFEASIBLE) X(UNKNOWN_SETTING) X(SETTING_WRONG_TYPE) \
    X(ANALOG_CONVERSION_REFUSAL) \
    X(LEAKAGE_INFEASIBLE) X(SETTING_OUT_OF_RANGE) X(SETTINGS_CONFLICT) X(DESIGN_REFUSED) \
    X(WAVEFORM_EXTRACTION_FAILED) X(WAVEFORM_MISSING) X(SWITCHING_FREQUENCY_OUTSIDE_BAND) \
    X(SWITCHING_FREQUENCY_OFF_TANK_RESONANCE)

// reason_name(r): the enumerator's name; nullptr only for a value that is not an enumerator. Never throws.
// reason_values(tag): every (name, value) pair, in declaration order (PyKirchhoff binds these as Python enums).
#define KH_REASON_CASE(n) case E::n: return #n;
#define KH_REASON_PAIR(n) {#n, E::n},
#define KH_DEFINE_REASON_TABLE(Enum, LIST)                                                                \
    inline const char* reason_name(Enum r) noexcept {                                                     \
        using E = Enum;                                                                                   \
        switch (r) { LIST(KH_REASON_CASE) }                                                               \
        return nullptr;                                                                                   \
    }                                                                                                     \
    inline std::vector<std::pair<const char*, Enum>> reason_values(Enum*) {                               \
        using E = Enum;                                                                                   \
        return { LIST(KH_REASON_PAIR) };                                                                  \
    }
KH_DEFINE_REASON_TABLE(Kirchhoff::AssemblerErrorReason, KH_ASSEMBLER_REASONS)
KH_DEFINE_REASON_TABLE(CTAS::CtasConversionReason, KH_CTAS_REASONS)
KH_DEFINE_REASON_TABLE(CTAS::FrequencyRangeStatus, KH_CTAS_FREQUENCY_RANGE_STATUSES)
KH_DEFINE_REASON_TABLE(CTAS::CtasContext::StrapTie, KH_CTAS_STRAP_TIES)
KH_DEFINE_REASON_TABLE(CTAS::CtasContext::ModePinLevel, KH_CTAS_MODE_PIN_LEVELS)
KH_DEFINE_REASON_TABLE(CTAS::ConfigurationStrap::Kind, KH_CTAS_CONFIGURATION_STRAP_KINDS)
KH_DEFINE_REASON_TABLE(CTAS::SlopeRamp::Kind, KH_CTAS_SLOPE_RAMP_KINDS)
KH_DEFINE_REASON_TABLE(CTAS::UnsimulatedFunction, KH_CTAS_UNSIMULATED_FUNCTIONS)
KH_DEFINE_REASON_TABLE(AAS::AasConversionReason, KH_AAS_REASONS)
KH_DEFINE_REASON_TABLE(CAS::CasErrorReason, KH_CAS_REASONS)
KH_DEFINE_REASON_TABLE(CAS::EsrSource, KH_CAS_ESR_SOURCES)
KH_DEFINE_REASON_TABLE(SAS::SasErrorReason, KH_SAS_REASONS)
KH_DEFINE_REASON_TABLE(SAS::FitCurrentSource, KH_SAS_FIT_CURRENT_SOURCES)
KH_DEFINE_REASON_TABLE(SAS::SemiconductorStandIn, KH_SAS_STAND_INS)
KH_DEFINE_REASON_TABLE(Kirchhoff::InitialStateMode, KH_INITIAL_STATE_MODES)
KH_DEFINE_REASON_TABLE(RAS::RasErrorReason, KH_RAS_REASONS)
KH_DEFINE_REASON_TABLE(MAS::MasErrorReason, KH_MAS_REASONS)
KH_DEFINE_REASON_TABLE(MAS::BeadDcCurrentEffect, KH_MAS_BEAD_DC_CURRENT_EFFECTS)
KH_DEFINE_REASON_TABLE(MAS::BeadCapacitorPlace, KH_MAS_BEAD_CAPACITOR_PLACES)
KH_DEFINE_REASON_TABLE(MAS::BeadDcResistanceSource, KH_MAS_BEAD_DC_RESISTANCE_SOURCES)
KH_DEFINE_REASON_TABLE(CIAS::CiasConversionReason, KH_CIAS_REASONS)
KH_DEFINE_REASON_TABLE(Kirchhoff::CatalogueUriError, KH_CATALOGUE_REASONS)
#undef KH_DEFINE_REASON_TABLE
#undef KH_REASON_PAIR
#undef KH_REASON_CASE

// Put r into data as "reason" (its name), or, for a value that is not an enumerator, "reason": null and
// "reasonNumber": the integer.
template <class E>
void put_reason(nlohmann::json& data, E r) {
    if (const char* name = reason_name(r)) {
        data["reason"] = name;
    } else {
        data["reason"] = nullptr;
        data["reasonNumber"] = static_cast<long long>(static_cast<std::underlying_type_t<E>>(r));
    }
}

#define KH_PAIR_KirchhoffErrorCode(n) {#n, Kirchhoff::KirchhoffErrorCode::n},
inline std::vector<std::pair<const char*, Kirchhoff::KirchhoffErrorCode>> reason_values(Kirchhoff::KirchhoffErrorCode*) { return { KH_ERROR_CODES(KH_PAIR_KirchhoffErrorCode) }; }
#undef KH_PAIR_KirchhoffErrorCode

// The numeric fields a coded error carries, per code.
inline nlohmann::json error_data(const KirchhoffError& e) {
    switch (e.code()) {
        case KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT:
            return {{"required", e.required()}, {"limit", e.limit()}, {"maximumTurnsRatio", e.maximumTurnsRatio()}};
        case KirchhoffErrorCode::NOT_STEADY_STATE:
        case KirchhoffErrorCode::STEADY_STATE_NOT_REACHED:
        case KirchhoffErrorCode::DEAD_TIME_INFEASIBLE:
        case KirchhoffErrorCode::LEAKAGE_INFEASIBLE:
        case KirchhoffErrorCode::DESIGN_REFUSED:
        case KirchhoffErrorCode::WAVEFORM_EXTRACTION_FAILED:
        case KirchhoffErrorCode::WAVEFORM_MISSING:
        case KirchhoffErrorCode::SWITCHING_FREQUENCY_OUTSIDE_BAND:
        case KirchhoffErrorCode::SWITCHING_FREQUENCY_OFF_TANK_RESONANCE:
            return nlohmann::json(e.fields());
        case KirchhoffErrorCode::UNKNOWN_SETTING:
        case KirchhoffErrorCode::SETTING_WRONG_TYPE:
        case KirchhoffErrorCode::SETTING_OUT_OF_RANGE:
        case KirchhoffErrorCode::SETTINGS_CONFLICT:
            return {{"setting", e.setting()}};
        case KirchhoffErrorCode::UNCLASSIFIED:   // never thrown (the constructor refuses it); it has no fields
        case KirchhoffErrorCode::ASSEMBLER_REFUSAL:
        case KirchhoffErrorCode::CONTROLLER_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::CATALOGUE_URI_REFUSAL:
        case KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::ANALOG_CONVERSION_REFUSAL:
            return nlohmann::json::object();
    }
    return nlohmann::json::object();   // not a KirchhoffErrorCode enumerator (the constructor cannot make one)
}

inline nlohmann::json error_object(KirchhoffErrorCode code, const std::string& message, nlohmann::json data) {
    const char* name = to_string(code);
    return nlohmann::json{{"code", name ? nlohmann::json(name) : nlohmann::json(nullptr)},
                          {"codeNumber", static_cast<int>(code)},
                          {"message", message}, {"data", std::move(data)}};
}

inline std::string error_string(KirchhoffErrorCode code, const std::string& message, nlohmann::json data) {
    // replace: a what() that is not valid UTF-8 must not turn the error report itself into a throw.
    return std::string(kErrorPrefix) +
           nlohmann::json{{"error", error_object(code, message, std::move(data))}}
               .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

template <class E>
nlohmann::json refusal_data(const E& e, std::vector<std::string> fields) {
    nlohmann::json data = nlohmann::json::object();
    put_reason(data, e.reason());
    data["fields"] = std::move(fields);
    return data;
}

// The coded error object {code, codeNumber, message, data} for the exception being handled, or nullopt when it is
// not a coded refusal (then the api reports UNCLASSIFIED). Call it ONLY inside a catch block.
inline std::optional<nlohmann::json> coded_error_unlocated() {
    try {
        throw;
    } catch (const KirchhoffError& e) {
        return error_object(e.code(), e.what(), error_data(e));
    } catch (const AssemblerError& e) {
        return error_object(KirchhoffErrorCode::ASSEMBLER_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const CTAS::CtasConversionError& e) {
        return error_object(KirchhoffErrorCode::CONTROLLER_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.missing()));
    } catch (const CatalogueUriException& e) {
        nlohmann::json data = refusal_data(e, {});
        data["failures"] = nlohmann::json::array();
        for (const auto& f : e.failures()) {
            data["fields"].push_back(f.component);
            nlohmann::json failure{{"component", f.component}, {"uri", f.uri}, {"matches", f.matches}};
            put_reason(failure, f.reason);
            data["failures"].push_back(std::move(failure));
        }
        return error_object(KirchhoffErrorCode::CATALOGUE_URI_REFUSAL, e.what(), std::move(data));
    } catch (const CAS::CasConversionError& e) {
        return error_object(KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const SAS::SasConversionError& e) {
        return error_object(KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const RAS::RasConversionError& e) {
        return error_object(KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const MAS::MasConversionError& e) {
        return error_object(KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const CIAS::CiasConversionError& e) {
        return error_object(KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL, e.what(), refusal_data(e, {e.field()}));
    } catch (const AAS::AasConversionError& e) {
        return error_object(KirchhoffErrorCode::ANALOG_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.kinds()));
    } catch (...) {
        return std::nullopt;
    }
}

// coded_error_unlocated() plus, for a refusal the assembler raised while lowering one TAS component (Located<E>,
// TasAssembler.hpp; ABT #3539), data.component (the ref as fidelity.components keys it) and data.stage. Call it ONLY
// inside a catch block.
inline std::optional<nlohmann::json> coded_error() {
    std::optional<nlohmann::json> err = coded_error_unlocated();
    if (!err) return err;
    try {
        throw;
    } catch (const ComponentLocation& at) {
        (*err)["data"]["component"] = at.component();
        (*err)["data"]["stage"] = at.stage();
    } catch (...) {
    }
    return err;
}

// The error string for the exception being handled. Call it ONLY inside a catch block. It does not throw: should
// building the report itself fail (out of memory), the fixed UNCLASSIFIED envelope below is returned instead.
inline std::string current_exception_error() {
    try {
        if (std::optional<nlohmann::json> err = coded_error())
            return std::string(kErrorPrefix) +
                   nlohmann::json{{"error", std::move(*err)}}.dump(-1, ' ', false,
                                                                   nlohmann::json::error_handler_t::replace);
        try {
            throw;
        } catch (const std::exception& e) {
            return error_string(KirchhoffErrorCode::UNCLASSIFIED, e.what(), nlohmann::json::object());
        } catch (...) {
            return error_string(KirchhoffErrorCode::UNCLASSIFIED, "unknown error", nlohmann::json::object());
        }
    } catch (...) {
        return R"(Exception: {"error":{"code":"UNCLASSIFIED","codeNumber":0,"message":"the error report could not be built","data":{}}})";
    }
}

// Run body; on any exception return the error string above (no exception crosses the api boundary).
template <class F>
std::string guarded(F&& body) {
    try {
        return body();
    } catch (...) {
        return current_exception_error();
    }
}

}  // namespace api
}  // namespace Kirchhoff

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif
