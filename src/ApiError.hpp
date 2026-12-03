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
//                         simulatedTime); {} for UNCLASSIFIED.
//                         A family's typed refusal (*_REFUSAL codes, ABT #2730) carries {"reason": the family's
//                         reason enumerator name, "fields": [document paths]}; CATALOGUE_URI_REFUSAL adds
//                         "failures": [{component, uri, reason, matches}]. Switch on code + data.reason.

#include "KirchhoffError.hpp"
#include "TasAssembler.hpp"
#include "CatalogueResolver.hpp"
#include "CtasConverter.hpp"
#include "SasConverter.hpp"
#include "RasConverter.hpp"
#include "MasConverter.hpp"
#include "CiasCircuitConverter.hpp"

#include <optional>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include <exception>
#include <stdexcept>
#include <string>

namespace Kirchhoff {
namespace api {

inline constexpr const char* kErrorPrefix = "Exception: ";

// The api's names of the family reason enums (fixed: they are what a caller switches on). Each list is the complete
// enumerator set; the switch in reason_name warns (-Wswitch) when a family adds an enumerator this table lacks.
#define KH_ASSEMBLER_REASONS(X) X(CatalogueDirectoryRequired) X(MissingField) X(UnsupportedFamily) \
    X(AmbiguousTimingComponent) X(ProgrammingComponentNotFound) X(CurrentSenseShuntNotFound) \
    X(CurrentSenseShuntAmbiguous) X(ControllerGroundAmbiguous) X(ConflictingPinWiring) X(NoReferencePeriod) \
    X(PinNotExposed) X(CurrentSenseShuntNotOnPowerInput) X(ErrorAmplifierOutputUnclamped)
#define KH_CTAS_REASONS(X) X(MissingBehavioralModel) X(MissingDatasheetField) X(InvalidDatasheetValue) \
    X(MissingCircuitValue) X(OutOfCurveRange) X(Unsupported) X(InvalidCircuitValue) X(DesignValueOnPart) \
    X(MissingBehavioralField) X(MissingSimulationSetting) X(InvalidSimulationSetting)
#define KH_SAS_REASONS(X) X(MissingField) X(PerDieElectricalNotLowerable) X(UnsupportedConfiguration) \
    X(PinoutRequired) X(PinoutInconsistent) X(UnknownPin)
#define KH_RAS_REASONS(X) X(MissingField) X(SeedNotRealizable) X(NotRisingCharacteristic) X(AmbientRequired) \
    X(UnsupportedTechnology)
#define KH_MAS_REASONS(X) X(MissingField) X(WindingMismatch) X(AmbiguousConfiguration) X(LeakageUnavailable) \
    X(LeakageInvalid) X(MultiLineLeakageUnmapped) X(DcResistanceCountMismatch)
#define KH_CIAS_REASONS(X) X(MissingField) X(InvalidValue)
#define KH_CATALOGUE_REASONS(X) X(Malformed) X(UnknownCatalogue) X(NotFound) X(Ambiguous)

#define KH_CASE_AssemblerErrorReason(n) case Kirchhoff::AssemblerErrorReason::n: return #n;
#define KH_PAIR_AssemblerErrorReason(n) {#n, Kirchhoff::AssemblerErrorReason::n},
inline const char* reason_name(Kirchhoff::AssemblerErrorReason r) {
    switch (r) { KH_ASSEMBLER_REASONS(KH_CASE_AssemblerErrorReason) }
    throw std::logic_error("reason_name(AssemblerErrorReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, Kirchhoff::AssemblerErrorReason>> reason_values(Kirchhoff::AssemblerErrorReason*) { return { KH_ASSEMBLER_REASONS(KH_PAIR_AssemblerErrorReason) }; }
#undef KH_CASE_AssemblerErrorReason
#undef KH_PAIR_AssemblerErrorReason
#define KH_CASE_CtasConversionReason(n) case CTAS::CtasConversionReason::n: return #n;
#define KH_PAIR_CtasConversionReason(n) {#n, CTAS::CtasConversionReason::n},
inline const char* reason_name(CTAS::CtasConversionReason r) {
    switch (r) { KH_CTAS_REASONS(KH_CASE_CtasConversionReason) }
    throw std::logic_error("reason_name(CtasConversionReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, CTAS::CtasConversionReason>> reason_values(CTAS::CtasConversionReason*) { return { KH_CTAS_REASONS(KH_PAIR_CtasConversionReason) }; }
#undef KH_CASE_CtasConversionReason
#undef KH_PAIR_CtasConversionReason
#define KH_CASE_SasErrorReason(n) case SAS::SasErrorReason::n: return #n;
#define KH_PAIR_SasErrorReason(n) {#n, SAS::SasErrorReason::n},
inline const char* reason_name(SAS::SasErrorReason r) {
    switch (r) { KH_SAS_REASONS(KH_CASE_SasErrorReason) }
    throw std::logic_error("reason_name(SasErrorReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, SAS::SasErrorReason>> reason_values(SAS::SasErrorReason*) { return { KH_SAS_REASONS(KH_PAIR_SasErrorReason) }; }
#undef KH_CASE_SasErrorReason
#undef KH_PAIR_SasErrorReason
#define KH_CASE_RasErrorReason(n) case RAS::RasErrorReason::n: return #n;
#define KH_PAIR_RasErrorReason(n) {#n, RAS::RasErrorReason::n},
inline const char* reason_name(RAS::RasErrorReason r) {
    switch (r) { KH_RAS_REASONS(KH_CASE_RasErrorReason) }
    throw std::logic_error("reason_name(RasErrorReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, RAS::RasErrorReason>> reason_values(RAS::RasErrorReason*) { return { KH_RAS_REASONS(KH_PAIR_RasErrorReason) }; }
#undef KH_CASE_RasErrorReason
#undef KH_PAIR_RasErrorReason
#define KH_CASE_MasErrorReason(n) case MAS::MasErrorReason::n: return #n;
#define KH_PAIR_MasErrorReason(n) {#n, MAS::MasErrorReason::n},
inline const char* reason_name(MAS::MasErrorReason r) {
    switch (r) { KH_MAS_REASONS(KH_CASE_MasErrorReason) }
    throw std::logic_error("reason_name(MasErrorReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, MAS::MasErrorReason>> reason_values(MAS::MasErrorReason*) { return { KH_MAS_REASONS(KH_PAIR_MasErrorReason) }; }
#undef KH_CASE_MasErrorReason
#undef KH_PAIR_MasErrorReason
#define KH_CASE_CiasConversionReason(n) case CIAS::CiasConversionReason::n: return #n;
#define KH_PAIR_CiasConversionReason(n) {#n, CIAS::CiasConversionReason::n},
inline const char* reason_name(CIAS::CiasConversionReason r) {
    switch (r) { KH_CIAS_REASONS(KH_CASE_CiasConversionReason) }
    throw std::logic_error("reason_name(CiasConversionReason): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, CIAS::CiasConversionReason>> reason_values(CIAS::CiasConversionReason*) { return { KH_CIAS_REASONS(KH_PAIR_CiasConversionReason) }; }
#undef KH_CASE_CiasConversionReason
#undef KH_PAIR_CiasConversionReason
#define KH_CASE_CatalogueUriError(n) case Kirchhoff::CatalogueUriError::n: return #n;
#define KH_PAIR_CatalogueUriError(n) {#n, Kirchhoff::CatalogueUriError::n},
inline const char* reason_name(Kirchhoff::CatalogueUriError r) {
    switch (r) { KH_CATALOGUE_REASONS(KH_CASE_CatalogueUriError) }
    throw std::logic_error("reason_name(CatalogueUriError): unknown enumerator " + std::to_string(static_cast<int>(r)));
}
inline std::vector<std::pair<const char*, Kirchhoff::CatalogueUriError>> reason_values(Kirchhoff::CatalogueUriError*) { return { KH_CATALOGUE_REASONS(KH_PAIR_CatalogueUriError) }; }
#undef KH_CASE_CatalogueUriError
#undef KH_PAIR_CatalogueUriError

// The numeric fields a coded error carries, per code.
inline nlohmann::json error_data(const KirchhoffError& e) {
    switch (e.code()) {
        case KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT:
            return {{"required", e.required()}, {"limit", e.limit()}, {"maximumTurnsRatio", e.maximumTurnsRatio()}};
        case KirchhoffErrorCode::NOT_STEADY_STATE:
            return nlohmann::json(e.fields());
        case KirchhoffErrorCode::UNCLASSIFIED:   // never thrown (the constructor refuses it); it has no fields
        case KirchhoffErrorCode::ASSEMBLER_REFUSAL:
        case KirchhoffErrorCode::CONTROLLER_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::CATALOGUE_URI_REFUSAL:
        case KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL:
        case KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL:
            return nlohmann::json::object();
    }
    throw std::logic_error("error_data: KirchhoffError carries code " + std::to_string(static_cast<int>(e.code())) +
                           ", which has no field list");
}

inline std::string error_string(KirchhoffErrorCode code, const std::string& message, nlohmann::json data) {
    nlohmann::json err{{"code", to_string(code)},
                       {"codeNumber", static_cast<int>(code)},
                       {"message", message},
                       {"data", std::move(data)}};
    // replace: a what() that is not valid UTF-8 must not turn the error report itself into a throw.
    return std::string(kErrorPrefix) +
           nlohmann::json{{"error", std::move(err)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

inline nlohmann::json error_object(KirchhoffErrorCode code, const std::string& message, nlohmann::json data) {
    return nlohmann::json{{"code", to_string(code)}, {"codeNumber", static_cast<int>(code)},
                          {"message", message}, {"data", std::move(data)}};
}
template <class E>
nlohmann::json refusal_data(const E& e, std::vector<std::string> fields) {
    return nlohmann::json{{"reason", reason_name(e.reason())}, {"fields", std::move(fields)}};
}

// The coded error object {code, codeNumber, message, data} for the exception being handled, or nullopt when it is
// not a coded refusal (then the api reports UNCLASSIFIED). Call it ONLY inside a catch block.
inline std::optional<nlohmann::json> coded_error() {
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
            data["failures"].push_back({{"component", f.component}, {"uri", f.uri},
                                        {"reason", reason_name(f.reason)}, {"matches", f.matches}});
        }
        return error_object(KirchhoffErrorCode::CATALOGUE_URI_REFUSAL, e.what(), std::move(data));
    } catch (const SAS::SasConversionError& e) {
        return error_object(KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const RAS::RasConversionError& e) {
        return error_object(KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const MAS::MasConversionError& e) {
        return error_object(KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL, e.what(), refusal_data(e, e.fields()));
    } catch (const CIAS::CiasConversionError& e) {
        return error_object(KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL, e.what(), refusal_data(e, {e.field()}));
    } catch (...) {
        return std::nullopt;
    }
}

// The error string for the exception being handled. Call it ONLY inside a catch block.
inline std::string current_exception_error() {
    if (std::optional<nlohmann::json> err = coded_error())
        return std::string(kErrorPrefix) +
               nlohmann::json{{"error", std::move(*err)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    try {
        throw;
    } catch (const std::exception& e) {
        return error_string(KirchhoffErrorCode::UNCLASSIFIED, e.what(), nlohmann::json::object());
    } catch (...) {
        return error_string(KirchhoffErrorCode::UNCLASSIFIED, "unknown error", nlohmann::json::object());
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
