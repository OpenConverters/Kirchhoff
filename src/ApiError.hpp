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

#include "KirchhoffError.hpp"

#include <nlohmann/json.hpp>

#include <exception>
#include <stdexcept>
#include <string>

namespace Kirchhoff {
namespace api {

inline constexpr const char* kErrorPrefix = "Exception: ";

// The numeric fields a coded error carries, per code.
inline nlohmann::json error_data(const KirchhoffError& e) {
    switch (e.code()) {
        case KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT:
            return {{"required", e.required()}, {"limit", e.limit()}, {"maximumTurnsRatio", e.maximumTurnsRatio()}};
        case KirchhoffErrorCode::NOT_STEADY_STATE:
            return nlohmann::json(e.fields());
        case KirchhoffErrorCode::UNCLASSIFIED:   // never thrown (the constructor refuses it); it has no fields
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

// The error string for the exception being handled. Call it ONLY inside a catch block.
inline std::string current_exception_error() {
    try {
        throw;
    } catch (const KirchhoffError& e) {
        return error_string(e.code(), e.what(), error_data(e));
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
