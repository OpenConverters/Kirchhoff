#pragma once

// Kirchhoff::KirchhoffError — a refusal a caller can ACT on carries a fixed code, never only a sentence.
//
// The message (what()) is for people and may be reworded at any time; a caller that needs to tell one refusal
// from another (offer the largest feasible turns ratio, highlight the input that breaks the design, ...)
// switches on code() and reads the numeric fields, never the text. Derives from std::invalid_argument, so a
// catch site for refusals still catches it. At the string api it crosses as data (ApiError.hpp): the code's name
// and number plus its numeric fields, next to the message.

#include <stdexcept>
#include <string>

namespace Kirchhoff {

enum class KirchhoffErrorCode : int {
    // The api's code for an exception that is NOT a KirchhoffError (ApiError.hpp). Never thrown.
    UNCLASSIFIED = 0,
    // The switch duty an operating point needs exceeds the largest duty the transformer can reset in the rest of
    // the period (single-switch forward: n_d/(1+n_d), n_d = Np/Nd of the demagnetizing winding). limit() is that
    // duty limit, required() the duty asked for, maximumTurnsRatio() the largest Np/Ns that runs at this input.
    FORWARD_DUTY_ABOVE_RESET_LIMIT = 1,
};

inline const char* to_string(KirchhoffErrorCode code) {
    switch (code) {
        case KirchhoffErrorCode::UNCLASSIFIED: return "UNCLASSIFIED";
        case KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT: return "FORWARD_DUTY_ABOVE_RESET_LIMIT";
    }
    throw std::logic_error("to_string(KirchhoffErrorCode): unknown code " + std::to_string(static_cast<int>(code)));
}

class KirchhoffError : public std::invalid_argument {
public:
    KirchhoffError(KirchhoffErrorCode code, const std::string& message, double required, double limit,
                   double maximumTurnsRatio)
        : std::invalid_argument(message), code_(code), required_(required), limit_(limit),
          maximumTurnsRatio_(maximumTurnsRatio) {
        if (code == KirchhoffErrorCode::UNCLASSIFIED)
            throw std::logic_error("KirchhoffError: UNCLASSIFIED is the api's code for an uncoded exception; "
                                   "a KirchhoffError must carry a real code");
    }
    // The same refusal, its code and numbers intact, with context put ahead of its message (a caller that adds where
    // the refusal happened must not turn it back into an uncoded exception).
    KirchhoffError with_context(const std::string& context) const {
        return KirchhoffError(code_, context + what(), required_, limit_, maximumTurnsRatio_);
    }
    KirchhoffErrorCode code() const noexcept { return code_; }
    double required() const noexcept { return required_; }
    double limit() const noexcept { return limit_; }
    double maximumTurnsRatio() const noexcept { return maximumTurnsRatio_; }

private:
    KirchhoffErrorCode code_;
    double required_, limit_, maximumTurnsRatio_;
};

}  // namespace Kirchhoff
