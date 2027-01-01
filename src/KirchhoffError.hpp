#pragma once

// Kirchhoff::KirchhoffError — a refusal a caller can ACT on carries a fixed code, never only a sentence.
//
// The message (what()) is for people and may be reworded at any time; a caller that needs to tell one refusal
// from another (offer the largest feasible turns ratio, highlight the input that breaks the design, ...)
// switches on code() and reads the numeric fields, never the text. Derives from std::invalid_argument, so a
// catch site for refusals still catches it. At the string api it crosses as data (ApiError.hpp): the code's name
// and number plus its numeric fields, next to the message.

#include <map>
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
    // A DC-input run's replayed switching period is not steady state (ABT #2731), judged loss-independently: the
    // capacitors still gain charge at more than storedLimit of the input power (capacitorPower = sum of mean(v) x
    // mean(i)), a winding's mean current misses the period before by more than windingStepLimit of its peak, or
    // an output's per-period mean still moves by more than driftLimit over the last driftPeriods periods (a slow swing
    // passes the other tests at its crest). fields(): capacitorPower [W], inputPower [W], storedFraction,
    // storedLimit, windingStep, windingStepLimit, outputDrift, driftLimit, driftPeriods, simulatedTime [s].
    NOT_STEADY_STATE = 2,
    // A component family's (or the assembler's) typed refusal, crossing the api as data (ApiError.hpp): data.reason
    // is the family's reason enumerator name, data.fields the document paths it names. Api codes only: never thrown
    // as a KirchhoffError (the C++ caller catches the family's own exception class).
    ASSEMBLER_REFUSAL = 3,                  // Kirchhoff::AssemblerError (AssemblerErrorReason)
    CONTROLLER_CONVERSION_REFUSAL = 4,      // CTAS::CtasConversionError (CtasConversionReason)
    CATALOGUE_URI_REFUSAL = 5,              // Kirchhoff::CatalogueUriException (CatalogueUriError); + data.failures
    SEMICONDUCTOR_CONVERSION_REFUSAL = 6,   // SAS::SasConversionError (SasErrorReason)
    RESISTOR_CONVERSION_REFUSAL = 7,        // RAS::RasConversionError (RasErrorReason)
    MAGNETIC_CONVERSION_REFUSAL = 8,        // MAS::MasConversionError (MasErrorReason)
    CIRCUIT_CONVERSION_REFUSAL = 9,         // CIAS::CiasConversionError (CiasConversionReason)
    CAPACITOR_CONVERSION_REFUSAL = 10,      // CAS::CasConversionError (CasErrorReason)
    // extract_operating_point(NGSPICE) could not settle a DC-input deck within its budgets (doubled runs, at most
    // 20000 switching periods and ~512 MB of captured vectors; a declared-state deck is shot first): a winding
    // current of the magnetic still differs between mid-run and the end of the last run by more than the tolerance.
    // fields(): windingChange (the fraction it still changes by), windingChangeLimit, winding (its index),
    // simulatedTime [s] (the last run's end).
    STEADY_STATE_NOT_REACHED = 11,
    // A builder's switch drive has no feasible dead time (Shannon WP0 B6): the conduction a switch is given, onFraction
    // of the period after the dead time before its turn-on, is not positive; the commanded interval onFraction +
    // deadFraction reaches the whole period (a held switch has no dead time); or deadFraction is negative (the
    // switches of a leg would overlap, e.g. a bridge's switchDutyFraction above 0.5). It replaces a silent clamp of a
    // complement's duty to 0 (Buck, Boost, Fsbb). fields(): onFraction, deadFraction, switchingFrequency [Hz].
    DEAD_TIME_INFEASIBLE = 12,
    // config names a setting Kirchhoff does not have (cfg::kSettings), or gives one a value of the wrong type. setting()
    // is its name.
    UNKNOWN_SETTING = 13,
    SETTING_WRONG_TYPE = 14,
    // AAS::AasConversionError (AasConversionReason; Alf ruling 256): an analog part the AAS lowering refuses, e.g. an
    // operational amplifier (no lowering) or a datasheet-only comparator. data.fields: the analog function(s) it met.
    ANALOG_CONVERSION_REFUSAL = 15,
    // The transformer's stated leakage is as large as the inductance it has to be part of (the magnetizing inductance, or
    // a series-resonant tank's Lr) (ABT #4227). fields(): leakageInductance [H], leakageLimit [H].
    LEAKAGE_INFEASIBLE = 16,
    // A setting's value is of the right type but outside what it can mean. setting() is its name.
    SETTING_OUT_OF_RANGE = 17,
    // Two settings state the same quantity. setting() is the name of the one to leave out or keep alone.
    SETTINGS_CONFLICT = 18,
    // design_magnetics: the steps of its answer, for a refusal that carries no code of its own (a coded one keeps its
    // code). The design step refused the spec: malformed, or no feasible design. fields(): none.
    DESIGN_REFUSED = 19,
    // design_magnetics: extracting a magnetic's operating point failed. fields(): none.
    WAVEFORM_EXTRACTION_FAILED = 20,
    // design_magnetics: the chosen engine has no time-domain waveform for a winding. fields(): winding (its index),
    // operatingPoint (its index).
    WAVEFORM_MISSING = 21,
    // The stated switching frequency lies outside the stated switching band, so the two contradict each other.
    // fields(): switchingFrequency [Hz], and bandMinimum / bandMaximum [Hz], each only when the spec states that end.
    SWITCHING_FREQUENCY_OUTSIDE_BAND = 22,
    // The stated switching frequency is not where the tank stated by its inductance and capacitance resonates.
    // fields(): switchingFrequency [Hz], tankResonance [Hz], differenceLimit (the fraction of the resonance allowed).
    SWITCHING_FREQUENCY_OFF_TANK_RESONANCE = 23,
};

// The code's name; nullptr only for a value that is not an enumerator (a KirchhoffError cannot carry one). Never
// throws: the api's error handler (ApiError.hpp) calls it while reporting an exception. The switch is compiled with
// -Wswitch as an error, so a new code without a name here fails the build.
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
#elif defined(_MSC_VER)
#pragma warning(push)
#pragma warning(error : 4062)
#endif
inline const char* to_string(KirchhoffErrorCode code) noexcept {
    switch (code) {
        case KirchhoffErrorCode::UNCLASSIFIED: return "UNCLASSIFIED";
        case KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT: return "FORWARD_DUTY_ABOVE_RESET_LIMIT";
        case KirchhoffErrorCode::NOT_STEADY_STATE: return "NOT_STEADY_STATE";
        case KirchhoffErrorCode::ASSEMBLER_REFUSAL: return "ASSEMBLER_REFUSAL";
        case KirchhoffErrorCode::CONTROLLER_CONVERSION_REFUSAL: return "CONTROLLER_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::CATALOGUE_URI_REFUSAL: return "CATALOGUE_URI_REFUSAL";
        case KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL: return "SEMICONDUCTOR_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL: return "RESISTOR_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL: return "MAGNETIC_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL: return "CIRCUIT_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL: return "CAPACITOR_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::STEADY_STATE_NOT_REACHED: return "STEADY_STATE_NOT_REACHED";
        case KirchhoffErrorCode::DEAD_TIME_INFEASIBLE: return "DEAD_TIME_INFEASIBLE";
        case KirchhoffErrorCode::UNKNOWN_SETTING: return "UNKNOWN_SETTING";
        case KirchhoffErrorCode::SETTING_WRONG_TYPE: return "SETTING_WRONG_TYPE";
        case KirchhoffErrorCode::ANALOG_CONVERSION_REFUSAL: return "ANALOG_CONVERSION_REFUSAL";
        case KirchhoffErrorCode::LEAKAGE_INFEASIBLE: return "LEAKAGE_INFEASIBLE";
        case KirchhoffErrorCode::SETTING_OUT_OF_RANGE: return "SETTING_OUT_OF_RANGE";
        case KirchhoffErrorCode::SETTINGS_CONFLICT: return "SETTINGS_CONFLICT";
        case KirchhoffErrorCode::DESIGN_REFUSED: return "DESIGN_REFUSED";
        case KirchhoffErrorCode::WAVEFORM_EXTRACTION_FAILED: return "WAVEFORM_EXTRACTION_FAILED";
        case KirchhoffErrorCode::WAVEFORM_MISSING: return "WAVEFORM_MISSING";
        case KirchhoffErrorCode::SWITCHING_FREQUENCY_OUTSIDE_BAND: return "SWITCHING_FREQUENCY_OUTSIDE_BAND";
        case KirchhoffErrorCode::SWITCHING_FREQUENCY_OFF_TANK_RESONANCE: return "SWITCHING_FREQUENCY_OFF_TANK_RESONANCE";
    }
    return nullptr;
}
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif

class KirchhoffError : public std::invalid_argument {
public:
    KirchhoffError(KirchhoffErrorCode code, const std::string& message, double required, double limit,
                   double maximumTurnsRatio)
        : std::invalid_argument(message), code_(code), required_(required), limit_(limit),
          maximumTurnsRatio_(maximumTurnsRatio) {
        if (code != KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT)
            throw std::logic_error("KirchhoffError: UNCLASSIFIED and the *_REFUSAL codes are api codes, never thrown; "
                                   "a KirchhoffError must carry a real code");
    }
    // A refusal whose numeric fields are named per code (see the code's comment for the names).
    KirchhoffError(KirchhoffErrorCode code, const std::string& message, std::map<std::string, double> fields)
        : std::invalid_argument(message), code_(code), required_(0.0), limit_(0.0), maximumTurnsRatio_(0.0),
          fields_(std::move(fields)) {
        if (code != KirchhoffErrorCode::NOT_STEADY_STATE && code != KirchhoffErrorCode::STEADY_STATE_NOT_REACHED &&
            code != KirchhoffErrorCode::DEAD_TIME_INFEASIBLE && code != KirchhoffErrorCode::LEAKAGE_INFEASIBLE &&
            code != KirchhoffErrorCode::DESIGN_REFUSED && code != KirchhoffErrorCode::WAVEFORM_EXTRACTION_FAILED &&
            code != KirchhoffErrorCode::WAVEFORM_MISSING &&
            code != KirchhoffErrorCode::SWITCHING_FREQUENCY_OUTSIDE_BAND &&
            code != KirchhoffErrorCode::SWITCHING_FREQUENCY_OFF_TANK_RESONANCE &&
            code != KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT)
            throw std::logic_error("KirchhoffError: UNCLASSIFIED and the *_REFUSAL codes are api codes, never thrown; "
                                   "a KirchhoffError must carry a real code");
        if (code == KirchhoffErrorCode::FORWARD_DUTY_ABOVE_RESET_LIMIT)
            throw std::logic_error("KirchhoffError: FORWARD_DUTY_ABOVE_RESET_LIMIT carries required/limit/"
                                   "maximumTurnsRatio, not named fields");
    }
    // A refusal of one config setting, by name.
    KirchhoffError(KirchhoffErrorCode code, const std::string& message, std::string setting)
        : std::invalid_argument(message), code_(code), required_(0.0), limit_(0.0), maximumTurnsRatio_(0.0),
          setting_(std::move(setting)) {
        if (code != KirchhoffErrorCode::UNKNOWN_SETTING && code != KirchhoffErrorCode::SETTING_WRONG_TYPE &&
            code != KirchhoffErrorCode::SETTING_OUT_OF_RANGE && code != KirchhoffErrorCode::SETTINGS_CONFLICT)
            throw std::logic_error("KirchhoffError: only the setting codes carry a setting's name");
    }
    // The same refusal, its code and numbers intact, with context put ahead of its message (a caller that adds where
    // the refusal happened must not turn it back into an uncoded exception).
    KirchhoffError with_context(const std::string& context) const {
        KirchhoffError e(*this);
        static_cast<std::invalid_argument&>(e) = std::invalid_argument(context + what());
        return e;
    }
    KirchhoffErrorCode code() const noexcept { return code_; }
    double required() const noexcept { return required_; }
    double limit() const noexcept { return limit_; }
    double maximumTurnsRatio() const noexcept { return maximumTurnsRatio_; }
    const std::map<std::string, double>& fields() const noexcept { return fields_; }
    const std::string& setting() const noexcept { return setting_; }

private:
    KirchhoffErrorCode code_;
    double required_, limit_, maximumTurnsRatio_;
    std::map<std::string, double> fields_;
    std::string setting_;
};

}  // namespace Kirchhoff
