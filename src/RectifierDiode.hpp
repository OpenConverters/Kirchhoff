#pragma once

// The forward drop of the rectifier diode a converter design sizes around (ABT #3480, Alf 2026-12-11).
//
// A design compensates its conversion ratio (turns ratio, duty) for the drop of the diodes in its conduction path. That
// drop must be the drop of the diode the deck SIMULATES, or design and simulation disagree: the PSFB real deck landed at
// -5.5 % because the design sized n for the ideal DIDEAL card (0.85 V at 2 A) while the deck ran the bound C4D10120A
// card (1.15 V at 2 A). So the design reads the drop from the diode BOUND to its rectifier positions, through the same
// lowering the deck's diode is built from:
//
//   * A bound part: config.rectifierDiode = {"part": <PEAS semiconductor diode document>, "junctionTemperature": <degC>}.
//     The part is lowered exactly as the TAS assembler lowers a component (component_fidelity: a part with
//     manufacturerInfo is DATASHEET; SAS::sas_lower with the SPICE_DIODE_CARD request sas_request() states at that
//     junction temperature), and the drop is the fitted card's DC law at the operating current,
//         V(I) = N_card * Vt * ln(1 + I / IS) + RS * I,   Vt = SAS::IDEAL_DIODE_VT (ngspice's 27 degC),
//     i.e. the .model D(IS N RS) line the CIAS emitter writes for it. The caller lowers the deck's diode at the same
//     junction temperature (AssemblyOptions::junctionTemperature).
//   * No bound part: the design binds the ideal diode, i.e. the requirements seed it emits. Lowered through the same
//     path it is a REQUIREMENTS seed, which the CIAS emitter renders as the DIDEAL card; its drop is that card's law,
//     SAS::ideal_diode_drop. The ideal deck is unchanged.
//   * A caller-stated drop (config.diodeVoltageDrop) is an input, not a default: the design uses exactly that.
//
// Anything that cannot be resolved throws, typed: RectifierDiodeException (the binding itself) or SAS's own
// SasConversionError (the part has no forward curve, no junction temperature, a card that does not fit, ...).
// Callers switch on reason(), never on the message.

#include <optional>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "SasConverter.hpp"

namespace Kirchhoff {

enum class RectifierDiodeError {
    BindingMalformed,   // config.rectifierDiode is not {"part": <object>, "junctionTemperature": <finite number>}
    NotADiode,          // config.rectifierDiode.part is not a PEAS semiconductor diode document
    NoForwardLaw,       // the part lowers to neither a fitted forward card nor the ideal seed (no drop to read)
};
const char* to_string(RectifierDiodeError reason);

class RectifierDiodeException : public std::invalid_argument {
public:
    RectifierDiodeException(RectifierDiodeError reason, std::string field, const std::string& message)
        : std::invalid_argument(message), reason_(reason), field_(std::move(field)) {}
    RectifierDiodeError reason() const { return reason_; }
    const std::string& field() const { return field_; }   // the config field at fault
private:
    RectifierDiodeError reason_;
    std::string field_;
};

// Where the design's rectifier drop came from.
enum class RectifierDropSource {
    STATED_DROP,       // config.diodeVoltageDrop, stated by the caller (fixed, current-independent)
    BOUND_PART_CARD,   // the bound part's fitted SPICE card (SAS DATASHEET lowering, SPICE_DIODE_CARD)
    IDEAL_SEED_CARD,   // no part bound: the ideal seed's DIDEAL card (SAS::ideal_diode_drop)
};
const char* to_string(RectifierDropSource source);

struct RectifierDrop {
    double voltage;                          // forward drop of ONE diode at the current [V]
    RectifierDropSource source;
    std::optional<SAS::DiodeCardFit> card;   // BOUND_PART_CARD: the card the deck's diode is built from
};

// The forward drop of one rectifier diode at `current` [A] (>= 0), resolved from the design's config as above.
RectifierDrop rectifier_diode_drop(const nlohmann::json& config, double current);

}  // namespace Kirchhoff
