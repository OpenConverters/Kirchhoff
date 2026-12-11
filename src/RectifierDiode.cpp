#include "RectifierDiode.hpp"

#include <cmath>

#include "ComponentRequirements.hpp"
#include "Fidelity.hpp"
#include "LoweringRequests.hpp"
#include "TasAssembler.hpp"

namespace Kirchhoff {

using nlohmann::json;

const char* to_string(RectifierDiodeError reason) {
    switch (reason) {
        case RectifierDiodeError::BindingMalformed: return "BindingMalformed";
        case RectifierDiodeError::NotADiode:        return "NotADiode";
        case RectifierDiodeError::NoForwardLaw:     return "NoForwardLaw";
    }
    return "?";
}

const char* to_string(RectifierDropSource source) {
    switch (source) {
        case RectifierDropSource::STATED_DROP:     return "STATED_DROP";
        case RectifierDropSource::BOUND_PART_CARD: return "BOUND_PART_CARD";
        case RectifierDropSource::IDEAL_SEED_CARD: return "IDEAL_SEED_CARD";
    }
    return "?";
}

namespace {

constexpr const char* kRef = "rectifier";   // the lowering's component name (messages only)

// The ideal diode a design binds when no part is bound: the requirements seed (no manufacturerInfo), which every
// design emits at its rectifier positions and the CIAS emitter renders as the DIDEAL card.
json ideal_seed() {
    json j;
    j["semiconductor"]["diode"] = json::object();
    j["inputs"]["designRequirements"]["deviceType"] = "diode";
    return j;
}

// The DC forward law of the emitted card at the simulator's thermal voltage (the .model D(IS N RS) line).
double card_drop(const SAS::DiodeCardFit& c, double current) {
    return c.cardEmissionCoefficient * SAS::IDEAL_DIODE_VT * std::log1p(current / c.saturationCurrent)
           + c.seriesResistance * current;
}

}  // namespace

RectifierDrop rectifier_diode_drop(const json& config, double current) {
    if (!std::isfinite(current) || current < 0.0)
        throw std::invalid_argument("rectifier_diode_drop: the forward current must be finite and >= 0, got " +
                                    std::to_string(current));
    if (const auto vd = req::fixed_diode_drop(config)) return {*vd, RectifierDropSource::STATED_DROP, std::nullopt};

    json part;
    std::optional<double> tj;
    if (config.is_object() && config.contains("rectifierDiode")) {
        const json& b = config.at("rectifierDiode");
        if (!b.is_object() || !b.contains("part") || !b.at("part").is_object())
            throw RectifierDiodeException(RectifierDiodeError::BindingMalformed, "config.rectifierDiode.part",
                "config.rectifierDiode must be {\"part\": <PEAS diode document>, \"junctionTemperature\": <degC>}, "
                "got " + b.dump().substr(0, 200));
        if (!b.contains("junctionTemperature") || !b.at("junctionTemperature").is_number()
            || !std::isfinite(b.at("junctionTemperature").get<double>()))
            throw RectifierDiodeException(RectifierDiodeError::BindingMalformed,
                "config.rectifierDiode.junctionTemperature",
                "config.rectifierDiode states no finite junctionTemperature (the deck lowers the part at a stated "
                "junction temperature; the design reads it at the same one)");
        part = b.at("part");
        tj = b.at("junctionTemperature").get<double>();
        if (!part.contains("semiconductor") || !part.at("semiconductor").is_object()
            || !part.at("semiconductor").contains("diode"))
            throw RectifierDiodeException(RectifierDiodeError::NotADiode, "config.rectifierDiode.part",
                "config.rectifierDiode.part is not a PEAS semiconductor diode document");
    } else {
        part = ideal_seed();
    }

    // Lowered exactly as the TAS assembler lowers the component (TasAssembler component_to_leaf).
    LoweringConditions lc;
    lc.junctionTemperature = tj;
    const PEAS::Fidelity f = component_fidelity(kRef, part, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS));
    const SAS::SasLowering low = SAS::sas_lower(part, f, sas_request(lc), kRef);
    if (low.diodeCard) return {card_drop(*low.diodeCard, current), RectifierDropSource::BOUND_PART_CARD, low.diodeCard};
    if (f.origin == PEAS::Fidelity::Origin::REQUIREMENTS)
        return {SAS::ideal_diode_drop(current), RectifierDropSource::IDEAL_SEED_CARD, std::nullopt};
    throw RectifierDiodeException(RectifierDiodeError::NoForwardLaw, "config.rectifierDiode.part",
        "the rectifier diode lowers to no fitted forward card and is not the ideal seed: no forward drop to size for");
}

namespace req {
double rectifier_drop(const json& config, double current) { return rectifier_diode_drop(config, current).voltage; }
}  // namespace req

}  // namespace Kirchhoff
