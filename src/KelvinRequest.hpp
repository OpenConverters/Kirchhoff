#pragma once

// KelvinRequest — the part-search request Kirchhoff hands Kelvin for one component, built from that
// component's designRequirements seed (ABT #3693).
//
// A seed carries more than the limits a catalogue part must meet: it also carries design CONTEXT that
// other consumers of the TAS read, and Kelvin refuses every requirement key it does not read. The keys
// below stay in the TAS and are removed only from what goes to Kelvin:
//   * controller  topology, switchingFrequency  — CTAS designRequirements requires both on a switching-
//                 controller seed; Kelvin takes the converter's topology and frequency from its options.
//   * magnetic    isolationSides, insulation    — the magnetic adviser (MKF) groups windings and
//                 coordinates the insulation from them.
//   * magnetic    leakageInductance             — the deck emitter derives the winding coupling from it,
//                 the magnetic adviser designs to it, and the Falstad export reads it.
//   * mosfet      onResistance, gateThresholdVoltage — the R_DS(on) / V_GS(th) the ideal switch is
//                 simulated with until a part is bound (SAS design values the lowering requires); they
//                 describe Kirchhoff's simulation model, not a limit on the part.
//   * diode       maximumForwardVoltage         — the builders write a built-in 0.6 V / 1.2 V (by reverse
//                 voltage), not a limit the user or the design stated; realize_tas (DatasheetModels.cpp)
//                 reads it as the requirements-derived diode's forward voltage.
// Every other key passes through untouched.

#include <nlohmann/json.hpp>

#include <string>
#include <vector>

namespace Kirchhoff {
namespace kelvin_request {

using nlohmann::json;

// The component families whose seeds carry keys Kelvin must not receive. Every other family (resistor,
// igbt, bjt, varistor, analog, ...) is forwarded unchanged.
enum class SeedFamily { Mosfet, Diode, Capacitor, Magnetic, Controller, Other };

// The family of a Kelvin search category (the category names the browser, the MCP and the Python
// binding pass to kelvin_select: "mosfet", "diode", "capacitor", "magnetic", "controller", ...).
inline SeedFamily seed_family_of_category(const std::string& category) {
    if (category == "mosfet") return SeedFamily::Mosfet;
    if (category == "diode") return SeedFamily::Diode;
    if (category == "capacitor") return SeedFamily::Capacitor;
    if (category == "magnetic") return SeedFamily::Magnetic;
    if (category == "controller") return SeedFamily::Controller;
    return SeedFamily::Other;
}

// The family of a TAS component, read from its data slot (the same slot keys Kelvin's TAS walker uses).
inline SeedFamily seed_family_of_component(const json& data) {
    if (!data.is_object()) return SeedFamily::Other;
    if (data.contains("magnetic")) return SeedFamily::Magnetic;
    if (data.contains("controller")) return SeedFamily::Controller;
    if (data.contains("capacitor")) return SeedFamily::Capacitor;
    if (data.contains("semiconductor") && data.at("semiconductor").is_object()) {
        const json& s = data.at("semiconductor");
        if (s.contains("mosfet")) return SeedFamily::Mosfet;
        if (s.contains("diode")) return SeedFamily::Diode;
    }
    return SeedFamily::Other;
}

// The seed keys of `family` that stay in the TAS but are not sent to Kelvin (see the header comment).
inline const std::vector<std::string>& design_only_keys(SeedFamily family) {
    static const std::vector<std::string> kNone;
    static const std::vector<std::string> kController{"topology", "switchingFrequency"};
    static const std::vector<std::string> kMagnetic{"isolationSides", "insulation", "leakageInductance"};
    static const std::vector<std::string> kMosfet{"onResistance", "gateThresholdVoltage"};
    static const std::vector<std::string> kDiode{"maximumForwardVoltage"};
    switch (family) {
        case SeedFamily::Controller: return kController;
        case SeedFamily::Magnetic: return kMagnetic;
        case SeedFamily::Diode: return kDiode;
        case SeedFamily::Mosfet: return kMosfet;
        case SeedFamily::Capacitor:
        case SeedFamily::Other: return kNone;
    }
    return kNone;
}

// The Kelvin search requirements for one seed: the seed without its family's design-only keys.
inline json search_requirements(SeedFamily family, const json& seed) {
    if (!seed.is_object()) return seed;   // Kelvin refuses a non-object itself, with its own reason
    json out = seed;
    for (const auto& key : design_only_keys(family)) out.erase(key);
    return out;
}

// A copy of `tas` whose component seeds are the Kelvin search requirements, for Kelvin's TAS walker
// (select_components). Only the copy handed to Kelvin changes; the caller's TAS keeps every key.
inline json search_tas(const json& tas) {
    json out = tas;
    if (!out.is_object() || !out.contains("topology") || !out.at("topology").contains("stages")) return out;
    for (auto& stage : out.at("topology").at("stages")) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
        json& circuit = stage.at("circuit");
        if (!circuit.contains("components")) continue;
        for (auto& comp : circuit.at("components")) {
            if (!comp.contains("data") || !comp.at("data").is_object()) continue;
            json& data = comp.at("data");
            if (!data.contains("inputs") || !data.at("inputs").is_object() ||
                !data.at("inputs").contains("designRequirements"))
                continue;
            json& seed = data.at("inputs").at("designRequirements");
            seed = search_requirements(seed_family_of_component(data), seed);
        }
    }
    return out;
}

}  // namespace kelvin_request
}  // namespace Kirchhoff
