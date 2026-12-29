#pragma once

// KelvinRequest — the part-search request Kirchhoff builds for Kelvin from one of ITS OWN component seeds
// (ABT #3693).
//
// Two kinds of request reach Kelvin, and they are treated differently:
//   * A request Kirchhoff builds from a seed it wrote into a TAS (the browser's part drawer through
//     api::kelvin_seed_request, and Kelvin's TAS walker through api::select_components). A seed carries more
//     than the limits a catalogue part must meet: design CONTEXT other consumers of the TAS read, and
//     rule-of-thumb values the builders write for the simulation. Those keys stay in the TAS and are left out
//     of this request (the table below).
//   * A request a CALLER writes (api::kelvin_select: the browser's selectCandidates, Python kelvin_select, the
//     MCP select_candidates). It is forwarded to Kelvin untouched, so a key Kelvin does not read is refused by
//     Kelvin (UNKNOWN_FIELD), never dropped here.
//
// Seed keys not sent to Kelvin:
//   * controller  topology, switchingFrequency  — CTAS designRequirements requires both on a switching-
//                 controller seed; Kelvin takes the converter's topology and frequency from its options.
//   * magnetic    topology                      — MKF decides the magnetic's role (storing or transferring
//                 energy) from it.
//   * magnetic    isolationSides, insulation    — the magnetic adviser (MKF) groups windings and
//                 coordinates the insulation from them.
//   * magnetic    leakageInductance             — the deck emitter derives the winding coupling from it,
//                 the magnetic adviser designs to it, and the Falstad export reads it.
//   * mosfet      onResistance, gateThresholdVoltage — the R_DS(on) / V_GS(th) the ideal switch is
//                 simulated with until a part is bound (SAS design values the lowering requires); they
//                 describe Kirchhoff's simulation model, not a limit on the part.
//   * diode       maximumForwardVoltage         — the drop the converter was designed with, not a limit the
//                 user or the design stated; realize_tas (DatasheetModels.cpp) reads it as the
//                 requirements-derived diode's forward voltage.
//   * diode       maximumReverseRecoveryTime    — TAS documents made before ABT #3972 carry a rule-of-thumb
//                 fraction (5 % of the switching period), not a design-stated limit.
//   * capacitor   maximumEsr                    — a rule-of-thumb fraction (0.5 % ripple budget for the
//                 filters, 1 % of the tank impedance for resonant caps, 10 % of R for snubber caps, 5 % of
//                 the step for FCML flying caps), not a design-stated limit; it stays in the TAS for the
//                 simulation.
// Every other seed key is sent unchanged.

#include <nlohmann/json.hpp>

#include <functional>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {
namespace kelvin_request {

using nlohmann::json;

// The component families whose seeds carry keys Kelvin must not receive. A seed of every other family
// (resistor, igbt, bjt, varistor, analog, ...) is sent unchanged.
enum class SeedFamily { Mosfet, Diode, Capacitor, Magnetic, Controller, Other };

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

// Why a seed key is not sent to Kelvin. A fixed enum: callers decide on it, never on a message.
//   KirchhoffContext — design context or a simulation-model value another consumer of the TAS reads
//                      (controller topology/frequency, magnetic topology/isolation/insulation/leakage, the ideal
//                      switch's R_DS(on)/V_GS(th)).
//   RuleOfThumb      — a limit the builders derive from a built-in value or fraction, not one the design
//                      states (the diode's V_F and older documents' trr, the capacitor ESR budgets).
// A TAS seed cannot say who wrote a key, so a limit hand-written into a TAS under one of these names is left
// out too; select_components reports every left-out key per component (`notSent`) so that is never silent.
enum class NotSentReason { KirchhoffContext, RuleOfThumb };

inline const char* not_sent_reason_name(NotSentReason reason) {
    switch (reason) {
        case NotSentReason::KirchhoffContext: return "KirchhoffContext";
        case NotSentReason::RuleOfThumb: return "RuleOfThumb";
    }
    throw std::logic_error("not_sent_reason_name: value outside NotSentReason");
}

struct NotSentKey {
    const char* key;
    NotSentReason reason;
};

// The seed keys of `family` that stay in the TAS but are not sent to Kelvin (see the header comment).
inline const std::vector<NotSentKey>& not_sent_keys(SeedFamily family) {
    using R = NotSentReason;
    static const std::vector<NotSentKey> kNone;
    static const std::vector<NotSentKey> kController{{"topology", R::KirchhoffContext},
                                                     {"switchingFrequency", R::KirchhoffContext}};
    static const std::vector<NotSentKey> kMagnetic{{"topology", R::KirchhoffContext},
                                                   {"isolationSides", R::KirchhoffContext},
                                                   {"insulation", R::KirchhoffContext},
                                                   {"leakageInductance", R::KirchhoffContext}};
    static const std::vector<NotSentKey> kMosfet{{"onResistance", R::KirchhoffContext},
                                                 {"gateThresholdVoltage", R::KirchhoffContext}};
    static const std::vector<NotSentKey> kDiode{{"maximumForwardVoltage", R::RuleOfThumb},
                                                {"maximumReverseRecoveryTime", R::RuleOfThumb}};
    static const std::vector<NotSentKey> kCapacitor{{"maximumEsr", R::RuleOfThumb}};
    switch (family) {
        case SeedFamily::Controller: return kController;
        case SeedFamily::Magnetic: return kMagnetic;
        case SeedFamily::Diode: return kDiode;
        case SeedFamily::Mosfet: return kMosfet;
        case SeedFamily::Capacitor: return kCapacitor;
        case SeedFamily::Other: return kNone;
    }
    return kNone;
}

// The keys of `seed` left out of its Kelvin request: [{"key": <name>, "reason": <NotSentReason name>}], in
// table order. Empty when the seed carries none.
inline json not_sent_report(SeedFamily family, const json& seed) {
    json out = json::array();
    if (!seed.is_object()) return out;
    for (const auto& k : not_sent_keys(family))
        if (seed.contains(k.key)) out.push_back({{"key", k.key}, {"reason", not_sent_reason_name(k.reason)}});
    return out;
}

// The Kelvin search requirements Kirchhoff builds from one of its seeds: the seed without its family's
// design-only keys. Only for a Kirchhoff seed; a caller's request goes to Kelvin untouched.
inline json seed_request(SeedFamily family, const json& seed) {
    if (!seed.is_object()) return seed;   // Kelvin refuses a non-object itself, with its own reason
    json out = seed;
    for (const auto& k : not_sent_keys(family)) out.erase(k.key);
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
            seed = seed_request(seed_family_of_component(data), seed);
        }
    }
    return out;
}

// Adds `notSent` (not_sent_report) to every component of a select_components result, from the seed of the TAS
// component with the same ref. Throws if a component whose seed had keys left out has no entry in the result:
// a left-out key must always be reported.
inline void annotate_not_sent(json& result, const json& tas) {
    if (!result.is_object() || !result.contains("components") || !result.at("components").is_array())
        throw std::logic_error("select_components: Kelvin's result has no components[]");
    std::map<std::string, json> reports;   // ref -> report, for every TAS component with a seed
    if (tas.is_object() && tas.contains("topology") && tas.at("topology").is_object() &&
        tas.at("topology").contains("stages"))
        for (const auto& stage : tas.at("topology").at("stages")) {
            if (!stage.contains("circuit") || !stage.at("circuit").is_object() ||
                !stage.at("circuit").contains("components"))
                continue;
            for (const auto& comp : stage.at("circuit").at("components")) {
                if (!comp.is_object() || !comp.contains("name") || !comp.at("name").is_string()) continue;
                if (!comp.contains("data") || !comp.at("data").is_object()) continue;
                const json& data = comp.at("data");
                if (!data.contains("inputs") || !data.at("inputs").is_object() ||
                    !data.at("inputs").contains("designRequirements"))
                    continue;
                reports[comp.at("name").get<std::string>()] =
                    not_sent_report(seed_family_of_component(data), data.at("inputs").at("designRequirements"));
            }
        }
    std::set<std::string> reported;
    for (auto& c : result.at("components")) {
        const std::string ref = c.value("ref", std::string());
        const auto it = reports.find(ref);
        c["notSent"] = it == reports.end() ? json::array() : it->second;
        reported.insert(ref);
    }
    for (const auto& [ref, report] : reports)
        if (!report.empty() && !reported.count(ref))
            throw std::logic_error("select_components: component '" + ref +
                                   "' had requirement keys left out of its Kelvin request but no entry in the result");
}

// The Kelvin search requirements for the component `ref` of a Kirchhoff TAS (the request the part drawer
// sends). Throws when the TAS has no such component or the component has no designRequirements seed.
inline json seed_request_for(const json& tas, const std::string& ref) {
    if (!tas.is_object() || !tas.contains("topology") || !tas.at("topology").is_object() ||
        !tas.at("topology").contains("stages") || !tas.at("topology").at("stages").is_array())
        throw std::invalid_argument("kelvin_seed_request: the TAS has no topology.stages[]");
    for (const auto& stage : tas.at("topology").at("stages")) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object() ||
            !stage.at("circuit").contains("components"))
            continue;
        for (const auto& comp : stage.at("circuit").at("components")) {
            if (!comp.is_object() || !comp.contains("name") || comp.at("name") != ref) continue;
            if (!comp.contains("data") || !comp.at("data").is_object() || !comp.at("data").contains("inputs") ||
                !comp.at("data").at("inputs").is_object() ||
                !comp.at("data").at("inputs").contains("designRequirements"))
                throw std::invalid_argument("kelvin_seed_request: component '" + ref +
                                            "' has no inputs.designRequirements seed");
            const json& data = comp.at("data");
            return seed_request(seed_family_of_component(data), data.at("inputs").at("designRequirements"));
        }
    }
    throw std::invalid_argument("kelvin_seed_request: the TAS has no component '" + ref + "'");
}

}  // namespace kelvin_request

namespace api {
namespace detail {
// The selector api::kelvin_select hands the caller's request to: the in-module Kelvin engine in production,
// a recorder in the tests (the request Kelvin receives is otherwise not observable).
using KelvinSelectFn = std::function<nlohmann::json(const std::string& category, const nlohmann::json& requirements,
                                                    const nlohmann::json& options)>;
// api::kelvin_select over `select`: parses the caller's requirements and options and forwards them unchanged.
std::string kelvin_select_via(const KelvinSelectFn& select, const std::string& category,
                              const std::string& reqJson, const std::string& optionsJson);
}  // namespace detail
}  // namespace api
}  // namespace Kirchhoff
