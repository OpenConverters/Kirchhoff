#pragma once

// The gate drive Kirchhoff's own topology builders state on every pwm stimulus they write.
//
// A TAS pwmWaveform states its two drive levels and the node they are measured from (onLevel, offLevel,
// reference are schema-required; nothing is implied). The builders drive their ideal power switches, whose
// model is Ron/Vth only, with a 0 V -> 5 V pulse from ground: the levels every builder-made deck has been
// simulated with. This writes those levels explicitly; it is a design choice of the builders' simulation,
// not a fact about any part.
//
// The CIAS switch is controlled by its gate-to-SOURCE voltage (nChannel: on when V_GS > Vt), so the drive is
// measured from the switch's own source: a switch whose source sits on the deck's ground keeps the ground
// reference, any other switch (a buck's high side, a bridge's upper leg, a floating secondary rectifier) is
// driven from its source pin. Every builder calls reference_ideal_gate_drives(tas) on the document it
// returns, after its topology and stimuli are final (a wrapper that rewires an inner builder's document calls
// it again); the reference is recomputed from the wiring each time, so it can never go stale.

#include "ControllerSeedWiring.hpp"
#include "NgspiceNodes.hpp"

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace Kirchhoff {

inline constexpr double kIdealGateOnLevel = 5.0;    // V, from ground, while the switch is commanded on
inline constexpr double kIdealGateOffLevel = 0.0;   // V, from ground, for the rest of the period

inline void set_ideal_gate_drive(nlohmann::json& waveform) {
    waveform["onLevel"] = kIdealGateOnLevel;
    waveform["offLevel"] = kIdealGateOffLevel;
    waveform["reference"] = nlohmann::json{{"kind", "ground"}};
}

// For every pwm stimulus of a builder-made document: reference the drive to the driven switch's source pin,
// unless that source is the deck's ground node. The levels are untouched. A stimulus whose stage, inline
// circuit or source net cannot be found is a builder bug and throws std::logic_error.
inline void reference_ideal_gate_drives(nlohmann::json& tas) {
    using nlohmann::json;
    if (!tas.contains("simulation") || !tas.at("simulation").contains("stimulus")) return;
    const ngnodes::InterStage is = ngnodes::read_inter_stage(tas.at("topology"));
    for (json& st : tas.at("simulation").at("stimulus")) {
        json& wf = st.at("waveform");
        if (wf.at("type").get<std::string>() != "pwm") continue;
        const std::string stage = st.at("stage").get<std::string>();
        const std::string comp = st.at("component").get<std::string>();
        const json* brick = nullptr;
        for (const json& s : tas.at("topology").at("stages"))
            if (s.at("name").get<std::string>() == stage) brick = &s.at("circuit");
        if (!brick || !brick->is_object())
            throw std::logic_error("reference_ideal_gate_drives: stimulus of '" + comp + "' names stage '" + stage +
                                   "', which has no inline circuit in this document");
        const std::string node = ngnodes::node_of_pin(stage, comp, "source", ngnodes::read_brick_nets(*brick), is);
        if (node.empty())
            throw std::logic_error("reference_ideal_gate_drives: '" + stage + "." + comp +
                                   "' has no source pin on any net of its stage circuit");
        if (node == "0") wf["reference"] = json{{"kind", "ground"}};
        else             wf["reference"] = json{{"kind", "componentPin"}, {"component", comp}, {"pin", "source"}};
    }
}

// An ideal isolated gate driver, stated as an explicit element of the brick (Alf 2026-12-03). A switch whose source
// floats (a synchronous rectifier's upper leg, Vienna's common-source pair) and whose gate signal comes from a
// CONTROL STAGE cannot take that signal directly: the control stage's outputs are measured from ground, and the
// switch is controlled by its gate-to-source voltage. A real converter puts an isolated gate driver in between;
// the builders place an ideal one, expressed in the existing PEAS vocabulary as a behavioral 'controlled' source:
// a unity-gain voltage-controlled voltage source whose output, between its pins out and outReference, repeats the
// voltage between its pins in and inReference. Nothing flows between the two sides, so it is galvanically
// isolated; the levels the switch sees are the control signal's own (5 V / 0 V). CIAS emits it as a native E.
inline constexpr const char* kIdealIsolatedGateDriverExpression = "(1)*v(in,inReference)";

inline nlohmann::json ideal_isolated_gate_driver() {
    using nlohmann::json;
    return json{{"behavioral", {{"nature", "controlled"},
                                {"output", {{"quantity", "voltage"},
                                            {"across", json::array({"out", "outReference"})},
                                            {"expression", kIdealIsolatedGateDriverExpression}}}}},
                {"inputs", {{"designRequirements", {{"name", "ideal isolated gate driver"}}}}}};
}

// Puts an ideal isolated gate driver (component "GD<switch>") between switch `sw` of `brick` and the control signal
// on its gate net: the switch's gate endpoint on that net becomes the driver's input pin; the driver's inReference
// joins `controlReferenceNet` (the net the control signal is measured from); its output drives the switch's own new
// net gate_<sw>, measured from the net of the switch's source pin. A switch, gate or source endpoint, or reference
// net that is not found exactly once is a builder bug and throws std::logic_error.
inline void insert_ideal_isolated_gate_driver(nlohmann::json& brick, const std::string& sw,
                                              const std::string& controlReferenceNet) {
    using nlohmann::json;
    const std::string drv = "GD" + sw;
    auto is_pin = [&](const json& ep, const char* pinName) {
        return ep.contains("component") && ep.at("component") == sw && ep.at("pin") == pinName; };
    json* gateNet = nullptr; json* sourceNet = nullptr; json* refNet = nullptr;
    size_t gateHits = 0, sourceHits = 0, refHits = 0;
    for (json& net : brick.at("connections")) {
        for (const json& ep : net.at("endpoints")) {
            if (is_pin(ep, "gate")) { gateNet = &net; ++gateHits; }
            if (is_pin(ep, "source")) { sourceNet = &net; ++sourceHits; }
        }
        if (net.at("name") == controlReferenceNet) { refNet = &net; ++refHits; }
    }
    if (gateHits != 1 || sourceHits != 1 || refHits != 1)
        throw std::logic_error("insert_ideal_isolated_gate_driver: switch '" + sw + "' needs exactly one gate net (" +
                               std::to_string(gateHits) + "), one source net (" + std::to_string(sourceHits) +
                               ") and one reference net '" + controlReferenceNet + "' (" + std::to_string(refHits) + ")");
    if (gateNet == sourceNet)
        throw std::logic_error("insert_ideal_isolated_gate_driver: switch '" + sw + "' has its gate on its source net");
    for (json& ep : gateNet->at("endpoints"))
        if (is_pin(ep, "gate")) ep = json{{"component", drv}, {"pin", "in"}};
    refNet->at("endpoints").push_back(json{{"component", drv}, {"pin", "inReference"}});
    sourceNet->at("endpoints").push_back(json{{"component", drv}, {"pin", "outReference"}});
    brick.at("components").push_back(json{{"name", drv}, {"data", ideal_isolated_gate_driver()}});
    brick.at("connections").push_back(json{{"name", "gate_" + sw}, {"endpoints", json::array({
        json{{"component", sw}, {"pin", "gate"}}, json{{"component", drv}, {"pin", "out"}}})}});
}

} // namespace Kirchhoff
