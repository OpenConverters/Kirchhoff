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

} // namespace Kirchhoff
