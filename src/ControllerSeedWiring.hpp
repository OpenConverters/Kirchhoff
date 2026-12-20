#pragma once

// Wires the BOM-only controller seeds of a builder-made TAS document to the switches they command (Shannon WP0 B,
// Alf 2026-12-20).
//
// Every builder appends one physicalControl stage per controller seed (req::control_stage: a CTAS designRequirements
// seed, `controller: {}`, sourced by the librarian for the BOM). A physicalControl stage must expose typed ports, and
// TAS validate_topology.py requires every brick port to be wired by a connection. The seed is therefore wired the way
// the real controller is: one pin and one port per switch it commands, each joined by an interStageConnection to that
// switch's gate port in its power stage. With a gate-driver seed in the document (DAB), the gate driver's outputs go
// to the gates and the controller's outputs go to the gate driver's inputs.
//
// Pin names are placeholders of the unbound seed (CTAS names a part's pins from its datasheet); the librarian maps
// them when it binds a part. TasAssembler skips a BOM-only control stage, and each new wire takes the name the
// assembler already gave the gate port, so the deck is unchanged.
//
// Every builder calls wire_controller_seeds on the document it returns, after its stimuli are final (a wrapper that
// rewires an inner builder's document calls it again). It is idempotent: each call first removes the wiring an
// earlier call made, then wires again from the document as it stands.

#include <nlohmann/json.hpp>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {

// One gate signal a controller commands: the power stage, the port of that stage's brick carrying the gate signal,
// and the label the seed's pin and port are named after.
struct SeedDrive {
    std::string stage;
    std::string port;
    std::string label;
};

namespace seed_wiring {

// A wire this file creates takes the name TasAssembler gives an unconnected stage port ("<stage>__<port>"), so the
// gate nodes of the deck keep their names and the deck is unchanged.
inline std::string wire_name(const std::string& stage, const std::string& port) { return stage + "__" + port; }

inline bool is_controller_seed_stage(const nlohmann::json& s) {
    if (s.value("role", "") != "control" || s.value("controlImplementation", "") != "physical") return false;
    if (!s.contains("circuit") || !s.at("circuit").is_object()) return false;
    const auto& comps = s.at("circuit").at("components");
    if (comps.size() != 1) return false;
    const auto& data = comps[0].at("data");
    return data.contains("controller") && data.at("controller").is_object() && data.at("controller").empty();
}

inline std::string seed_category(const nlohmann::json& s) {
    const auto& data = s.at("circuit").at("components")[0].at("data");
    return data.at("inputs").at("designRequirements").at("category").get<std::string>();
}

// The port of `brick` on the net of `sw`'s gate pin; a port "gate_<sw>" is added to that net when it has none.
inline std::string gate_port_of(nlohmann::json& brick, const std::string& stage, const std::string& sw) {
    using nlohmann::json;
    json* gateNet = nullptr;
    size_t hits = 0;
    for (json& net : brick.at("connections"))
        for (const json& ep : net.at("endpoints"))
            if (ep.contains("component") && ep.at("component") == sw && ep.at("pin") == "gate") { gateNet = &net; ++hits; }
    if (hits != 1)
        throw std::logic_error("wire_controller_seeds: switch '" + stage + "." + sw + "' has " + std::to_string(hits) +
                               " gate connections, expected one");
    std::vector<std::string> ports;
    for (const json& ep : gateNet->at("endpoints"))
        if (ep.contains("port")) ports.push_back(ep.at("port").get<std::string>());
    if (ports.size() > 1)
        throw std::logic_error("wire_controller_seeds: the gate net of '" + stage + "." + sw + "' carries " +
                               std::to_string(ports.size()) + " ports, expected at most one");
    if (ports.size() == 1) return ports[0];
    const std::string port = "gate_" + sw;
    for (const json& p : brick.at("ports"))
        if (p.at("name") == port)
            throw std::logic_error("wire_controller_seeds: stage '" + stage + "' already has a port '" + port +
                                   "' on another net");
    brick.at("ports").push_back(json{{"name", port}});
    gateNet->at("endpoints").push_back(json{{"port", port}});
    return port;
}

} // namespace seed_wiring

// The gate signals of the document's pwm / pwmSchedule stimuli, one per driven switch, labelled with the switch name
// (stage-qualified when two stages drive switches of the same name).
inline std::vector<SeedDrive> stimulus_seed_drives(nlohmann::json& tas) {
    using nlohmann::json;
    std::vector<std::pair<std::string, std::string>> driven;
    if (tas.contains("simulation") && tas.at("simulation").contains("stimulus"))
        for (const json& st : tas.at("simulation").at("stimulus")) {
            const std::string type = st.at("waveform").at("type").get<std::string>();
            if (type != "pwm" && type != "pwmSchedule") continue;
            driven.emplace_back(st.at("stage").get<std::string>(), st.at("component").get<std::string>());
        }
    std::map<std::string, int> nameCount;
    for (const auto& [stage, sw] : driven) ++nameCount[sw];
    std::vector<SeedDrive> drives;
    for (const auto& [stage, sw] : driven) {
        json* brick = nullptr;
        for (json& s : tas.at("topology").at("stages"))
            if (s.at("name") == stage && s.contains("circuit") && s.at("circuit").is_object()) brick = &s.at("circuit");
        if (!brick)
            throw std::logic_error("wire_controller_seeds: stimulus of '" + sw + "' names stage '" + stage +
                                   "', which has no inline circuit");
        drives.push_back({stage, seed_wiring::gate_port_of(*brick, stage, sw),
                          nameCount[sw] > 1 ? stage + "_" + sw : sw});
    }
    return drives;
}

// Removes the seeds' interStageConnection wiring only: their endpoints in every interStageConnection and the wires
// wire_controller_seeds created (a wire left with at most one terminal once its seed endpoints are gone). The seeds keep their own ports and brick nets, so the document stays schema-valid.
// For a wrapper that restructures an inner builder's stages (interleave_stage), which then wires again.
inline void unwire_controller_seeds(nlohmann::json& tas) {
    using nlohmann::json;
    std::set<std::string> seedNames;
    for (const json& s : tas.at("topology").at("stages"))
        if (seed_wiring::is_controller_seed_stage(s)) seedNames.insert(s.at("name").get<std::string>());
    json& iscs = tas.at("topology").at("interStageConnections");
    json kept = json::array();
    for (json& c : iscs) {
        json eps = json::array();
        for (const json& ep : c.at("endpoints"))
            if (!(ep.contains("stage") && seedNames.count(ep.at("stage").get<std::string>()))) eps.push_back(ep);
        // A wire that only joined a seed to (at most) one other terminal is one this file created: it goes.
        if (eps.size() != c.at("endpoints").size() && eps.size() <= 1) continue;
        c["endpoints"] = eps;
        kept.push_back(c);
    }
    iscs = kept;
}

// Wires every controller seed of `tas` to `drives` (see the header comment). A document with seeds and no drive, two
// controller seeds besides a gate driver, or a gate driver without a controller is a builder bug: std::logic_error.
inline void wire_controller_seeds(nlohmann::json& tas, const std::vector<SeedDrive>& drives) {
    using nlohmann::json;
    json& stages = tas.at("topology").at("stages");
    json* controllerSeed = nullptr;
    json* driverSeed = nullptr;
    std::set<std::string> seedNames;
    for (json& s : stages) {
        if (!seed_wiring::is_controller_seed_stage(s)) continue;
        seedNames.insert(s.at("name").get<std::string>());
        json*& slot = seed_wiring::seed_category(s) == "gateDriver" ? driverSeed : controllerSeed;
        if (slot) throw std::logic_error("wire_controller_seeds: two seeds of one kind ('" +
                                         slot->at("name").get<std::string>() + "', '" + s.at("name").get<std::string>() + "')");
        slot = &s;
    }
    if (seedNames.empty()) return;
    if (!controllerSeed) throw std::logic_error("wire_controller_seeds: a gate-driver seed without a controller seed");
    if (drives.empty()) throw std::logic_error("wire_controller_seeds: controller seed with no switch to command");

    // Remove an earlier call's wiring: the seeds' endpoints in every interStageConnection and the wires this function
    // created (unwire_controller_seeds), then the seeds' own pins, ports and connections.
    unwire_controller_seeds(tas);
    json& iscs = tas.at("topology").at("interStageConnections");
    for (json* seed : {controllerSeed, driverSeed}) {
        if (!seed) continue;
        (*seed)["ports"] = json::array();
        (*seed)["circuit"]["ports"] = json::array();
        (*seed)["circuit"]["connections"] = json::array();
    }

    auto add_terminal = [](json& seed, const std::string& port, const std::string& pin) {
        const std::string comp = seed.at("circuit").at("components")[0].at("name").get<std::string>();
        seed["circuit"]["ports"].push_back(json{{"name", port}});
        seed["circuit"]["connections"].push_back(json{{"name", port}, {"endpoints", json::array({
            json{{"component", comp}, {"pin", pin}}, json{{"port", port}}})}});
        seed["ports"].push_back(json{{"port", port}, {"type", "control"}});
    };
    auto join = [&](const std::string& wireName, const json& existing, const json& added) {
        for (json& c : iscs)
            for (const json& ep : c.at("endpoints"))
                if (ep == existing) { c["endpoints"].push_back(added); return; }
        iscs.push_back(json{{"name", wireName}, {"kind", "wire"},
                            {"endpoints", json::array({existing, added})}});
    };

    json& gateSide = driverSeed ? *driverSeed : *controllerSeed;
    const std::string gateSideName = gateSide.at("name").get<std::string>();
    std::set<std::string> labels;
    for (const SeedDrive& d : drives) {
        if (!labels.insert(d.label).second)
            throw std::logic_error("wire_controller_seeds: two drives labelled '" + d.label + "'");
        add_terminal(gateSide, "gate_drive_" + d.label, "gate_" + d.label);
        join(seed_wiring::wire_name(d.stage, d.port),
             json{{"stage", d.stage}, {"port", d.port}}, json{{"stage", gateSideName}, {"port", "gate_drive_" + d.label}});
        if (driverSeed) {
            add_terminal(*controllerSeed, "gate_command_" + d.label, "gate_" + d.label);
            add_terminal(*driverSeed, "gate_input_" + d.label, "in_" + d.label);
            iscs.push_back(json{{"name", seed_wiring::wire_name(controllerSeed->at("name").get<std::string>(),
                                                                "gate_command_" + d.label)},
                                {"kind", "wire"},
                                {"endpoints", json::array({
                                    json{{"stage", controllerSeed->at("name")}, {"port", "gate_command_" + d.label}},
                                    json{{"stage", gateSideName}, {"port", "gate_input_" + d.label}}})}});
        }
    }
}

// The common case: the seeds command the switches the document's stimuli drive.
inline void wire_controller_seeds(nlohmann::json& tas) {
    const std::vector<SeedDrive> drives = stimulus_seed_drives(tas);
    wire_controller_seeds(tas, drives);
}

} // namespace Kirchhoff
