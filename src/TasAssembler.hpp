#pragma once

// TasAssembler — the generic "TAS module method to generate the circuit": walk ANY TAS topology
// document (topology.stages[] each instantiating a CIAS brick of PEAS parts, wired by
// interStageConnections[]), expand every component via its per-family to_cias generator, flatten the
// two-level net namespace (stage-local brick nets + inter-stage nets), and emit a runnable ngspice
// deck (cards via the CIAS converter + a testbench synthesized from inputs + simulation.stimulus).
//
// This generalizes the flyback-specific builder. It lives in Kirchhoff for now (Kirchhoff links all family +
// CIAS libs); Phase 7 moves it to TAS/src as the canonical TAS method. Realizes decision 5 (CIAS/
// the orchestrator expands non-ideal components via the family to_cias).
//
// Net flattening:
//   * inter-stage connections group (stage,port) pairs into one node; externalPort named *GND* -> "0",
//     other externalPort/wire -> the connection name (Vin/Vout/sw_node/...).
//   * a stage's brick connection that exposes a grouped port uses that node; otherwise it is a
//     stage-internal node "<stage>__<connection>".
//   * each (stage,component,pin) maps to its node; component pins == the atom terminals from to_cias.

#include <nlohmann/json.hpp>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>
#include "Fidelity.hpp"

namespace Kirchhoff {

// Why the assembler itself refused a component (the family converters throw their own typed errors).
// Callers branch on this enum, never on the message text.
enum class AssemblerErrorReason {
    CatalogueDirectoryRequired,  // a component's data is a catalogue URI, and no catalogue directory was given
    MissingField,                // a value the lowering needs is not stated; fields() names it
    UnsupportedFamily,           // a part family the assembler has no lowering for (e.g. a gas-discharge tube)
    AmbiguousTimingComponent     // several resistors (or capacitors) sit on a controller's oscillator programming pin
};

class AssemblerError : public std::runtime_error {
public:
    AssemblerError(AssemblerErrorReason reason, std::vector<std::string> fields, const std::string& message)
        : std::runtime_error(message), reason_(reason), fields_(std::move(fields)) {}
    AssemblerErrorReason reason() const { return reason_; }
    const std::vector<std::string>& fields() const { return fields_; }
private:
    AssemblerErrorReason reason_;
    std::vector<std::string> fields_;
};

/**
 * @brief Turn any TAS topology document into a runnable ngspice deck.
 *
 * This is the generic simulate step of the Kirchhoff pipeline. It accepts the
 * TAS document produced by any `build_<topology>_tas(...)` (or a hand-written
 * one) and returns a complete ngspice netlist, including a `.control` block that
 * runs the transient analysis and measures the output voltage — so the returned
 * text can be simulated directly with `ngspice -b <file>`.
 *
 * @param tasDoc   A TAS document: `inputs` (designRequirements + operatingPoints),
 *                 `topology` (stages[] of CIAS bricks + interStageConnections[]),
 *                 and `simulation` (analyses + stimulus).
 * @param fidelity How each component is modelled (see PEAS::Fidelity): use
 *                 `Origin::REQUIREMENTS` for an ideal-component deck; the assembler
 *                 upgrades individual components to real models where parts are bound.
 * @return The ngspice deck as a string.
 */
std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity);

/**
 * @brief The SAME assembly rendered in the LTspice dialect (a second SPICE backend).
 *
 * Identical circuit, different simulator target — this demonstrates that the CIAS intermediate
 * representation is simulator-AGNOSTIC and the lowering is not ngspice-specific. Almost every card is
 * byte-identical; the dialect-specific pieces are the behavioural ternary (`if()` vs `?:`) and the
 * batch/measurement convention (deck-level `.meas` vs an ngspice `.control` block). Run with
 * `wine LTspice.exe -b -Run <file>`; see tests/test_ltspice_backend.cpp for the cross-simulator check.
 */
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity);

/**
 * @brief tas_to_ngspice for a document whose brick components name catalogue parts by URI
 *        ("TAS/data/<catalogue>.ndjson?partNumber=<part number>").
 *
 * Every URI is resolved IN MEMORY against `<catalogueDir>/<catalogue>.ndjson` (exact match on the
 * record's datasheetInfo.part.partNumber or manufacturerInfo.reference; see CatalogueResolver.hpp) before
 * the deck is assembled. The resolved document is never written or returned. Throws
 * Kirchhoff::CatalogueUriException (reason enum: Malformed / UnknownCatalogue / NotFound / Ambiguous) when
 * any URI cannot be resolved. An empty catalogueDir is the two-argument overload.
 */
std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity,
                           const std::string& catalogueDir);
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity,
                           const std::string& catalogueDir);

/**
 * @brief Caller-injected leakage source (ABT #2705, Alf 2026-12-01 round 3).
 *
 * Called for a bound common-mode choke whose record states no leakageInductance, with the whole PEAS magnetic
 * record and the frequency (Hz) to evaluate at. Returns one leakage inductance per secondary (secondary 1..n,
 * henries), each referred to the primary as the short-circuit inductance Lp*(1 - k^2): what MKF's
 * calculate_leakage_inductance(magnetic_autocomplete(record), f, 0) returns per winding after the source winding.
 * It THROWS when it cannot compute the value. Kirchhoff never computes leakage itself: MKF (which links
 * Kirchhoff) passes its own; PyKirchhoff takes a Python callable (scripts/pyom_leakage.py wraps PyOpenMagnetics).
 *
 * The frequency is the design's switching frequency: inputs.designRequirements.switchingFrequency (resolved
 * with the PEAS resolver) when stated, else the frequency of the deck's pwm stimuli when they all agree; with
 * neither, a choke that needs the provider throws AssemblerError(MissingField).
 */
using LeakageProvider = std::function<std::vector<double>(const nlohmann::json& magneticRecord, double frequencyHz)>;

struct AssemblyOptions {
    std::string catalogueDir;          // empty: no catalogue URI resolution
    LeakageProvider leakageProvider;   // empty: a CMC without stated leakage throws MAS LeakageUnavailable
};

std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options);
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options);

/**
 * @brief Why a controller was left out of the deck and kept for the BOM only (ABT #2705, Alf 2026-12-01 round 4).
 *
 * A role:control stage is skipped when none of its controllers can be lowered: no controller.behavioral block, no
 * AAS analog law, and not a shunt regulator / gate driver CTAS lowers from its record. Inside a control stage that
 * IS rendered (it holds a law or a record-lowered controller), a law-less controller is skipped while a pwm stimulus
 * drives the gate. Each skipped controller is reported, never dropped silently. Callers switch on the enum.
 */
enum class BomOnlyReason {
    MissingBehavioralModel   // no behavioral block, and its category is not lowered from the record
};
const char* to_string(BomOnlyReason reason);

struct BomOnlyController {
    std::string stage;                 // the TAS stage name
    std::string component;             // the component ref inside the stage's brick
    BomOnlyReason reason;
    std::vector<std::string> missing;  // document paths that would make it lowerable, e.g. "controller.behavioral"
};

struct AssemblyReport {
    std::vector<BomOnlyController> bomOnlyControllers;
};

// The same assembly, also filling `report` (cleared first) with what was left out of the deck.
std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report);
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report);

} // namespace Kirchhoff
