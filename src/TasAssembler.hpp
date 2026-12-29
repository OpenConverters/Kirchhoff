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
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "CasConverter.hpp"   // CAS::EsrSource
#include "CtasConverter.hpp"  // CTAS::FrequencyRangeStatus
#include "Fidelity.hpp"
#include "MasConverter.hpp"   // MAS::ChipBeadModel
#include "SasConverter.hpp"   // SAS::DiodeCardFit, SAS::DiodePointCard, SAS::SemiconductorStandIn

namespace Kirchhoff {

// Why the assembler itself refused a component (the family converters throw their own typed errors).
// Callers branch on this enum, never on the message text.
enum class AssemblerErrorReason {
    CatalogueDirectoryRequired,  // a component's data is a catalogue URI, and no catalogue directory was given
    MissingField,                // a value the lowering needs is not stated; fields() names it
    UnsupportedFamily,           // a part family the assembler has no lowering for (e.g. a gas-discharge tube)
    AmbiguousTimingComponent,    // several resistors (or capacitors) sit on a controller's oscillator programming pin
    // ABT #2730 (CTAS c633e52: a catalogue controller's f_SW and R_i come from the circuit)
    ProgrammingComponentNotFound, // no resistor (or capacitor) the oscillator programming needs sits on the pin
    CurrentSenseShuntNotFound,   // the current-sense pin's net reaches (through series filter resistors) no shunt
                                 // that carries switch current to the controller's ground (low side) or from a rail
                                 // wired to another controller pin (high side); fields() names the pin
    CurrentSenseShuntAmbiguous,  // it reaches shunts on more than one pair of nets (parallel shunts on ONE pair are
                                 // combined); fields() names the pin
    ControllerGroundAmbiguous,   // the controller's ground pins sit on different nets; fields() names them
    ConflictingPinWiring,        // a part-form controller is wired by both a datasheet pin and the leaf port that pin
                                 // becomes (isenseP / isenseM / rampInP / rampInM / slopeCurrentP / slopeCurrentM);
                                 // fields() names the leaf port
    NoReferencePeriod,           // no pwm stimulus, no line frequency and not exactly one rendered controller
                                 // frequency; fields() names the controllers left out of the deck ("stage.ref")
    PinNotExposed,               // a brick wires a component pin its lowered leaf does not have (e.g. a catalogue
                                 // controller's SS / drive pins, which no lowering models); fields() = {"stage.ref.pin"}.
                                 // Also: a pwm stimulus's gate is reachable by no node the source can use: a top-level
                                 // (ground / node) reference with the gate on no stage port, or a gate pin no
                                 // connection of its stage wires; fields() = {"stage.component.signal"}
    CurrentSenseShuntNotOnPowerInput, // a shunt on the current-sense path ends neither on the controller's ground (low
                                 // side) nor on a power-stage input port (high side: the converter's input rail, a
                                 // powerStage's inputPort as joined by interStageConnections); fields() = {"stage.ref.pin"
                                 // of the sense pin, "stage.shunt"}  (Alf 2026-12-02)
    GateSupplyNotDriven,         // the gate outputs of a controller swing to a vin / vcc pin whose net nothing charges from
                                 // the converter's input, and its record states no regulator of its own for that pin
                                 // (electrical.biasRegulator): every gate would stay near 0 V; fields() = {"stage.ref.pin"}
    CurrentSenseShuntNotInMainSwitch, // the controller's main switch is the high side of a synchronous pair and the
                                 // current-sense shunt is in the low side, whose current is the rectifier's, not the main
                                 // switch's, and the part does not emulate the current (currentSense.rampPin); fields() =
                                 // {"stage.ref.pin" of the sense pin, "stage.shunt"}
    ErrorAmplifierOutputUnclamped, // the circuit closes a SWITCHING loop through a part's internal error amplifier (its
                                 // gate output reaches a semiconductor), and the record prints no COMP output levels to
                                 // clamp it to (the CTAS schema has no such field): the loop would run unclamped.
                                 // fields() = {"stage.ref.<COMP pin>", "manufacturerInfo.datasheetInfo.electrical.
                                 // errorAmplifier"}  (Alf 2026-12-02)
    // A pwm stimulus states its drive (TAS pwmWaveform onLevel / offLevel / reference); PinNotExposed above also
    // covers an unreachable stimulus gate:
    StimulusReferenceNotFound,   // reference names a component pin, "<stage>.<net>" or node that does not exist;
                                 // fields() = {"simulation.stimulus[i].waveform.reference"}
    InvalidStimulus,             // onLevel == offLevel: not a drive; fields() names both
    DeadTimeExceedsOnTime,       // a pwm stimulus's deadTime (the delay before its turn-on edge, taken out of the
                                 // dutyCycle fraction) is at least the commanded on-time dutyCycle / frequency, for
                                 // 0 < dutyCycle < 1: the switch would never turn on; fields() = {".deadTime",
                                 // ".dutyCycle"} of simulation.stimulus[i].waveform  (Shannon WP0 B6)
    UnsupportedStimulus,         // a stimulus form the emitter does not lower (an unknown reference kind, a
                                 // "<stage>.<net>" reference in another stage than the stimulus's own; a drive on a
                                 // switch that is not pwm, e.g. constant / pwmSchedule / event, fields() =
                                 // {"simulation.stimulus[i].waveform.type"}; a stimulus limited to some operating
                                 // points, fields() = {"simulation.stimulus[i].operatingPoints"}; a node stimulus whose waveform is not
                                 // constant, or whose reference is a top-level node)
    StimulusTargetNotFound,      // a node stimulus (TAS nodeStimulus, signal voltage; ruling 167 of ABT #3049) names a
                                 // net that is no connection of its stage, a component pin that neither a connection
                                 // nor a card of the stage's subcircuit uses, or a stage not rendered into the deck;
                                 // fields() = {"simulation.stimulus[i].target"}
    InitialConditionNodeNotFound, // simulation.initialConditions names a node the assembled netlist does not have;
                                 // fields() = {"simulation.initialConditions[i].node"}
    AmbiguousSwitchingFrequency, // a part is lowered at the converter's switching frequency, the design states none and
                                 // drives no pwm stimulus, and its controllers' clocks (from their R_T / C_T) differ:
                                 // no single frequency. fields() = {"stage.ref"} of every clocked controller
                                 // (ABT #3539, ruling 20 of ABT #3049)
    // ABT #3541 (CTAS 83ccfde: converter ICs with integrated switches)
    ModeSelectLevelUnknown,      // the part's electrical.modePin.pin is tied (directly or through 0 ohm) neither to
                                 // the controller's ground nor to one of its vin / vcc pins, or to both;
                                 // fields() = {"stage.ref.pin"}
    PowerGoodNetLoaded,          // a four-switch buck-boost's open-drain power-good pin drives a net that holds more than
                                 // pull-up resistors (the flag is not modelled, so nothing may read it); fields() =
                                 // {"stage.ref.<PGOOD pin>"}  (ABT #3543)
    // ABT #3049: a design with several outputs solves a converter IC's timing law at the output the IC regulates, the
    // output terminal its feedback pin reaches through resistors. fields() = {"stage.ref.<FB pin>", reached outputs...}
    RegulatedOutputNotFound,     // the feedback pin reaches no output terminal
    RegulatedOutputAmbiguous,    // it reaches more than one
    // ABT #3049: an IC whose ground pins sit on a rail other than node 0 (an inverting Fly-Buck / buck-boost) regulates
    // the divider's far end relative to that rail, and its timing law reads the voltages relative to it.
    RegulatedRailVoltageUnknown, // the rail states no output voltage and the divider is not one resistor from FB to the
                                 // rail and one to the far end, to read it from V_REF; fields() = {"stage.ref.<FB pin>"}
    RegulatedVoltageNotPositive, // the IC's ground rail is not below the net it regulates; fields() =
                                 // {"stage.ref.<FB pin>", the output terminal on the IC's ground net, if any}
    // ABT #3049: a controller with no R_T / C_T on its oscillator programming pin takes its clock from the controller whose
    // sync output (pins[] function syncOut) drives the pin, directly or through one series resistor / capacitor.
    SynchronizationSourceAmbiguous,  // several sync outputs drive it; fields() = {"stage.ref.<pin>", each driving pin}
    SynchronizationLoop,             // the controllers clock each other; fields() = {"stage.ref" around the loop}
    SynchronizationSourceClockless,  // the driving controller has no fixed clock; fields() = {the driven pin, the driving pin}
    SynchronizationFrequencyUnknown, // the circuit configures the part, or the one driving it, for a sync-to-switching
                                     // ratio or a disabled sync output its record does not state; fields() = the pins /
                                     // record fields that select it
    SlaveErrorAmplifierNotModelled,  // a synchronised slave's feedback pin is tied to its supply, which disables its error
                                     // amplifier, and its record does not state that (electrical.errorAmplifier.disable),
                                     // or the scheme's leaf has no input for an outside COMP voltage. fields() =
                                     // {"stage.ref.<FB pin>"}
    ErrorAmplifierDisableUndetermined, // the pin that switches the amplifier off is tied to a supply, and that does not
                                       // settle it: the supply's voltage is unknown or not above the printed maximum, or
                                       // the record prints no maximum. fields() = {"stage.ref.<pin>"}, and the record's
                                       // aboveVoltage.maximum when it is absent
    DeviceCurrentsUnknown,             // DeviceCurrents::SAVED and the netlist holds a device whose terminal currents ngspice's
                                       // tables are not mapped here (a MOS model level other than 1/2/3/6/9 / BSIM3 / BSIM4, an
                                       // m-device whose model card is not in the deck, a .include / .lib the deck pulls in);
                                       // fields() = {the flattened device name}  (ruling 177 of ABT #3049)
    InvalidAssemblyOption,             // AssemblyOptions::controllers names no catalogue controller the deck renders, or its
                                       // JSON form is malformed; fields() = {"controllers.<stage>.<component>[.<key>]"}.
                                       // AssemblyOptions::semiconductorStandIns names no semiconductor the deck lowers;
                                       // fields() = {"semiconductorStandIns.<component>"}
    ComponentNotSchemaConformant,      // a component document does not parse into the typed structs its family converter
                                       // reads it through, which are generated from the schema copies this build pins
                                       // (deps/RAS, deps/CAS, deps/SAS + deps/PEAS); typically a record using an enum
                                       // value added to the schemas after those pins. fields() = {the document path that
                                       // failed, e.g. "resistor", "inputs.designRequirements", "semiconductor.mosfet"};
                                       // located on the component. Checked for every component before any lowering
                                       // (EmbeddedSchema.hpp).
    RegulatedOutputVoltageUnknown,     // ruling 216: a constant-on-time law reads V_OUT from the circuit's regulation
                                       // setpoint (CTAS onTimeLaw.outputVoltageFrom 'regulationSetpoint'), and the circuit
                                       // does not give it as V_REF x the feedback divider: the part wires no single feedback
                                       // pin, or its pin carries other than nothing / one resistor to the IC's ground and one
                                       // to another net, or the bottom resistor is not > 0 ohm. fields() =
                                       // {"stage.ref.<FB pin>"} (each feedback pin when none or several are wired)
    // Alf ruling 218 (CTAS e71d7b6): what the circuit puts on each electrical.configurationPins pin, the strap CTAS selects
    // the printed row by (CtasContext::configurationStraps). fields() = {"stage.ref.<pin>"}
    UnsupportedStrap,                  // the pin's net is not one of the four readable straps: it is not on the analog
                                       // ground / node 0, not on a supply rail, not unconnected, and not exactly one
                                       // resistor to the analog ground with nothing else on it (a divider, a resistor to a
                                       // rail, several resistors, a capacitor beside the resistor, another part)
    StrapLevelUnknown,                 // the pin is tied to a supply rail and its level cannot be told high: the rail's
                                       // steady level before the part starts is not known (an output rail, a rail with no
                                       // known source), the record prints no tiedHigh threshold for the pin (fields() also
                                       // names electrical.configurationPins[<i>]), or the rail's least level is below it
    ClamplessSoftStartNeedsInitialConditions // Alf ruling 233: a catalogue controller's soft start charges its pin from a
                                       // current source with no printed clampVoltage (CTAS SoftStartModel, ruling 225:
                                       // LM5117 / LM25117), so the pin has no DC operating point, and the deck would solve
                                       // one: the document states no simulation.initialConditions (no uic), or
                                       // initialStateMode OPERATING_POINT_HELD. fields() = {"stage.ref.<SS pin>",
                                       // "simulation.initialConditions"}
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

// The TAS component a typed refusal was raised for (ABT #3539). The family converters do not know which component of
// the TAS they lower, so the assembler rethrows each family's typed refusal (SAS / CAS / RAS / MAS / CTAS / CIAS
// *ConversionError, and its own AssemblerError from a component's lowering) as Located<E>: still an E, so every catch
// of the family type keeps working, and also a ComponentLocation, which the api reports as data.component /
// data.stage (ApiError.hpp). component() is the ref exactly as PEAS::Fidelity::componentOrigins keys it (the
// component's name in its brick, e.g. "Q1"), so a caller can override that component's fidelity on the typed field.
// The innermost location wins: a refusal already located is never relabelled by an enclosing lowering.
class ComponentLocation {
public:
    ComponentLocation(std::string stage, std::string component)
        : stage_(std::move(stage)), component_(std::move(component)) {}
    virtual ~ComponentLocation() = default;
    const std::string& stage() const noexcept { return stage_; }          // topology.stages[].name
    const std::string& component() const noexcept { return component_; }  // the ref in that stage's brick
private:
    std::string stage_, component_;
};

template <class E>
class Located : public E, public ComponentLocation {
public:
    Located(const E& e, std::string stage, std::string component)
        : E(e), ComponentLocation(std::move(stage), std::move(component)) {}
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
 *        ("TAS/data/<catalogue>.ndjson?partNumber=<part number>[&manufacturer=<name>]").
 *
 * Every URI is resolved IN MEMORY against `<catalogueDir>/<catalogue>.ndjson` (exact match on the
 * record's datasheetInfo.part.partNumber or manufacturerInfo.reference, and manufacturerInfo.name when the
 * URI states a manufacturer; see CatalogueResolver.hpp) before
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

/**
 * @brief Whether an ngspice deck records every device's terminal current (ABT #3013).
 *
 * SAVED emits `.options savecurrents`: ngspice then keeps an @dev[i] vector per device terminal (the per-component
 * waveforms and the api's simulate_ngspice summary read them). NOT_SAVED leaves it out, for a caller that reads only
 * node voltages and voltage-source / inductor branch currents, which ngspice saves either way: the run is the same
 * (same time points, same values), with fewer vectors (deck_019: 35 instead of 68, peak RSS 764 MB instead of 1452). The LTspice
 * dialect has no such option and ignores this.
 */
enum class DeviceCurrents { SAVED, NOT_SAVED };

/**
 * @brief The `.save` vectors of every device terminal current in an ngspice netlist (ruling 177 of ABT #3049).
 *
 * What DeviceCurrents::SAVED writes instead of `.options savecurrents`. ngspice's savecurrents (inp.c,
 * inp_savecurrents) saves @m[id] @m[is] @m[ig] @m[ib] for EVERY m-device whatever its model, and a VDMOS has no ib
 * (vdmos.c asks id, is, ig only); unpatched libngspice then dies in sh_ExecutePerLoop. This walks the netlist the way
 * ngspice flattens it (device `r1` in instance `x1` of a subcircuit is `r.x1.r1`, nested `r.x1.x2.r1`) and names, per
 * device, the same vectors savecurrents names, minus the ones the device's ngspice ask table does not offer:
 * r/c/l/b/f/g/w/s [i], i [current], d [id], q [ic ie ib is], j [id is ig igd], m: VDMOS [id is ig], MOS levels
 * 1/2/6 [id is ig ib], 3/9 [id is ig ib] (OPU), BSIM3 (8/49) and BSIM4 (14/54) [id]. Anything else throws
 * AssemblerError(DeviceCurrentsUnknown). Vector names are lower case, as ngspice reports them. The first line is
 * the title; `.control`..`.endc` is skipped.
 */
std::vector<std::string> device_current_saves(const std::string& netlist);

// What the record of a catalogue controller does not hold and the circuit does not show. Nothing here has a default: a
// value the lowering needs and this does not state is refused by CTAS.
struct ControllerSettings {
    // V: the levels the gate output swings between, for a part whose record states no electrical.gateDrive.outputLevels.
    // With outputLevels stated, CTAS refuses them (DesignValueOnPart).
    std::optional<double> driveHigh, driveLow;
    // CtasContext::vendorModelValues: values read from the vendor's own simulation model for quantities the sheet does
    // not print, under the key VendorModelValueNotStored names.
    std::map<std::string, double> vendorModelValues;
};

/**
 * @brief How a deck that states initial conditions (TAS simulation.initialConditions) starts its transient (Alf
 *        2026-12-19, ruling 165).
 *
 * SKIP_OPERATING_POINT is the TAS realisation (.ic + `.tran ... uic`): ngspice computes no operating point, every node the
 * conditions do not name starts at 0 V. OPERATING_POINT_HELD states the same `.ic` lines without uic: ngspice first solves
 * a DC operating point with those nodes held at their stated voltages, and the transient starts from it, so a node no
 * condition names (a capacitor-free diode-OR node fed from a held output) starts consistent with its neighbours. A caller
 * choice, like semiconductorStandIns; the TAS document is the same. If that operating point does not converge, the run
 * fails (ngspice's status); nothing falls back to uic.
 */
enum class InitialStateMode { SKIP_OPERATING_POINT, OPERATING_POINT_HELD };

struct AssemblyOptions {
    std::string catalogueDir;          // empty: no catalogue URI resolution
    LeakageProvider leakageProvider;   // empty: a CMC without stated leakage throws MAS LeakageUnavailable
    // The analysis junction temperature [degC] every DATASHEET semiconductor is lowered at (SAS curve families, body
    // diode and forward-curve fits). Stated by the CALLER; NO default (Alf 2026-12-08): unset, SAS refuses every
    // DATASHEET semiconductor with SasErrorReason::JunctionTemperatureNotStated. Ideal (REQUIREMENTS) semiconductors
    // never read it. The forms without AssemblyOptions state none.
    std::optional<double> junctionTemperature;
    DeviceCurrents deviceCurrents = DeviceCurrents::SAVED;   // what the overloads without options emit
    // s: how fast the sample-and-hold of an emulated current sense (CTAS currentSense.rampPin, LM5117) follows its input
    // (CtasContext::sampleTimeConstant). A setting of the simulation, NO default: unset, CTAS refuses such a part
    // (MissingSimulationSetting). Other parts never read it.
    std::optional<double> sampleTimeConstant;
    // Per catalogue controller, keyed "<stage>.<component>". A key no rendered catalogue controller has is refused
    // (InvalidAssemblyOption).
    std::map<std::string, ControllerSettings> controllers;
    // Per semiconductor, keyed by its component ref as PEAS::Fidelity::componentOrigins: the stand-in SAS lowers that part
    // with (SasLoweringRequest::with_stand_in; Alf 2026-12-14, ruling 141). Stated by the CALLER, who decides which parts
    // run that way; SAS refuses a stand-in that does not apply to the part. A key no lowered semiconductor has is refused
    // (InvalidAssemblyOption, fields {"semiconductorStandIns.<ref>"}). Empty: every part runs with its full model.
    std::map<std::string, SAS::SemiconductorStandIn> semiconductorStandIns;
    // How a deck with initial conditions starts (InitialStateMode). OPERATING_POINT_HELD on a document that states no
    // initial conditions is refused (InvalidAssemblyOption, fields {"initialStateMode"}), and so is a stated winding
    // current under it (ngspice reads an inductor's IC= only under uic): fields
    // {"simulation.initialConditions[<i>].current"}.
    InitialStateMode initialStateMode = InitialStateMode::SKIP_OPERATING_POINT;
};

// The JSON form: {"<stage>.<component>": {"driveHigh"?, "driveLow"?, "vendorModelValues"?: {"<CTAS key>": number}}}.
// Anything else throws AssemblerError InvalidAssemblyOption naming the field.
std::map<std::string, ControllerSettings> controller_settings_from_json(const nlohmann::json& j);

std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options);
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options);

// The fidelity the assembler lowers the component `ref` with: an explicit fidelity.componentOrigins[ref] entry wins;
// otherwise a BOUND part (manufacturerInfo, or a magnetic's core/coil) is DATASHEET (MKF_MODEL for a magnetic carrying
// an MKF subcircuit) and a requirements seed is REQUIREMENTS. Exposed so a design reads a part exactly as its deck
// lowers it (the rectifier drop, ABT #3480).
PEAS::Fidelity component_fidelity(const std::string& ref, const nlohmann::json& data, const PEAS::Fidelity& base);

/**
 * @brief Why a controller was left out of the deck and kept for the BOM only (ABT #2705, Alf 2026-12-01 round 4).
 *
 * A role:control stage is skipped when none of its controllers can be lowered: no control law (controller.behavioral of an
 * ideal controller, manufacturerInfo.datasheetInfo.controlLaw of a part), no AAS analog law, and not a shunt regulator / gate driver CTAS lowers from its record. Inside a control stage that
 * IS rendered (it holds a law or a record-lowered controller), a law-less controller is skipped while a pwm stimulus
 * drives the gate. Each skipped controller is reported, never dropped silently. Callers switch on the enum.
 */
enum class BomOnlyReason {
    MissingBehavioralModel   // no control law, and its category is not lowered from the record
};
const char* to_string(BomOnlyReason reason);

struct BomOnlyController {
    std::string stage;                 // the TAS stage name
    std::string component;             // the component ref inside the stage's brick
    BomOnlyReason reason;
    std::vector<std::string> missing;  // document paths that would make it lowerable: "controller.behavioral" or
                                       // "controller.manufacturerInfo.datasheetInfo.controlLaw"
    // As DerivedControllerValues::frequencyRangeStatus, when this controller's clock was read for the parts that depend
    // on it (a capacitor's ESR, a synchronised controller); unset otherwise.
    std::optional<CTAS::FrequencyRangeStatus> frequencyRangeStatus;
};

/**
 * @brief The design values the assembler read from the circuit for a rendered controller (ABT #2730).
 *
 * A catalogue controller (CTAS part form, c633e52) does not carry its switching frequency or current-sense gain: the
 * assembler finds the timing component on electrical.oscillator.programmingPin and the shunt that
 * controlLaw.currentSense.pin senses, and CTAS turns them into f_SW (the part's own curve) and
 * R_i = internalGain x R_shunt. Every value used is reported here so a reader can check it against the design.
 * A behavioural controller whose law is checked against its part's oscillator is reported the same way.
 */
struct CircuitComponentValue {
    std::string stage;        // the TAS stage holding the component
    std::string component;    // its ref in that stage's brick
    double value = 0.0;       // ohm (resistor) or farad (capacitor), as its family converter resolves it
};

/// The controller a synchronised controller takes its clock from (ABT #3049).
struct ControllerSynchronization {
    std::string stage, component, pin;   // the driving controller and its sync output
    double phaseDelay = 0.0;             // degrees [0, 360): this controller's clock behind the undelayed clock
    std::vector<std::string> leftOut;    // "stage.ref" of the resistors / capacitors that only carry the sync signal (a
                                         // coupling capacitor, a noise filter): not in the deck
};

/// The pin whose supply voltage switches a controller's error amplifier off (electrical.errorAmplifier.disable, ABT #3049).
struct ErrorAmplifierDisabled {
    std::string pin;
    double voltage = 0.0;    // V, the least the supply can be: a converter input, or a bias regulator's printed minimum
    double threshold = 0.0;  // V, the printed maximum it is above
};

/// Where a rail voltage the assembler solved a timing law at comes from (Alf 2026-12-12, ruling 41).
enum class RailVoltageSource {
    DeclaredOutput,    // designRequirements.outputs[] states it
    FeedbackDivider    // derived: V_REF and the controller's two-resistor feedback divider
};
const char* to_string(RailVoltageSource source);
struct DerivedRailVoltage {
    std::string net;        // the deck net
    double voltage = 0.0;   // V, relative to the converter's ground
    RailVoltageSource source = RailVoltageSource::DeclaredOutput;
};

// The second gate output of a controller with a synchronous rectifier (CTAS synchronous_gate_drive): its pins and the
// printed dead times.
struct SynchronousGateValues {
    bool mainSwitchHighSide = false;       // the scheme drives the high side (buck) / the low side (boost, flyback, SEPIC)
    std::vector<std::string> gatePins;     // the rectifier's gate output pin(s)
    std::vector<std::string> levelPins;    // the pins its drive levels follow
    double highOffToLowOn = 0.0, lowOffToHighOn = 0.0;   // s
};

// The controller's own VCC regulator, modelled in its leaf (CTAS internal_supply): the gates are held off until
// V(outputPin) reaches uvloStart.
struct InternalSupplyValues {
    std::string inputPin, outputPin;
    double regulationVoltage = 0.0, uvloStart = 0.0;   // V
};

// The wired enable / line-UVLO pin, modelled in the leaf (CTAS enable_input).
struct EnableInputValues {
    std::string pin;
    double startThreshold = 0.0, stopThreshold = 0.0;   // V
    std::optional<double> hysteresisCurrent;            // A, out of the pin while the part is enabled
    std::optional<double> standbyThreshold;             // V
};

// The gate output of the part's disconnect switch, modelled in the leaf (CTAS disconnect_switch_gate): chargeCurrent up to
// V(supplyPin) + levelAboveSupply while the part runs.
struct DisconnectSwitchGateValues {
    std::string gatePin, supplyPin;
    double chargeCurrent = 0.0;      // A
    double levelAboveSupply = 0.0;   // V
};

// The part's bootstrap charge pump, modelled in the leaf (CTAS bootstrap_charge_pump, rulings 175, 182): chargeCurrent into
// bootPin up to the printed V(bootPin) - V(switchNodePin) while the thresholds it names allow it.
struct BootstrapChargePumpValues {
    std::string bootPin, switchNodePin;
    double chargeCurrent = 0.0;                          // A
    std::vector<std::pair<double, double>> regulation;   // (V(switchNodePin), level), V
};

// A function of a wired controller pin which the deck does not simulate (CTAS unsimulated_pins, and the disconnect
// switch's, DisconnectSwitchGate::unsimulated). A pin can have more than one.
struct UnsimulatedPin {
    std::string pin;
    CTAS::UnsimulatedFunction function;
};

struct DerivedControllerValues {
    std::optional<InternalSupplyValues> internalSupply;
    std::optional<EnableInputValues> enableInput;
    std::optional<DisconnectSwitchGateValues> disconnectSwitchGate;
    std::optional<BootstrapChargePumpValues> bootstrapChargePump;
    std::optional<double> zeroCrossThreshold;           // V, set when the rectifier runs in diode emulation
    std::vector<UnsimulatedPin> unsimulatedPins;
    std::string softStartPin;                           // the wired pin whose soft start the leaf runs (its current, its limit on the
                                                        // reference); empty: none, also for a slave, which has neither
    std::string stage;                                  // the controller's stage
    std::string component;                              // the controller's ref
    std::optional<double> switchingFrequency;           // Hz, the clock the lowered leaf runs at (none: no clock)
    // Where that clock, computed from the timing R / C, lies in the sheet's range. OutsideRecommendedRange: outside it by
    // less than the part's own printed frequency tolerance (ABT #3049, ruling 50). FrequencyRangeNotPrinted: the sheet
    // prints the equation but no frequency range, so the clock is computed and labelled, never checked (ruling 216).
    // Unset: no clock, or one not computed
    // from a timing R / C (fixed, synchronised, stated by a behavioural block).
    std::optional<CTAS::FrequencyRangeStatus> frequencyRangeStatus;
    std::string oscillatorProgramming;                  // electrical.oscillator.programming ("" when not read)
    // The circuit context ruling 216 reads from the circuit around the part (CTAS CtasContext): the tie of the
    // oscillator.pinSelection pin (every pinSelection, the fixed-only one included), the level the circuit puts on a
    // logic electrical.modePin (tied low / high, or open), and the output the circuit regulates (V_REF x the feedback
    // divider, V) for an on-time law whose V_OUT is outputVoltageFrom 'regulationSetpoint'. Unset: not read.
    std::optional<CTAS::CtasContext::StrapTie> oscillatorSelectTie;
    std::optional<CTAS::CtasContext::ModePinLevel> modePinLevel;
    std::optional<double> regulatedOutputVoltage;
    // The strap the circuit puts on each electrical.configurationPins pin (Alf ruling 218), in record order: the kind
    // CTAS selects the printed row by, and for ResistorToGround the resistor with its nominal value. Empty: the record
    // states no configuration pins.
    struct ConfigurationStrap {
        std::string pin;
        CTAS::ConfigurationStrap::Kind kind = CTAS::ConfigurationStrap::Kind::Open;
        std::optional<CircuitComponentValue> resistor;
    };
    std::vector<ConfigurationStrap> configurationStraps;
    std::optional<CircuitComponentValue> timingResistor;
    std::optional<CircuitComponentValue> timingCapacitor;
    std::string currentSensePin;                        // controlLaw.currentSense.pin ("" for an ideal block)
    std::optional<double> internalGain;                 // controlLaw.currentSense.internalGain, V/V
    // "lowSide": the shunt runs from the switch-current net to the controller's ground, sensed as V(CS, ground);
    // "highSide": from a rail wired to another controller pin to the switch-current net, sensed as V(rail pin, CS).
    // A part with a sense pair (a wired pin of function currentSenseNegative) reads V(CS, that pin) in either placement,
    // and shuntReferencePin is that pin (ABT #3049).
    std::string shuntPlacement;
    std::string shuntReferencePin;                      // the controller pin on the shunt's far side (ground / rail)
    std::vector<CircuitComponentValue> shunts;          // every resistor of the shunt (several = in parallel)
    std::optional<double> shuntResistance;              // their equivalent resistance, ohm
    std::vector<CircuitComponentValue> senseFilterResistors;  // series resistors from the CS pin to the shunt
    std::optional<double> currentSenseGain;             // R_i = internalGain x R_shunt, V/A
    // voltageModePWM part form (CTAS c9bf2fb): the ramp as printed.
    std::string rampKind;                               // "fixed" / "inputFeedForward" / "rampPin" ("" when not voltage mode)
    std::optional<double> rampAmplitude;                // fixed: V
    std::optional<double> rampFractionOfInput;          // inputFeedForward: ramp = fraction x V(inputPin, ground)
    std::string rampInputPin;
    // peakCurrentMode part: the slope ramp it adds, as printed (electrical.slopeCompensation.ramp), the resistor that
    // programs it, and the pin of an emulated current sense's ramp capacitor (controlLaw.currentSense.rampPin).
    std::optional<CTAS::SlopeRamp> slopeRamp;
    std::optional<CircuitComponentValue> slopeResistor;
    std::string emulatedRampPin;
    // The part's internal error amplifier (CTAS, Alf 2026-12-02), modelled when the circuit wires its feedback pin.
    std::string feedbackPin;                            // pins[] function "feedback" ("" when not modelled)
    std::string compensationPin;                        // pins[] function "compensation"
    std::string errorAmplifierType;                     // "voltage" / "transconductance" ("" when not modelled)
    std::optional<double> errorAmplifierGain;           // voltage: V/V (the record's dB converted)
    std::optional<double> errorAmplifierPole;           // voltage: Hz, gainBandwidth / gain
    std::optional<double> errorAmplifierTransconductance;  // transconductance: S
    std::optional<double> errorAmplifierSourceCurrent;  // A
    std::optional<double> errorAmplifierSinkCurrent;    // A
    std::optional<double> referenceVoltage;             // V, resolved
    std::string amplifierReferencePin;                  // the ground pin the amplifier and reference return to (agnd first)
    std::optional<double> errorAmplifierOutputHigh;     // V above its printed reference pin (outputLevels.high, resolved)
    // Set: the sheet prints the high level only as a minimum (this value, V above the same pin), so errorAmplifierOutputHigh
    // is the part's own supply instead (CTAS LevelBasis::OwnSupply, Alf 2026-12-14). A COMP above it is not guaranteed.
    std::optional<double> errorAmplifierGuaranteedHigh;
    std::optional<double> errorAmplifierOutputLow;      // V above its printed reference pin (outputLevels.low, resolved)
    // Set: the circuit switches the amplifier off, it is not in the deck, and compensationPin is an input driven from
    // outside (an interleaved slave sharing the master's COMP). feedbackPin and the errorAmplifier* values are then unset.
    std::optional<ErrorAmplifierDisabled> errorAmplifierDisabledBy;
    // electrical.gateDrive.outputLevels (CTAS 404684e): "railToRail" / "belowSupply" / "regulated" ("" = an ideal block's
    // driveHigh / driveLow, or a part's ControllerSettings), and the part pins the gate levels follow.
    std::string gateDriveLevels;
    std::vector<std::string> gateDrivePins;
    std::optional<SynchronousGateValues> synchronousGate;   // set: the part also drives a synchronous rectifier
    // Four-switch buck-boost (CTAS fourSwitchBuckBoost, ABT #3543): the circuit values its lowering reads.
    std::optional<CircuitComponentValue> slopeCapacitor;  // C_SLOPE on electrical.slopeCompensation.ramp.pin
    std::optional<CircuitComponentValue> modeStrapResistor;  // R_MODE from electrical.modePin.pin to the analog ground
    std::string modeStrapTie;                           // "analogGround" / "biasSupply" ("" = resistor or not read)
    std::optional<double> modeStrapVoltage;             // V, the strap voltage the part decodes
    std::string modeLightLoad;                          // "ccm" / "diodeEmulation" ("" = not read)
    std::string modeOverload;                           // "hiccup" / "cycleByCycle" / "ambiguous" (not simulated)
    std::optional<CircuitComponentValue> ditherCapacitor;  // C_DITH on electrical.frequencyDither.pin
    bool ditherDisabled = false;                        // the dither pin tied to the analog ground
    std::optional<ControllerSynchronization> synchronizedTo;  // its clock comes from another controller's sync output
    // The controller's ground rail when it is not the converter's ground (an inverting constant-on-time IC).
    std::optional<DerivedRailVoltage> groundRail;
};

/**
 * @brief Why a node voltage of simulation.initialConditions (or an input-source node's level) was not stated as `.ic`
 *        in an ngspice deck (Alf 2026-12-06, with the KLU solver).
 *
 * ngspice needs a diagonal matrix entry for every `.ic` node, and under KLU it cannot create one; a node that owns
 * none (reached only through inductors, voltage sources or controlled-source branches) would abort the run at load.
 * Such an `.ic` is left out (a deck comment names it) and reported here. Callers switch on the enum.
 */
enum class InitialConditionDropReason {
    NoMatrixDiagonal,  // no element stamps a diagonal MNA entry on the node (TasAssembler .ic rule)
    WindingInSubcircuit   // a winding's start current: its magnetic is a real part's subcircuit, whose inductors are its own
};
const char* to_string(InitialConditionDropReason reason);

struct DroppedInitialCondition {
    std::string node;     // the deck node, as the .ic would have named it (e.g. "XcllcCell.pri_top")
    std::string field;    // the document path that stated it ("simulation.initialConditions[i].node", or the input
                          // voltage for a source node)
    double voltage = 0.0; // the value that was not stated, V
    InitialConditionDropReason reason;
    // WindingInSubcircuit: the winding and its current (A) instead of a node and a voltage.
    struct Winding { std::string stage, component; int index = 0; double current = 0.0; };
    std::optional<Winding> winding = std::nullopt;
};
nlohmann::json to_json(const DroppedInitialCondition& d);

/**
 * @brief The series ESR a DATASHEET capacitor was lowered with, and where CAS read it (ABT #3049, ruling 42).
 *
 * One entry per capacitor lowered from its datasheet (an ideal capacitor has no ESR and no entry). ESR_POINTS holds at
 * the switching frequency; ESR_FROM_DF is the maker's dissipation factor at its own test frequency (esrFrequency):
 * the part states no esrPoints, or its curve does not reach the switching frequency. A catalogue dissipation factor
 * is usually a maximum, so that ESR is an upper-side estimate. CONSTANT_DF carries a ceramic's stated
 * dissipation factor to the switching frequency at constant DF; ESR_SERIES_PLUS_DF is a ceramic's stated esr split into a
 * fixed series resistance plus the DF's share, DF / (2 pi f C), at the switching frequency (ruling 174);
 * SCALAR_ESR_UNDER_DF_LIMIT is a ceramic's stated esr held at any frequency when its DF is stated only as a maximum
 * (ruling 193); ESR_FROM_IMPEDANCE is a wet electrolytic's
 * impedance, read where it is clearly resistive. Callers switch on `source`.
 */
struct CapacitorEsr {
    std::string stage;                    // the TAS stage name
    std::string component;                // the component ref inside the stage's brick
    double esr = 0.0;                     // ohm, the resistor of the deck
    CAS::EsrSource source;
    std::optional<double> esrFrequency;   // Hz the ESR holds at (none: the record states no frequency for it)
    double switchingFrequency = 0.0;      // Hz, the frequency the lowering asked for
};
// source as its CAS::EsrSource enumerator name (PyKirchhoff.EsrSource).
nlohmann::json to_json(const CapacitorEsr& c);
/**
 * @brief The model a DATASHEET chip bead was lowered with and how well it follows the maker's curve (Alf, 2026-12-12).
 *
 * One entry per chip bead lowered from its datasheet. `model` is MAS's own report (MasConverter.hpp, ChipBeadModel):
 * the fitted elements, the curve they were fitted to, the relative |Z| errors, whether they meet the target, and the typed
 * labels (capacitorPlace, dcResistanceSource, dcCurrentEffect).
 */
struct ChipBead {
    std::string stage;                    // the TAS stage name
    std::string component;                // the component ref inside the stage's brick
    MAS::ChipBeadModel model;
};
// The typed labels as their enumerator names (PyKirchhoff.BeadDcCurrentEffect, BeadCapacitorPlace, BeadDcResistanceSource).
nlohmann::json to_json(const ChipBead& b);
/**
 * @brief The diode models a DATASHEET semiconductor was lowered with (Alf 2026-12-14, rulings 141 and 146).
 *
 * One entry per DATASHEET semiconductor whose lowering fitted or built a diode card (an ideal part, or one without a diode,
 * has no entry). The members are SAS's own report (SasConverter.hpp): bodyDiodeCard for a MOSFET's body diode, diodeCard for
 * a diode fitted to its forward curve, diodePointCard for a diode simulated with the DIODE_FORWARD_POINT stand-in (standIn
 * set), printedMosfet for a MOSFET simulated with the MOSFET_PRINTED_VALUES stand-in (its VDMOS card and the gate-drain
 * capacitance table of its own Cgd atom). A card's ratedCurrentSource says what set its fit range: BODY_DIODE_CURVE_LAST_POINT is the curve's last drawn
 * point, not a rating (the record states no body-diode continuous current). Callers switch on these enums.
 */
struct SemiconductorModel {
    std::string stage;                    // the TAS stage name
    std::string component;                // the component ref inside the stage's brick
    std::optional<SAS::SemiconductorStandIn> standIn;   // the stand-in the caller asked for (none: the part's full model)
    std::optional<SAS::DiodeCardFit> bodyDiodeCard;
    std::optional<SAS::DiodeCardFit> diodeCard;
    std::optional<SAS::DiodePointCard> diodePointCard;
    std::optional<SAS::PrintedMosfetModel> printedMosfet;   // the MOSFET_PRINTED_VALUES stand-in (rulings 142/169/171)
};
// {stage, component, standIn: SemiconductorStandIn name | null, bodyDiode?, diode?: {forwardCurrentMin, forwardCurrentMax,
// currentSource: FitCurrentSource name, curveTemperature, maxRelativeError, saturationCurrent, emissionCoefficient,
// seriesResistance}, diodePoint?: {forwardVoltage, forwardCurrent, saturationCurrent, emissionCoefficient,
// seriesResistance}, printedMosfet?: {thresholdVoltage, onResistance, onResistanceVgs, transconductance, inputCapacitance,
// reverseTransferCapacitance, capacitanceMeasurementVds, gateSourceCapacitance, gateResistance, subthresholdSlope,
// gateDrainCapacitance: [{voltage (V_DG), capacitance}], minimumDrainSourceCapacitance}} (PyKirchhoff.FitCurrentSource,
// SemiconductorStandIn).
nlohmann::json to_json(const SemiconductorModel& m);
/// An output terminal whose operating point states a load current of exactly 0 A: the deck has no load element for it
/// (TAS inputs.json, ABT #3049). `node` is its deck node, so a caller can still read the rail's voltage.
struct UnloadedOutput {
    std::string name;     // designRequirements.outputs[].name ("" when the entry states none)
    size_t index = 0;     // its position in designRequirements.outputs[] (the <i> a load element would carry)
    std::string node;
};

struct AssemblyReport {
    std::vector<BomOnlyController> bomOnlyControllers;
    std::vector<DerivedControllerValues> derivedControllerValues;
    std::vector<DroppedInitialCondition> droppedInitialConditions;   // ngspice decks only (the LTspice dialect keeps all)
    std::vector<CapacitorEsr> capacitorEsr;
    std::vector<ChipBead> chipBeads;
    std::vector<SemiconductorModel> semiconductorModels;
    std::vector<UnloadedOutput> unloadedOutputs;
    // The way the deck starts its transient when it states initial conditions (AssemblyOptions::initialStateMode);
    // unset for a deck without any (ngspice then solves a plain operating point).
    std::optional<InitialStateMode> initialStateMode;
};

// The derived values as JSON (null for an absent optional), for the api and the bindings. An enum is its enumerator's name
// (frequencyRangeStatus: PyKirchhoff.FrequencyRangeStatus).
nlohmann::json to_json(const DerivedControllerValues& d);
// frequencyRangeStatus only when set: an entry whose clock was not read has no such key.
nlohmann::json to_json(const BomOnlyController& b);

// The same assembly, also filling `report` (cleared first) with what was left out of the deck.
std::string tas_to_ngspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report);
std::string tas_to_ltspice(const nlohmann::json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report);

} // namespace Kirchhoff
