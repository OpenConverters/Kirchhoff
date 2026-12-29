#pragma once

// Kirchhoff::api — the string-in / string-out (JSON) facade over the typed Kirchhoff core.
//
// This is the SINGLE integration boundary every out-of-process / cross-namespace consumer uses:
//   * libKirchhoff.cpp   — the Emscripten/embind WASM module (the OpenMagnetics Wizard) binds these 1:1.
//   * MKF / WebLibMKF     — link Kirchhoff and call these; they parse the returned JSON into their OWN
//                           generated types (OpenMagnetics::Inputs, …), so KH's MAS:: types never enter an
//                           MKF translation unit and the two MAS namespaces can never collide.
//
// Every function takes JSON as a std::string and returns JSON (or a raw ngspice netlist) as a std::string.
// On error the returned string starts with "Exception: " (callers check that prefix) — no exception crosses
// the boundary. After the prefix comes ONE JSON object, the same shape for every error (ApiError.hpp):
//   {"error":{"code":"FORWARD_DUTY_ABOVE_RESET_LIMIT","codeNumber":1,"message":"...","data":{"required":..,...}}}
// Decide on code/codeNumber (KirchhoffErrorCode; UNCLASSIFIED/0 for an uncoded exception) and read data;
// the message is for people. Topology is a string arg (the 24-row dispatcher), so there is one entry point per verb, not
// per topology.

#include <functional>
#include <optional>
#include <string>
#include <vector>

// Export macro: when KH is built as the shared libKirchhoffApi (KIRCHHOFF_BUILD_SHARED_API), ONLY these
// functions get default visibility; everything else (all of KH's MAS::/internal symbols) stays hidden
// inside the .so. That is what lets MKF link KH without its own `namespace MAS` types colliding with KH's
// identically-named ones — the string API is the only thing that crosses the library boundary.
#if defined(_WIN32)
  #if defined(KIRCHHOFF_API_EXPORTS)
    #define KH_API __declspec(dllexport)
  #else
    #define KH_API __declspec(dllimport)
  #endif
#else
  #define KH_API __attribute__((visibility("default")))
#endif

namespace Kirchhoff {
namespace api {

// design_<topo>(spec) -> TAS document. `topology` is the lowercase name (flyback, buck, llc, …).
KH_API std::string design_tas(const std::string& topology, const std::string& specJson);

// design_<topo>(spec) -> {tas, analyticalWaveforms}. Same TAS as design_tas, plus the FULL analytical
// operating points (waveforms + harmonics + processed) the builders compute and then strip when baking
// the TAS: {"analyticalWaveforms": {"<component>": <MAS::OperatingPoint json>, ...}} keyed by the TAS
// component name (e.g. "T1"). This is how time-domain waveforms for the custom-label families
// (resonant / phase-shift / half-bridge) reach a frontend without an ngspice run — out-of-band, so the
// TAS document itself stays minimal and schema-valid.
// And "unusedSettings": see unused_settings.
KH_API std::string design_tas_full(const std::string& topology, const std::string& specJson);

// The names in spec.config this design never read, e.g. ["inductorRippleRatio"] for a buck given its ripple under both
// names (ABT #3971): the design is made without them. process_converter reports the same list as
// diagnostics.unusedSettings; this is for a caller of design_tas, whose TAS document has no place for it. A name
// Kirchhoff does not have, or a value of the wrong type, is refused instead (UNKNOWN_SETTING, SETTING_WRONG_TYPE).
KH_API std::string unused_settings(const std::string& topology, const std::string& specJson);

// Assemble any TAS into a runnable deck. `fidelityJson` selects component models, e.g. {"origin":"REQUIREMENTS"}.
KH_API std::string generate_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson);
KH_API std::string generate_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson,
                                            const std::string& catalogueDir);
KH_API std::string generate_ltspice_circuit(const std::string& tasJson, const std::string& fidelityJson);

// Assemble a TAS and RUN it in-process through libngspice, returning a compact per-vector summary:
//   {success, error, tStart, tEnd, points, vectors:{<name>:{average,min,max,last}}}
// This is why MKF no longer needs its own ngspice: the simulator lives in Kirchhoff, and any MKF/test
// functionality that needs a circuit solved calls this. Returns {"success":false,...} (not an Exception
// string) when the build has no libngspice, so callers can branch on it.
KH_API std::string simulate_ngspice(const std::string& tasJson, const std::string& fidelityJson);
// Same, for a TAS whose brick components name catalogue parts by URI ("TAS/data/<catalogue>.ndjson?
// partNumber=<pn>[&manufacturer=<name>]"): the URIs are resolved in memory against <catalogueDir>/<catalogue>.ndjson for this call
// only (Kirchhoff::resolve_catalogue_uris). An unresolvable URI is reported as {"success":false,"error":...,
// "catalogueUriFailures":[{component,uri,reason}]} with reason in Malformed/UnknownCatalogue/NotFound/
// Ambiguous. An empty catalogueDir is the two-argument form.
KH_API std::string simulate_ngspice(const std::string& tasJson, const std::string& fidelityJson,
                                    const std::string& catalogueDir);

// The leakage provider across the string boundary (ABT #2705): called with the PEAS magnetic record as a JSON
// string and the frequency in Hz; returns one primary-referred short-circuit leakage inductance per secondary
// (see Kirchhoff::LeakageProvider in TasAssembler.hpp), or throws. MKF passes its own computation here
// (magnetic_autocomplete + calculate_leakage_inductance); Kirchhoff never computes leakage. A provider exception
// is reported like any other failure ("Exception: ..." / success false).
using LeakageProviderJson = std::function<std::vector<double>(const std::string& magneticRecordJson, double frequencyHz)>;
KH_API std::string generate_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson,
                                            const std::string& catalogueDir, const LeakageProviderJson& leakageProvider);
KH_API std::string simulate_ngspice(const std::string& tasJson, const std::string& fidelityJson,
                                    const std::string& catalogueDir, const LeakageProviderJson& leakageProvider);
// The assembled deck together with what the assembly left out (ABT #2705 round 4):
//   {"deck": "<ngspice deck>", "bomOnlyControllers": [{stage, component, reason, missing[]}]}
// reason is a Kirchhoff::BomOnlyReason name (today only "MissingBehavioralModel"). simulate_ngspice reports the same
// list under "bomOnlyControllers". Both also carry "derivedControllerValues" (ABT #2730): per rendered behavioural
// controller, what the assembler read from the circuit — switchingFrequency, the timing R / C, the current-sense shunt
// (placement lowSide/highSide, reference pin, each parallel resistor + equivalent), filter resistors, internalGain,
// currentSenseGain (R_i), and a voltage-mode part's printed ramp — see Kirchhoff::to_json(DerivedControllerValues).
// frequencyRangeStatus, in both lists, is the CTAS::FrequencyRangeStatus name of a clock computed from the timing R / C:
// "Within", "OutsideRecommendedRange" (outside the sheet's range by less than its own printed frequency tolerance), or
// "FrequencyRangeNotPrinted" (the sheet prints the equation but no range: computed, never checked; ruling 216);
// null: no such clock (a bomOnlyControllers entry has the key only when that controller's clock was read).
// derivedControllerValues[] also carries the circuit context ruling 216 reads: "oscillatorSelectTie" (a
// CTAS::CtasContext::StrapTie name, "AnalogGround" / "BiasSupply": the tie of an oscillator.pinSelection pin),
// "modePinLevel" ("Low" / "High" / "Open": the level the circuit puts on a logic electrical.modePin) and
// "regulatedOutputVoltage" (V_REF x the feedback divider, V, for an on-time law whose V_OUT is the regulation
// setpoint); null when not read.
// "configurationStraps": [{pin, kind, resistor}] -- the strap the circuit puts on each electrical.configurationPins pin
// (Alf ruling 218): kind a CTAS::ConfigurationStrap::Kind name ("TiedLow" / "TiedHigh" / "ResistorToGround" / "Open"),
// resistor {stage, component, value} for ResistorToGround, else null; [] when the record states no configuration pins.
// And "droppedInitialConditions": [{node, field, voltage, reason}] -- each node voltage the assembler's .ic rule did
// not state (reason is a Kirchhoff::InitialConditionDropReason name: "NoMatrixDiagonal", the node owns no diagonal
// matrix entry, which the KLU solver needs for an .ic). A winding's start current left out because its magnetic is a
// real part's subcircuit is {stage, component, winding, current, field, reason: "WindingInSubcircuit"}.
// And "capacitorEsr": [{stage, component, esr, source, esrFrequency, switchingFrequency}] -- the ESR each DATASHEET
// capacitor was lowered with; source is the CAS::EsrSource name: "ESR_POINTS" (the maker's curve at the switching
// frequency), "ESR_FROM_DF" (the maker's dissipation factor at esrFrequency, because the part has no curve or its
// curve does not reach the switching frequency), "SCALAR_ESR", "STORED_MODEL_PARAMS", "CONSTANT_DF" (a
// ceramic's stated DF carried to the switching frequency), "ESR_SERIES_PLUS_DF" (a ceramic's stated esr as a series
// resistance plus the DF term at the switching frequency), "SCALAR_ESR_UNDER_DF_LIMIT" (a ceramic's
// stated esr held at any frequency, its DF stated only as a maximum; ruling 193), "ESR_FROM_IMPEDANCE" (wet
// electrolytic: its impedance). esrFrequency null: not stated.
// And "chipBeads": [{stage, component, dcResistance, dcResistanceSource, sections: [{inductance, resistance}],
// capacitorPlace, capacitance, impedancePoints, resistanceOnlyPoints, frequencyMin, frequencyMax, impedanceFrequencyMax,
// cornersInsideCurve, withinTarget, rmsImpedanceError, maxImpedanceError, dcCurrentEffect}] -- the model each DATASHEET chip
// bead was lowered with (MAS::ChipBeadModel): DC resistance in series with one or two L parallel R sections and at most one
// capacitor, fitted to the maker's whole curve, and its relative |Z| errors over that curve. withinTarget false: the
// error is above MAS::BEAD_IMPEDANCE_ERROR_TARGET. dcResistanceSource: "STATED", or "MEASURED_AT_LOWEST_FREQUENCY" (the
// maker's measured bead has less than the maximum he states). capacitorPlace: "NONE" (capacitance null),
// "ACROSS_BOTH_SECTIONS", "ACROSS_FIRST_SECTION". dcCurrentEffect: today only "NO_DC_CURRENT_EFFECT" (the curves are
// measured without DC current).
// And "semiconductorModels": [{stage, component, standIn, bodyDiode?, diode?, diodePoint?, printedMosfet?}] -- the diode model each
// DATASHEET semiconductor was lowered with (Kirchhoff::SemiconductorModel). bodyDiode / diode: {forwardCurrentMin,
// forwardCurrentMax, currentSource, curveTemperature, maxRelativeError, saturationCurrent, emissionCoefficient,
// seriesResistance}; currentSource is the SAS::FitCurrentSource name ("BODY_DIODE_CURVE_LAST_POINT": the curve's last
// drawn point, the record states no body-diode continuous current). diodePoint: {forwardVoltage, forwardCurrent,
// saturationCurrent, emissionCoefficient, seriesResistance}, the DIODE_FORWARD_POINT stand-in; standIn is the
// SAS::SemiconductorStandIn name or null. printedMosfet: the MOSFET_PRINTED_VALUES stand-in's VDMOS card values and the
// gate-drain capacitance table of its Cgd atom ({thresholdVoltage, onResistance, onResistanceVgs, transconductance,
// inputCapacitance, reverseTransferCapacitance, capacitanceMeasurementVds, gateSourceCapacitance, gateResistance,
// subthresholdSlope, gateDrainCapacitance: [{voltage, capacitance}], minimumDrainSourceCapacitance}).
// And "unloadedOutputs": [{output, outputIndex, node}] -- each output whose operating point states a load current of 0 A:
// it has no load element, and node is where its voltage is read.
// A failure is reported as "Exception: ..." like generate_ngspice_circuit; a family's typed refusal carries code
// *_REFUSAL with data {reason, fields} (ApiError.hpp).
KH_API std::string assemble_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson,
                                            const std::string& catalogueDir, const LeakageProviderJson& leakageProvider);

// The same three with the analysis junction temperature [degC] every DATASHEET semiconductor is lowered at
// (Kirchhoff::AssemblyOptions::junctionTemperature). The caller states it; there is no default: std::nullopt, and
// every form above without this argument, state none, and a DATASHEET semiconductor is then refused with code
// SEMICONDUCTOR_CONVERSION_REFUSAL, data.reason "JunctionTemperatureNotStated" (simulate_ngspice: the same error
// string). Ideal (REQUIREMENTS) semiconductors never read it.
KH_API std::string generate_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson,
                                            const std::string& catalogueDir, const LeakageProviderJson& leakageProvider,
                                            std::optional<double> junctionTemperature);
KH_API std::string simulate_ngspice(const std::string& tasJson, const std::string& fidelityJson,
                                    const std::string& catalogueDir, const LeakageProviderJson& leakageProvider,
                                    std::optional<double> junctionTemperature);
KH_API std::string assemble_ngspice_circuit(const std::string& tasJson, const std::string& fidelityJson,
                                            const std::string& catalogueDir, const LeakageProviderJson& leakageProvider,
                                            std::optional<double> junctionTemperature);

// Run a RAW .ac deck string in-process and return the complex sweep:
//   {success, error, frequenciesHz:[...], vectors:{"<name>":{re:[...], im:[...]}}}
// The deck needs circuit + `.ac` + `.end` (any .control block is stripped by the runner; `run`
// executes the deck's own analysis). Built for cross-engine verification (Hertz ABT #299): an
// independent ngspice solve of the same netlist an analytical transfer-function model claims.
KH_API std::string run_ngspice_ac(const std::string& deck);

// The extract surface (replaces MKF's simulate_and_extract trio) — all operate on the assembled TAS.
// engine ∈ {"analytical","ngspice"}. magneticName empty = the main magnetic. fidelityJson is the
// NGSPICE deck directive (base origin + per-component overrides), same shape as tas_to_ngspice's.
KH_API std::string extract_operating_point(const std::string& tasJson, const std::string& engine,
                                    const std::string& magneticName,
                                    const std::string& fidelityJson = "{\"origin\":\"REQUIREMENTS\"}");
// The same with the analysis junction temperature [degC] the NGSPICE deck's DATASHEET semiconductors are lowered at
// (see generate_ngspice_circuit's junctionTemperature form). No default: std::nullopt, and the form above, state none.
KH_API std::string extract_operating_point(const std::string& tasJson, const std::string& engine,
                                           const std::string& magneticName, const std::string& fidelityJson,
                                           std::optional<double> junctionTemperature);
KH_API std::string topology_waveforms(const std::string& tasJson);   // [{name,isMain,inputs}]

// Per-component time-domain waveforms for every NON-magnetic power component (switches, diodes,
// capacitors, resistors) from ONE ngspice run: {engine, referencePeriod, components:[{ref,stage,kind,
// voltage:{label,waveform,processed}, current:{waveform,processed}}]}. Magnetics keep their per-winding
// waveforms via topology_waveforms/extract_operating_point; this is the complement (switch V_DS, diode
// current, cap ripple…). Returns {"success":false,...} when built without libngspice, so callers branch.
// windowJson selects the switching period read (see ComponentWaveforms.hpp): "{}" = the last period for a
// DC converter, the inductor-current peak of the line cycle for a PFC / Vienna stage.
KH_API std::string component_waveforms(const std::string& tasJson, const std::string& fidelityJson,
                                       const std::string& windowJson = "{}");
// The same with the analysis junction temperature [degC] (as extract_operating_point's). No default.
KH_API std::string component_waveforms(const std::string& tasJson, const std::string& fidelityJson,
                                       const std::string& windowJson, std::optional<double> junctionTemperature);

// Add a requirements-derived datasheet model (real Rds(on) / forward drop / ratings, NO fabricated
// parasitics) to every MOSFET/diode that isn't already bound, so a subsequent DATASHEET-fidelity
// simulate/deck/component_waveforms renders real-conduction devices instead of ideal switches. Returns
// the realized TAS. Idempotent; magnetics untouched (their real path is the MKF core export).
KH_API std::string realize_tas(const std::string& tasJson);

KH_API std::string diagnostics(const std::string& tasJson);
// magneticName selects which magnetic to design (BOM ref == component name); "" -> the main magnetic.
KH_API std::string main_magnetic_inputs(const std::string& tasJson, const std::string& magneticName = "");

// --- Kelvin component sourcing (real parts from the TAS DB) ---
// Walk a TAS and select a real candidate list per fillable component seed (delegating to Kelvin,
// the shared selector). `dataDir` = the TAS/data NDJSON dir; `cacheDir` = the .kidx shard cache
// (empty = build in memory). `optionsJson` = Kelvin options (topology, maxCandidates, …).
// Returns {"components":[{ref,family,kind?,filled,mpn?|deferred?|error?,selection?}]} — the same
// candidate lists KH shows in PartDrawer and HS feeds to its LLM chooser. Body diodes, numerical
// aids, magnetics (→ MKF), and already-bound parts are deferred.
// Kelvin searches each seed's request (kelvin_seed_request), which leaves out the keys that stay in the TAS for
// the simulation. Every component of the result carries "notSent": [{"key", "reason"}] listing the keys of its
// seed that were left out, reason one of KirchhoffContext / RuleOfThumb (KelvinRequest.hpp NotSentReason);
// [] when none. A limit hand-written into the TAS under one of those names is reported there, not dropped.
KH_API std::string select_components(const std::string& tasJson, const std::string& dataDir,
                                     const std::string& cacheDir, const std::string& optionsJson);

// Bind a chosen candidate's envelope into the named component's data slot (verbatim; already
// schema-valid) and return the new TAS. The component then reads as DATASHEET fidelity — a
// subsequent realize/simulate renders the real part; the numerical snubber strips when it carries
// its Coss. This is the real-part replacement for realize_tas's "requirements-derived" fabrication.
KH_API std::string bind_part(const std::string& tasJson, const std::string& ref,
                             const std::string& envelopeJson);

// Browser sourcing (no filesystem): load a prebuilt Kelvin shard from raw bytes into a persistent
// in-module engine, then select over the loaded families. Candidates carry mpn/manufacturer/
// margins/evidence + the record's byte span (srcOffset/srcLength) — NOT the full envelope; the
// caller fetches the chosen record itself (HTTP Range into the hosted NDJSON) and passes it to
// bind_part. kelvin_load_shard returns {family,rowCount,buildId}; kelvin_select returns a
// SelectionResult, or {error:"NoCandidates",rejections,...} when nothing satisfies the request.
KH_API std::string kelvin_load_shard(const std::string& family, const std::string& shardBytes);
// The shard layout the linked Kelvin reads. Part of the browser's CACHE KEY:
// a shard's URL carries the buildId, which hashes the serialized rows only, so
// a format bump that leaves a family's rows unchanged leaves its URL unchanged
// — and .kidx is served "immutable, 1 year". The version has to be in the URL
// or a stale shard is served back forever (seen on Faraday after v10 -> v11).
KH_API unsigned kelvin_shard_format_version();
// designReqJson is the caller's requirements block. It is forwarded to Kelvin UNTOUCHED: a key Kelvin does
// not read is refused by Kelvin (UNKNOWN_FIELD), never dropped here (ABT #3693). To search for a component
// of a Kirchhoff TAS, pass kelvin_seed_request's result, not the raw seed.
KH_API std::string kelvin_select(const std::string& category, const std::string& designReqJson,
                                 const std::string& optionsJson);
// The Kelvin search requirements Kirchhoff builds from the seed of component `ref` in a TAS it designed: the
// seed without the keys that stay in the TAS for the simulation and the other consumers (controller
// topology/switchingFrequency, magnetic isolationSides/insulation/leakageInductance, the mosfet's simulated
// onResistance/gateThresholdVoltage, the diode's built-in maximumForwardVoltage and rule-of-thumb
// maximumReverseRecoveryTime, the capacitor's rule-of-thumb maximumEsr): KelvinRequest.hpp.
// select_components builds the same request for every seed of the TAS it walks. Refuses an unknown ref or a
// component without a designRequirements seed.
KH_API std::string kelvin_seed_request(const std::string& tasJson, const std::string& ref);
// Kelvin's substitute ranker over spec blocks the caller supplies (no shard, no FS). The blocks are
// CrossRef.hpp's flat ones, and every candidate needs `lifecycle_status` (null when its record states
// none): a kelvin_select candidate is not one. A refusal comes back as "Exception: ...".
KH_API std::string cross_reference_string(const std::string& category, const std::string& originalJson,
                                          const std::string& candidatesJson,
                                          const std::string& optionsJson);

// One-shot: spec -> {topology, inputs, operatingPoint, diagnostics, tas}. Mirrors WebLibMKF process_converter.
KH_API std::string process_converter(const std::string& topology, const std::string& specJson,
                              const std::string& engine);

// spec -> the magnetic's MAS::Inputs (designRequirements + operatingPoints) for ANY topology — the
// "design requirements" entry point the OpenMagnetics Wizards / MagneticAdviser consume, WITHOUT
// having to carry the TAS. For the 24 switching topologies this is design_tas + main_magnetic_inputs
// in one call; `topology` additionally accepts "common_mode_choke" (aliases "cmc"/"commonModeChoke"),
// which has no TAS at all — a CMC is a component, not a converter — and routes to the CMC designer.
KH_API std::string design_magnetic_inputs(const std::string& topology, const std::string& specJson);

// EVERY magnetic of a design as a complete MAS::Inputs: schema-valid, with time-domain current and voltage waveforms on
// every winding, all from the ONE stated engine ("analytical" | "ngspice"; never switched when it cannot deliver).
//   {topology, engine, unusedSettings:[...], magnetics:[{name, isMain, inputs, waveformSamples, analyticalCurrentRms}]}
// waveformSamples is the fewest samples of any winding signal; analyticalCurrentRms [A] the analytical model's value per
// winding, to compare engines. The chokes and the current transformer (names as in design_magnetic_inputs) return their
// one magnetic, without analyticalCurrentRms, and have the analytical engine only.
// Refusals: DESIGN_REFUSED, WAVEFORM_EXTRACTION_FAILED, WAVEFORM_MISSING, or the more specific code a refusal carries.
// An AC-input converter (PFC, Vienna) wants "analytical": the ngspice extraction keeps 128 samples per line cycle.
KH_API std::string design_magnetics(const std::string& topology, const std::string& specJson, const std::string& engine);

// Common-mode choke one-shot (the calculate_cmc_inputs replacement, both normal and "advanced"
// desiredInductance mode): wizard spec -> {"inputs": <MAS::Inputs>, "cmcDiagnostics":
// {computedInductance, dominantFrequency, dominantImpedance}}. The Inputs object is returned intact
// under its own key (never polluted with the diagnostics — every materialized object stays
// schema-valid); legacy shims spread `inputs` at the root and attach `cmcDiagnostics` themselves.
KH_API std::string design_cmc(const std::string& specJson);

// Differential-mode choke one-shot (the calculate_dmc_inputs replacement): wizard spec -> {"inputs":
// <MAS::Inputs>, "dmcDiagnostics": {computedInductance, computedMinFrequency, computedMaxFrequency,
// impedanceAtMinFrequency, numberWindings}}. Same envelope convention as design_cmc.
KH_API std::string design_dmc(const std::string& specJson);

// DMC "help me with the design" LC sizing (the propose_dmc_design replacement): wizard spec ->
// {inductance, capacitance, cutoffFrequency, targetAttenuation_dB, peakCurrent, ...}. The wizard reads
// `inductance` and re-calls design_dmc with it as minimumInductance. Analytical only (no ngspice verify).
KH_API std::string propose_dmc_design(const std::string& specJson);

// Current-transformer one-shot (the process_current_transformer replacement): spec (waveformLabel,
// maximumPrimaryCurrentPeak, frequency, turnsRatio, burdenResistor, ambientTemperature, +optional
// secondaryDcResistance/dutyCycle/diodeVoltageDrop/maximumMagnetizingError) -> the MAS::Inputs (a 2-winding transformer with the
// burden-resistor sensing operating point). No diagnostics block (bare Inputs).
KH_API std::string design_current_transformer(const std::string& specJson);

// The DC range an off-line converter is designed for, from its line voltage in volts AC and either the bulk capacitor or
// the ripple allowed on it (OfflineInput.hpp): {busVoltage: {minimum, nominal?, maximum}, bulkCapacitance, busRippleRatio}.
KH_API std::string design_offline_input(const std::string& specJson);

// CMC ngspice simulations for the wizard's EMI / waveform views (require an ngspice-enabled build).
// simulate_cmc_ideal_waveforms(spec, L, parasiticCap_pF, dvdt_V_ns): per-winding CM sine → {success,
// inputs:{operatingPoints:[...]}, converterWaveforms:[], cmcDiagnostics}. simulate_cmc_lisn_waveforms(
// spec, L): CISPR LISN sweep over the spec impedance frequencies → {success, converterWaveforms:[...]}.
// Both return {"success":false,...} (not an Exception string) when built without libngspice.
KH_API std::string simulate_cmc_ideal_waveforms(const std::string& specJson, double inductance,
                                                double parasiticCapPf, double dvdtVPerNs);
KH_API std::string simulate_cmc_lisn_waveforms(const std::string& specJson, double inductance);

// DMC ngspice simulations (require an ngspice-enabled build). Both simulate the SAME LC filter — the
// capacitance argument, else the spec's filterCapacitance, else fc = fsw/10 auto-sizing (which needs
// switchingFrequency; capacitance 0 = auto-size). simulate_dmc_waveforms(spec, L, capacitance): LC
// low-pass sim → {success, converterWaveforms:[...], failedFrequencies?}. verify_dmc_attenuation(spec,
// L, capacitance): per-point required/measured/theoretical attenuation + simulated flag + pass/fail.
KH_API std::string simulate_dmc_waveforms(const std::string& specJson, double inductance,
                                          double capacitance = 0.0);
KH_API std::string verify_dmc_attenuation(const std::string& specJson, double inductance,
                                          double capacitance);
// SPICE-button netlists (text): the ideal CM deck of simulate_cmc_ideal_waveforms, and the LC deck of
// simulate_dmc_waveforms at the first test frequency. Both take the wizard spec; errors → "Exception: ...".
KH_API std::string generate_cmc_ngspice_circuit(const std::string& specJson);
KH_API std::string generate_dmc_ngspice_circuit(const std::string& specJson);

/// PFC "I know the design" helper (legacy webMKF determine_pfc_mode): given the wizard spec and a
/// user-chosen inductance, label the actual conduction mode against the boundary (CrCM) inductance
/// sized at the line-voltage peak. Returns {"actualMode": "...", "criticalInductance": L} (dump) or
/// "Exception: ..." on failure (e.g. sepic/cuk variants, which are CCM-only by design).
KH_API std::string determine_pfc_mode(const std::string& spec, double inductance);

}  // namespace api
}  // namespace Kirchhoff
