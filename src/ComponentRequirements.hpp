#pragma once

// ComponentRequirements — build the per-component `inputs.designRequirements` (and, for magnetics,
// `inputs.operatingPoints`) that a converter design imposes on each power-train part, detailed enough
// to source a real part. These populate the EXISTING per-family designRequirements schemas
// (SAS/CAS/MAS inputs/designRequirements.json) — no schema invention.
//
// Conventions (from standard power-supply part-selection practice; see Kirchhoff/docs/component-requirements.md):
//   * Voltage ratings: required rating = peak voltage stress / V_DERATE (80% derating, IPC-9592).
//   * Current ratings: semiconductor continuous rating sized to the PEAK device current (conservative);
//     capacitor ripple-current rating = the RMS current the cap actually carries.
//   * Stresses are evaluated at the worst-case input-voltage corner (max V for voltage, min V for current).
//
// These are REQUIREMENTS (minimum ratings / maximum allowed parasitics), not a chosen part. The
// component object itself (semiconductor/capacitor/magnetic) stays empty until a part is sourced.

#include "ConfigSettings.hpp"
#include "KirchhoffConfig.hpp"    // cfg::insulation_requirements
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
#include <optional>
#include <utility>
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include "SasConverter.hpp"   // SAS::ideal_diode_drop — single source for the DIDEAL forward drop
#include "DimensionJson.hpp"      // PEAS::resolve_dimensional_values — canonical {nominal,min,max} resolver
#include "CapacitorCurrent.hpp"
#include "Topology.hpp"           // Kirchhoff::Topology (= MAS::Topology) + topology_to_string

namespace Kirchhoff {
namespace req {

using nlohmann::json;

constexpr double V_DERATE = 0.8;   // operate at <= 80% of the device voltage rating
constexpr double ESR_RIPPLE_FRACTION = 0.005;  // ESR ripple-voltage budget = 0.5% of Vout

// The rectifier forward drop a converter design sizes around. A spec that states the drop (config
// "diodeVoltageDrop", mapped from the MAS topology schemas' diodeVoltageDrop) gets exactly that FIXED drop,
// independent of current: a caller-stated input, not a default. Throws on a malformed or negative value.
inline std::optional<double> fixed_diode_drop(const json& config) {
    if (!cfg::has(config, "diodeVoltageDrop")) return std::nullopt;
    const json& v = cfg::at(config, "diodeVoltageDrop");
    if (!v.is_number())
        throw std::invalid_argument("config.diodeVoltageDrop must be a number (volts), got " + v.dump());
    const double vd = v.get<double>();
    if (!(vd >= 0.0))
        throw std::invalid_argument("config.diodeVoltageDrop must be >= 0 V, got " + std::to_string(vd));
    return vd;
}
// Otherwise the drop of the diode BOUND to the rectifier positions at that current, read through the lowering the
// deck's diode is built from (ABT #3480, RectifierDiode.hpp): the bound part's fitted SPICE card
// (config.rectifierDiode), or, with no part bound, the ideal seed's DIDEAL card. Throws typed when it cannot.
// Defined in RectifierDiode.cpp.
double rectifier_drop(const json& config, double current);
// The efficiency a design compensates its conversion ratio for (turns ratio / duty / processed power): the
// spec's stated designRequirements.efficiency, or 1 (the ideal, historical conversion) when it states none.
inline double conversion_efficiency(const json& designRequirements) {
    if (!designRequirements.is_object() || !designRequirements.contains("efficiency")) return 1.0;
    const double eta = designRequirements.at("efficiency").get<double>();
    if (!(eta > 0.0 && eta <= 1.0))
        throw std::invalid_argument("designRequirements.efficiency must be in (0, 1], got " + std::to_string(eta));
    return eta;
}

// The drop the ANALYTICAL waveform solvers are given where they historically assumed an ideal (0 V)
// rectifier: the spec's fixed diodeVoltageDrop when it states one, else 0 (unchanged behaviour).
inline double analytical_rectifier_drop(const json& config) {
    if (const auto vd = fixed_diode_drop(config)) return *vd;
    return 0.0;
}

// The MAS `isolationSide` enum, in ordinal order (utils.json#/$defs/isolationSide). A transformer with N
// galvanically-distinct secondaries (multi-output isolated converters) tags winding k with ordinal k so
// the magnetic adviser groups each output on its own ground. Windings that SHARE a ground (a demag/reset
// winding referenced to the primary, a center-tap half-winding) reuse the same ordinal as their partner.
// Throws past the enum (12 sides) rather than emitting a schema-invalid tag.
inline std::string isolation_side(size_t ordinal) {
    static const char* kSides[] = {"primary", "secondary", "tertiary", "quaternary", "quinary", "senary",
                                   "septenary", "octonary", "nonary", "denary", "undenary", "duodenary"};
    if (ordinal >= sizeof(kSides) / sizeof(kSides[0]))
        throw std::runtime_error("req::isolation_side: ordinal " + std::to_string(ordinal) +
                                 " exceeds the 12 MAS isolationSide values");
    return kSides[ordinal];
}

// "Design around the magnetic" (ABT #30 / della-Pollock flow): if the caller pinned the magnetizing
// inductance in the spec — any of magnetizingInductance / desiredInductance / inductance, as a number or
// {nominal} — the topology sizes the REST of the stage around THAT L instead of computing its own. Returns
// nullopt if none is provided (compute as before).
inline std::optional<double> provided_inductance(const json& designRequirements) {
    if (designRequirements.is_object())
        for (const char* k : {"magnetizingInductance", "desiredInductance", "inductance"})
            if (designRequirements.contains(k))
                return PEAS::resolve_dimensional_values(designRequirements.at(k));   // canonical resolver, not raw nominal
    return std::nullopt;
}

// "Design around the magnetic" for TRANSFORMERS (della-Pollock Pass 2): when the caller pins the chosen
// magnetic, the primary:secondary turns ratio is part of that constraint (the REALIZED ratio of the cored
// transformer MKF designed), so the topology must size the rest of the stage around THAT ratio instead of
// re-deriving its own from the duty ceiling — otherwise the fixed magnetic and the rest of the design drift.
// Reads designRequirements.turnsRatios[idx] (number or {nominal/maximum/minimum}), idx defaulting to the
// primary:first-secondary ratio. Returns nullopt if none is pinned (derive as before).
inline std::optional<double> provided_turns_ratio(const json& designRequirements, size_t idx = 0) {
    if (designRequirements.is_object() && designRequirements.contains("turnsRatios")) {
        const auto& tr = designRequirements.at("turnsRatios");
        if (tr.is_array() && idx < tr.size())
            return PEAS::resolve_dimensional_values(tr.at(idx));   // canonical resolver, not raw nominal
    }
    return std::nullopt;
}

// "Design around a pinned resonant tank" (the resonant-topology Advanced flow, mirroring MKF's
// AdvancedLlc/AdvancedCllc which take desiredResonantInductance / desiredResonantCapacitance as
// INDEPENDENT pins alongside the magnetizing inductance). Reads designRequirements.desiredResonantInductance
// / resonantInductance (and the capacitance analog), number or {nominal/…}. Returns nullopt if unpinned
// (the topology sizes the tank from Q·Rac as before). Kept separate from provided_inductance because for a
// resonant converter the RESONANT L and the MAGNETIZING L are distinct constraints.
inline std::optional<double> provided_resonant_inductance(const json& designRequirements) {
    if (designRequirements.is_object())
        for (const char* k : {"desiredResonantInductance", "resonantInductance"})
            if (designRequirements.contains(k))
                return PEAS::resolve_dimensional_values(designRequirements.at(k));
    return std::nullopt;
}
// "Design around a pinned series inductance" (the DAB Advanced flow, mirroring MKF's AdvancedDab which
// takes desiredSeriesInductance). For a dual-active-bridge the SERIES (resonant/leakage) inductance Lr is
// the tank element the SPS power transfer is sized around; pinning it fixes the tank and the rest of the
// stage (Lm floor, switch ratings) is sized around THAT value instead of the D3-derived one. Reads
// designRequirements.desiredSeriesInductance / seriesInductance (number or {nominal/…}). Returns nullopt
// if unpinned (derive from the modulation as before). Kept separate from provided_resonant_inductance
// because the two are semantically distinct pins in MKF (AdvancedDab vs AdvancedLlc/Cllc).
inline std::optional<double> provided_series_inductance(const json& designRequirements) {
    if (designRequirements.is_object())
        for (const char* k : {"desiredSeriesInductance", "seriesInductance"})
            if (designRequirements.contains(k))
                return PEAS::resolve_dimensional_values(designRequirements.at(k));
    return std::nullopt;
}
inline std::optional<double> provided_resonant_capacitance(const json& designRequirements) {
    if (designRequirements.is_object())
        for (const char* k : {"desiredResonantCapacitance", "resonantCapacitance"})
            if (designRequirements.contains(k))
                return PEAS::resolve_dimensional_values(designRequirements.at(k));
    return std::nullopt;
}
// The SECONDARY half of a two-sided (CLLC) tank: designRequirements.desiredSecondaryResonantInductance /
// desiredSecondaryResonantCapacitance (number or {nominal/…}), the physical Lr2 / Cr2 on the Vout side (not
// referred). The primary half uses provided_resonant_inductance / provided_resonant_capacitance above (ABT #1538).
inline std::optional<double> provided_secondary_resonant_inductance(const json& designRequirements) {
    if (designRequirements.is_object() && designRequirements.contains("desiredSecondaryResonantInductance"))
        return PEAS::resolve_dimensional_values(designRequirements.at("desiredSecondaryResonantInductance"));
    return std::nullopt;
}
inline std::optional<double> provided_secondary_resonant_capacitance(const json& designRequirements) {
    if (designRequirements.is_object() && designRequirements.contains("desiredSecondaryResonantCapacitance"))
        return PEAS::resolve_dimensional_values(designRequirements.at("desiredSecondaryResonantCapacitance"));
    return std::nullopt;
}

// --- semiconductor: MOSFET main switch ---
inline constexpr double kIdealSwitchOnResistance = 0.01;   // ohm, MKF SW1 RON; the most an ideal switch has
inline constexpr double kIdealSwitchGateThreshold = 2.5;   // V, MKF SW1 VT (n-channel)

// The on-resistance [ohm] the switch is simulated with until a part is bound: the one asked of the part, at most the ideal
// switch's. At a few volts and tens of amperes the parts asked for have well under 1 mOhm; 10 mOhm would take a fifth of a
// 2.4 V input (ABT #4387).
inline double simulated_on_resistance(double maxRdsOn) {
    if (!(maxRdsOn > 0.0)) throw std::invalid_argument("a switch's maximum on-resistance must be positive, got " + std::to_string(maxRdsOn));
    return std::min(kIdealSwitchOnResistance, maxRdsOn);
}

// No maximumJunctionTemperature: a limit is stated only when the user or the design states one, and no
// design states a junction-temperature limit (ABT #3693; it was a built-in 125 C on every switch).
inline json mosfet(const std::string& role, double ratedVds, double ratedId, double maxRdsOn) {
    json r;
    r["deviceType"] = "mosfet";
    // Every switch Kirchhoff models is driven source-referenced, gate above source:
    // an N-channel device. The catalogue holds P-channel parts too, with ratings of
    // the same magnitudes, so the channel has to be asked for (SAS designRequirements).
    r["channel"] = "nChannel";
    r["role"] = role;
    r["ratedDrainSourceVoltage"] = ratedVds;
    r["ratedContinuousDrainCurrent"] = ratedId;
    r["maximumOnResistance"] = maxRdsOn;
    // The R_DS(on) and V_GS(th) the switch is simulated with until a part is bound (SAS design values; a MOSFET
    // stating neither is refused, there is no default). The builders simulate MKF's ideal switch
    // (.model SW1 SW VT=2.5 VH=0.5 RON=0.01 ROFF=1e6), with a lower RON where the part is asked to have one: a design choice of the builders' simulation, stated in
    // the document as the 5 V / 0 V gate drive is (IdealGateDrive.hpp), not a fact about any part.
    r["onResistance"] = simulated_on_resistance(maxRdsOn);
    r["gateThresholdVoltage"] = kIdealSwitchGateThreshold;
    return r;
}

// The switch a converter's input current flows through, where the winding current does not carry the stated efficiency's
// margin already (the buck family: its inductor carries the output current): it is rated for the current the input
// draws with those losses, 1/efficiency higher, at the same share of loss (ABT #4397).
inline json input_switch(double ratedVds, double ratedId, double maxRdsOn, double efficiency) {
    return mosfet("mainSwitch", ratedVds, ratedId / efficiency, maxRdsOn * efficiency * efficiency);
}

// --- semiconductor: body diode of a sourced FET (anti-parallel) ---
// A basic, SAS-valid diode requirement tagged role "bodyDiode": the fill DEFERS it (the FET it
// shadows carries the real device) rather than sourcing it as an independent rectifier. Ratings
// mirror the switch it shadows (it blocks the same bus and freewheels the same current).
inline json body_diode(double ratedVr, double ratedIf) {
    json r;
    r["deviceType"] = "diode";
    r["ratedReverseVoltage"] = ratedVr;
    r["ratedForwardCurrent"] = ratedIf;
    r["role"] = "bodyDiode";
    return r;
}

// --- semiconductor: rectifier diode (role omitted — the SAS role enum has no generic output rectifier) ---
// `forwardDrop` is the drop the converter was designed with (rectifier_drop at its design current), or the ideal deck
// diode's at its current for a clamp, reset or line-bridge diode: the drop realize_tas (DatasheetModels.cpp) writes in
// its stand-in part, not a limit on the part to buy. No recovery-time limit: no design states one (ABT #3972).
inline json diode(double ratedVr, double ratedIf, double forwardDrop) {
    json r;
    r["deviceType"] = "diode";
    r["ratedReverseVoltage"] = ratedVr;
    r["ratedForwardCurrent"] = ratedIf;
    r["maximumForwardVoltage"] = forwardDrop;
    return r;
}

// --- controller / gate driver (CTAS family): the control IC that drives the stage ---
// `category` is the CTAS controllerCategory discriminator (pwmController / llcController /
// pfcController / gateDriver / …) so the HS librarian sources the right CLASS of part for
// the topology's control mode. It lives at the TOP LEVEL of the seed's designRequirements
// (ctas/inputs/designRequirements.json requires `category` there — NOT under `function`,
// which is the PART's datasheetInfo discriminator, a different object). The selector also
// matches the converter's topology, Vin and fsw: for switching-converter categories the
// schema additionally requires `topology` + `switchingFrequency` in the seed, injected by
// finalize_control_seeds() once the assembled doc carries them.
inline json controller(const std::string& category) {
    json r;
    r["category"] = category;
    return r;
}

// The switching-converter controller categories: ctas/inputs/designRequirements.json requires
// `topology` + `switchingFrequency` in the seed for exactly these (so an ideal behavioural switch
// model can be built from the seed alone). Other categories (gateDriver, supervisor, …) need only
// `category`. Mirrors the schema's if/then enum.
inline bool is_switching_controller_category(const std::string& category) {
    return category == "pwmController" || category == "multiphaseController" ||
           category == "llcController" || category == "pfcController" ||
           category == "dualPwmController" || category == "phaseShiftController" ||
           category == "digitalController";
}

// Inject the topology + switching frequency that switching-controller seeds require, reading the
// frequency from the assembled doc's top-level designRequirements. Call once per build_*_tas after
// the stages and top-level designRequirements are set, passing the converter's typed
// Kirchhoff::Topology (= MAS::Topology) value (e.g. Topology::FLYBACK_CONVERTER). The enum serializes
// to the canonical CTAS string ("flybackConverter") via topology_to_string. Non-switching controller
// seeds are left untouched.
//
// It also states the topology in the designRequirements of EVERY magnetic (ABT #1468, #2054): without it a consumer has
// to guess whether a multi-winding magnetic stores or transfers energy (MKF judged DAB transformers as inductors). It
// names the CONVERTER, so a resonant or output inductor carries it too.
inline void finalize_control_seeds(json& tas, Topology topologyEnum) {
    const std::string topology = topology_to_string(topologyEnum);
    if (!tas.contains("topology") || !tas.at("topology").contains("stages")) return;
    const json& dreq = tas.at("inputs").at("designRequirements");
    for (auto& st : tas["topology"]["stages"]) {
        if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
        for (auto& c : st["circuit"]["components"]) {
            if (!c.contains("data")) continue;
            if (c.at("data").contains("magnetic") && c.at("data").contains("inputs") &&
                c.at("data").at("inputs").contains("designRequirements"))
                c["data"]["inputs"]["designRequirements"]["topology"] = topology;
            if (!c.at("data").contains("controller")) continue;
            // Only a controller carrying a CTAS designRequirements SEED gets topology+fsw injected. A
            // BEHAVIOURAL controller model (e.g. the CLLLC synchronous-rectifier `controller.behavioral`)
            // has no inputs.designRequirements — reading it via operator[] would auto-vivify a null node
            // and `null.value("category", ...)` throws json type_error.306, breaking the whole build
            // (abt #57). Skip any controller without an object designRequirements seed.
            const json& data = c.at("data");
            if (!data.contains("inputs") || !data.at("inputs").is_object()
                || !data.at("inputs").contains("designRequirements")
                || !data.at("inputs").at("designRequirements").is_object())
                continue;
            json& dr = c["data"]["inputs"]["designRequirements"];
            if (is_switching_controller_category(dr.value("category", std::string{}))) {
                dr["topology"] = topology;
                dr["switchingFrequency"] = dreq.at("switchingFrequency");
            }
        }
    }
}

// A ready-to-append physicalControl STAGE carrying one controller seed. role "control"
// => the assembler skips it in the power deck (the gate is driven by the stimulus /
// control law), but the HS librarian walks its circuit and sources the real control IC.
// Add ONE line — control_stage("<ctas-category>") — to a topology's stages array.
inline json control_stage(const std::string& category,
                          const std::string& stageName = "control",
                          const std::string& compName = "U1") {
    json comp;
    comp["name"] = compName;
    comp["data"]["controller"] = json::object();
    comp["data"]["inputs"]["designRequirements"] = controller(category);
    json brick;
    brick["name"] = stageName + "-brick";
    // A physicalControl stage must expose >=1 typed port (tas/topology.json). The controller's
    // gate-drive output is a signal-level ('control') terminal. The brick is sourced for the BOM
    // only — the power-deck assembler skips role:"control" stages — so it is NOT electrically wired
    // here (the interStageConnections to the switch gates belong to the control-circuit realisation),
    // which is why `connections` stays empty.
    json gatePort; gatePort["name"] = "gate_drive";
    gatePort["description"] = "Controller gate-drive / control-signal output.";
    brick["ports"] = json::array({gatePort});
    brick["components"] = json::array({comp});
    brick["connections"] = json::array();
    json s;
    s["name"] = stageName;
    s["role"] = "control";
    s["controlImplementation"] = "physical";
    s["circuit"] = brick;
    json pb; pb["port"] = "gate_drive"; pb["type"] = "control";
    s["ports"] = json::array({pb});
    return s;
}

// A physicalControl STAGE carrying a behavioural control LAW that is wired electrically into the converter (PFC and
// Vienna current/voltage loops, the CLLC/CLLLC synchronous-rectifier controller). `ports` types each brick terminal by
// the net it touches (Alf 2026-12-20): gate outputs and sense nodes 'control', DC taps as the power stage types that
// net, AC phase taps 'acLine'; the ground terminal stays untyped (portType has no ground value). Every analog block of
// the law (AAS summer / integrator / multiplier / comparator, `analog: {<family>: {behavioral}}`) gets the AAS seed
// peas.json requires on every component, its deviceType read from the block's own family key.
inline json law_control_stage(const std::string& stageName, json brick, const std::vector<json>& ports) {
    for (auto& c : brick.at("components")) {
        json& data = c.at("data");
        if (!data.contains("analog")) continue;
        if (data.at("analog").size() != 1)
            throw std::logic_error("law_control_stage: analog component '" + c.at("name").get<std::string>() +
                                   "' must state exactly one AAS family");
        data["inputs"]["designRequirements"]["deviceType"] = data.at("analog").begin().key();
    }
    json s;
    s["name"] = stageName;
    s["role"] = "control";
    s["controlImplementation"] = "physical";
    s["circuit"] = std::move(brick);
    s["ports"] = ports;
    return s;
}

// --- capacitor ---
inline json capacitor(double capacitance, double ratedVoltage, double minRippleCurrentRms,
                      double maxEsr, const std::string& role) {
    json r;
    r["capacitance"]["nominal"] = capacitance;
    r["ratedVoltage"] = ratedVoltage;
    r["minimumRippleCurrent"] = minRippleCurrentRms;
    r["maximumEsr"] = maxEsr;
    r["role"] = role;
    return r;
}

// The ripple current a capacitor must carry, and the series resistance with which that current moves its voltage by no
// more than config.esrRippleFraction of `voltage`.
inline void state_capacitor_current(json& designRequirements, const CapacitorCurrent& current, double voltage,
                                    double esrRippleFraction) {
    if (!(current.rms > 0.0) || !(current.peakToPeak > 0.0) || !(voltage > 0.0) || !(esrRippleFraction > 0.0))
        throw std::logic_error("state_capacitor_current: current, voltage and esrRippleFraction must be > 0");
    designRequirements["minimumRippleCurrent"] = current.rms;
    designRequirements["maximumEsr"] = esrRippleFraction * voltage / current.peakToPeak;
}

// --- resistor (snubber damping R, current sense, bias/bleed, feedback divider) ---
// RAS-conformant: ras/inputs/designRequirements.json requires deviceType + resistance + powerRating
// for the resistor branch (unevaluatedProperties:false there, so ONLY RAS-defined fields). `role`
// is the optional converter-function enum (snubber/damping/bleed/currentSense/divider/...).
inline json resistor(double resistance, double powerRating, const std::string& role) {
    json r;
    r["deviceType"] = "resistor";
    r["resistance"]["nominal"] = resistance;
    r["powerRating"] = powerRating;
    r["role"] = role;
    return r;
}

// --- REAL RC snubber across a hard-switched device (EMI / ring damper) ---
// Distinct from the NUMERICAL convergence snubbers (Csn*/Rsn*/Csw*, which only give an IDEAL switch a
// finite dV/dt so ngspice converges and are STRIPPED once a real device's Coss does that physically):
// this is a sourced power-path part — real refdes (NOT Csn*/Rsn*/Csw*), real requirements, RENDERED and
// sourced by the assembler/fill. It is a series R–C damper wired ACROSS a hard-switched node (a bridge
// leg, a flyback drain clamp, the Cuk coupling node).
//
// Returns {capData, resData}: full component `data` objects (family wrapper + inputs.designRequirements
// seed) ready to hand to comp("Crc…", …) / comp("Rrc…", …). The CALLER sizes the capacitance (via
// cfg::snubber_cap — the eps·P/(V²·f) energy budget) and the damping resistance (via cfg::snubber_res) so
// the ONE sizing rule stays in KirchhoffConfig; this helper only turns those into sourceable ratings:
//   * cap: rated to blockingVoltage / voltageDerate (cfg::v_derate_capacitor); ripple = the charge·f_sw it cycles; its
//     ESR must stay well below the discrete series R so the R (not the cap's parasitic) sets the damping.
//   * resistor: dissipates the cap's per-cycle charge+discharge energy P_R = C·V_block²·f_sw, ×2 margin.
// Throws (no silent default, per the no-fallbacks rule) if any input is non-positive — a missing stress
// is a bug in the caller, not something to paper over with a "typical" value.
inline std::pair<json, json> snubber(double capacitance, double resistance,
                                     double blockingVoltage, double switchingFrequency, double voltageDerate,
                                     const std::string& role = "snubber") {
    if (!(capacitance > 0.0) || !(resistance > 0.0) ||
        !(blockingVoltage > 0.0) || !(switchingFrequency > 0.0) || !(voltageDerate > 0.0))
        throw std::invalid_argument(
            "req::snubber: capacitance, resistance, blockingVoltage, switchingFrequency and voltageDerate must all be "
            "> 0 (no default snubber sizing)");
    const double ratedVoltage = blockingVoltage / voltageDerate;                   // cfg::v_derate_capacitor (0.8, IPC-9592)
    const double rippleRms     = capacitance * blockingVoltage * switchingFrequency; // ~charge·f_sw the cap cycles
    const double maxEsr        = 0.1 * resistance;   // the discrete series R must dominate the damping, not the ESR
    json cap; cap["capacitor"] = json::object();
    cap["inputs"]["designRequirements"] = capacitor(capacitance, ratedVoltage, rippleRms, maxEsr, role);
    const double powerRating = 2.0 * capacitance * blockingVoltage * blockingVoltage * switchingFrequency;
    json res; res["resistor"] = json::object();
    res["inputs"]["designRequirements"] = resistor(resistance, powerRating, role);
    return {cap, res};
}

// One winding's excitation: current (peak drives saturation, rms drives heating) AND voltage (the
// volt-seconds drive the flux swing / core loss). The PEAS excitation schema requires both, plus
// frequency. processed-waveform peaks are absolute magnitudes.
inline json winding_excitation(const std::string& currentLabel, double frequency,
                               double iPeak, double iRms, double iOffset, double iPkPk,
                               std::optional<double> dutyCycle,
                               double vPeak, double vRms, double vOffset, double vPkPk) {
    json ci;
    ci["label"] = currentLabel;
    ci["peak"] = iPeak; ci["rms"] = iRms; ci["offset"] = iOffset; ci["peakToPeak"] = iPkPk;
    if (dutyCycle) ci["dutyCycle"] = *dutyCycle;
    json vo;
    vo["label"] = "rectangular";
    vo["peak"] = vPeak; vo["rms"] = vRms; vo["offset"] = vOffset; vo["peakToPeak"] = vPkPk;
    if (dutyCycle) vo["dutyCycle"] = *dutyCycle;
    json e;
    e["frequency"] = frequency;
    e["current"]["processed"] = ci;
    e["voltage"]["processed"] = vo;
    return e;
}

// The isolation voltage the spec states [V] (designRequirements.isolationVoltage), or nothing: absent or 0.
inline std::optional<double> isolation_voltage(const json& designRequirements) {
    if (!designRequirements.contains("isolationVoltage") || designRequirements.at("isolationVoltage").is_null()) return std::nullopt;
    const json& stated = designRequirements.at("isolationVoltage");
    if (!stated.is_number() || !(stated.get<double>() >= 0.0) || !std::isfinite(stated.get<double>()))
        throw std::invalid_argument("designRequirements.isolationVoltage must be a finite number of volts >= 0, got " + stated.dump());
    return stated.get<double>() > 0.0 ? std::optional<double>(stated.get<double>()) : std::nullopt;
}

// The insulation a transformer's barrier must meet, from the spec's isolation voltage and insulation* settings; none when it
// states neither. The MAS insulation-requirements model coordinates from the mains supply voltage (it DERIVES the withstand):
// it has no field for a dielectric-withstand target, and putting the withstand (e.g. 1500 V) into mainSupplyVoltage makes an
// insulation coordinator read it as a 1500 V mains and reject it (IEC 62368-1 table 27). So coordinate at the actual peak
// WORKING voltage the barrier sees (the largest winding peak).
inline void set_insulation_requirement(json& inputs, const std::optional<double>& isolationVoltage, const json& config) {
    const json insulation = cfg::insulation_requirements(config, isolationVoltage.has_value());
    if (insulation.is_null()) return;
    double workingVoltage = 0.0;
    for (const auto& exc : inputs.at("operatingPoints").at(0).at("excitationsPerWinding"))
        if (exc.contains("voltage") && exc.at("voltage").contains("processed"))
            workingVoltage = std::max(workingVoltage, std::abs(exc.at("voltage").at("processed").value("peak", 0.0)));
    if (!(workingVoltage > 0.0))
        throw std::invalid_argument("the transformer needs insulation, but no winding has a peak voltage to coordinate it at");
    json& requirement = inputs["designRequirements"]["insulation"];
    requirement = insulation;
    requirement["mainSupplyVoltage"]["nominal"] = workingVoltage;
}

// --- magnetic: full inputs (designRequirements + one operating point) ---
// turnsRatioIsCeiling (optional, parallel to turnsRatios): mark a step-down ratio that was sized from
// the topology's MAXIMUM duty as a CEILING. Such a ratio is emitted as a {maximum} requirement instead
// of {nominal}, so the magnetic adviser's NumberTurns rejects integer-turn realizations whose realized
// N_pri/N_sec overshoots it (which would need more than the max duty — for forward/push-pull/bridge that
// is per-switch D >= 0.5, shorting the transformer) and adds primary turns until the ratio fits. A bare
// {nominal} only enforces a loose +/- threshold band, letting e.g. 12/4 = 3.0 slip past a 2.72 target.
// Structural ratios (a matched 1:1 second primary / demag winding) must stay {nominal} (exact). Default
// empty -> every ratio nominal (unchanged behaviour for non-duty-limited magnetics).
// lmIsMinimum (default false): emit the magnetizing inductance as a MINIMUM-only requirement
// (Lm >= value) instead of a nominal target with +/- tolerance. A true TRANSFORMER (energy-transfer:
// forward/bridge/push-pull/dab/etc.) wants Lm MAXIMISED to minimise magnetizing current, so it should
// be left UNGAPPED — and the magnetic adviser only skips gapping when Lm is minimum-only (a nominal
// target makes it GAP the core to hit that exact Lm, which forces many turns onto a small core ->
// an overfilled, degenerate, high-leakage winding that kills phase-shift/duty power transfer, abt #56).
// Energy-storing magnetics (flyback / flybuck coupled inductors) and resonant tanks (LLC/CLLC Lm) need
// a SPECIFIC gapped Lm, so they keep the default nominal+tolerance.
inline json magnetic_inputs(double Lm, double lmTolerance,
                            const std::vector<double>& turnsRatios,
                            const std::vector<std::string>& isolationSides,
                            std::optional<double> isolationVoltage,
                            double ambientC,
                            const std::vector<json>& excitationsPerWinding,
                            const std::vector<bool>& turnsRatioIsCeiling = {},
                            bool lmIsMinimum = false,
                            const json& insulationConfig = json::object()) {   // the insulation* settings
    json dr;
    if (lmIsMinimum) {
        dr["magnetizingInductance"]["minimum"] = Lm;
    } else {
        dr["magnetizingInductance"]["nominal"] = Lm;
        dr["magnetizingInductance"]["minimum"] = Lm * (1.0 - lmTolerance);
        dr["magnetizingInductance"]["maximum"] = Lm * (1.0 + lmTolerance);
    }
    dr["turnsRatios"] = json::array();
    for (size_t i = 0; i < turnsRatios.size(); ++i) {
        if (i < turnsRatioIsCeiling.size() && turnsRatioIsCeiling[i])
            dr["turnsRatios"].push_back(json{{"maximum", turnsRatios[i]}});
        else
            dr["turnsRatios"].push_back(json{{"nominal", turnsRatios[i]}});
    }
    dr["isolationSides"] = isolationSides;
    json op;
    op["conditions"]["ambientTemperature"] = ambientC;
    op["excitationsPerWinding"] = excitationsPerWinding;
    json inputs;
    inputs["designRequirements"] = dr;
    inputs["operatingPoints"] = json::array({op});
    set_insulation_requirement(inputs, isolationVoltage, insulationConfig);
    return inputs;
}

// Leakage-inductance requirement of a magnetic (MAS designRequirements.leakageInductance, one entry per
// primary-to-secondary pair, primary-referred). `bound` is "nominal" when the spec wants the transformer to
// REALISE that leakage (an integrated resonant / series inductor), "maximum" when it is a parasitic to keep
// below the value.
inline void set_leakage_requirement(json& magneticInputs, const std::vector<double>& leakage, const char* bound) {
    json arr = json::array();
    for (double l : leakage) {
        if (!(l > 0))
            throw std::invalid_argument("leakage inductance requirement must be > 0 H, got " + std::to_string(l));
        arr.push_back(json{{bound, l}});
    }
    magneticInputs["designRequirements"]["leakageInductance"] = arr;
}
// The same, for a transformer that may have up to `maximum` and is taken to have `expected` until it is chosen.
inline void set_leakage_requirement(json& magneticInputs, size_t secondaries, double expected, double maximum) {
    set_leakage_requirement(magneticInputs, std::vector<double>(secondaries, maximum), "maximum");
    if (expected > 0)   // an ideally coupled transformer expects none
        for (auto& entry : magneticInputs["designRequirements"]["leakageInductance"]) entry["nominal"] = expected;
}

// Append a second operating point to a magnetic's inputs: the first operating point with the primary (winding 0)
// current raised by `deltaCurrent` at every sample — a magnetizing-current (flux) excursion the secondaries do
// not see, so the ampere-turn identity stays consistent. Used for the transient flux a line step drives before
// the loop and the DC-blocking capacitor re-settle. The processed offset/peak and the sampled waveform move
// together; the harmonics (DC term only changes) are dropped so a consumer recomputes them from the waveform.
inline void append_primary_shifted_operating_point(json& magneticInputs, double deltaCurrent, const std::string& name) {
    json op = magneticInputs.at("operatingPoints").at(0);
    json& cur = op.at("excitationsPerWinding").at(0).at("current");
    if (cur.contains("waveform") && cur.at("waveform").contains("data"))
        for (auto& x : cur.at("waveform").at("data")) x = x.get<double>() + deltaCurrent;
    if (cur.contains("processed")) {
        json& p = cur.at("processed");
        if (!p.contains("offset"))
            throw std::runtime_error("append_primary_shifted_operating_point: primary current has no processed offset");
        const double mean = p.contains("average") ? p.at("average").get<double>() : p.at("offset").get<double>();
        p["offset"] = p.at("offset").get<double>() + deltaCurrent;
        if (p.contains("average")) p["average"] = p.at("average").get<double>() + deltaCurrent;
        if (p.contains("peak")) p["peak"] = p.at("peak").get<double>() + std::abs(deltaCurrent);
        // E[(x+Δ)²] = E[x²] + 2·Δ·E[x] + Δ²
        if (p.contains("rms")) {
            const double r = p.at("rms").get<double>();
            p["rms"] = std::sqrt(std::max(0.0, r * r + 2.0 * deltaCurrent * mean + deltaCurrent * deltaCurrent));
        }
    }
    cur.erase("harmonics");
    op["name"] = name;
    magneticInputs.at("operatingPoints").push_back(op);
}

// Fold a discrete two-terminal series magnetic (a resonant / series inductor `name`, pins primary_start /
// primary_end) out of a stage: the component is removed and the two nets it bridged are merged into one. Used
// when the spec realises that inductance as the transformer's leakage (MAS integratedResonantInductor /
// useLeakageInductance): the caller sets the transformer's leakageInductance requirement to the same value, from
// which the deck emitter derives the coupling, so the tank keeps its inductance without a discrete part.
inline void fold_series_inductor(std::vector<json>& comps, std::vector<json>& conns, const std::string& name) {
    const auto before = comps.size();
    comps.erase(std::remove_if(comps.begin(), comps.end(),
                               [&](const json& c) { return c.value("name", std::string()) == name; }),
                comps.end());
    if (comps.size() + 1 != before)
        throw std::runtime_error("fold_series_inductor: stage has no single component '" + name + "'");
    std::vector<size_t> touching;
    for (size_t i = 0; i < conns.size(); ++i)
        for (const auto& ep : conns[i].at("endpoints"))
            if (ep.value("component", std::string()) == name) { touching.push_back(i); break; }
    if (touching.size() != 2)
        throw std::runtime_error("fold_series_inductor: '" + name + "' must bridge exactly two nets, found " +
                                 std::to_string(touching.size()));
    json merged = json::array();
    for (size_t i : touching)
        for (const auto& ep : conns[i].at("endpoints"))
            if (ep.value("component", std::string()) != name) merged.push_back(ep);
    conns[touching[0]]["endpoints"] = merged;
    conns.erase(conns.begin() + static_cast<std::ptrdiff_t>(touching[1]));
}

// The series R-C across the transformer primary, on the transformer's side of the series inductor: Crc_pri from
// `windingNet` (the inductor's far end) and Rrc_pri to `returnNet`. Across the bridge itself it would damp nothing, the
// switches hold that voltage; so a design whose series inductance is the transformer's own leakage has none (ABT #3975).
inline void add_primary_snubber(std::vector<json>& comps, std::vector<json>& conns, const std::pair<json, json>& rc,
                                const std::string& windingNet, const std::string& returnNet) {
    comps.push_back({{"name", "Crc_pri"}, {"data", rc.first}});
    comps.push_back({{"name", "Rrc_pri"}, {"data", rc.second}});
    int found = 0;
    for (auto& net : conns) {
        const std::string name = net.at("name");
        if (name == windingNet) { net["endpoints"].push_back({{"component", "Crc_pri"}, {"pin", "1"}}); ++found; }
        if (name == returnNet) { net["endpoints"].push_back({{"component", "Rrc_pri"}, {"pin", "2"}}); ++found; }
    }
    if (found != 2) throw std::logic_error("add_primary_snubber: no single net '" + windingNet + "' and '" + returnNet + "'");
    conns.push_back({{"name", "rc_pri_mid"},
                     {"endpoints", json::array({{{"component", "Crc_pri"}, {"pin", "2"}},
                                                {{"component", "Rrc_pri"}, {"pin", "1"}}})}});
}

// The same fold on a circuit block whose components/connections are JSON arrays.
inline void fold_series_inductor(json& circuit, const std::string& name) {
    std::vector<json> comps(circuit.at("components").begin(), circuit.at("components").end());
    std::vector<json> conns(circuit.at("connections").begin(), circuit.at("connections").end());
    fold_series_inductor(comps, conns, name);
    circuit["components"] = comps;
    circuit["connections"] = conns;
}

} // namespace req
} // namespace Kirchhoff
