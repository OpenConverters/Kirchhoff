#pragma once

// Kirchhoff design configuration — NO bare magic literals in topology code.
//
// Every otherwise-hardcoded design/auxiliary value is read from the TAS input doc's optional `config`
// object via cfg::get(...). When the user supplies no override, the value comes from either a PRINCIPLED
// RULE derived from the circuit's own quantities (power, blocking voltage, switching frequency, load) or a
// named, documented engineering default — never an unexplained constant scattered in the code.
//
//   tasInputs["config"] = {                 // all optional; omit any to take the principled default
//     "snubberCap":        2.2e-9,          // force an explicit snubber capacitance (F)
//     "snubberEnergyFrac": 1e-3,            // or just retune the rule's loss budget
//     "vDerate":           0.8, ...
//   }
//
// The dimensionless rule factors (energy/loss budgets, damping fraction) ARE design parameters, not magic:
// each has a documented meaning and is itself overridable. The rules make the auxiliary values SCALE with
// the converter (a snubber on an 800 V bus must differ from one on a 5 V rail) instead of a fixed literal.

#include "ConfigSettings.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {
namespace cfg {

using nlohmann::json;

// The config object is tasInputs["config"] (may be absent/empty). Designs extract it once and carry it on
// the Design struct so the build stage can read it too.
// An unknown name or a value of the wrong type is refused here (ConfigSettings.hpp).
inline json object_of(const json& tasInputs) {
    json config = tasInputs.is_object() ? tasInputs.value("config", json::object()) : json::object();
    check_settings(config);
    return config;
}

// Read config[key] if the user supplied it; otherwise return the principled/derived fallback.
inline double get(const json& config, const char* key, double fallback) {
    const json* v = find(config, key);
    if (!v) return fallback;
    check_kind(key, *v, SettingKind::NUMBER);
    return v->get<double>();
}

// String variant of get(...) — for categorical design knobs supplied as strings (e.g. "rectifierType":
// "centerTapped" | "fullBridge" | "currentDoubler" | "voltageDoubler"). Same no-magic policy: the
// topology passes its principled default; the user may override via the config object. Comparison is
// done case-insensitively by the consumer (see rectifierType parsing in the resonant/bridge topologies).
inline std::string get_str(const json& config, const char* key, const char* fallback) {
    const json* v = find(config, key);
    if (!v) return fallback;
    check_kind(key, *v, SettingKind::TEXT);
    return v->get<std::string>();
}

// Boolean variant of get(...) — for on/off design-variant flags (e.g. "coupledInductor", "bidirectional",
// "isolated"). Absent keeps the topology's principled default.
inline bool get_bool(const json& config, const char* key, bool fallback) {
    const json* v = find(config, key);
    if (!v) return fallback;
    check_kind(key, *v, SettingKind::FLAG);
    return v->get<bool>();
}

// A TEXT setting that takes one of a fixed list of words. Any other word throws, naming the list.
inline std::string get_choice(const json& config, const char* key, const char* fallback,
                              const std::vector<std::string>& choices) {
    const std::string s = get_str(config, key, fallback);
    if (std::find(choices.begin(), choices.end(), s) != choices.end()) return s;
    std::string list;
    for (const auto& c : choices) list += (list.empty() ? "" : ", ") + c;
    throw std::invalid_argument(std::string("Kirchhoff: config.") + key + " '" + s + "' is not one of: " + list);
}

// The insulation the transformer's barrier must meet (MAS designRequirements.insulation, less the voltage it
// coordinates at). One setting, insulationType, chooses the level: "basic" (simple) or "reinforced", the usual two, or
// another MAS class. The rest have the values typical of enclosed equipment supplied from an installation's outlets
// (IEC 62368-1: overvoltage category II, pollution degree 2, material group II, up to 2000 m), each changeable
// (Alf, 2026-12-28, ABT #3978). A spec that states an isolationVoltage and no type gets reinforced; one that states
// neither has no insulation requirement: null.
inline json insulation_requirements(const json& config, bool statesIsolationVoltage) {
    if (!statesIsolationVoltage && !find(config, "insulationType")) return json();
    json ins;
    ins["insulationType"] = get_choice(config, "insulationType", "reinforced",
                                       {"functional", "basic", "supplementary", "double", "reinforced"});
    ins["overvoltageCategory"] = get_choice(config, "insulationOvervoltageCategory", "II", {"I", "II", "III", "IV"});
    ins["pollutionDegree"] = get_choice(config, "insulationPollutionDegree", "PD2", {"PD1", "PD2", "PD3", "PD4"});
    ins["cti"] = get_choice(config, "insulationCti", "groupII", {"groupI", "groupII", "groupIIIA", "groupIIIB"});
    const double altitude = get(config, "insulationAltitude", 2000.0);
    if (!(altitude >= 0.0) || !std::isfinite(altitude))
        throw std::invalid_argument("Kirchhoff: config.insulationAltitude must be >= 0 m");
    ins["altitude"]["maximum"] = altitude;
    ins["standards"] = json::array({"IEC 62368-1"});
    if (const json* stated = find(config, "insulationStandards")) {
        const std::vector<std::string> known{"IEC 60664-1", "IEC 61558-1", "IEC 60335-1", "IEC 62368-1"};
        const bool ok = stated->is_array() && !stated->empty() &&
            std::all_of(stated->begin(), stated->end(), [&](const json& s) {
                return s.is_string() && std::find(known.begin(), known.end(), s.get<std::string>()) != known.end(); });
        if (!ok)
            throw std::invalid_argument("Kirchhoff: config.insulationStandards must be a list of IEC 60664-1, IEC 61558-1, "
                                        "IEC 60335-1 and IEC 62368-1, got " + stated->dump());
        ins["standards"] = *stated;
    }
    return ins;
}

// config "rectifier": "diode" (the default) or "synchronous". Any other word throws; it used to mean a diode.
inline bool synchronous_rectifier(const json& config) {
    const std::string s = get_str(config, "rectifier", "diode");
    if (s == "synchronous") return true;
    if (s == "diode") return false;
    throw std::invalid_argument("Kirchhoff: unknown rectifier '" + s + "' (diode or synchronous)");
}

// Primary-bridge topology flag (ABT #91). Parses config[key] = "halfBridge" (default) | "fullBridge"
// (case/space/underscore/hyphen-insensitive) into "is it a full bridge?". Half-bridge is a split-cap leg
// driving the tank at ±Vin/2 (bridge factor 0.5); full-bridge is a 4-MOSFET primary driving at ±Vin
// (factor 1.0). An ABSENT/empty value keeps the topology's principled default (half-bridge for LLC/SRC); a
// PRESENT but unrecognized string is malformed input and THROWS (no silent default — that would build a
// different primary than the user asked for, mirroring parse_rectifier_type).
inline bool full_bridge_selected(const json& config, const char* key = "bridgeType",
                                 bool fallback = false) {
    std::string s = get_str(config, key, fallback ? "fullBridge" : "halfBridge"), t;
    for (char c : s)
        if (!std::isspace(static_cast<unsigned char>(c)) && c != '_' && c != '-')
            t += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (t.empty()) return fallback;
    if (t == "halfbridge" || t == "hb") return false;
    if (t == "fullbridge" || t == "fb") return true;
    throw std::invalid_argument("Kirchhoff: unknown bridgeType '" + s + "'");
}

// ── Documented, overridable dimensionless design-parameter defaults ──────────────────────────────────
// (These are the *rule* knobs. A user who wants a different policy sets them in config; nothing in a
//  topology hardcodes them.)
constexpr double kSnubberEnergyFrac = 5e-3;   // ACROSS-DEVICE snubber may store <= this fraction of throughput/cycle
constexpr double kSnubberRes        = 100.0;  // series-RC / R∥C snubber damping R [Ω] — like the snubber CAP, a
                                              // numerical constant (a √(L/C) or RC-reset derivation gives different
                                              // values per C and shifts the LLC tank's input-current/efficiency
                                              // artifact); empirically 100 Ω damps the whole family. Overridable.
// Numerical commutation-snubber caps (see kNodeSnubberCap note — solver constants, not formulas; a P/V²
// derivation over-sizes them at the rectifier's low blocking voltage). Overridable per design via config.
constexpr double kRectifierSnubberCap = 100e-12;  // R∥C across resonant/rectifier diodes (LLC/SRC/Weinberg)
constexpr double kDiodeSnubberCap     = 1e-9;     // series-RC across a hard-commutated freewheel diode (Cuk)
// Bridge midpoint node cap — a NUMERICAL solver constant, NOT a formula. It tames the ideal-switch floating-
// midpoint dV/dt; empirically the same small value works across the whole bridge family (5 V → 800 V). An
// operating-point derivation (C ∝ P/V²) was tried and REJECTED: it over-sizes at low Vin and shifts the
// commutation droop enough to fail points. So it is a named, documented, overridable constant — never a
// scattered literal. Override per design via config "nodeSnubberCap".
constexpr double kNodeSnubberCap    = 2.2e-9;
// Quasi-resonant (valley-switching) flyback drain-node resonant capacitance. This is a REAL, load-bearing
// design element (it sets the valley timing t_v = π·√(Lm·Cr) the QRM design solves around), not a numerical
// aid. Default = a typical drain-node total for the sub-150 W QR class: superjunction-FET Coss(er)
// (~50–100 pF) + transformer intrawinding capacitance (~100–150 pF). Override per design via config
// "resonantCapacitance" (e.g. when an external ZVS-extension cap is added).
constexpr double kQrResonantCap     = 220e-12;
constexpr double kBiasLossFrac      = 1e-3;   // a DC-bias/bleed resistor dissipates <= this fraction of rated P
constexpr double kLoopBreakerFrac   = 1e-4;   // numerical loop-breaker R as a fraction of the reflected load R
constexpr double kVoltageDerate     = 0.8;    // operate devices at <= this fraction of rating (IPC-9592)
constexpr double kNodeShuntRes      = 1e9;    // ngspice rshunt: large node-to-ground R, REAL decks only (see below)
constexpr double kTranIterLimit     = 100;    // ngspice itl4: transient Newton iterations per timestep (default 10)
// ngspice gmin (the conductance ngspice puts across every pn junction; default 1e-12 S) for the SRC deck (ABT #2189). Its full-
// bridge rectifier hangs the transformer secondary on four junctions alone: while all four are off (at the start,
// and at every tank-current zero crossing) the secondary's common mode sees nothing but 4 x gmin, the coupled-
// winding stamp goes near singular, and the transient aborts ("Timestep too small ... node sec_a", the web's
// 400 V -> 48 V / 500 W default). 1e-12 and 1e-11 abort, 1e-10 runs; 1e-9 keeps a decade of margin. A solver
// setting, not a part: 1 nS across a 48 V diode is 48 nA (2 uW), below any real rectifier's reverse leakage, and
// it does not persist into the next in-process deck (each circuit carries its own gmin).
constexpr double kSrcJunctionGmin   = 1e-9;
// Hysteresis of the synchronous-rectifier controller's turn-off comparator (CLLC and CLLLC, the CTAS
// synchronousRectifier law modelled on TI UCC24612), on the drain-source voltage the part senses; the builders scale
// it onto the in-line sense signal exactly as they scale the turn-off level (x Rsense / R_DS(on)). UCC24612 prints no
// hysteresis on its turn-off level (SLUSCM5A p. 6 lists VTHVGOFF, VTHVGON and the re-arm level, and the CTAS record
// TAS/data/controllers.ndjson UCC24612 carries turnOn/turnOff/rearm thresholds and turnOffDelay, no hysteresis), so
// this is NOT a datasheet value: it is the 1 mV probed on deck_019 and approved by Alf (2026-12-06, ABT #3013). Why it
// is needed: with none, switching the SR moves the sensed voltage across the threshold by more than its distance to
// it (deck_019 at t = 2.1239 ms: SR on -> 8.998 mV, SR off -> 9.005 mV, threshold 9 mV), the loop has no consistent
// state, and ngspice grinds at 1e-17 s steps for millions of points. Any band above that 6.5 uV jump clears it.
constexpr double kSrTurnOffHysteresis = 1e-3;   // [V] of drain-source voltage
// SRC full-bridge rectifier: the capacitance of each secondary winding terminal to the secondary return (ABT #2189) —
// what the bridge's return-diode junction gives a real rectifier. The deck's diodes have none, so while all four block
// (every tank-current zero crossing) the secondary's common mode had no capacitance at all and its inductance hung on
// junction leakage alone: a pole of L/R ~ 1e-17 s that ngspice cannot step through ("Timestep too small ... node
// sec_a"). gmin only stretches that pole, so a design whose tank current is discontinuous every half period still
// aborted: the web's I-know default (n = 8.33, driven at the 100 kHz resonance) at t = 78 us. With this capacitance
// the deck runs at the default gmin too (1 pF already does). A numerical aid like the bridge's Csw (same value): it
// is lossless and stores 2 x 0.5 x 100 pF x Vout^2 per edge (0.1 % of the rail's period energy at 48 V / 500 W).
constexpr double kSrcRectifierNodeCap = 100e-12;
// SRC centre-tapped rectifier: the capacitance of each secondary winding end (sec_top, sec_bot: the D1/D2 anodes) to
// the secondary return (Alf 2026-12-08, ABT #3016). The full-bridge rectifier has kSrcRectifierNodeCap on its two
// terminals; the centre-tapped one had nothing, so a rectifier diode's turn-on was an instantaneous change of an
// algebraic constraint at a capacitance-free node. When that edge fell on a gate-edge breakpoint (order and step reset)
// Newton could not converge: the resonant-validation "12V5A 36-72 V" deck at 36 V aborted at t = 6.5 T (Q2 turn-on in
// the start-up, D2 just starting to conduct; "Timestep too small ... node xsrccell.pri_top"), and whether it did
// depended on the stimulus timing to the ppm (6 of 10 perturbations of +-1..10 ppm aborted; a 2 ppm shift of fsw from
// the SAS diode IS rule flipped it). Diagnosis: refdesigns_work/stimulus_migration/p6/cllc_light.md, Problem B. 10 pF
// (as CLLLC's leg caps; 1 pF already cures it) completes every perturbation. On the six SRC agreement decks (12V5A at
// 36/48/72 V, 500W-FB at 360/400/440 V) it moves Vout by -0.30 % to +0.16 % (the 36 V deck aborts without it; +0.01 % at
// a stimulus timing where it completes) and costs x1.20 in-process ngspice time (x1.18..x1.20 over three rounds).
// A numerical aid like kSrcRectifierNodeCap: lossless, it stores 0.5 x 10 pF x (2 Vout)^2 per edge, and is stripped at real fidelity,
// where the rectifier diodes' own junction capacitance does the job.
constexpr double kSrcSecondaryNodeCap = 10e-12;
// CLLLC and CLLC secondary-bridge legs: the capacitance of each leg node (node_c, node_d: the winding/tank ends of the SR bridge)
// to the secondary return (Alf 2026-12-05). The deck's SR switches have no Coss and their body diodes no junction
// capacitance, and the bridge's RC snubber sits leg to leg, so neither leg's own voltage had a C/dt stamp. On the
// resonant-validation grid (400 V -> 48 V / 480 W, Cout 100 uF, start-up from rest) the light-load points below
// resonance overshoot Vout and park the rectifier at its conduction edge for many periods; with nothing but the
// exponential diode KCL at those nodes, trap Newton swung them +-0.15 V per iterate and aborted (TIMESTEP_TOO_SMALL,
// "trouble with node xclllcpower.pri_top", f/fr 0.85 / 0.95 / 1.0 at load 0.5; diagnosis:
// refdesigns_work/stimulus_migration/clllc_diag, HANDOFF.md Session 10). 1 pF and 10 pF from each leg to sgnd both
// complete all three points (~0.35 M Newton iterations, ~1.2 s, against aborts after 15-174 s); 10 pF keeps a decade of
// margin. A numerical aid like the bridge snubber: lossless, it stores 0.5 x 10 pF x Vout^2 per leg edge, and is
// stripped at real fidelity, where the devices' own Coss and junction capacitance do the job.
constexpr double kClllcRectifierLegCap = 10e-12;
// CLLLC turns ratio over the input range (ABT #2160): the gain the tank keeps in hand at the binding corner. When the
// unity-at-nominal ratio cannot regulate every input of designRequirements.inputVoltage inside the switching band, the
// ratio moves to the end of the window of working ratios nearest it and steps inside by this fraction, so the corner
// that sets that end needs at most 1/(1 + margin) of the largest (or 1 + margin times the smallest) gain the band's
// regulation branch reaches. 2 %: on the web's default (380-420 V -> 48 V / 240 W,
// Q 0.4, 90-150 kHz) the working ratios span only [7.402, 7.765], a 4.9 % window, so a margin above 2.4 % at both
// ends would refuse the web's own default; at 2 % the binding 380 V corner needs 1.0122 against the 1.0324 peak the
// band reaches, five times the 0.4 % that a +-5 % tolerance on Lr and Cr takes off that peak.
constexpr double kClllcRatioGainMargin = 0.02;

// ── Principled auxiliary-component rules (for the ideal-switch ngspice decks) ─────────────────────────

// Snubber capacitance. Sized from an ENERGY BUDGET: the cap may store/return at most `eps` of the energy
// the stage moves per switching cycle, so it neither dissipates meaningfully nor detunes the power train:
//     C = eps · P / (V_block^2 · f_sw).
// Scales correctly with power, blocking voltage and frequency (unlike a fixed 100 pF / 1 nF / 2.2 nF).
inline double snubber_cap(const json& in, double P, double Vblock, double fsw) {
    const double eps = get(in, "snubberEnergyFrac", kSnubberEnergyFrac);
    // config.snubberCap pins every energy-budget snubber to one value (ABT #2160: a design evaluated at another
    // input voltage keeps its snubbers). A pin that is not a positive, finite number throws.
    if (const json* pin = find(in, "snubberCap")) {
        const json& v = *pin;
        if (!v.is_number() || !(v.get<double>() > 0.0) || !std::isfinite(v.get<double>()))
            throw std::invalid_argument("config.snubberCap must be a positive, finite capacitance in F, got " + v.dump());
        return v.get<double>();
    }
    return eps * P / (Vblock * Vblock * fsw);
}

// Explicit numerical-aid marker (ABT #96). A numerical convergence snubber / loop-breaker exists ONLY to
// tame the infinite dV/dt of an IDEAL switch so ngspice converges; at real fidelity the switch's own Coss
// does that physically, so the assembler STRIPS it (see TasAssembler::is_numerical_aid). That strip used to
// be inferred from the refdes prefix (Csn*/Rsn*/Csw*), which silently deleted any REAL, sourceable part
// whose refdes happened to match (e.g. a real "Csnubber"). Instead we tag each numerical aid EXPLICITLY, on
// a schema-legal field: inputs.designRequirements.name == kNumericalAidName. It is a DEDICATED marker, never
// the electrical refdes, so a real part can never be stripped by accident — a missed tag merely leaves a
// redundant snubber in the deck (safe over-damping), never removes a real component. `name` is the only free
// string the closed CAS/RAS designRequirements schemas expose (role is a fixed enum; extra keys are rejected
// by unevaluatedProperties:false), so the marker lives there.
inline const char* kNumericalAidName = "__kh_numerical_aid__";

// Tag a numerical-aid component SEED (a capacitor/resistor `data` json, i.e. {capacitor|resistor, inputs})
// so the real-fidelity strip removes it explicitly. Idempotent; overwrites any prior designRequirements.name.
inline void mark_numerical_aid(json& seed) {
    seed["inputs"]["designRequirements"]["name"] = kNumericalAidName;
}

// True iff a component `data` json carries the explicit numerical-aid marker.
inline bool is_numerical_aid(const json& data) {
    return data.is_object() && data.contains("inputs") && data.at("inputs").is_object()
        && data.at("inputs").contains("designRequirements") && data.at("inputs").at("designRequirements").is_object()
        && data.at("inputs").at("designRequirements").contains("name")
        && data.at("inputs").at("designRequirements").at("name") == kNumericalAidName;
}

// Numerical commutation-snubber capacitances — documented constants above, each overridable. (Not
// operating-point-derived; see kNodeSnubberCap for why a formula is wrong for these.)
inline double node_snubber_cap(const json& in)      { return get(in, "nodeSnubberCap",      kNodeSnubberCap); }
inline double qr_resonant_cap(const json& in)       { return get(in, "resonantCapacitance", kQrResonantCap); }
inline double rectifier_snubber_cap(const json& in) { return get(in, "rectifierSnubberCap", kRectifierSnubberCap); }
inline double diode_snubber_cap(const json& in)     { return get(in, "diodeSnubberCap",     kDiodeSnubberCap); }
inline double src_rectifier_node_cap(const json& in) { return get(in, "rectifierNodeCap", kSrcRectifierNodeCap); }
inline double src_secondary_node_cap(const json& in) { return get(in, "secondaryNodeCap", kSrcSecondaryNodeCap); }
inline double clllc_rectifier_leg_cap(const json& in) { return get(in, "rectifierLegCap", kClllcRectifierLegCap); }

// Series-RC / R∥C snubber damping resistance — the documented numerical constant above, overridable.
inline double snubber_res(const json& in) {
    return get(in, "snubberRes", kSnubberRes);
}

// The resistance of a series R-C across the winding a KNOWN series inductance feeds: 2·sqrt(L/C), critical damping of
// that loop (ABT #3975). config.snubberRes still pins it.
inline double critical_snubber_res(const json& in, double seriesInductance, double snubberCapacitance) {
    return get(in, "snubberRes", 2.0 * std::sqrt(seriesInductance / snubberCapacitance));
}

// How far that capacitor passes the winding's voltage step, as a fraction of it: the overshoot of the series R-L-C.
inline double snubber_overshoot(double resistance, double seriesInductance, double snubberCapacitance) {
    const double damping = 0.5 * resistance * std::sqrt(snubberCapacitance / seriesInductance);
    return damping < 1.0 ? std::exp(-M_PI * damping / std::sqrt(1.0 - damping * damping)) : 0.0;
}

// ngspice `rshunt` — a large resistance from every node to ground, giving each node a DC reference, which is
// what a STIFF MKF_MODEL core needs: a real-core subcircuit (coupled inductors near unity coupling, or a
// frequency-dependent-loss R-L ladder) presents a near-singular branch the DC operating point / transient
// cannot resolve otherwise, so it diverges "across the whole bracket" (ABT #33).
// At 1e9 Ohm the leakage (~nA) is negligible vs any converter load, so it breaks the singularity
// without detuning Vout. REAL decks only. Overridable.
inline double node_shunt_res(const json& in) { return get(in, "nodeShuntRes", kNodeShuntRes); }

// ngspice `itl4` — max transient Newton iterations per timestep. ngspice cuts the timestep when a point does
// not converge in itl4 iterations; for a stiff core that bottoms out at "timestep too small". Raising it lets
// the solver work harder at a hard point instead of collapsing the step. REAL decks only. Overridable.
inline double tran_iter_limit(const json& in) { return get(in, "tranIterLimit", kTranIterLimit); }

// DC-bias / bleed resistor (a node that needs a defined DC path — e.g. a DAB floating midpoint). Sized to
// dissipate at most `delta` of rated power at the blocking voltage:  R = V_block^2 / (delta · P).
inline double bias_res(const json& in, double Vblock, double P) {
    const double delta = get(in, "biasLossFrac", kBiasLossFrac);
    return get(in, "biasRes", Vblock * Vblock / (delta * P));
}

// Numerical loop-breaker resistance for an otherwise-singular all-inductor mesh: the smallest R that keeps
// ngspice non-singular without dissipating — a tiny fraction of the reflected load resistance.
inline double loop_breaker_res(const json& in, double Rload) {
    const double frac = get(in, "loopBreakerFrac", kLoopBreakerFrac);
    return get(in, "loopBreakerRes", frac * Rload);
}

// Device voltage derating (required rating = peak stress / derate). Default kVoltageDerate (0.8,
// IPC-9592 1.25x). The general "vDerate" sets all device classes at once.
inline double v_derate(const json& in) { return get(in, "vDerate", kVoltageDerate); }

// Per-device-class voltage derating, so a consumer (e.g. HS's realism gate) can drive a DIFFERENT
// derating per class — FET 1.5x, diode 1.3x, capacitor 1.5x — instead of one uniform factor. Each
// per-class knob falls back to the general "vDerate", then to the class default, so existing configs
// that set only "vDerate" (or nothing) are unchanged. required rating = peak stress / derate, so a
// SMALLER derate fraction => a LARGER required rating (stricter).
inline double v_derate_mosfet(const json& in)    { return get(in, "vDerateMosfet",    v_derate(in)); }
inline double v_derate_diode(const json& in)     { return get(in, "vDerateDiode",     v_derate(in)); }
inline double v_derate_capacitor(const json& in) { return get(in, "vDerateCapacitor", v_derate(in)); }

// Diode current derating: a rectifier or clamp diode is rated at its design current / this fraction (config
// "iDerateDiode"). The resonant converters rate theirs at the peak current instead, and do not read it.
inline double i_derate_diode(const json& in) {
    const double f = get(in, "iDerateDiode", 0.7);
    if (!(f > 0.0 && f <= 1.0))
        throw std::invalid_argument("config.iDerateDiode must be in (0, 1], got " + std::to_string(f));
    return f;
}

// ── Per-topology design knobs (externally configurable so HS can drive the design) ────────────────────
// Each takes the topology's principled default and lets config override it. HS sets these in
// tasInputs["config"] to steer Kirchhoff's sizing (e.g. to match its own realism-gate policy).

// Inductor current-ripple ratio ΔI_L/I (sizes the magnetizing inductance). Default differs per topology
// (buck/boost/forward 0.4, push/half-bridge 0.3), passed in as `dflt`; config "rippleRatio" overrides.
inline double ripple_ratio(const json& in, double dflt) { return get(in, "rippleRatio", dflt); }

// Alternative inductor sizing (ABT #95): cap the PEAK switch/inductor current at config "maximumSwitchCurrent"
// instead of the ripple-ratio rule. Returns the target inductor-current ripple ΔI_L (peak-to-peak) to feed into
// the topology's L = …/(ΔI_L · fsw · …) sizing formula.
//   - If the user did NOT set "maximumSwitchCurrent": returns rippleRatio · rippleReferenceCurrent — BYTE-
//     IDENTICAL to the historical ripple-ratio sizing (the caller passes its existing reference current).
//   - If set: returns 2·(maximumSwitchCurrent − averageInductorCurrent), so sizing L to this ripple lands the
//     peak inductor current (Iavg + ΔI_L/2) EXACTLY on maximumSwitchCurrent at the topology's sizing corner.
// THROWS (no silent fallback, per the no-defaults rule) if the cap is <= the average inductor current — the DC
// current alone already exceeds the requested peak, so no finite L can satisfy it.
//   - If the spec states BOTH the cap and its ripple ratio (`rippleRatioExplicit`), both are honoured: the smaller
//     ripple wins (the larger inductance), so the ripple ratio holds AND the peak stays under the cap.
inline double max_current_ripple(const json& in, double rippleRatio, double rippleReferenceCurrent,
                                 double averageInductorCurrent, const char* who, bool rippleRatioExplicit = false) {
    if (has(in, "maximumSwitchCurrent")) {
        const double cap = get(in, "maximumSwitchCurrent", 0.0);
        if (cap <= averageInductorCurrent)
            throw std::invalid_argument(std::string(who) + ": maximumSwitchCurrent (" + std::to_string(cap)
                + " A) <= average inductor current (" + std::to_string(averageInductorCurrent)
                + " A) — no finite inductance can cap the peak that low");
        const double capRipple = 2.0 * (cap - averageInductorCurrent);
        return rippleRatioExplicit ? std::min(capRipple, rippleRatio * rippleReferenceCurrent) : capRipple;
    }
    return rippleRatio * rippleReferenceCurrent;
}

// Switch-stress LIMITS from the spec (MAS topology schemas: maximumSwitchCurrent / maximumDrainSourceVoltage).
// Topologies whose inductor sizing can absorb the current cap use max_current_ripple above; every other design
// checks its resulting stress here and THROWS, naming the stress and the limit, when the design exceeds it.
inline void check_maximum_switch_current(const json& in, double peakSwitchCurrent, const char* who) {
    if (!has(in, "maximumSwitchCurrent")) return;
    const double cap = get(in, "maximumSwitchCurrent", 0.0);
    if (peakSwitchCurrent > cap)
        throw std::invalid_argument(std::string(who) + ": the design's peak switch current " +
                                    std::to_string(peakSwitchCurrent) + " A exceeds maximumSwitchCurrent " +
                                    std::to_string(cap) + " A");
}
inline void check_maximum_drain_source_voltage(const json& in, double drainSourceStress, const char* who) {
    if (!has(in, "maximumDrainSourceVoltage")) return;
    const double cap = get(in, "maximumDrainSourceVoltage", 0.0);
    if (drainSourceStress > cap)
        throw std::invalid_argument(std::string(who) + ": the switch drain-source stress " +
                                    std::to_string(drainSourceStress) + " V exceeds maximumDrainSourceVoltage " +
                                    std::to_string(cap) + " V");
}

// Output-voltage ripple as a fraction of Vout (sizes the output capacitor). config "outputRippleFraction".
inline double output_ripple_fraction(const json& in, double dflt = 0.01) { return get(in, "outputRippleFraction", dflt); }

// The output capacitor that keeps the output within that ripple (peak to peak).
// Fed by an inductor: it takes the inductor's triangular ripple current (peak to peak), dV = dI/(8*f*C), f the
// frequency of that ripple (twice the switching frequency behind a full-wave rectifier).
inline double capacitance_for_ripple_current(const json& in, double peakToPeak, double frequency, double outputVoltage) {
    const double fraction = output_ripple_fraction(in);
    if (!(fraction > 0)) throw std::invalid_argument("config.outputRippleFraction must be > 0");
    return peakToPeak / (8.0 * frequency * fraction * std::fabs(outputVoltage));
}
// Alone with the load for a time (the rectifier off): it gives up I*t.
inline double capacitance_for_unfed_time(const json& in, double current, double time, double outputVoltage) {
    const double fraction = output_ripple_fraction(in);
    if (!(fraction > 0)) throw std::invalid_argument("config.outputRippleFraction must be > 0");
    return current * time / (fraction * std::fabs(outputVoltage));
}
// Behind a full-wave rectifier fed by a resonant tank: half-sine current pulses of the tank's own width, two per
// switching period, that touch at or above the resonance and leave a gap below it. The capacitor charges while the
// pulse is above the load current; the pulse's peak follows from its mean being the load current.
inline double capacitance_for_resonant_pulses(const json& in, double current, double switchingFrequency,
                                              double resonantFrequency, double outputVoltage) {
    const double pulse = std::max(switchingFrequency, resonantFrequency);   // the frequency of the pulse's sine
    const double peak = 0.5 * M_PI * pulse / switchingFrequency;            // per ampere of load
    const double crossing = std::asin(1.0 / peak);
    const double chargeTime = (2.0 * peak * std::cos(crossing) - (M_PI - 2.0 * crossing)) / (2.0 * M_PI * pulse);
    return capacitance_for_unfed_time(in, current, chargeTime, outputVoltage);
}

// Share of the power pulse's time that reversing the current through the transformer's leakage (or the series inductor
// that works with it) may take at rated load. It sets the PSFB's and PSHB's series inductance and the largest leakage the
// hard-switched converters accept. config "commutationDutyLoss" (ABT #4227).
inline double commutation_duty_loss(const json& in) {
    const double loss = get(in, "commutationDutyLoss", 0.02);
    if (!(loss > 0.0 && loss < 1.0))
        throw std::invalid_argument("commutationDutyLoss must be between 0 and 1, got " + std::to_string(loss));
    return loss;
}
// Switch Rds(on) loss budget as a fraction of rated power (the maxOnResistance requirement). config "rdsOnLossFraction".
inline double rds_on_loss_fraction(const json& in, double dflt = 0.01) { return get(in, "rdsOnLossFraction", dflt); }

// Ideal-deck transient analysis window/step (the real-deck path overrides these in regulate). config
// "tranStopTime" / "tranMaxTimeStep".
inline double tran_stop_time(const json& in, double dflt = 0.004)   { return get(in, "tranStopTime", dflt); }
inline double tran_max_timestep(const json& in, double dflt = 5e-8) { return get(in, "tranMaxTimeStep", dflt); }

// "I know the design I want" switch-timing pins (ABT #2134), for the operating point the design evaluates
// (operatingPoints[0]). config "forcedDutyCycle" (0 < D < 1) makes the main switch run at exactly that duty:
// the design no longer derives the duty from the requested output voltage; the output voltage the converter
// then delivers into the requested load is a RESULT (same contract as "driveAtSwitchingFrequency" for the
// resonant converters). config "forcedDeadTime" (s, >= 0) sets the dead time between complementary switches.
// Absent -> std::nullopt (the topology derives them). Present but malformed -> THROWS (never ignored).
inline std::optional<double> forced_duty_cycle(const json& in) {
    const json* pin = find(in, "forcedDutyCycle");
    if (!pin) return std::nullopt;
    const json& v = *pin;
    if (!v.is_number())
        throw std::invalid_argument("Duty Cycle: the value sent is not a number.");
    const double d = v.get<double>();
    if (!(d > 0.0 && d < 1.0))
        throw std::invalid_argument("Duty Cycle: " + std::to_string(d) + " is not a duty cycle; enter a value "
                                    "between 0 and 1 (for example 0.45).");
    return d;
}
inline std::optional<double> forced_dead_time(const json& in) {
    const json* pin = find(in, "forcedDeadTime");
    if (!pin) return std::nullopt;
    const json& v = *pin;
    if (!v.is_number())
        throw std::invalid_argument("Dead Time: the value sent is not a number.");
    const double t = v.get<double>();
    if (!(t >= 0.0) || !std::isfinite(t))
        throw std::invalid_argument("Dead Time: " + std::to_string(t) + " s is not a dead time; enter zero or a "
                                    "positive time.");
    return t;
}

// Design pins for one-design-many-voltages evaluation (ABT #2160). The web designs a converter once over the
// whole input-voltage range and then evaluates THAT converter at each input voltage the user entered; every
// part the design would otherwise size from the operating point is pinned back to the design call's value
// through config. A pin is a positive, finite value (F or H); present but malformed -> THROWS (never ignored).
// `context` names the topology and `what` the part, so the message says which pin is wrong.
inline double checked_pin_value(const json& v, const std::string& context, const std::string& key) {
    if (!v.is_number())
        throw std::invalid_argument(context + ": config." + key + " must be a number, got " + v.dump());
    const double x = v.get<double>();
    if (!(x > 0.0) || !std::isfinite(x))
        throw std::invalid_argument(context + ": config." + key + " must be a positive, finite value, got " + v.dump());
    return x;
}
inline std::optional<double> pinned_part(const json& in, const char* key, const std::string& context) {
    const json* v = find(in, key);
    if (!v) return std::nullopt;
    return checked_pin_value(*v, context, key);
}
// The bus capacitor of a rectifier fed from the line (PFC, Vienna; ABT #3973): `forRipple` keeps the bus within its
// ripple (outputRippleFraction, 0.05 of the bus by default there, TI UCC28180 9.2.2.10). A stated hold-up raises it: the
// capacitor alone carries `power` for config.holdUpTime (s) while the bus falls to config.minimumHoldUpVoltage (V),
// C = 2*P*t/(V^2 - Vmin^2). The two are stated together or not at all.
inline constexpr double kBusRippleFraction = 0.05;
inline double bus_ripple_fraction(const json& in, const std::string& context) {
    const double fraction = output_ripple_fraction(in, kBusRippleFraction);
    if (!(fraction > 0)) throw std::invalid_argument(context + ": config.outputRippleFraction must be > 0");
    return fraction;
}
inline double bus_capacitance(const json& in, double forRipple, double power, double busVoltage, const std::string& context) {
    const auto time = pinned_part(in, "holdUpTime", context), lowest = pinned_part(in, "minimumHoldUpVoltage", context);
    if (time.has_value() != lowest.has_value())
        throw std::invalid_argument(context + ": config.holdUpTime and config.minimumHoldUpVoltage are stated together: how "
                                    "long the bus must last, and the voltage it may fall to");
    if (!time) return forRipple;
    if (!(*lowest < busVoltage))
        throw std::invalid_argument(context + ": config.minimumHoldUpVoltage " + std::to_string(*lowest) +
                                    " V is not below the " + std::to_string(busVoltage) + " V bus");
    return std::max(forRipple, 2.0 * power * *time / (busVoltage * busVoltage - *lowest * *lowest));
}
// Half-bridge split capacitors: peak-to-peak ripple of the midpoint over half the lowest input (splitCapacitorRipple).
inline constexpr double kSplitCapacitorRipple = 0.02;
// Capacitor that takes a charge (A*s) within a ripple, a fraction of its voltage (config `rippleKey`).
inline double capacitance_for_charge(const json& in, const char* rippleKey, double dflt, double charge, double voltage,
                                     const std::string& context) {
    const double fraction = get(in, rippleKey, dflt);
    if (!(fraction > 0)) throw std::invalid_argument(context + ": config." + rippleKey + " must be > 0");
    return charge / (fraction * voltage);
}
// A per-output part (one output filter per rail): a single number pins a single-output design; an array pins
// every rail, one value per output, in output order. A number for a multi-output design, or an array of the
// wrong length, cannot be honoured and throws.
inline std::optional<std::vector<double>> pinned_parts_per_output(const json& in, const char* key, size_t outputs,
                                                                  const std::string& context) {
    const json* pin = find(in, key);
    if (!pin) return std::nullopt;
    const json& v = *pin;
    std::vector<double> out;
    if (v.is_array()) {
        if (v.size() != outputs)
            throw std::invalid_argument(context + ": config." + std::string(key) + " has " + std::to_string(v.size()) +
                                        " values but the design has " + std::to_string(outputs) +
                                        " outputs; give one value per output");
        for (const auto& x : v) out.push_back(checked_pin_value(x, context, key));
        return out;
    }
    if (outputs != 1)
        throw std::invalid_argument(context + ": config." + std::string(key) + " is a single value but the design has " +
                                    std::to_string(outputs) + " outputs; give an array with one value per output");
    out.push_back(checked_pin_value(v, context, key));
    return out;
}

} // namespace cfg
} // namespace Kirchhoff
