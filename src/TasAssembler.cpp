#include "TasAssembler.hpp"
#include "RasConverter.hpp"
#include "CasConverter.hpp"
#include "SasConverter.hpp"
#include "AasConverter.hpp"
#include "CtasConverter.hpp"
#include "MasConverter.hpp"
#include "CiasConverter.hpp"
#include "CiasCircuitConverter.hpp"
#include "KirchhoffConfig.hpp"
#include "CatalogueResolver.hpp"
#include "DimensionJson.hpp"   // PEAS::resolve_dimensional_values — canonical {nominal,min,max} resolver

#include <sstream>
#include <map>
#include <set>
#include <vector>
#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <cmath>
#include <optional>

namespace Kirchhoff {

using nlohmann::json;

namespace {

// Rise = fall time of every PWM gate PULSE the assembler emits ("1n" in the deck).
constexpr double kPulseEdgeTime = 1e-9;
struct PulseEdge { double start; double period; };   // transition start within the period, and the period

// A transient must not END inside (or within one edge time of) a gate transition. The browser's ngspice
// (45.2, built by MKF's CMake for WASM) never returns when .tran's stop time lands on a PULSE edge: the
// isolated-buck wizard default (750 kHz, stop = 52 periods, the rising gate edge at every period start)
// ran > 400 s in node while the same deck finishes in 64 ms natively (system ngspice); stopping 2.7 ns
// before or 1.3 ns after the edge finishes in < 0.5 s. Callers ask for a whole number of periods, which
// is exactly where edges sit, so every switching deck is exposed. Moving the stop time 1 ns past the end
// of the offending transition costs nothing: the extraction windows the LAST period ending at the stop
// time, and any full-period window of a periodic steady state is a full period.
double stop_time_clear_of_gate_edges(double stopTime, const std::vector<PulseEdge>& edges) {
    for (size_t pass = 0; pass <= edges.size(); ++pass) {
        bool moved = false;
        for (const auto& e : edges) {
            double phase = std::fmod(stopTime - e.start, e.period);
            if (phase < 0) phase += e.period;
            // Inside [start - edge, start + edge] (the transition plus one edge time before it).
            const double sinceStart = (phase > e.period - kPulseEdgeTime) ? phase - e.period : phase;
            if (sinceStart >= -kPulseEdgeTime && sinceStart <= kPulseEdgeTime) {
                stopTime += (2.0 * kPulseEdgeTime - sinceStart);   // → 1 ns past the transition's end
                moved = true;
            }
        }
        if (!moved) return stopTime;
    }
    throw std::runtime_error("TasAssembler: could not place the transient stop time clear of the gate edges "
                             "(edges closer than 2 ns apart)");
}

// True iff some component's PEAS designRequirements tags the deck with this topology (the controller seed does,
// via req::finalize_control_seeds).
bool deck_declares_topology(const json& tasDoc, const std::string& topology) {
    if (!tasDoc.contains("topology") || !tasDoc.at("topology").contains("stages")) return false;
    for (const auto& st : tasDoc.at("topology").at("stages")) {
        if (!st.contains("circuit") || !st.at("circuit").is_object() || !st.at("circuit").contains("components")) continue;
        for (const auto& c : st.at("circuit").at("components")) {
            if (!c.contains("data") || !c.at("data").is_object()) continue;
            const json& d = c.at("data");
            if (d.contains("inputs") && d.at("inputs").is_object() && d.at("inputs").contains("designRequirements")
                && d.at("inputs").at("designRequirements").is_object()
                && d.at("inputs").at("designRequirements").value("topology", std::string{}) == topology)
                return true;
        }
    }
    return false;
}

bool contains_ci(const std::string& s, const std::string& sub) {
    std::string a = s, b = sub;
    std::transform(a.begin(), a.end(), a.begin(), ::tolower);
    std::transform(b.begin(), b.end(), b.begin(), ::tolower);
    return a.find(b) != std::string::npos;
}

// TDAS time base (oscillator / timer / latch, PEAS-RFC 0001 §7) -> a one-atom CIAS leaf carrying the family's
// `behavioral` block; the CIAS circuit converter realises that atom (PULSE / phase-accumulator source, astable
// or monostable timer, self-holding latch). TDAS is a schema-only package, so there is no family library to
// call: the leaf is the whole lowering, as AAS's single_atom_leaf is for its analog blocks. The exposed pins
// are the ones CIAS realises for that family and mode.
json timebase_to_leaf(const json& data) {
    const json& tb = data.at("timeBase");
    std::string fam;
    for (const char* k : {"oscillator", "timer", "latch"})
        if (tb.contains(k)) { fam = k; break; }
    if (fam.empty())
        throw std::runtime_error("TasAssembler: timeBase component has no oscillator/timer/latch family");
    const json& block = tb.at(fam);
    if (!block.contains("behavioral") || !block.at("behavioral").is_object())
        throw std::runtime_error("TasAssembler: timeBase " + fam + " has no behavioral block — a datasheet-only "
                                 "part cannot be realized as an ideal element");
    const json& b = block.at("behavioral");
    std::vector<std::string> pins;
    if (fam == "latch") {
        pins = {"setPlus", "setMinus", "resetPlus", "resetMinus", "outPlus", "outMinus"};
    } else if (fam == "oscillator") {
        pins = {"outPlus", "outMinus"};
        if (b.contains("frequencyControl")) { pins.push_back("ctrlPlus"); pins.push_back("ctrlMinus"); }
    } else {
        if (!b.contains("mode") || !b.at("mode").is_string())
            throw std::runtime_error("TasAssembler: timeBase timer behavioral block has no 'mode'");
        const std::string mode = b.at("mode").get<std::string>();
        if (mode == "astable")         pins = {"outPlus", "outMinus"};
        else if (mode == "monostable") pins = {"trgPlus", "trgMinus", "outPlus", "outMinus"};
        else throw std::runtime_error("TasAssembler: timeBase timer has unknown mode '" + mode +
                                      "' (expected astable/monostable)");
    }
    json atom;
    atom["timeBase"][fam]["behavioral"] = b;
    json leaf;
    leaf["name"] = fam;
    leaf["ports"] = json::array();
    leaf["components"] = json::array({ json{{"name", "C"}, {"data", atom}} });
    leaf["connections"] = json::array();
    for (const auto& p : pins) {
        leaf["ports"].push_back(json{{"name", p}});
        leaf["connections"].push_back(json{{"name", p}, {"endpoints", json::array({
            json{{"component", "C"}, {"pin", p}}, json{{"port", p}} })}});
    }
    return leaf;
}

// EMAS circuit protection -> a CIAS leaf on pins "1","2". EMAS is a schema-only package (no family library),
// so, as for the TDAS time base, the leaf is the whole lowering. A one-shot fuse in normal operation is its
// cold resistance (EMAS fuseElectrical.coldResistance); a fuse that does not state it THROWS (Alf 2026-12-01:
// no silent short). The other protection families have no lowering yet and throw.
json protection_to_leaf(const json& data, const PEAS::Fidelity& f, const std::string& ref) {
    const json& p = data.at("protection");
    if (f.origin == PEAS::Fidelity::Origin::REQUIREMENTS)
        throw AssemblerError(AssemblerErrorReason::MissingField, {"manufacturerInfo"},
                             "TasAssembler: protection '" + ref + "' is a pre-sourcing seed; a fuse is lowered "
                             "from the bound part's fuseElectrical.coldResistance");
    const json* di = nullptr;
    if (p.is_object() && p.contains("manufacturerInfo") && p.at("manufacturerInfo").is_object()
        && p.at("manufacturerInfo").contains("datasheetInfo"))
        di = &p.at("manufacturerInfo").at("datasheetInfo");
    if (!di || !di->contains("part") || !di->at("part").contains("family"))
        throw AssemblerError(AssemblerErrorReason::MissingField, {"datasheetInfo.part.family"},
                             "TasAssembler: protection '" + ref + "' states no datasheetInfo.part.family");
    const std::string family = di->at("part").at("family").get<std::string>();
    if (family != "fuse")
        throw AssemblerError(AssemblerErrorReason::UnsupportedFamily, {},
                             "TasAssembler: protection '" + ref + "' is a '" + family + "'; only a one-shot "
                             "fuse (its cold resistance) is lowered");
    if (!di->contains("electrical") || !di->at("electrical").contains("coldResistance"))
        throw AssemblerError(AssemblerErrorReason::MissingField, {"fuseElectrical.coldResistance"},
                             "TasAssembler: fuse '" + ref + "' states no fuseElectrical.coldResistance; it is not "
                             "rendered as a short");
    const double r = PEAS::resolve_dimensional_values(di->at("electrical").at("coldResistance"));
    json atom;
    atom["resistor"] = json::object();
    atom["inputs"]["designRequirements"]["resistance"]["nominal"] = r;
    json leaf;
    leaf["name"] = "fuse";
    leaf["ports"] = json::array({json{{"name", "1"}}, json{{"name", "2"}}});
    leaf["components"] = json::array({json{{"name", "R"}, {"data", atom}}});
    leaf["connections"] = json::array();
    for (const char* pin : {"1", "2"})
        leaf["connections"].push_back(json{{"name", pin}, {"endpoints", json::array({
            json{{"component", "R"}, {"pin", pin}}, json{{"port", pin}} })}});
    return leaf;
}

// What a family lowering needs from the circuit around the component, beyond its own data.
struct LeafContext {
    std::string ref;                            // the component's name in its brick
    std::optional<size_t> wiredSecondaries;     // magnetics: highest secondary{i} with a wired pin (0: none)
    std::optional<double> ambientTemperature;   // operatingPoints[0].ambientTemperature, degC (thermistors)
    MAS::LeakageOf leakageOf;                   // CMC leakage from the caller's provider (empty: none given)
    CTAS::CtasContext ctas;                     // controllers: R_T / C_T found on the oscillator programming pin
};

// Dispatch a PEAS component to its family to_cias generator (decision 5: the orchestrator expands).
// AAS (analog) and CTAS (controller) now have real converter libs, exactly like RAS/CAS/SAS/MAS; a TDAS time
// base lowers to its single CIAS atom (timebase_to_leaf); EMAS protection to protection_to_leaf.
json component_to_leaf(const json& data, const PEAS::Fidelity& f, const LeafContext& ctx) {
    if (data.is_string())
        throw AssemblerError(AssemblerErrorReason::CatalogueDirectoryRequired, {},
                             "TasAssembler: component '" + ctx.ref + "' names a catalogue part by URI ('" +
                             data.get<std::string>() + "'); pass the catalogue directory to resolve it");
    if (data.contains("resistor"))      return RAS::ras_to_cias(data, f);
    if (data.contains("varistor"))      return RAS::ras_to_cias(data, f, "varistor");
    if (data.contains("thermistor"))    return RAS::ras_to_cias(data, f, "thermistor", ctx.ambientTemperature);
    if (data.contains("protection"))    return protection_to_leaf(data, f, ctx.ref);
    if (data.contains("capacitor"))     return CAS::cas_to_cias(data, f);
    if (data.contains("semiconductor")) return SAS::sas_to_cias(data, f);
    if (data.contains("magnetic"))      return MAS::mas_to_cias(data, f, "transformer", ctx.wiredSecondaries, ctx.leakageOf);
    if (data.contains("analog"))        return AAS::aas_to_cias(data, f);    // AAS analog block
    if (data.contains("controller"))    return CTAS::ctas_to_cias(data, f, "controller", ctx.ctas);  // CTAS controller
    if (data.contains("timeBase"))      return timebase_to_leaf(data);       // TDAS time base
    throw std::runtime_error("TasAssembler: component data has no PEAS discriminator "
                             "(resistor/varistor/thermistor/protection/capacitor/semiconductor/magnetic/analog/"
                             "controller/timeBase)");
}

double op_input_voltage(const json& inputs) {
    if (inputs.contains("operatingPoints") && !inputs.at("operatingPoints").empty())
        return inputs.at("operatingPoints").at(0).at("inputVoltage").get<double>();
    return PEAS::resolve_dimensional_values(inputs.at("designRequirements").at("inputVoltage"));
}

double num_or_nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }

// The load is NOT a converter component — it is the boundary condition the converter drives,
// the dual of the input source. Synthesize the matching ngspice element from the per-operating-point
// output condition (TAS inputs.operatingPoints[k].outputs[i]): magnitude = current|power, behaviour =
// loadType (default 'resistive'). Vout = the OP voltage setpoint or the designRequirements nominal.
std::string emit_load_card(const std::string& node, const json& inputs, size_t outputIndex) {
    const json& dr = inputs.at("designRequirements");
    double vout = num_or_nominal(dr.at("outputs").at(outputIndex).at("voltage"));

    std::string loadType = "resistive";
    bool hasCurrent = false, hasPower = false;
    double current = 0, power = 0;
    if (inputs.contains("operatingPoints") && !inputs.at("operatingPoints").empty()) {
        const json& opOut = inputs.at("operatingPoints").at(0).at("outputs").at(outputIndex);
        loadType = opOut.value("loadType", "resistive");
        if (opOut.contains("voltage")) vout = opOut.at("voltage").get<double>();
        if (opOut.contains("current")) { current = opOut.at("current").get<double>(); hasCurrent = true; }
        if (opOut.contains("power"))   { power   = opOut.at("power").get<double>();   hasPower = true; }
    }
    if (!hasCurrent && !hasPower)
        throw std::runtime_error("TasAssembler: output " + std::to_string(outputIndex) +
                                 " has neither current nor power to size the load");
    // Fill in the missing magnitude from Vout (schema guarantees exactly one of current/power).
    // Vout may be NEGATIVE (an inverting rail: cuk, or a flyback secondary wired in reverse - ABT
    // #904). Power is a magnitude, so derive it from |Vout|; the load current keeps Vout's sign,
    // which is exactly right for the sink below (a negative rail draws current 0 -> node).
    const double P = hasPower ? power : std::fabs(vout) * current;
    const double I = hasCurrent ? current : (vout != 0 ? power / vout : 0);

    // Distinct element name per output: bare for the primary (outputIndex 0, keeps the single-output
    // decks byte-identical), numeric-suffixed for additional outputs so names never collide.
    const std::string sfx = (outputIndex == 0) ? std::string() : std::to_string(outputIndex);
    std::ostringstream c;
    c.precision(10);
    if (loadType == "resistive") {
        if (P <= 0 || vout == 0)
            throw std::runtime_error("TasAssembler: cannot size a resistive load (need Vout != 0 and power > 0)");
        c << "Rload" << sfx << " " << node << " 0 " << (vout * vout / P) << "\n";
    } else if (loadType == "constantCurrent") {
        // Ideal current sink: I flows node -> 0 through the source, i.e. drawn out of the output.
        c << "Iload" << sfx << " " << node << " 0 DC " << I << "\n";
    } else if (loadType == "constantPower") {
        // CPL — behavioural sink drawing constant power P (negative incremental resistance). A naive
        // i = P/v pins the output at 0 forever at startup (v->0 => ~unbounded sink). A resistive soft
        // knee instead becomes a near-short at low v and traps a weak source at a spurious low
        // equilibrium. Use a CURRENT-LIMITED CPL: i = P/max(v, Vk). Below Vk it draws a constant Imax
        // = P/Vk (not a short, so the output can climb through startup); above Vk it is exact P/v —
        // and Vk = Vout/2 keeps the operating point (v ~ Vout) firmly in the true constant-power region.
        if (P <= 0 || vout == 0)
            throw std::runtime_error("TasAssembler: cannot size a constant-power load (need Vout != 0 and power > 0)");
        // Work on |v|: on a negative rail the knee and the sink both mirror, so the branch draws
        // constant power out of a rail sitting below ground exactly as it does above it.
        const double vKnee = 0.5 * std::fabs(vout);   // Imax = P/Vk = 2*Iop; constant power for |v| > |Vout|/2
        const std::string vAbs = "abs(V(" + node + "))";
        if (vout > 0)
            c << "Bload" << sfx << " " << node << " 0 I = " << P << " / max(" << vAbs << ", " << vKnee << ")\n";
        else
            c << "Bload" << sfx << " " << node << " 0 I = -" << P << " / max(" << vAbs << ", " << vKnee << ")\n";
    } else {
        throw std::runtime_error("TasAssembler: loadType '" + loadType + "' is not supported by the "
                                 "ngspice emitter yet (battery / converter loads need extra parameters)");
    }
    return c.str();
}

// Fidelity inferred PER COMPONENT from its data: a BOUND part (real architecture / manufacturerInfo
// from the librarian's selection) -> DATASHEET (real device model); a pre-sourcing SEED (empty part +
// requirements) -> REQUIREMENTS (ideal). This lets the SAME TAS get progressively more real as parts
// are bound (the Heaviside librarian round-trip), and mixed (real magnetic + ideal passives) decks.
// An explicit fidelity.componentOrigins["<ref>"] entry is a USER DIRECTIVE and wins over the
// inference: REQUIREMENTS renders the ideal seed model even for a bound part; DATASHEET/MKF_MODEL
// demand the corresponding data and the family converter throws when it is absent (no downgrade).
PEAS::Fidelity infer_fidelity(const std::string& ref, const json& data, const PEAS::Fidelity& base) {
    if (auto it = base.componentOrigins.find(ref); it != base.componentOrigins.end()) {
        PEAS::Fidelity f = base;
        f.origin = it->second;
        return f;
    }
    auto bound = [](const json& obj) {
        return obj.is_object() && (obj.contains("manufacturerInfo") || obj.contains("core") || obj.contains("coil"));
    };
    bool real = false;
    if (data.contains("semiconductor") && data.at("semiconductor").is_object()) {
        const json& s = data.at("semiconductor");
        for (const char* k : {"mosfet", "diode", "igbt", "bjt", "optocoupler"})
            if (s.contains(k) && bound(s.at(k))) real = true;
    } else if (data.contains("capacitor"))  real = bound(data.at("capacitor"));
    else if (data.contains("resistor"))     real = bound(data.at("resistor"));
    else if (data.contains("varistor"))     real = bound(data.at("varistor"));
    else if (data.contains("thermistor"))   real = bound(data.at("thermistor"));
    else if (data.contains("protection"))   real = bound(data.at("protection"));
    else if (data.contains("controller"))   real = bound(data.at("controller"));
    else if (data.contains("magnetic"))     real = bound(data.at("magnetic"));
    PEAS::Fidelity f = base;
    f.origin = real ? PEAS::Fidelity::Origin::DATASHEET : PEAS::Fidelity::Origin::REQUIREMENTS;
    // A magnetic whose component carries an MKF-exported subcircuit in its PEAS `outputs` (CIAS ABT #947:
    // magnetic.modelOutputs is a key the MAS magnetic schema forbids) uses the MKF_MODEL origin specifically (the real
    // magnetic path), as opposed to the DATASHEET (datasheet-parasitics) path used by other parts.
    if (data.contains("magnetic") && data.at("magnetic").is_object()
        && data.contains("outputs")
        && data.at("outputs").is_object()
        && data.at("outputs").contains("spiceSubcircuit"))
        f.origin = PEAS::Fidelity::Origin::MKF_MODEL;
    return f;
}

// ngspice node/identifier-safe form of an arbitrary TAS port/stage name.
std::string sanitize(const std::string& s) {
    std::string r;
    for (char c : s) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_') r += c;
        else if (c == '+') r += 'p';
        else if (c == '-') r += 'n';
        else r += '_';
    }
    return r;
}

// Numerical dV/dt convergence snubbers tame the infinite dV/dt of an IDEAL switch so ngspice converges.
// When the switch becomes a REAL model carrying its output capacitance Coss (and the rectifier diode its
// junction cap Cj), THAT parasitic does the dV/dt limiting physically, so the numerical snubber is redundant
// and would over-damp (skew ZVS/loss). We strip it then — but ONLY when every semiconductor in the brick is
// real-and-carries-its-parasitic (else an ideal switch still needs it).
//
// The numerical aids are tagged EXPLICITLY at emit time (cfg::mark_numerical_aid → the schema-legal
// inputs.designRequirements.name == cfg::kNumericalAidName marker), NOT inferred from the refdes (ABT #96):
// a refdes-prefix test silently deleted any real, sourceable part whose name happened to start with
// Csn/Rsn/Csw. FUNCTIONAL aids that must survive to the real deck (the Rdcr* coupled-inductor loop-breakers
// and the DAB's Rbias* DC-reference) are simply left unmarked, so they are never candidates here.
bool is_numerical_snubber(const json& componentData) {
    return Kirchhoff::cfg::is_numerical_aid(componentData);
}

// A bound controller's datasheet category (manufacturerInfo.datasheetInfo.function.category), if stated.
std::optional<std::string> controller_category(const json& data) {
    if (!data.is_object() || !data.contains("controller") || !data.at("controller").is_object()) return std::nullopt;
    const json& c = data.at("controller");
    if (!c.contains("manufacturerInfo") || !c.at("manufacturerInfo").contains("datasheetInfo")) return std::nullopt;
    const json& di = c.at("manufacturerInfo").at("datasheetInfo");
    if (!di.contains("function") || !di.at("function").contains("category")
        || !di.at("function").at("category").is_string())
        return std::nullopt;
    return di.at("function").at("category").get<std::string>();
}

// A bound controller with no behavioral law that CTAS lowers from its record (ABT #2705: the shunt regulator and
// the gate driver; every other category throws MissingBehavioralModel in CTAS).
bool controller_lowered_from_record(const json& data) {
    if (!data.is_object() || !data.contains("controller") || data.at("controller").contains("behavioral")) return false;
    const auto cat = controller_category(data);
    return cat && (*cat == "shuntRegulator" || *cat == "gateDriver");
}

// A controller that is sourced for the BOM only while a pwm stimulus drives the gate: no behavioral law and no
// record lowering (a PWM controller IC, or a controller seed).
bool controller_is_bom_only(const json& data) {
    return data.is_object() && data.contains("controller") && data.at("controller").is_object()
           && !data.at("controller").contains("behavioral") && !controller_lowered_from_record(data);
}

bool stage_has_record_lowered_controller(const json& stage) {
    if (!stage.contains("circuit") || !stage.at("circuit").is_object()) return false;
    for (const auto& c : stage.at("circuit").value("components", json::array()))
        if (c.contains("data") && controller_lowered_from_record(c.at("data"))) return true;
    return false;
}

// The value of the one resistor / capacitor atom a passive's leaf holds (its own family converter resolves it).
std::optional<double> passive_atom_value(const json& leaf, const char* family, const char* quantity) {
    std::optional<double> v;
    for (const auto& a : leaf.at("components")) {
        const json& d = a.at("data");
        if (!d.contains(family) || !d.contains("inputs") || !d.at("inputs").contains("designRequirements")
            || !d.at("inputs").at("designRequirements").contains(quantity))
            continue;
        if (v) return std::nullopt;   // two atoms of the family: no single value
        v = PEAS::resolve_dimensional_values(d.at("inputs").at("designRequirements").at(quantity));
    }
    return v;
}

// A control stage carries a BEHAVIOURAL ANALOG control LAW iff one of its components has a `data.analog`
// block (comparator / integrator / multiplier / summer) — the blocks CIAS lowers into B-sources. Such a
// law is the ACTUAL gate driver of a closed-loop converter (PFC / Vienna have no open-loop stimulus, so
// their switch is driven ONLY by this law). A bare CTAS controller-IC seed (data.controller only) carries
// no analog law and is sourced for the BOM only. Used to decide which role:control stages to render.
bool stage_has_analog_control_law(const json& stage) {
    if (!stage.contains("circuit") || !stage.at("circuit").is_object()) return false;
    const json& brick = stage.at("circuit");
    if (!brick.contains("components") || !brick.at("components").is_array()) return false;
    for (const auto& c : brick.at("components")) {
        if (!c.contains("data") || !c.at("data").is_object()) continue;
        const json& data = c.at("data");
        if (data.contains("analog"))
            return true;   // a raw AAS analog block (comparator/integrator/multiplier/summer) -> render
        // A CTAS controller carrying its BEHAVIOURAL law (controller.behavioral, lowered by ctas_to_cias into AAS
        // blocks) is a gate driver too: the CLLC/CLLLC current-sensed synchronous rectifier, whose comparators
        // commutate the receiving bridge on the sign of its tank current (ABT #1525). A controller-IC seed
        // (controller + designRequirements, no behavioral) stays BOM-only.
        if (data.contains("controller") && data.at("controller").is_object() &&
            data.at("controller").contains("behavioral"))
            return true;
    }
    return false;
}

} // namespace

static std::string to_lower(std::string s) { for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return s; }

const char* to_string(BomOnlyReason reason) {
    switch (reason) {
        case BomOnlyReason::MissingBehavioralModel: return "MissingBehavioralModel";
    }
    throw std::logic_error("to_string(BomOnlyReason): unknown enumerator");
}

static std::string tas_to_spice(const json& tasDoc, const PEAS::Fidelity& fidelity,
                                CIAS::SpiceDialect dialect, const LeakageProvider& leakageProvider = {},
                                AssemblyReport* report = nullptr) {
    // Every controller left out of the deck is recorded (ABT #2705 round 4: skip, but report it).
    auto report_bom_only = [&](const std::string& stageName, const json& brick, bool lawlessOnly) {
        if (!report) return;
        for (const auto& c : brick.value("components", json::array())) {
            if (!c.contains("data") || !c.at("data").is_object() || !c.at("data").contains("controller")) continue;
            if (lawlessOnly && !controller_is_bom_only(c.at("data"))) continue;
            report->bomOnlyControllers.push_back(BomOnlyController{
                stageName, c.at("name").get<std::string>(), BomOnlyReason::MissingBehavioralModel,
                {"controller.behavioral"}});
        }
    };
    const bool lt = (dialect == CIAS::SpiceDialect::Ltspice);
    const json& topo = tasDoc.at("topology");
    const json& stages = topo.at("stages");
    const json interStage = topo.value("interStageConnections", json::array());
    const json sim = tasDoc.value("simulation", json::object());

    // --- 1. inter-stage groups: (stage,port) -> group name; group -> {kind,direction,nodeName} ---
    std::map<std::pair<std::string, std::string>, std::string> groupOf;
    std::map<std::string, std::string> groupKind, groupDir;
    for (const auto& ic : interStage) {
        const std::string name = ic.at("name").get<std::string>();
        // kind is schema-required for every interStageConnection (internalNet "wire" / externalNet
        // "externalPort"); direction is schema-required for external ports. Read them as required — a
        // missing kind/direction is a malformed topology, not something to silently default (no-fallback rule).
        const std::string kind = ic.at("kind").get<std::string>();
        groupKind[name] = kind;
        groupDir[name] = (kind == "externalPort") ? ic.at("direction").get<std::string>() : std::string();
        for (const auto& ep : ic.at("endpoints"))
            groupOf[{ep.at("stage").get<std::string>(), ep.at("port").get<std::string>()}] = name;
    }
    auto group_node = [&](const std::string& g) -> std::string {
        if (groupKind[g] == "externalPort" && contains_ci(g, "gnd")) return "0";
        return g;
    };

    // The external node a stage port resolves to: the inter-stage group node if the port is
    // grouped, else a private net "<stage>__<port>" (e.g. a gate driven only by the stimulus).
    auto node_for_stage_port = [&](const std::string& stage, const std::string& port) -> std::string {
        auto it = groupOf.find({stage, port});
        if (it != groupOf.end()) return group_node(it->second);
        return stage + "__" + port;
    };

    // --- 2. each stage -> its OWN .subckt (CIAS brick), instantiated with an X line ---
    // Each stage in topology.stages[] is an independent CIAS brick; we keep that structure in the
    // netlist (one subcircuit per stage) instead of flattening every atom into one circuit. The
    // subcircuit's formal nodes are the stage's ports (in order); the X line wires them to the
    // global nodes from the inter-stage connections.
    // CIAS moved the dialect from a per-call arg to converter state: the simulator target is chosen at
    // construction (CircuitSimulator), and to_subckt() renders in that dialect. Build the converter once
    // for this deck's dialect.
    CIAS::CiasCircuitConverter conv(lt ? CIAS::CircuitSimulator::Ltspice
                                       : CIAS::CircuitSimulator::Ngspice);
    std::ostringstream subckts, instances;
    // Real-magnetic ngspice subcircuits (MKF export) are GLOBAL defs hoisted to the deck top level
    // (deduplicated by reference); stage bodies only instantiate them via an X line. They can't be
    // inlined in a stage brick — the brick serializer mangles nested .subckt/.param/.ends.
    std::ostringstream magSubckts;
    std::set<std::string> seenMagRefs;
    // (stage,component,pin) -> the stage port it is exposed on (for the stimulus to reach it).
    std::map<std::tuple<std::string, std::string, std::string>, std::string> pinPort;
    // Switching frequencies of the controllers rendered into the deck (controller.behavioral.switchingFrequency, which
    // CTAS has checked against the part's oscillator): the deck's timescale when no pwm stimulus sets one.
    std::set<double> controllerFrequencies;
    bool deckHasRealComponent = false;   // any real part (DATASHEET semi OR MKF_MODEL magnetic) -> gets cshunt
    bool deckHasPwmStimulus = false;
    for (const auto& st : sim.value("stimulus", json::array()))
        if (st.contains("waveform") && st.at("waveform").value("type", "") == "pwm") deckHasPwmStimulus = true;
    // The operating point's ambient (degC), which a thermistor's resistance depends on. Absent -> unset, and a
    // thermistor throws (RAS) rather than assume 25 degC.
    std::optional<double> ambient;
    {
        const json& in = tasDoc.at("inputs");
        if (in.contains("operatingPoints") && in.at("operatingPoints").is_array() && !in.at("operatingPoints").empty()
            && in.at("operatingPoints").at(0).contains("ambientTemperature"))
            ambient = PEAS::resolve_dimensional_values(in.at("operatingPoints").at(0).at("ambientTemperature"));
    }

    // The frequency a leakage provider evaluates at (see LeakageProvider): the stated design-wide switching
    // frequency, else the pwm stimuli's common frequency. Looked up only when a choke needs the provider.
    auto leakage_frequency = [&]() -> double {
        const json& in = tasDoc.at("inputs");
        if (in.contains("designRequirements") && in.at("designRequirements").contains("switchingFrequency"))
            return PEAS::resolve_dimensional_values(in.at("designRequirements").at("switchingFrequency"));
        std::set<double> fs;
        for (const auto& st : sim.value("stimulus", json::array()))
            if (st.contains("waveform") && st.at("waveform").value("type", "") == "pwm")
                fs.insert(st.at("waveform").at("frequency").get<double>());
        if (fs.size() == 1) return *fs.begin();
        throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.switchingFrequency"},
                             "TasAssembler: a common-mode choke's leakage comes from the leakage provider at the "
                             "switching frequency, and the document states none (no designRequirements."
                             "switchingFrequency, and " + std::to_string(fs.size()) + " distinct pwm stimulus "
                             "frequencies)");
    };
    MAS::LeakageOf leakageOf;
    if (leakageProvider)
        leakageOf = [&](const json& record) { return leakageProvider(record, leakage_frequency()); };

    // A per-component fidelity override naming a ref that exists nowhere in the TAS is a caller
    // error (typo / stale ref) — validate up front rather than silently ignoring the directive.
    if (!fidelity.componentOrigins.empty()) {
        std::set<std::string> refs;
        for (const auto& stage : stages)
            if (stage.contains("circuit") && stage.at("circuit").is_object()
                && stage.at("circuit").contains("components"))
                for (const auto& comp : stage.at("circuit").at("components"))
                    refs.insert(comp.value("name", std::string()));
        for (const auto& [ref, org] : fidelity.componentOrigins)
            if (!refs.count(ref))
                throw std::runtime_error("TasAssembler: fidelity.components override names '" + ref +
                                         "' but no component with that ref exists in the TAS");
    }

    for (const auto& stage : stages) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;  // control stages (no brick)
        // A physicalControl stage (role "control") DOES carry a circuit (its controller IC),
        // but it is sourced for the BOM only — the gate is driven by the stimulus, not by
        // instantiating the controller in the power deck. Skip it so a sourced control IC never
        // double-drives the gate; the fill still walks its circuit. EXCEPTION: a control stage that
        // carries a behavioural ANALOG control LAW (PFC/Vienna's comparator+integrator+multiplier
        // closed loop) is the ONLY thing driving its switch — there is no stimulus — so it MUST be
        // lowered into the deck. Without this the PFC/Vienna switch gate floats and the converter
        // delivers ~0 V (a regression from emitting a control-IC seed in every topology and skipping
        // every role:control stage).
        // ABT #2705 (Alf 2026-12-01, round 4): SKIP, BUT REPORT IT. A control stage holding a bound shunt
        // regulator or gate driver (CTAS lowers those from the record) is rendered too; inside it, under a pwm
        // stimulus, the controllers without a law stay BOM-only (bomOnly below). Every controller of a skipped
        // stage goes to report->bomOnlyControllers (reason MissingBehavioralModel), so the skip is never silent.
        if (stage.value("role", "") == "control" && !stage_has_analog_control_law(stage)
            && !stage_has_record_lowered_controller(stage)) {
            report_bom_only(stage.at("name").get<std::string>(), stage.at("circuit"), true);
            continue;
        }
        const std::string sname = stage.at("name").get<std::string>();
        const json& brick = stage.at("circuit");

        // Build the per-stage CIAS atom-brick (ports + expanded atoms + local wiring), sanitizing
        // port names to ngspice-safe identifiers.
        json sub;
        sub["name"] = sanitize(sname);
        sub["ports"] = json::array();
        for (const auto& p : brick.at("ports"))
            sub["ports"].push_back(json{{"name", sanitize(p.at("name").get<std::string>())}});

        sub["components"] = json::array();
        sub["connections"] = json::array();
        // Expand each component to its (possibly multi-atom) leaf and INLINE it: the leaf's ports ARE
        // the component's pins; its internal nets become "<comp>__<net>"; its atoms become "<comp>"
        // (single-atom, deck unchanged) or "<comp>_<atom>" (multi-atom equivalent circuit, e.g. a real
        // capacitor = C + series ESR). Fidelity is inferred per component (bound part -> real model).
        // leaf port -> the atom pin(s) it exposes. A vector (not a single pin) so one leaf port can fan
        // out to several atom pins — e.g. a controller leaf whose `nodeC` sense port feeds two
        // comparators. Single-atom leaves (every passive/switch) map a port to exactly one pin.
        std::map<std::string, std::map<std::string, std::vector<std::pair<std::string, std::string>>>> portToAtomPin;
        // Strip this brick's numerical dV/dt snubbers iff EVERY semiconductor is a real part whose parasitic
        // (mosfet Coss / diode Cj) is at least as large as the LARGEST snubber cap in the brick — i.e. the
        // device can actually REPLACE that snubber for convergence. A real part missing its parasitic, OR
        // whose parasitic is SMALLER than the snubber (a small-Coss HV switch can't tame the dV/dt the 2.2 nF
        // node snubber was handling at the coarse period/200 timestep), keeps the snubbers — the deck stays
        // convergent, just slightly over-damped. Any ideal seed keeps them too. Per-component, so a librarian
        // round-trip that fully sources a brick can strip even with the deck's base still REQUIREMENTS. (This
        // magnitude gate is why stripping a 2.2 nF node snubber needs Coss>=2.2 nF, while an energy-sized DAB
        // (~600 pF) or a 100 pF rectifier snubber strips with an ordinary nF-scale parasitic.)
        auto numAt = [](const json& obj, std::initializer_list<const char*> path) -> double {
            const json* cur = &obj;
            for (const char* k : path) { if (!cur->is_object() || !cur->contains(k)) return 0.0; cur = &cur->at(k); }
            if (cur->is_number()) return cur->get<double>();
            if (cur->is_object() && cur->contains("nominal") && cur->at("nominal").is_number())
                return cur->at("nominal").get<double>();
            return 0.0;
        };
        double maxSnubberCap = 0.0;
        for (const auto& comp : brick.at("components"))
            if (is_numerical_snubber(comp.at("data"))) {
                const double c = numAt(comp.at("data"), {"inputs", "designRequirements", "capacitance"});
                if (c > maxSnubberCap) maxSnubberCap = c;
            }
        bool hasSemi = false, allRealAdequate = true;
        for (const auto& comp : brick.at("components")) {
            const json& cd = comp.at("data");
            if (!cd.is_object() || !cd.contains("semiconductor")) continue;
            hasSemi = true;
            if (infer_fidelity(comp.at("name").get<std::string>(), cd, fidelity).origin
                != PEAS::Fidelity::Origin::DATASHEET) { allRealAdequate = false; continue; }
            deckHasRealComponent = true;
            const json& semi = cd.at("semiconductor");
            if (semi.contains("mosfet") &&
                numAt(semi.at("mosfet"), {"manufacturerInfo", "datasheetInfo", "electrical", "outputCapacitance"}) < maxSnubberCap)
                allRealAdequate = false;
            if (semi.contains("diode") &&
                numAt(semi.at("diode"), {"manufacturerInfo", "datasheetInfo", "electrical", "junctionCapacitance"}) < maxSnubberCap)
                allRealAdequate = false;
        }
        const bool stripSnubbers = hasSemi && allRealAdequate;

        // A topology supplies an ideal anti-parallel BODY DIODE across each ideal switch (dead-time freewheel
        // / clamp). When the switch becomes REAL it carries its OWN body diode (the SAS multi-atom leaf), so
        // the topology one is a duplicate — two ideal diodes in parallel across the same node pair is a
        // SINGULAR mesh ngspice can't solve ("timestep too small; trouble with node ..."). Strip the topology
        // body diode iff it is anti-parallel to a REAL switch (its anode/cathode nets are that switch's
        // source/drain). Detected structurally from the brick wiring, so it needs no per-topology marker and
        // never touches a rectifier diode (those don't sit across a switch). Independent of the snubber gate.
        std::map<std::pair<std::string, std::string>, std::string> pinNet;
        for (const auto& conn : brick.at("connections")) {
            const std::string net = conn.at("name").get<std::string>();
            for (const auto& ep : conn.at("endpoints"))
                if (ep.contains("component"))
                    pinNet[{ep.at("component").get<std::string>(), ep.at("pin").get<std::string>()}] = net;
        }
        auto netOf = [&](const std::string& c, const std::string& p) -> std::string {
            auto it = pinNet.find({c, p}); return it == pinNet.end() ? std::string() : it->second;
        };
        std::vector<std::pair<std::string, std::string>> realSwitchDS;   // {drain net, source net} per real mosfet
        for (const auto& comp : brick.at("components")) {
            const json& cd = comp.at("data");
            const std::string n = comp.at("name").get<std::string>();
            if (cd.is_object() && cd.contains("semiconductor") && cd.at("semiconductor").contains("mosfet")
                && infer_fidelity(n, cd, fidelity).origin == PEAS::Fidelity::Origin::DATASHEET) {
                realSwitchDS.push_back({netOf(n, "drain"), netOf(n, "source")});
            }
        }
        auto isRedundantBodyDiode = [&](const std::string& dn, const json& dd) -> bool {
            if (!dd.is_object() || !dd.contains("semiconductor") || !dd.at("semiconductor").contains("diode"))
                return false;
            const std::string a = netOf(dn, "anode"), k = netOf(dn, "cathode");
            if (a.empty() || k.empty()) return false;
            for (const auto& ds : realSwitchDS)
                if ((a == ds.second && k == ds.first) || (a == ds.first && k == ds.second)) return true;
            return false;
        };

        std::set<std::string> strippedNumericalAids;   // snubbers + redundant body diodes dropped for a real brick
        // Controllers that stay BOM-only in a rendered control stage while a pwm stimulus drives the gate (the
        // stage was rendered for a record-lowered shunt regulator / gate driver it also holds).
        std::set<std::string> bomOnly;
        // (component, pin) consumed as circuit context, not wired: a controller's oscillator programming pin that
        // its leaf does not expose (the R_T / C_T on it becomes the CtasContext).
        std::set<std::pair<std::string, std::string>> consumedPins;
        std::map<std::string, const json*> compData;
        for (const auto& comp : brick.at("components")) compData[comp.at("name").get<std::string>()] = &comp.at("data");
        for (const auto& comp : brick.at("components")) {
            const std::string cname = comp.at("name").get<std::string>();
            if (stage.value("role", "") == "control" && deckHasPwmStimulus && controller_is_bom_only(comp.at("data"))) {
                bomOnly.insert(cname);
                if (report)
                    report->bomOnlyControllers.push_back(BomOnlyController{
                        sname, cname, BomOnlyReason::MissingBehavioralModel, {"controller.behavioral"}});
                continue;
            }
            if (stripSnubbers && is_numerical_snubber(comp.at("data"))) { strippedNumericalAids.insert(cname); continue; }
            if (isRedundantBodyDiode(cname, comp.at("data"))) { strippedNumericalAids.insert(cname); continue; }
            const json& data = comp.at("data");
            const PEAS::Fidelity compFidelity = infer_fidelity(cname, data, fidelity);
            // Hoist a real magnetic's MKF subcircuit to the deck top level (once per reference); the
            // stage body (below) only emits the X instance that references it. Gated on the RESOLVED
            // per-component fidelity, not just data presence: a magnetic the user overrode to ideal
            // must not leave its (unreferenced) .subckt in the deck nor trigger the real-deck cshunt.
            if (compFidelity.origin == PEAS::Fidelity::Origin::MKF_MODEL
                && data.contains("magnetic") && data.at("magnetic").is_object()
                && data.contains("outputs")
                && data.at("outputs").is_object()
                && data.at("outputs").contains("spiceSubcircuit")) {
                deckHasRealComponent = true;   // an MKF_MODEL magnetic is a stiff real core -> needs cshunt too
                const json& sk = data.at("outputs").at("spiceSubcircuit");
                if (seenMagRefs.insert(sk.at("reference").get<std::string>()).second) {
                    std::string text = sk.at("text").get<std::string>();
                    magSubckts << text;
                    if (text.empty() || text.back() != '\n') magSubckts << "\n";
                    magSubckts << "\n";
                }
            }
            LeafContext ctx;
            ctx.ref = cname;
            ctx.ambientTemperature = ambient;
            ctx.leakageOf = leakageOf;
            // Oscillator programming (CTAS electrical.oscillator): the resistor / capacitor on the part's
            // programmingPin are the circuit's R_T / C_T, each valued by its own family converter.
            if (data.contains("controller") && data.at("controller").is_object()
                && data.at("controller").contains("manufacturerInfo")
                && data.at("controller").at("manufacturerInfo").contains("datasheetInfo")) {
                const json& di = data.at("controller").at("manufacturerInfo").at("datasheetInfo");
                if (di.contains("electrical") && di.at("electrical").contains("oscillator")) {
                    const json& osc = di.at("electrical").at("oscillator");
                    const std::string prog = osc.value("programming", "");
                    if (prog == "resistor" || prog == "capacitor" || prog == "resistorCapacitor") {
                        if (!osc.contains("programmingPin"))
                            throw AssemblerError(AssemblerErrorReason::MissingField,
                                                 {"electrical.oscillator.programmingPin"},
                                                 "TasAssembler: controller '" + cname + "' is " + prog +
                                                 "-programmed and states no oscillator programmingPin");
                        const std::string ppin = osc.at("programmingPin").get<std::string>();
                        const std::string pnet = netOf(cname, ppin);
                        if (pnet.empty())
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + ppin},
                                                 "TasAssembler: the oscillator programming pin '" + ppin + "' of "
                                                 "controller '" + cname + "' is not wired in its brick");
                        consumedPins.insert({cname, ppin});
                        for (const auto& [cp, net] : pinNet) {
                            if (net != pnet || cp.first == cname) continue;
                            const json& nd = *compData.at(cp.first);
                            const PEAS::Fidelity nf = infer_fidelity(cp.first, nd, fidelity);
                            auto set_once = [&](std::optional<double>& slot, std::optional<double> v,
                                                const char* what) {
                                // A second R (or C) on the pin is ambiguous even at an equal value: two equal
                                // resistors in parallel are R/2, so no single one of them is R_T.
                                if (!v || slot)
                                    throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + ppin},
                                                         std::string("TasAssembler: no single ") + what + " on the "
                                                         "oscillator programming pin '" + ppin + "' of controller '" +
                                                         cname + "'");
                                slot = v;
                            };
                            if (nd.is_object() && nd.contains("resistor"))
                                set_once(ctx.ctas.timingResistance,
                                         passive_atom_value(RAS::ras_to_cias(nd, nf), "resistor", "resistance"), "R_T");
                            else if (nd.is_object() && nd.contains("capacitor"))
                                set_once(ctx.ctas.timingCapacitance,
                                         passive_atom_value(CAS::cas_to_cias(nd, nf), "capacitor", "capacitance"), "C_T");
                        }
                    }
                }
            }
            {   // highest secondary winding index this brick wires on the component (0: primary only)
                size_t wired = 0;
                for (const auto& [cp, net] : pinNet) {
                    if (cp.first != cname) continue;
                    const std::string& pin = cp.second;
                    static const std::string pre = "secondary";
                    if (pin.compare(0, pre.size(), pre) != 0) continue;
                    const size_t us = pin.find('_', pre.size());
                    if (us == std::string::npos || us == pre.size()) continue;
                    const std::string idx = pin.substr(pre.size(), us - pre.size());
                    if (!std::all_of(idx.begin(), idx.end(), [](unsigned char ch) { return std::isdigit(ch); }))
                        continue;
                    wired = std::max(wired, static_cast<size_t>(std::stoul(idx)));
                }
                ctx.wiredSecondaries = wired;
            }
            json leaf = component_to_leaf(data, compFidelity, ctx);
            if (data.contains("controller") && data.at("controller").is_object()
                && data.at("controller").contains("behavioral")
                && data.at("controller").at("behavioral").contains("switchingFrequency"))
                controllerFrequencies.insert(PEAS::resolve_dimensional_values(
                    data.at("controller").at("behavioral").at("switchingFrequency")));
            const bool single = leaf.at("components").size() == 1;
            // A magnetic's winding atom ("T") keeps the component's name even when the leaf adds atoms (the
            // DATASHEET winding resistances, MAS Rpri/Rsec<i>): every consumer of the deck reads the winding
            // branches as L<comp>_pri / L<comp>_sec<i> (ConverterExtract, ComponentWaveforms, the initial
            // currents below), and the resistances must not rename them.
            const bool magneticLeaf = data.is_object() && data.contains("magnetic");
            auto aname = [&](const std::string& lc) {
                return (single || (magneticLeaf && lc == "T")) ? cname : cname + "_" + lc;
            };
            for (const auto& lc : leaf.at("components"))
                sub["components"].push_back(json{{"name", aname(lc.at("name").get<std::string>())},
                                                 {"data", lc.at("data")}});
            for (const auto& lconn : leaf.at("connections")) {
                std::string lport;
                std::vector<std::pair<std::string, std::string>> pins;
                for (const auto& ep : lconn.at("endpoints")) {
                    if (ep.contains("port")) lport = ep.at("port").get<std::string>();
                    else if (ep.contains("component"))
                        pins.push_back({aname(ep.at("component").get<std::string>()),
                                        ep.at("pin").get<std::string>()});
                }
                if (!lport.empty() && !pins.empty()) {
                    portToAtomPin[cname][lport] = pins;            // leaf port -> all atom pins it exposes
                } else {                                            // internal net of the equivalent circuit
                    json ic; ic["name"] = cname + "__" + lconn.at("name").get<std::string>();
                    ic["endpoints"] = json::array();
                    for (const auto& pr : pins)
                        ic["endpoints"].push_back(json{{"component", pr.first}, {"pin", pr.second}});
                    sub["connections"].push_back(ic);
                }
            }
        }

        // A gate driver's output follows V(vdd, gnd) (CTAS): both supply ports must be wired to the nets that supply
        // and reference it (decision 2026-12-01: the CIAS document names them by leaf port).
        for (const auto& comp : brick.at("components")) {
            const std::string cn = comp.at("name").get<std::string>();
            if (bomOnly.count(cn) || controller_category(comp.at("data")) != std::optional<std::string>("gateDriver")
                || comp.at("data").at("controller").contains("behavioral"))
                continue;
            for (const char* port : {"vdd", "gnd"})
                if (netOf(cn, port).empty())
                    throw AssemblerError(AssemblerErrorReason::MissingField, {cn + "." + port},
                                         "TasAssembler: gate driver '" + cn + "' has no wired '" + port + "' port; "
                                         "its output follows V(vdd, gnd)");
        }

        // The stage brick's connections, each (component,pin) remapped to the real atom+pin it became.
        for (const auto& conn : brick.at("connections")) {
            std::string exposedPort;
            for (const auto& ep : conn.at("endpoints"))
                if (ep.contains("port")) exposedPort = ep.at("port").get<std::string>();

            json c;
            c["name"] = conn.at("name").get<std::string>();
            c["endpoints"] = json::array();
            for (const auto& ep : conn.at("endpoints")) {
                if (ep.contains("component")) {
                    const std::string cn = ep.at("component").get<std::string>();
                    if (strippedNumericalAids.count(cn)) continue;   // endpoint of a stripped snubber / body diode
                    if (bomOnly.count(cn)) continue;                 // a BOM-only controller is not instantiated
                    const std::string rawPin = ep.at("pin").get<std::string>();
                    std::string pn = rawPin;
                    auto cit = portToAtomPin.find(cn);
                    if (cit != portToAtomPin.end() && !cit->second.count(pn)) {
                        const json& cd = *compData.at(cn);
                        if (consumedPins.count({cn, pn})) continue;  // oscillator programming pin -> CtasContext
                        // A package pin designator ('1', '2', ...) of a semiconductor maps to its leaf port through
                        // the record's mechanical.pinout (SAS; throws SasConversionError PinoutRequired / UnknownPin /
                        // PinoutInconsistent when it cannot).
                        if (cd.is_object() && cd.contains("semiconductor")) pn = SAS::leaf_port_for_pin(cd, pn);
                    }
                    if (cit == portToAtomPin.end() || !cit->second.count(pn))
                        throw std::runtime_error("TasAssembler: pin '" + pn + "' of " + sname + "." + cn +
                                                 " is not exposed by its component leaf");
                    for (const auto& ap : cit->second.at(pn))   // fan-out: one brick pin -> ≥1 atom pin
                        c["endpoints"].push_back(json{{"component", ap.first}, {"pin", ap.second}});
                    if (!exposedPort.empty()) pinPort[{sname, cn, rawPin}] = exposedPort;
                } else if (ep.contains("port")) {
                    c["endpoints"].push_back(json{{"port", sanitize(ep.at("port").get<std::string>())}});
                }
            }
            // A private snubber node whose every endpoint was stripped becomes empty — drop it (no floating node).
            if (!c.at("endpoints").empty()) sub["connections"].push_back(c);
        }

        std::string subcktText = conv.to_subckt(CIAS::CiasCircuit::from_json(sub));
        // Initial winding currents (TAS initialBranchCurrent): IC=<A> on that winding's inductor line in
        // this stage's subcircuit; the transient then runs with UIC (see the .tran below). The CIAS
        // serializer names a magnetic's windings L<comp>_pri, L<comp>_sec1, ... — a winding without such
        // a line (e.g. a real-fidelity magnetic rendered as an MKF subcircuit) cannot take an initial
        // current here, and that is an error, not something to skip.
        if (tasDoc.contains("simulation") && tasDoc.at("simulation").contains("initialConditions")) {
            for (const auto& ic : tasDoc.at("simulation").at("initialConditions")) {
                if (!ic.contains("current")) continue;
                if (ic.at("stage").get<std::string>() != sname) continue;
                const std::string comp = ic.at("component").get<std::string>();
                const int winding = ic.value("winding", 0);
                const std::string suffix = winding == 0 ? std::string("pri") : "sec" + std::to_string(winding);
                const std::string want = to_lower("L" + comp + "_" + suffix);
                std::istringstream in(subcktText);
                std::ostringstream out;
                std::string line;
                bool found = false;
                while (std::getline(in, line)) {
                    const std::string first = to_lower(line.substr(0, line.find(' ')));
                    if (!found && first == want) {
                        std::ostringstream v;
                        v.precision(17);   // a restart state: every digit counts (the default 6 truncated it)
                        v << line << " IC=" << ic.at("current").get<double>();
                        line = v.str();
                        found = true;
                    }
                    out << line << "\n";
                }
                if (!found)
                    throw std::runtime_error("TasAssembler: initial current for winding " + std::to_string(winding)
                                             + " of " + sname + "." + comp + " — no inductor line '" + want
                                             + "' in the stage's subcircuit");
                subcktText = out.str();
            }
        }
        subckts << subcktText << "\n";

        // instance: X<stage> <node per port, in declaration order> <subcktName>
        instances << "X" << sanitize(sname);
        for (const auto& p : brick.at("ports"))
            instances << " " << node_for_stage_port(sname, p.at("name").get<std::string>());
        instances << " " << sanitize(sname) << "\n";
    }

    // --- 3. testbench: subckt defs + instances + input source(s) + load + stimulus + analysis ---
    std::ostringstream os;
    os.precision(10);
    os << "* Kirchhoff TAS-assembled deck (" << (fidelity.is_ideal() ? "ideal" : "real")
       << ", one subcircuit per stage)\n";
    os << magSubckts.str();   // global real-magnetic subcircuit defs (hoisted, deduped)
    os << subckts.str();
    os << instances.str();

    const double vin = op_input_voltage(tasDoc.at("inputs"));
    const json& dreq = tasDoc.at("inputs").at("designRequirements");
    const std::string inputType = dreq.value("inputType", "dc");
    std::string outputNode;
    std::vector<std::string> dcSourceNodes;   // their level must be stated in .ic under uic (below)
    std::vector<std::string> acInputNodes;   // collected for a single floating AC source (acSinglePhase)
    size_t outputIdx = 0;                     // enumerates output external ports -> outputs[] index
    const size_t nOutputs = dreq.at("outputs").size();
    for (const auto& [g, kind] : groupKind) {
        if (kind != "externalPort") continue;
        const std::string node = group_node(g);
        if (node == "0") continue;
        if (groupDir[g] == "input") {
            if (inputType == "acSinglePhase" || inputType == "acThreePhase")
                acInputNodes.push_back(node);   // emit AC source(s) below
            else { os << "V" << g << " " << node << " 0 DC " << vin << "\n"; dcSourceNodes.push_back(node); }
        }
        if (groupDir[g] == "output") {
            // One load per output external port, each sized from its OWN outputs[] condition and given a
            // distinct element name (bare for the primary output, suffixed for the rest) so a multi-output
            // deck does not collide two loads on one name / size both from output 0.
            if (outputIdx >= nOutputs)
                throw std::runtime_error("TasAssembler: more output external ports than declared outputs[] ("
                                         + std::to_string(nOutputs) + ")");
            if (outputIdx == 0) outputNode = node;   // primary output drives the vout meas
            os << emit_load_card(node, tasDoc.at("inputs"), outputIdx);
            ++outputIdx;
        }
    }
    // Single-phase AC input: ONE sinusoidal source. `inputVoltage` is RMS line voltage (schema), so the
    // SIN amplitude is vin·√2; lineFrequency is required for AC. The source FLOATS across the two input
    // terminals (line, neutral) feeding a diode bridge whose DC return is ground — exactly the
    // non-isolated boost-PFC front end. (Falls back to source-to-ground if only one input node exists.)
    if (inputType == "acSinglePhase") {
        if (!dreq.contains("lineFrequency"))
            throw std::runtime_error("TasAssembler: acSinglePhase input requires designRequirements.lineFrequency");
        const json& lf = dreq.at("lineFrequency");
        const double lineFreq = PEAS::resolve_dimensional_values(lf);
        const double vpeak = vin * std::sqrt(2.0);
        const std::string nL = acInputNodes.empty() ? "acLine" : acInputNodes[0];
        const std::string nN = acInputNodes.size() >= 2 ? acInputNodes[1] : std::string("0");
        os << "Vac " << nL << " " << nN << " SIN(0 " << vpeak << " " << lineFreq << ")\n";
    }
    // Three-phase AC input: THREE sinusoidal sources, 120° apart, each from a phase node to ground
    // (neutral = ground = the converter's DC midpoint — a 4-wire connection that keeps every node
    // referenced, vs a floating star). `inputVoltage` is the per-phase (line-to-neutral) RMS, so each
    // amplitude is vin·√2. Phase nodes are taken in sorted group order as A, B, C (0°, −120°, −240°).
    if (inputType == "acThreePhase") {
        if (!dreq.contains("lineFrequency"))
            throw std::runtime_error("TasAssembler: acThreePhase input requires designRequirements.lineFrequency");
        if (acInputNodes.size() < 3)
            throw std::runtime_error("TasAssembler: acThreePhase input needs 3 phase nodes (got "
                                     + std::to_string(acInputNodes.size()) + ")");
        const json& lf = dreq.at("lineFrequency");
        const double lineFreq = PEAS::resolve_dimensional_values(lf);
        const double vpeak = vin * std::sqrt(2.0);
        const char* names[3] = {"Vpha", "Vphb", "Vphc"};
        const double phase[3] = {0.0, -120.0, -240.0};
        for (int i = 0; i < 3; ++i)
            os << names[i] << " " << acInputNodes[i] << " 0 SIN(0 " << vpeak << " " << lineFreq
               << " 0 0 " << phase[i] << ")\n";
    }

    double fsw = 0.0;
    bool fswKnown = false;   // set once a pwm stimulus supplies the switching frequency
    // Every PULSE transition (start time within the period, and the period): used below to keep the
    // transient's stop time out of a gate edge.
    std::vector<PulseEdge> pulseEdges;
    const bool useIcDeck = !sim.value("initialConditions", json::array()).empty();   // .tran … uic (below)
    for (const auto& st : sim.value("stimulus", json::array())) {
        const json& wf = st.at("waveform");
        if (wf.value("type", "") != "pwm") continue;
        const std::string stage = st.at("stage").get<std::string>();
        const std::string comp = st.at("component").get<std::string>();
        const std::string sig = st.at("signal").get<std::string>();   // schema-required on a stimulus
        auto it = pinPort.find({stage, comp, sig});
        if (it == pinPort.end())
            throw std::runtime_error("TasAssembler: stimulus target " + stage + "." + comp +
                                     "." + sig + " is not exposed on a stage port");
        const std::string stimNode = node_for_stage_port(stage, it->second);
        fsw = wf.at("frequency").get<double>();          // schema-required on a pwmWaveform
        fswKnown = true;
        const double duty = wf.at("dutyCycle").get<double>();   // schema-required on a pwmWaveform
        const double period = 1.0 / fsw, ton = duty * period;
        // A statically-held synchronous switch (e.g. an FSBB leg kept ON in the buck/boost region, or a
        // gate held OFF) is expressed as dutyCycle 1.0 / 0.0. A PULSE with ton==period glitches at every
        // period boundary (fall coincident with the next rise), briefly opening the switch; emit a constant
        // DC gate instead. Fractional duties keep the normal PULSE drive.
        if (duty >= 1.0) {
            os << "Vstim_" << stage << "_" << comp << " " << stimNode << " 0 DC 5\n";
        } else if (duty <= 0.0) {
            os << "Vstim_" << stage << "_" << comp << " " << stimNode << " 0 DC 0\n";
        } else {
            // Optional phase shift (degrees) -> PULSE delay TD = phaseDeg/360 * period. Enables
            // interleaved / phase-shifted multi-switch drives (push-pull 180 deg, bridges, etc.).
            const double phaseDeg = wf.value("phase", 0.0);
            // Under uic a pulse that wraps the period end (phase + duty > 360°) starts one period early
            // (ngspice takes a negative TD), else the first period lacks its wrapped head: the switch sits
            // open where it should conduct, and an undamped mode (an FCML boost's flying capacitors, which
            // start on their periodic orbit) keeps that kick for the whole run. Never without uic: the
            // operating point is solved at t = 0, and a gate already on there shorts its inductor through
            // the switch (12 V / 10 mΩ = 1.2 kA in an interleaved boost, 15 kV on Cout at turn-off).
            double td = (phaseDeg / 360.0) * period;
            if (useIcDeck && td + ton > period) td -= period;
            os << "Vstim_" << stage << "_" << comp << " " << stimNode << " 0 PULSE(0 5 "
               << td << " 1n 1n " << ton << " " << period << ")\n";
            pulseEdges.push_back({td, period});                          // rising edge
            pulseEdges.push_back({td + kPulseEdgeTime + ton, period});   // falling edge
        }
    }

    // transient analysis
    double stopTime = 0, maxStep = 0;
    for (const auto& an : sim.value("analyses", json::array())) {
        if (an.value("type", "") == "transient") {
            stopTime = an.at("stopTime").get<double>();   // schema-required on a transientAnalysis
            maxStep = an.value("maximumTimeStep", 0.0);   // optional (defaulted from the reference period)
        }
    }
    // Reference period for the default stopTime/maxStep AND the output-averaging window. A switching
    // converter uses its switching period; a closed-loop AC-input converter (PFC/Vienna, no pwm stimulus)
    // has no switching stimulus in the deck, so use the line period. With neither, there is no timescale to
    // invent — throw (no-fallback rule) rather than fall back to a magic 100 kHz seed.
    double refPeriod = 0.0;
    if (fswKnown) {
        refPeriod = 1.0 / fsw;
    } else if ((inputType == "acSinglePhase" || inputType == "acThreePhase") && dreq.contains("lineFrequency")) {
        refPeriod = 1.0 / PEAS::resolve_dimensional_values(dreq.at("lineFrequency"));
    } else if (controllerFrequencies.size() == 1) {
        // ABT #2705: a DC deck driven by its own rendered controller (no pwm stimulus) switches at that
        // controller's frequency. Reached only where the deck had no timescale before (no stimulus, no line).
        fsw = *controllerFrequencies.begin();
        fswKnown = true;
        refPeriod = 1.0 / fsw;
    }
    if (refPeriod <= 0)
        throw std::runtime_error("TasAssembler: cannot determine a reference period — the deck has no pwm "
                                 "stimulus frequency, no lineFrequency and not exactly one rendered controller "
                                 "switching frequency (" + std::to_string(controllerFrequencies.size()) +
                                 " distinct) to size the transient / averaging window");
    if (stopTime <= 0) stopTime = 600 * refPeriod;
    if (maxStep <= 0) maxStep = refPeriod / 200.0;
    // End a switching deck on a WHOLE number of switching periods (ABT #1525). The extraction reads the LAST
    // period before the stop time and orients each simulated winding signal by its correlation with the
    // analytical one, which starts at the switching cycle (the PULSE delays count from t = 0). The builders ask
    // for a fixed stop time (4 ms), a whole number of periods only at round frequencies: a CLLC solved to
    // 139.32 kHz stopped 0.28 of a period into a cycle, the correlation of the shifted current came out
    // negative, and the extraction flipped both winding currents (-3223 W primary / -3227 W secondary for a
    // converter delivering +3.3 kW). Rounding UP keeps at least the requested settle time.
    if (fswKnown) {
        const double periods = std::ceil(stopTime / refPeriod - 1e-6);
        stopTime = std::max(1.0, periods) * refPeriod;
    }
    stopTime = stop_time_clear_of_gate_edges(stopTime, pulseEdges);

    // Optional initial conditions: pre-charge nodes at t=0 (e.g. a resonant converter's output cap)
    // and run the transient with use-initial-conditions (UIC) so ngspice SKIPS the DC operating point.
    // Two things this unblocks: a resonant tank whose series caps make the DC operating point singular
    // (UIC steps over it), and an active synchronous rectifier that can't self-start into a 0 V output
    // (the precharge gives it a rail to rectify into). The IC node names are inter-stage group /
    // external-port names, mapped to their top-level deck node here (so the in-subckt output cap, whose
    // terminal IS the external port node, is initialised correctly). Simulator-agnostic in TAS; this is
    // just the ngspice realisation.
    const json initialConditions = sim.value("initialConditions", json::array());
    const bool useIc = !initialConditions.empty();
    // A node is either an inter-stage group / external-port name, or "<stage>.<net>" for a net INSIDE a
    // stage's subcircuit (e.g. an isolated rail that has no external port): the stage is instantiated as
    // X<stage>, and ngspice addresses its internal node as X<stage>.<net>.
    for (const auto& ic : initialConditions) {
        if (ic.contains("current")) {
            if (!ic.contains("stage") || !ic.contains("component"))
                throw std::runtime_error("TasAssembler: an initial current needs stage and component: " + ic.dump());
            continue;   // emitted as IC= on the winding's inductor line in its stage subcircuit (above)
        }
        if (!ic.contains("node") || !ic.contains("voltage"))
            throw std::runtime_error("TasAssembler: an initial condition is neither a node voltage nor a winding current: " + ic.dump());
        const std::string node = ic.at("node").get<std::string>();
        const auto dot = node.find('.');
        const std::string deckNode = (dot == std::string::npos) ? group_node(node)
                                                                : "X" + sanitize(node.substr(0, dot)) + "." + node.substr(dot + 1);
        os << ".ic v(" << deckNode << ")=" << ic.at("voltage").get<double>() << "\n";
    }
    // Under uic ngspice computes no operating point: every capacitor starts at the difference of the .ic
    // values of its two nodes, and a node without one counts as 0 V — a DC SOURCE node included. A cap from
    // the input rail (the AHB's blocking cap Cb, Vin to cb_mid) then started at −V(cb_mid) instead of
    // Vin − V(cb_mid). State every DC source's level, as the ngspice manual prescribes for uic.
    if (useIc)
        for (const auto& n : dcSourceNodes) os << ".ic v(" << n << ")=" << vin << "\n";

    // Gear integration + tight tolerances tame the stiff ideal diodes; both ngspice and LTspice accept these
    // option names + the Gear method. For a REAL deck only, append cshunt (cfg::node_shunt_cap, overridable):
    // a tiny node-to-ground cap that keeps a stiff stripped-body-diode resonant tank (llc/src) from going
    // singular. Gated on real semiconductors — it would detune the pinned ideal decks (see KirchhoffConfig).
    os << ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear";
    // savecurrents makes ngspice record every device's terminal current as an @dev[key] vector
    // (@s.<inst>.<sw>[i], @d...[id], @c...[i], @r...[i], @l...[i]) — the data the per-component
    // waveform extraction reads. ngspice-only (LTspice has no such option and would reject it).
    if (!lt) os << " savecurrents";
    // SRC: the full-bridge rectifier's secondary floats on its junctions while the diodes are off (cfg::
    // kSrcJunctionGmin). Keyed on the topology the components declare, like PSHB's shunt below; gmin is a
    // per-circuit option and goes away with the circuit.
    if (deck_declares_topology(tasDoc, "seriesResonantConverter")) os << " gmin=" << cfg::kSrcJunctionGmin;
    if (deckHasRealComponent) {
        // Real-deck convergence aids (ABT #33): cshunt = node-to-ground dV/dt; rshunt = node-to-ground DC
        // reference that breaks a stiff MKF_MODEL core's near-singular branch (cshunt alone can't); itl4 lets
        // the transient grind through a hard point instead of collapsing to "timestep too small". These apply
        // to the whole deck (every node), so a topology that needs a per-node DC path on its IDEAL deck must
        // NOT bolt them on here — it would detune the pinned ideal results; use a deck-local bleed resistor in
        // the brick instead (see e.g. Psfb). (cshunt used to persist into later in-process runs as ngspice's
        // global `cshunt_value`; NgspiceRunner now restores the interpreter's variables before every run.)
        const json in = cfg::object_of(tasDoc.at("inputs"));
        // PSHB's stiff gapped MKF_MODEL core (the low turns ratio the realism gate pins) leaves its fast primary /
        // Lr nodes with no defined dV/dt at 1 pF and the transient collapses across the whole control bracket
        // (abt #66); 1 nF (~1.6 MΩ at fsw) is electrically negligible there. Keyed on the topology the deck's
        // components declare (PEAS designRequirements.topology) — the TAS has no schema-legal place for a solver
        // option, which is why the design no longer writes tas.inputs.config (ABT #1674).
        const double shunt = deck_declares_topology(tasDoc, "phaseShiftedHalfBridgeConverter")
            ? cfg::get(in, "nodeShuntCap", 1e-9) : cfg::node_shunt_cap(in);
        os << " cshunt=" << shunt
           << " rshunt=" << cfg::node_shunt_res(in)
           << " itl4="   << cfg::tran_iter_limit(in);
    }
    os << "\n";
    os << ".tran " << maxStep << " " << stopTime << " 0 " << maxStep << (useIc ? " uic" : "") << "\n";
    // Output-averaging window: cover an integer number of the lowest output-ripple cycle so the mean is not
    // biased by ripple phase. A switching converter ripples at fsw → average 50 switching periods; an
    // AC-input converter's output ripples at 2·fline → average a full line period (refPeriod). Clamp at 0 so
    // a short stopTime can never produce a negative window start.
    const double measSpan = fswKnown ? 50.0 / fsw : refPeriod;
    const double from = std::max(0.0, stopTime - measSpan);
    if (lt) {
        // LTspice (-b batch) auto-runs the .tran and evaluates deck-level .meas directives — no ngspice
        // .control/interactive block. The same measurement, in LTspice's .meas dialect.
        if (!outputNode.empty())
            os << ".meas tran vout AVG V(" << outputNode << ") from=" << from << " to=" << stopTime << "\n";
        os << ".end\n";
    } else {
        os << ".control\nrun\n";
        if (!outputNode.empty()) {
            os << "meas tran vout AVG v(" << outputNode << ") from=" << from << " to=" << stopTime << "\n";
            os << "print vout\n";
        }
        os << ".endc\n.end\n";
    }
    return os.str();
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity) {
    return tas_to_spice(tasDoc, fidelity, CIAS::SpiceDialect::Ngspice);
}

// The catalogue URIs are resolved in memory, for this call only (ABT #2705): the resolved document is a
// local here and is neither written nor returned.
std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const std::string& catalogueDir) {
    if (catalogueDir.empty()) return tas_to_ngspice(tasDoc, fidelity);
    return tas_to_spice(resolve_catalogue_uris(tasDoc, catalogueDir), fidelity, CIAS::SpiceDialect::Ngspice);
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const std::string& catalogueDir) {
    if (catalogueDir.empty()) return tas_to_ltspice(tasDoc, fidelity);
    return tas_to_spice(resolve_catalogue_uris(tasDoc, catalogueDir), fidelity, CIAS::SpiceDialect::Ltspice);
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options) {
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ngspice, options.leakageProvider);
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options) {
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ltspice, options.leakageProvider);
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report) {
    report = AssemblyReport{};
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ngspice, options.leakageProvider, &report);
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report) {
    report = AssemblyReport{};
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ltspice, options.leakageProvider, &report);
}

// Second backend: the SAME assembled circuit rendered in the LTspice dialect. Proves the CIAS→backend
// boundary is simulator-agnostic, not ngspice-shaped (see tests/test_ltspice_backend.cpp).
std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity) {
    return tas_to_spice(tasDoc, fidelity, CIAS::SpiceDialect::Ltspice);
}

} // namespace Kirchhoff
