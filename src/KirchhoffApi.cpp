#include "KirchhoffApi.hpp"

#include "Kirchhoff.hpp"          // design_<topo>/build_<topo>_tas + tas_to_ngspice/ltspice + extract surface
#include "CatalogueResolver.hpp" // CatalogueUriException (typed catalogue-URI failures)
#include "ConverterExtract.hpp"   // extract_operating_point / topology_waveforms / diagnostics / main_magnetic_inputs
#include "ConverterAnalytical.hpp" // captured_operating_points — full-waveform registry filled during builds
#include "ComponentWaveforms.hpp" // component_waveforms — per-component V/I from one ngspice run
#include "DatasheetModels.hpp"    // derive_datasheet_models — realize real-conduction semiconductors
#include "FidelityJson.hpp"       // PEAS::fidelity_from_json
#include "DimensionJson.hpp"      // PEAS::resolve_dimensional_values on raw json (spec validation)
#include "Clllc.hpp"              // topologies not in the Kirchhoff.hpp umbrella
#include "Pfc.hpp"
#include "Vienna.hpp"
#include "Cmc.hpp"                // common-mode choke — a component designer (no TAS), not a topology row
#include "Dmc.hpp"                // differential-mode choke — component designer + LC propose
#include "OfflineInput.hpp" // AC line range -> DC bus range
#include "CurrentTransformer.hpp" // current transformer — component designer (burden-resistor sensing)
#include "KirchhoffConfig.hpp"      // cfg::forced_duty_cycle (ABT #2134)
#include "JsonUtil.hpp"           // strip_nulls — schema-valid serialization of typed MAS objects
#include "ApiError.hpp"           // guarded(): every exception -> the coded "Exception: {error}" envelope

#include <iostream>
#include <algorithm>
#include <optional>
#include <sstream>
#include <iterator>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>
#include <string>
#include <unordered_map>

using json = nlohmann::json;

namespace Kirchhoff {
namespace api {

namespace {

// guarded() (ApiError.hpp) funnels any exception into the "Exception: {\"error\":{code,...}}" string: a bad spec
// surfaces as a coded error report, never a crash / thrown exception crossing the ABI.

// The topology dispatch table: name -> design_<topo>(spec) then build_<topo>_tas(design). Turns KH's 24
// typed (design_X, build_X_tas) pairs into a single by-name entry point (WebLibMKF's process_converter had
// this; the typed KH core did not).
using TasBuilder = std::function<json(const json&)>;

const std::unordered_map<std::string, TasBuilder>& tas_builders() {
    static const std::unordered_map<std::string, TasBuilder> table = {
#define KH_ROW(name) { #name, [](const json& s) { return Kirchhoff::build_##name##_tas(Kirchhoff::design_##name(s)); } }
        KH_ROW(flyback), KH_ROW(boost), KH_ROW(buck), KH_ROW(forward), KH_ROW(two_switch_forward),
        KH_ROW(sepic), KH_ROW(cuk), KH_ROW(zeta), KH_ROW(push_pull), KH_ROW(psfb), KH_ROW(ahb),
        KH_ROW(acf), KH_ROW(fsbb), KH_ROW(llc), KH_ROW(cllc), KH_ROW(clllc), KH_ROW(src), KH_ROW(dab),
        KH_ROW(isolated_buck), KH_ROW(isolated_buck_boost), KH_ROW(weinberg), KH_ROW(pfc),
        KH_ROW(vienna), KH_ROW(pshb), KH_ROW(inverting_buck_boost),
        KH_ROW(two_switch_flyback), KH_ROW(active_clamp_flyback),
        KH_ROW(half_bridge), KH_ROW(full_bridge), KH_ROW(lcc),
#undef KH_ROW
    };
    return table;
}

// The spec's operating ambient temperature [°C]: operatingPoints[0].ambientTemperature, else the documented
// emitted default of 25 (SPEC §2). The 24 converter builders each stamp a hardcoded 25 into the TAS and the
// registry; the api layer resolves the real value here and threads it through in one place (apply_ambient +
// restamp_captured_ambient) rather than editing every builder.
double spec_ambient(const json& spec) {
    if (spec.contains("operatingPoints") && spec.at("operatingPoints").is_array()
        && !spec.at("operatingPoints").empty()) {
        const json& op0 = spec.at("operatingPoints").at(0);
        if (op0.contains("ambientTemperature") && op0.at("ambientTemperature").is_number())
            return op0.at("ambientTemperature").get<double>();
    }
    return 25.0;
}

// Overwrite every ambient the builders stamped uniformly at 25 °C with the spec's real ambient: the TAS-level
// operating points AND every magnetic component's operatingPoints[].conditions (what MKF's adviser designs
// the core against). Only touches magnetics that already carry an ambient, so a component designer's own
// ambient is never clobbered.
void apply_ambient(json& tas, double ambientC) {
    if (tas.contains("inputs") && tas.at("inputs").contains("operatingPoints"))
        for (auto& op : tas.at("inputs").at("operatingPoints"))
            if (op.contains("ambientTemperature")) op["ambientTemperature"] = ambientC;
    if (!tas.contains("topology") || !tas.at("topology").contains("stages")) return;
    for (auto& st : tas.at("topology").at("stages")) {
        if (!st.contains("circuit") || !st.at("circuit").is_object()
            || !st.at("circuit").contains("components")) continue;
        for (auto& c : st.at("circuit").at("components")) {
            if (!c.contains("data") || !c.at("data").is_object()) continue;
            json& data = c.at("data");
            if (!data.contains("magnetic")) continue;
            if (!data.contains("inputs") || !data.at("inputs").is_object()
                || !data.at("inputs").contains("operatingPoints")) continue;
            for (auto& op : data.at("inputs").at("operatingPoints"))
                if (op.contains("conditions") && op.at("conditions").contains("ambientTemperature"))
                    op.at("conditions").at("ambientTemperature") = ambientC;
        }
    }
}

// Requirements that describe no converter must be REFUSED, not designed around. The engine validated in
// places and not in others: fs=0, Vout=0 and Vout>Vin were already rejected with specific exceptions,
// while efficiency=1.5, Vin,min>Vin,nom, Pout=0 and Vin,min=0 sailed through and produced designs whose
// parts were then drawn as fact — a 0 F output capacitor on a Pout=0 buck, a 0 H transformer with a turns
// ratio of zero on a Vin,min=0 forward (ABT #747). Silently designing for a requirement nobody can build
// is exactly what the no-fallbacks rule forbids, so the check lives at the one choke point every caller
// passes through (WASM, pybind, the MCP servers) rather than in 24 builders.
void validate_requirements(const json& spec) {
    if (!spec.contains("designRequirements") || !spec.at("designRequirements").is_object())
        throw std::invalid_argument("spec: designRequirements missing");
    const json& dr = spec.at("designRequirements");

    // TAS's regulation mode per output (TAS inputs.json outputRequirement): Kirchhoff models voltage-regulated outputs
    // only, so any other mode is refused, never designed as if it were voltage-regulated (Alf, 2026-11-15). An output
    // that states none is read as voltage-regulated with a deprecation warning: TAS requires the field and this becomes
    // an error once Kirchhoff's callers state it (WebFrontend, Henry, the examples).
    if (dr.contains("outputs") && dr.at("outputs").is_array()) {
        for (size_t i = 0; i < dr.at("outputs").size(); ++i) {
            const json& o = dr.at("outputs").at(i);
            const std::string name = o.contains("name") && o.at("name").is_string() ? o.at("name").get<std::string>() : std::to_string(i);
            if (!o.contains("regulation")) {
                std::cerr << "[Kirchhoff] deprecated: designRequirements.outputs '" << name
                          << "' states no regulation; read as 'voltage' (TAS requires it; it will become an error)\n";
                continue;
            }
            if (!o.at("regulation").is_string())
                throw std::invalid_argument("designRequirements.outputs '" + name + "': regulation must be a string");
            const std::string mode = o.at("regulation").get<std::string>();
            if (mode != "voltage")
                throw std::invalid_argument("designRequirements.outputs '" + name + "': regulation '" + mode +
                                            "' is not modelled; Kirchhoff models voltage-regulated outputs only");
        }
    }

    if (dr.contains("efficiency") && dr.at("efficiency").is_number()) {
        const double eta = dr.at("efficiency").get<double>();
        if (!(eta > 0.0) || eta > 1.0)
            throw std::invalid_argument("designRequirements.efficiency must be in (0, 1]; got "
                                        + std::to_string(eta));
    }
    if (dr.contains("switchingFrequency")) {
        const double fs = PEAS::resolve_dimensional_values(dr.at("switchingFrequency"));
        if (!(fs > 0.0))
            throw std::invalid_argument("designRequirements.switchingFrequency must be > 0; got "
                                        + std::to_string(fs));
    }
    if (dr.contains("inputVoltage")) {
        const json& iv = dr.at("inputVoltage");
        const double nom = PEAS::resolve_dimensional_values(iv);
        if (!(nom > 0.0))
            throw std::invalid_argument("designRequirements.inputVoltage nominal must be > 0; got "
                                        + std::to_string(nom));
        // A bound is only a bound if it bounds: an input range that excludes its own nominal, or starts at
        // zero volts, describes no supply. (0 is not "unspecified" — an absent bound is.)
        if (iv.is_object() && iv.contains("minimum") && iv.at("minimum").is_number()) {
            const double lo = iv.at("minimum").get<double>();
            if (!(lo > 0.0))
                throw std::invalid_argument("designRequirements.inputVoltage.minimum must be > 0 when given; got "
                                            + std::to_string(lo));
            if (lo > nom)
                throw std::invalid_argument("designRequirements.inputVoltage.minimum (" + std::to_string(lo)
                                            + ") is above the nominal (" + std::to_string(nom) + ")");
        }
        if (iv.is_object() && iv.contains("maximum") && iv.at("maximum").is_number()) {
            const double hi = iv.at("maximum").get<double>();
            if (hi < nom)
                throw std::invalid_argument("designRequirements.inputVoltage.maximum (" + std::to_string(hi)
                                            + ") is below the nominal (" + std::to_string(nom) + ")");
        }
    }
    if (dr.contains("outputs") && dr.at("outputs").is_array()) {
        size_t i = 0;
        for (const json& o : dr.at("outputs")) {
            const std::string name = o.value("name", "outputs[" + std::to_string(i) + "]");
            if (o.contains("voltage")) {
                const double v = PEAS::resolve_dimensional_values(o.at("voltage"));
                // Inverting topologies legitimately ask for a negative rail; zero is not a rail.
                if (v == 0.0)
                    throw std::invalid_argument("output '" + name + "': voltage must be non-zero");
            }
            ++i;
        }
    }
    if (spec.contains("operatingPoints") && spec.at("operatingPoints").is_array()) {
        for (const json& op : spec.at("operatingPoints")) {
            if (!op.contains("outputs") || !op.at("outputs").is_array()) continue;
            for (const json& o : op.at("outputs")) {
                if (!o.contains("power") || !o.at("power").is_number()) continue;
                const double p = o.at("power").get<double>();
                if (!(p > 0.0))
                    throw std::invalid_argument("operating point '" + op.value("name", std::string("?"))
                                                + "', output '" + o.value("name", std::string("?"))
                                                + "': power must be > 0; got " + std::to_string(p));
            }
        }
    }
}

// "I know the design I want" switch-timing pins (ABT #2134): config.forcedDutyCycle is honoured by the PWM
// converters whose design drives one main duty (DutyPin.hpp), config.forcedDeadTime only by the active-clamp
// forward and the isolated buck (the designs with a dead time between complementary switches). Any other
// topology REFUSES them rather than silently designing at a duty the caller did not ask for.
void validate_switch_timing_pins(const std::string& topology, const json& spec) {
    const json config = Kirchhoff::cfg::object_of(spec);
    static const char* const kDutyPinnable[] = {"flyback", "forward", "two_switch_forward", "acf", "push_pull",
                                                "isolated_buck_boost", "isolated_buck"};
    if (cfg::has(config, "forcedDutyCycle") &&
        std::none_of(std::begin(kDutyPinnable), std::end(kDutyPinnable),
                     [&](const char* t) { return topology == t; }))
        throw std::invalid_argument("Duty Cycle: the " + topology + " design does not take a fixed duty cycle "
                                    "(it is available for the flyback, forward, two-switch forward, active clamp "
                                    "forward, push-pull, isolated buck-boost and isolated buck). Leave the Duty "
                                    "Cycle empty.");
    if (cfg::has(config, "forcedDeadTime") && topology != "acf" && topology != "isolated_buck") {
        if (topology == "isolated_buck_boost")
            throw std::invalid_argument("Dead Time: the isolated buck-boost has no complementary switch, so a dead "
                                        "time does not apply. Leave the Dead Time empty.");
        throw std::invalid_argument("Dead Time: the " + topology + " design has no dead time to set (only the "
                                    "active clamp forward and the isolated buck take one). Leave the Dead Time "
                                    "empty.");
    }
}

// The rails a duty-pinned design delivers, {|V|, P} per requested output in order. Read from the design itself
// (design_<topo> is deterministic and cheap): the TAS does not list every rail as an output (the isolated
// buck-boost's and the isolated buck's single secondary is an internal load).
std::vector<std::pair<double, double>> pinned_rails(const std::string& topology, const json& spec) {
    auto legs = [](const auto& d) {
        std::vector<std::pair<double, double>> r;
        for (const auto& leg : d.outputs) r.emplace_back(leg.voltage, leg.power);
        return r;
    };
    if (topology == "flyback") return legs(Kirchhoff::design_flyback(spec));
    if (topology == "forward") return legs(Kirchhoff::design_forward(spec));
    if (topology == "two_switch_forward") return legs(Kirchhoff::design_two_switch_forward(spec));
    if (topology == "acf") return legs(Kirchhoff::design_acf(spec));
    if (topology == "push_pull") return legs(Kirchhoff::design_push_pull(spec));
    if (topology == "isolated_buck_boost") {
        const auto d = Kirchhoff::design_isolated_buck_boost(spec);
        std::vector<std::pair<double, double>> r{{d.primaryVoltage, d.primaryPower}};
        for (const auto& leg : d.secondaries) r.emplace_back(leg.voltage, leg.power);
        return r;
    }
    if (topology == "isolated_buck") {
        const auto d = Kirchhoff::design_isolated_buck(spec);
        std::vector<std::pair<double, double>> r{{d.primaryVoltage, d.primaryPower}};
        for (const auto& leg : d.secondaries) r.emplace_back(leg.voltage, leg.power);
        return r;
    }
    throw std::runtime_error("process_converter: no pinned-duty rails for topology '" + topology + "'");
}

// The pinned-duty result for the caller (ABT #2134): the duty the switch ran at and, per output, the voltage
// asked for next to the voltage and power the design delivers at that duty. The delivered voltage carries the
// sign of the requested one (the design works on magnitudes).
void add_duty_pin_diagnostics(json& diag, const std::string& topology, const json& spec) {
    const json config = Kirchhoff::cfg::object_of(spec);
    const auto duty = Kirchhoff::cfg::forced_duty_cycle(config);
    if (!duty) return;
    const json& requested = spec.at("designRequirements").at("outputs");
    const auto rails = pinned_rails(topology, spec);
    if (requested.size() != rails.size())
        throw std::runtime_error("process_converter: the design has " + std::to_string(rails.size()) +
                                 " output rails for " + std::to_string(requested.size()) + " requested outputs");
    json outputs = json::array();
    for (size_t i = 0; i < rails.size(); ++i) {
        const double asked = PEAS::resolve_dimensional_values(requested.at(i).at("voltage"));
        json o = json::object();
        o["name"] = requested.at(i).contains("name") ? requested.at(i).at("name")
                                                     : json("output " + std::to_string(i + 1));
        o["requestedVoltage"] = asked;
        o["voltage"] = (asked < 0.0) ? -rails[i].first : rails[i].first;
        o["power"] = rails[i].second;
        outputs.push_back(std::move(o));
    }
    diag["forcedDutyCycle"] = *duty;
    diag["outputs"] = std::move(outputs);
}

// diagnostics.dutyCycle is the MODEL's switch duty (ABT #2134), not a re-measurement of the resampled waveform
// (the 128-point resample turned a 0.5 pin into 0.5039, and on the push-pull it measured the dot-reference
// primary half's current, about 1 − D). The duty is the one the analytical solver registered for the main
// magnetic's captured operating point — the operating point diagnostics mirrors. A line-frequency envelope
// (pfc, vienna full line cycle) has no measured duty; its solver registers the duty at the line-voltage peak,
// which is reported. A main magnetic without a registered duty is an error.
void report_model_duty(json& diag, const std::string& topology) {
    const bool measured = diag.contains("dutyCycle");
    std::string mainName;
    for (const auto& m : diag.at("magnetics"))
        if (m.at("isMain").get<bool>()) mainName = m.at("name").get<std::string>();
    if (mainName.empty())
        throw std::runtime_error("process_converter: '" + topology + "' diagnostics name no main magnetic");
    const auto& captures = Kirchhoff::analytical::captured_operating_points();
    const auto& duties = Kirchhoff::analytical::captured_model_duties();
    if (captures.size() != duties.size())
        throw std::runtime_error("process_converter: the capture and duty registries disagree in length");
    // The LAST capture of the main magnetic is the one in the TAS (a builder that reuses another's build, e.g. the
    // active-clamp flyback on the flyback, re-captures it) — the same one analyticalWaveforms keeps.
    for (size_t k = captures.size(); k-- > 0;) {
        const size_t i = k;
        if (captures[i].first != mainName) continue;
        if (Kirchhoff::analytical::declared_model_duty(mainName))
            throw std::runtime_error("process_converter: '" + topology + "' both captured and declared a duty for " +
                                     mainName);
        if (!duties[i].second) {
            throw std::runtime_error("process_converter: the analytical model of '" + topology +
                                     "' registered no switch duty for its main magnetic " + mainName);
        }
        if (measured) {
            // The capture must be the operating point diagnostics measured: same sampled primary-current duty.
            const json& proc = captures[i].second.at("excitationsPerWinding").at(0).at("current").at("processed");
            if (!proc.contains("dutyCycle") || proc.at("dutyCycle").get<double>() != diag.at("dutyCycle").get<double>())
                throw std::runtime_error("process_converter: the last captured operating point of " + mainName +
                                         " is not the one '" + topology + "' diagnostics measured");
        }
        diag["dutyCycle"] = duties[i].second->dutyCycle;
        // A second, independently switched leg (four-switch buck-boost in its buck-boost modes) reports its
        // own duty beside the first; no other topology carries the key.
        if (duties[i].second->boostLegDutyCycle) diag["boostLegDutyCycle"] = *duties[i].second->boostLegDutyCycle;
        return;
    }
    // No analytical operating point for the main magnetic: its excitation was written inline, at the duty the
    // builder declared for it.
    if (const auto declared = Kirchhoff::analytical::declared_model_duty(mainName)) {
        diag["dutyCycle"] = declared->dutyCycle;
        if (declared->boostLegDutyCycle) diag["boostLegDutyCycle"] = *declared->boostLegDutyCycle;
        return;
    }
    throw std::runtime_error("process_converter: '" + topology + "' captured no operating point for its main "
                             "magnetic " + mainName);
}

// ── Sourcing ratings over the whole input range (ABT #2160) ──────────────────────────────────────────────────
// A converter is designed once and evaluated at every input voltage the user entered, so the parts it is
// sourced with must be the same at every one of those voltages: each semiconductor, capacitor and resistor is
// rated for the worst case over designRequirements.inputVoltage, never for the one operating point being run.
// The builders rate a part at the operating point they are given; the api layer therefore builds the design
// at the range's corners (minimum, nominal, maximum) and keeps, per rating, the worst value of those builds and
// the operating point's own: the largest stress rating and the strictest limit. A spec without a range (one
// input voltage) builds once and is unchanged.
struct RatingRule { const char* key; bool largestIsWorst; };
constexpr RatingRule kRatingRules[] = {
    // stresses the part must withstand: the largest over the range
    {"ratedVoltage", true}, {"ratedDrainSourceVoltage", true}, {"ratedContinuousDrainCurrent", true},
    {"ratedReverseVoltage", true}, {"ratedForwardCurrent", true}, {"powerRating", true},
    {"minimumRippleCurrent", true},
    // limits the part must meet: the strictest (smallest) over the range
    {"maximumOnResistance", false}, {"maximumEsr", false}, {"maximumForwardVoltage", false},
    {"maximumReverseRecoveryTime", false}, {"maximumJunctionTemperature", false},
    // what the switch is simulated with follows its limit (req::simulated_on_resistance, ABT #4387)
    {"onResistance", false},
};

// The sourcing requirements of a non-magnetic TAS component (semiconductor, capacitor, resistor, controller),
// or nullptr. A magnetic's inputs are its MAS operating points, which describe the operating point by design.
json* sourcing_requirements(json& component) {
    if (!component.contains("data") || !component.at("data").is_object()) return nullptr;
    json& data = component.at("data");
    if (data.contains("magnetic")) return nullptr;
    if (!data.contains("inputs") || !data.at("inputs").is_object()) return nullptr;
    json& inputs = data.at("inputs");
    if (!inputs.contains("designRequirements") || !inputs.at("designRequirements").is_object()) return nullptr;
    return &inputs.at("designRequirements");
}

// The input voltages the ratings are taken over: the range's minimum, nominal and maximum (resolved with the
// PEAS resolver), without repeats. Empty when the spec states no range (minimum == maximum).
std::vector<double> input_range_corners(const json& spec) {
    const json& iv = spec.at("designRequirements").at("inputVoltage");
    const double lo = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    const double hi = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    if (!(lo < hi)) return {};
    const double nom = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::NOMINAL);
    std::vector<double> corners{lo};
    if (nom != lo && nom != hi) corners.push_back(nom);
    corners.push_back(hi);
    return corners;
}

// The spec evaluated at input voltage `vin`: operatingPoints[0] (the one the designs read) at that voltage.
// A spec without operating points is designed at its nominal requirements; its corner operating point carries
// the nominal outputs of designRequirements.
json spec_at_input_voltage(const json& spec, double vin) {
    json s = spec;
    if (s.contains("operatingPoints") && s.at("operatingPoints").is_array() && !s.at("operatingPoints").empty()) {
        s["operatingPoints"][0]["inputVoltage"] = vin;
        return s;
    }
    const json& dr = spec.at("designRequirements");
    if (!dr.contains("outputs") || !dr.at("outputs").is_array())
        throw std::invalid_argument("rating the parts over the input range: designRequirements.outputs missing");
    json op;
    op["name"] = "inputVoltageCorner";
    op["inputVoltage"] = vin;
    op["ambientTemperature"] = spec_ambient(spec);
    op["outputs"] = json::array();
    size_t i = 0;
    for (const json& o : dr.at("outputs")) {
        if (!o.contains("voltage") || !o.contains("power"))
            throw std::invalid_argument("rating the parts over the input range: designRequirements.outputs[" +
                                        std::to_string(i) + "] needs a voltage and a power");
        json oo;
        oo["name"] = o.value("name", "output" + std::to_string(i));
        oo["voltage"] = PEAS::resolve_dimensional_values(o.at("voltage"));
        oo["power"] = PEAS::resolve_dimensional_values(o.at("power"));
        op["outputs"].push_back(oo);
        ++i;
    }
    s["operatingPoints"] = json::array({op});
    return s;
}

// Fold the corner builds' ratings into the operating point's TAS. Every RATED component (one carrying a rating
// key above) is matched at each corner by stage name and component name; one missing at a corner means the rated
// parts change with the input voltage, which the one-design rule cannot rate, so it throws. A component with no
// rating (a behavioural controller block, e.g. the PFC's average-current oscillator, which exists only when the
// operating point selects that control law) has nothing to fold and is not looked for.
void rate_over_input_range(json& tas, const std::vector<std::pair<double, json>>& corners) {
    if (!tas.contains("topology") || !tas.at("topology").contains("stages")) return;
    auto named = [](const json& list, const std::string& name) -> const json* {
        for (const auto& e : list)
            if (e.is_object() && e.value("name", std::string()) == name) return &e;
        return nullptr;
    };
    json& stages = tas.at("topology").at("stages");
    for (json& stage : stages) {
        if (!stage.contains("circuit") || !stage.at("circuit").is_object() ||
            !stage.at("circuit").contains("components"))
            continue;
        const std::string stageName = stage.value("name", std::string());
        for (json& component : stage.at("circuit").at("components")) {
            json* req = sourcing_requirements(component);
            if (!req) continue;
            const bool rated = std::any_of(std::begin(kRatingRules), std::end(kRatingRules),
                                           [&](const RatingRule& r) { return req->contains(r.key); });
            if (!rated) continue;
            const std::string componentName = component.value("name", std::string());
            const std::string where = "component '" + componentName + "' of stage '" + stageName + "'";
            for (const auto& [vin, cornerTas] : corners) {
                const std::string at = " at the input voltage " + std::to_string(vin) + " V";
                const json* cornerStage = named(cornerTas.at("topology").at("stages"), stageName);
                if (!cornerStage)
                    throw std::runtime_error("rating the parts over the input range: the design has no stage '" +
                                             stageName + "'" + at);
                const json* cornerComponentPtr = named(cornerStage->at("circuit").at("components"), componentName);
                if (!cornerComponentPtr)
                    throw std::runtime_error("rating the parts over the input range: the design has no " + where + at);
                json cornerComponent = *cornerComponentPtr;
                const json* creq = sourcing_requirements(cornerComponent);
                for (const auto& rule : kRatingRules) {
                    if (!req->contains(rule.key)) continue;
                    if (!req->at(rule.key).is_number())
                        throw std::runtime_error(std::string("rating the parts over the input range: ") + rule.key +
                                                 " of the " + where + " is not a number");
                    if (!creq || !creq->contains(rule.key) || !creq->at(rule.key).is_number())
                        throw std::runtime_error(std::string("rating the parts over the input range: the ") + where +
                                                 " has no numeric " + rule.key + at);
                    const double mine = req->at(rule.key).get<double>();
                    const double theirs = creq->at(rule.key).get<double>();
                    (*req)[rule.key] = rule.largestIsWorst ? std::max(mine, theirs) : std::min(mine, theirs);
                }
            }
        }
    }
}

// One build of the design for `spec`: clears and refills the full-waveform registry.
json build_tas_once(const TasBuilder& builder, const json& spec) {
    // Every build starts with an empty full-waveform registry; the builders' named
    // excitations_processed(op, component) calls fill it as they bake the TAS.
    Kirchhoff::analytical::clear_captured_operating_points();
    json tas = builder(spec);
    // Thread the spec's ambient (default 25 °C) through the artifacts the builders stamped at 25: the TAS
    // operating points, every magnetic's operating-point conditions, and the captured full-waveform registry.
    const double ambientC = spec_ambient(spec);
    apply_ambient(tas, ambientC);
    Kirchhoff::analytical::restamp_captured_ambient(ambientC);
    return tas;
}

json build_tas_for(const std::string& topology, const json& spec) {
    validate_requirements(spec);
    validate_switch_timing_pins(topology, spec);
    auto it = tas_builders().find(topology);
    if (it == tas_builders().end())
        throw std::runtime_error("Kirchhoff::api: unknown topology '" + topology + "'");
    // The range corners are built FIRST: each build clears the registry, and the operating point's own build
    // (last) is the one whose captured waveforms the callers read.
    std::vector<std::pair<double, json>> corners;
    const bool hasOp = spec.contains("operatingPoints") && spec.at("operatingPoints").is_array() &&
                       !spec.at("operatingPoints").empty();
    const auto designVin = [&]() -> std::optional<double> {
        if (hasOp) {
            const json& op0 = spec.at("operatingPoints").at(0);
            if (op0.contains("inputVoltage") && op0.at("inputVoltage").is_number())
                return op0.at("inputVoltage").get<double>();
            return std::nullopt;
        }
        return PEAS::resolve_dimensional_values(spec.at("designRequirements").at("inputVoltage"));
    }();
    for (const double vin : input_range_corners(spec)) {
        if (designVin && *designVin == vin) continue;   // the operating point's own build rates this corner
        // A spec the design refuses at its own operating point reports that refusal as it always did; only a
        // design that runs at the operating point but not at a corner of its range fails with the corner.
        const auto corner_context = [&]() {
            std::ostringstream v; v << vin;   // 6 significant digits: "350 V", not "350.000000 V"
            return "rating the parts over the input range: the design cannot be evaluated at the input voltage " +
                   v.str() + " V: ";
        };
        try {
            corners.emplace_back(vin, build_tas_once(it->second, spec_at_input_voltage(spec, vin)));
        } catch (const KirchhoffError& e) {
            build_tas_once(it->second, spec);
            throw e.with_context(corner_context());   // keeps its code and numbers for the caller
        } catch (const std::exception& e) {
            build_tas_once(it->second, spec);
            throw std::runtime_error(corner_context() + e.what());
        }
    }
    json tas = build_tas_once(it->second, spec);
    rate_over_input_range(tas, corners);
    return tas;
}

// The registry as a json object {"<component>": <full MAS::OperatingPoint>}. Read it immediately after
// build_tas_for — the next build clears it.
json captured_waveforms_json() {
    json out = json::object();
    for (const auto& [component, opJson] : Kirchhoff::analytical::captured_operating_points())
        out[component] = opJson;
    return out;
}

Kirchhoff::ExtractEngine engine_from(const std::string& e) {
    if (e == "ngspice" || e == "NGSPICE") return Kirchhoff::ExtractEngine::NGSPICE;
    if (e == "analytical" || e == "ANALYTICAL" || e.empty()) return Kirchhoff::ExtractEngine::ANALYTICAL;
    throw std::runtime_error("extract engine must be 'analytical' or 'ngspice', got '" + e + "'");
}

// Envelope a designed magnetic COMPONENT (CMC / DMC): the schema-clean Inputs under "inputs" + its
// diagnostics under the component's documented key ("cmcDiagnostics" / "dmcDiagnostics"). The Inputs is
// stripped of the quicktype null members so every emitted object stays schema-valid; the diagnostics
// live OUTSIDE it (never polluting the schema type). Legacy shims spread `inputs` at the root and attach
// the diagnostics sibling themselves — one shape for every component designer.
std::string component_result(const MAS::Inputs& inputs, const char* diagKey, json diagnostics) {
    json inputsJson = Kirchhoff::strip_nulls(json(inputs));
    return json{{"inputs", std::move(inputsJson)}, {diagKey, std::move(diagnostics)}}.dump();
}

}  // namespace

std::string design_tas(const std::string& topology, const std::string& spec) {
    return guarded([&] { return build_tas_for(topology, json::parse(spec)).dump(); });
}

std::string design_tas_full(const std::string& topology, const std::string& spec) {
    return guarded([&] {
        const json specJson = json::parse(spec);
        const Kirchhoff::cfg::SettingReads reads;
        json tas = build_tas_for(topology, specJson);
        return json{
            {"tas", std::move(tas)},
            {"analyticalWaveforms", captured_waveforms_json()},
            {"unusedSettings", reads.unread(Kirchhoff::cfg::object_of(specJson))},
        }.dump();
    });
}

std::string unused_settings(const std::string& topology, const std::string& spec) {
    return guarded([&] {
        const json specJson = json::parse(spec);
        const Kirchhoff::cfg::SettingReads reads;
        build_tas_for(topology, specJson);
        return json(reads.unread(Kirchhoff::cfg::object_of(specJson))).dump();
    });
}

std::string generate_ngspice_circuit(const std::string& tas, const std::string& fidelity) {
    return guarded([&] {
        return Kirchhoff::tas_to_ngspice(json::parse(tas), PEAS::fidelity_from_json(json::parse(fidelity)));
    });
}

std::string generate_ngspice_circuit(const std::string& tas, const std::string& fidelity,
                                     const std::string& catalogueDir) {
    return generate_ngspice_circuit(tas, fidelity, catalogueDir, LeakageProviderJson());
}

namespace {
// The controllers the assembly left out of the deck (ABT #2705 round 4), with the typed reason as its enum name.
json bom_only_controllers_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& b : report.bomOnlyControllers)
        list.push_back(Kirchhoff::to_json(b));
    return list;
}

// The node voltages the .ic rule left out of the deck, with the typed reason as its enum name (Alf 2026-12-06).
json dropped_initial_conditions_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& d : report.droppedInitialConditions) list.push_back(Kirchhoff::to_json(d));
    return list;
}

// The output terminals left without a load element because their operating point states 0 A (ABT #3049).
json unloaded_outputs_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& u : report.unloadedOutputs) list.push_back(json{{"output", u.name}, {"outputIndex", u.index}, {"node", u.node}});
    return list;
}

// The design values read from the circuit for each rendered behavioural controller (ABT #2730).
json derived_controller_values_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& d : report.derivedControllerValues) list.push_back(Kirchhoff::to_json(d));
    return list;
}

// The ESR each DATASHEET capacitor was lowered with and its CAS::EsrSource (ABT #3049).
json capacitor_esr_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& c : report.capacitorEsr) list.push_back(Kirchhoff::to_json(c));
    return list;
}

// The diode model each DATASHEET semiconductor was lowered with (SAS::SasLowering; rulings 141 and 146).
json semiconductor_models_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& m : report.semiconductorModels) list.push_back(Kirchhoff::to_json(m));
    return list;
}

// The model each DATASHEET chip bead was lowered with and its fit error (MAS::ChipBeadModel).
json chip_beads_json(const Kirchhoff::AssemblyReport& report) {
    json list = json::array();
    for (const auto& b : report.chipBeads) list.push_back(Kirchhoff::to_json(b));
    return list;
}

Kirchhoff::AssemblyOptions assembly_options(const std::string& catalogueDir, const LeakageProviderJson& provider,
                                            std::optional<double> junctionTemperature) {
    Kirchhoff::AssemblyOptions o;
    o.catalogueDir = catalogueDir;
    o.junctionTemperature = junctionTemperature;
    if (provider)
        o.leakageProvider = [provider](const json& record, double f) { return provider(record.dump(), f); };
    return o;
}
}  // namespace

std::string generate_ngspice_circuit(const std::string& tas, const std::string& fidelity,
                                     const std::string& catalogueDir, const LeakageProviderJson& leakageProvider) {
    return generate_ngspice_circuit(tas, fidelity, catalogueDir, leakageProvider, std::nullopt);
}

std::string generate_ngspice_circuit(const std::string& tas, const std::string& fidelity,
                                     const std::string& catalogueDir, const LeakageProviderJson& leakageProvider,
                                     std::optional<double> junctionTemperature) {
    return guarded([&] {
        return Kirchhoff::tas_to_ngspice(json::parse(tas), PEAS::fidelity_from_json(json::parse(fidelity)),
                                         assembly_options(catalogueDir, leakageProvider, junctionTemperature));
    });
}

std::string assemble_ngspice_circuit(const std::string& tas, const std::string& fidelity,
                                     const std::string& catalogueDir, const LeakageProviderJson& leakageProvider) {
    return assemble_ngspice_circuit(tas, fidelity, catalogueDir, leakageProvider, std::nullopt);
}

std::string assemble_ngspice_circuit(const std::string& tas, const std::string& fidelity,
                                     const std::string& catalogueDir, const LeakageProviderJson& leakageProvider,
                                     std::optional<double> junctionTemperature) {
    return guarded([&] {
        Kirchhoff::AssemblyReport report;
        std::string deck = Kirchhoff::tas_to_ngspice(json::parse(tas), PEAS::fidelity_from_json(json::parse(fidelity)),
                                                     assembly_options(catalogueDir, leakageProvider,
                                                                      junctionTemperature), report);
        return json{{"deck", std::move(deck)}, {"bomOnlyControllers", bom_only_controllers_json(report)},
                    {"derivedControllerValues", derived_controller_values_json(report)},
                    {"droppedInitialConditions", dropped_initial_conditions_json(report)},
                    {"capacitorEsr", capacitor_esr_json(report)}, {"chipBeads", chip_beads_json(report)},
                    {"semiconductorModels", semiconductor_models_json(report)},
                    {"unloadedOutputs", unloaded_outputs_json(report)}}.dump();
    });
}

std::string generate_ltspice_circuit(const std::string& tas, const std::string& fidelity) {
    return guarded([&] {
        return Kirchhoff::tas_to_ltspice(json::parse(tas), PEAS::fidelity_from_json(json::parse(fidelity)));
    });
}

std::string simulate_ngspice(const std::string& tas, const std::string& fidelity) {
    return simulate_ngspice(tas, fidelity, std::string());
}

std::string simulate_ngspice(const std::string& tas, const std::string& fidelity, const std::string& catalogueDir) {
    return simulate_ngspice(tas, fidelity, catalogueDir, LeakageProviderJson());
}

std::string simulate_ngspice(const std::string& tas, const std::string& fidelity, const std::string& catalogueDir,
                             const LeakageProviderJson& leakageProvider) {
    return simulate_ngspice(tas, fidelity, catalogueDir, leakageProvider, std::nullopt);
}

std::string simulate_ngspice(const std::string& tas, const std::string& fidelity, const std::string& catalogueDir,
                             const LeakageProviderJson& leakageProvider, std::optional<double> junctionTemperature) {
    return guarded([&] {
        if (!Kirchhoff::ngspice_in_process_available())
            return json{{"success", false}, {"error", "Kirchhoff built without libngspice"}}.dump();
        std::string deck;
        Kirchhoff::AssemblyReport report;
        try {
            deck = Kirchhoff::tas_to_ngspice(json::parse(tas), PEAS::fidelity_from_json(json::parse(fidelity)),
                                             assembly_options(catalogueDir, leakageProvider, junctionTemperature),
                                             report);
        } catch (const Kirchhoff::CatalogueUriException& e) {
            // Reported as data with the typed reason per URI (callers switch on `reason`, not the text).
            json fails = json::array();
            for (const auto& f : e.failures())
                fails.push_back(json{{"component", f.component}, {"uri", f.uri},
                                     {"reason", Kirchhoff::to_string(f.reason)}, {"matches", f.matches}});
            return json{{"success", false}, {"error", e.what()}, {"catalogueUriFailures", fails}}.dump();
        }
        Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
        json out;
        out["success"] = r.success;
        out["error"] = r.error;
        out["bomOnlyControllers"] = bom_only_controllers_json(report);
        out["derivedControllerValues"] = derived_controller_values_json(report);
        out["droppedInitialConditions"] = dropped_initial_conditions_json(report);
        out["capacitorEsr"] = capacitor_esr_json(report);
        out["chipBeads"] = chip_beads_json(report);
        out["semiconductorModels"] = semiconductor_models_json(report);
        out["unloadedOutputs"] = unloaded_outputs_json(report);
        if (r.success && !r.time.empty()) {
            out["tStart"] = r.time.front();
            out["tEnd"] = r.time.back();
            out["points"] = r.time.size();
            json vecs = json::object();
            for (const auto& kv : r.vectors) {
                const auto& v = kv.second;
                if (v.empty()) continue;
                double sum = 0, mn = v.front(), mx = v.front();
                for (double x : v) { sum += x; mn = std::min(mn, x); mx = std::max(mx, x); }
                vecs[kv.first] = json{{"average", sum / v.size()}, {"min", mn}, {"max", mx}, {"last", v.back()}};
            }
            out["vectors"] = std::move(vecs);
        }
        return out.dump();
    });
}

std::string run_ngspice_ac(const std::string& deck) {
    return guarded([&] {
        if (!Kirchhoff::ngspice_in_process_available())
            return json{{"success", false}, {"error", "Kirchhoff built without libngspice"}}.dump();
        Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
        json out;
        out["success"] = r.success;
        out["error"] = r.error;
        auto freq = r.vectors.find("frequency");
        if (r.success && freq == r.vectors.end()) {
            // a transient deck through this entry is a caller bug, not a fallback case
            return json{{"success", false},
                        {"error", "no frequency vector in the result — run_ngspice_ac needs an .ac deck"}}
                .dump();
        }
        if (r.success) {
            out["frequenciesHz"] = freq->second;
            json vecs = json::object();
            for (const auto& kv : r.vectors) {
                if (kv.first == "frequency") continue;
                json v;
                v["re"] = kv.second;
                auto im = r.vectorsImag.find(kv.first);
                if (im != r.vectorsImag.end()) v["im"] = im->second;
                vecs[kv.first] = v;
            }
            out["vectors"] = vecs;
        }
        return out.dump();
    });
}

std::string extract_operating_point(const std::string& tas, const std::string& engine,
                                    const std::string& magneticName, const std::string& fidelityJson) {
    return extract_operating_point(tas, engine, magneticName, fidelityJson, std::nullopt);
}

std::string extract_operating_point(const std::string& tas, const std::string& engine,
                                    const std::string& magneticName, const std::string& fidelityJson,
                                    std::optional<double> junctionTemperature) {
    return guarded([&] {
        MAS::OperatingPoint op = Kirchhoff::extract_operating_point(json::parse(tas), engine_from(engine),
                                                                    magneticName,
                                                                    PEAS::fidelity_from_json(json::parse(fidelityJson)),
                                                                    junctionTemperature);
        return Kirchhoff::strip_nulls(json(op)).dump();   // schema-valid: no null for an unset optional
    });
}

std::string topology_waveforms(const std::string& tas) {
    return guarded([&] {
        json out = json::array();
        for (auto& m : Kirchhoff::topology_waveforms(json::parse(tas))) {
            json mi = m.inputs;
            out.push_back(json{{"name", m.name}, {"isMain", m.isMain}, {"inputs", std::move(mi)}});
        }
        return out.dump();
    });
}

std::string component_waveforms(const std::string& tas, const std::string& fidelity, const std::string& window) {
    return component_waveforms(tas, fidelity, window, std::nullopt);
}

std::string component_waveforms(const std::string& tas, const std::string& fidelity, const std::string& window,
                                std::optional<double> junctionTemperature) {
    return guarded([&] {
        // Like simulate_ngspice, report the no-libngspice case as data (success:false), not an Exception
        // string, so the frontend can branch to "run analytical / rebuild" instead of erroring.
        if (!Kirchhoff::ngspice_in_process_available())
            return json{{"success", false}, {"error", "Kirchhoff built without libngspice"}}.dump();
        return Kirchhoff::component_waveforms(json::parse(tas),
                                              PEAS::fidelity_from_json(json::parse(fidelity)),
                                              json::parse(window.empty() ? std::string("{}") : window),
                                              junctionTemperature).dump();
    });
}

std::string realize_tas(const std::string& tas) {
    return guarded([&] { return Kirchhoff::derive_datasheet_models(json::parse(tas)).dump(); });
}

std::string diagnostics(const std::string& tas) {
    return guarded([&] { return Kirchhoff::diagnostics(json::parse(tas)).dump(); });
}

std::string main_magnetic_inputs(const std::string& tas, const std::string& magneticName) {
    return guarded([&] {
        MAS::Inputs in = Kirchhoff::main_magnetic_inputs(json::parse(tas), magneticName);
        json j = in; return j.dump();
    });
}

namespace {
// The COMPONENT particular cases: a CMC / DMC / current transformer is not a converter — there is no TAS to build; the
// Inputs come straight from the component designer. nullopt for everything else (a switching topology).
std::optional<MAS::Inputs> component_magnetic_inputs(const std::string& topology, const std::string& spec) {
    if (topology == "common_mode_choke" || topology == "cmc" || topology == "commonModeChoke")
        return Kirchhoff::build_cmc_inputs(Kirchhoff::design_cmc(json::parse(spec)));
    if (topology == "differential_mode_choke" || topology == "dmc" || topology == "differentialModeChoke")
        return Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(json::parse(spec)));
    if (topology == "current_transformer" || topology == "currentTransformer")
        return Kirchhoff::design_current_transformer(json::parse(spec));
    return std::nullopt;
}

// Run one step of design_magnetics: a coded refusal passes unchanged, any other exception gets the step's code.
template <class F>
auto coded_step(KirchhoffErrorCode code, F&& body) -> decltype(body()) {
    try {
        return body();
    } catch (const std::exception& e) {
        if (coded_error()) throw;
        throw KirchhoffError(code, e.what(), std::map<std::string, double>{});
    }
}

// The fewest samples of any winding's current or voltage waveform, over every operating point. Throws WAVEFORM_MISSING
// when a winding has none.
size_t fewest_waveform_samples(const json& inputs, const std::string& magnetic, const std::string& engine) {
    size_t fewest = std::numeric_limits<size_t>::max();
    const json& operatingPoints = inputs.at("operatingPoints");
    for (size_t p = 0; p < operatingPoints.size(); ++p) {
        const json& windings = operatingPoints.at(p).at("excitationsPerWinding");
        for (size_t w = 0; w < windings.size(); ++w)
            for (const char* signal : {"current", "voltage"}) {
                const json::json_pointer data(std::string("/") + signal + "/waveform/data");
                if (!windings.at(w).contains(data) || windings.at(w).at(data).size() < 2)
                    throw KirchhoffError(KirchhoffErrorCode::WAVEFORM_MISSING,
                                         "design_magnetics: the " + engine + " engine has no " + signal + " waveform for winding " +
                                             std::to_string(w) + " of magnetic '" + magnetic + "' (operating point " +
                                             std::to_string(p) + ")",
                                         std::map<std::string, double>{{"winding", static_cast<double>(w)},
                                                                       {"operatingPoint", static_cast<double>(p)}});
                fewest = std::min(fewest, windings.at(w).at(data).size());
            }
    }
    return fewest;
}

// {name, isMain, inputs, waveformSamples} of one magnetic, checked to be complete.
json complete_magnetic(const std::string& name, bool isMain, json inputs, const std::string& engine) {
    const size_t samples = fewest_waveform_samples(inputs, name, engine);
    return json{{"name", name}, {"isMain", isMain}, {"inputs", std::move(inputs)}, {"waveformSamples", samples}};
}
}  // namespace

std::string design_magnetic_inputs(const std::string& topology, const std::string& spec) {
    return guarded([&] {
        std::optional<MAS::Inputs> in = component_magnetic_inputs(topology, spec);
        if (!in) in = Kirchhoff::main_magnetic_inputs(build_tas_for(topology, json::parse(spec)));
        return Kirchhoff::strip_nulls(json(*in)).dump();
    });
}

std::string design_magnetics(const std::string& topology, const std::string& spec, const std::string& engine) {
    return guarded([&] {
        const Kirchhoff::ExtractEngine source = engine_from(engine);
        const std::string engineName = source == Kirchhoff::ExtractEngine::NGSPICE ? "ngspice" : "analytical";
        json magnetics = json::array(), unusedSettings = json::array();
        const std::optional<MAS::Inputs> component = coded_step(KirchhoffErrorCode::DESIGN_REFUSED, [&] {
            return component_magnetic_inputs(topology, spec); });
        if (component) {
            if (source != Kirchhoff::ExtractEngine::ANALYTICAL)
                throw std::invalid_argument("design_magnetics: '" + topology + "' is a component, not a converter: it has the "
                                            "analytical engine only");
            magnetics.push_back(complete_magnetic(topology, true, Kirchhoff::strip_nulls(json(*component)), engineName));
        } else {
            json tas, waveforms;
            coded_step(KirchhoffErrorCode::DESIGN_REFUSED, [&] {
                const json specJson = json::parse(spec);
                const Kirchhoff::cfg::SettingReads reads;
                tas = build_tas_for(topology, specJson);
                waveforms = captured_waveforms_json();   // before anything else builds
                unusedSettings = reads.unread(Kirchhoff::cfg::object_of(specJson));
            });
            for (const auto& m : Kirchhoff::topology_waveforms(tas)) {
                json inputs = Kirchhoff::strip_nulls(json(m.inputs));
                json rms = json::array();
                for (const auto& winding : inputs.at("operatingPoints").at(0).at("excitationsPerWinding"))
                    rms.push_back(winding.at("current").at("processed").at("rms"));
                if (source == Kirchhoff::ExtractEngine::NGSPICE)
                    inputs["operatingPoints"][0] = coded_step(KirchhoffErrorCode::WAVEFORM_EXTRACTION_FAILED, [&] {
                        return Kirchhoff::strip_nulls(json(Kirchhoff::extract_operating_point(tas, source, m.name))); });
                else if (waveforms.contains(m.name))
                    inputs["operatingPoints"][0] = waveforms.at(m.name);
                json entry = complete_magnetic(m.name, m.isMain, std::move(inputs), engineName);
                entry["analyticalCurrentRms"] = std::move(rms);
                magnetics.push_back(std::move(entry));
            }
        }
        return json{{"topology", topology}, {"engine", engineName}, {"unusedSettings", std::move(unusedSettings)},
                    {"magnetics", std::move(magnetics)}}.dump();
    });
}

std::string design_cmc(const std::string& spec) {
    return guarded([&] {
        Kirchhoff::CmcDesign d = Kirchhoff::design_cmc(json::parse(spec));
        json diag{
            {"computedInductance", d.computedInductance},
            {"dominantFrequency", d.dominantFrequency},
            {"dominantImpedance", d.dominantImpedance},
        };
        return component_result(Kirchhoff::build_cmc_inputs(d), "cmcDiagnostics", std::move(diag));
    });
}

std::string design_dmc(const std::string& spec) {
    return guarded([&] {
        Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(json::parse(spec));
        json diag{
            {"computedInductance", d.computedInductance},
            {"computedMinFrequency", d.computedMinFrequency},
            {"computedMaxFrequency", d.computedMaxFrequency},
            {"impedanceAtMinFrequency", d.computedImpedanceAtMinFreq},
            {"numberWindings", d.numberOfWindings},
        };
        return component_result(Kirchhoff::build_dmc_inputs(d), "dmcDiagnostics", std::move(diag));
    });
}

std::string propose_dmc_design(const std::string& spec) {
    return guarded([&] { return Kirchhoff::propose_dmc_design(json::parse(spec)).dump(); });
}

std::string design_current_transformer(const std::string& spec) {
    return guarded([&] {
        return Kirchhoff::strip_nulls(json(Kirchhoff::design_current_transformer(json::parse(spec)))).dump();
    });
}

std::string design_offline_input(const std::string& spec) {
    return guarded([&] { return Kirchhoff::design_offline_input(json::parse(spec)).dump(); });
}

std::string simulate_cmc_ideal_waveforms(const std::string& spec, double inductance,
                                         double parasiticCapPf, double dvdtVPerNs) {
    return guarded([&] {
        const json specJson = json::parse(spec);
        Kirchhoff::CmcDesign d = Kirchhoff::design_cmc(specJson);
        // Legacy wizard contract: the aux spec may carry the waveform-window controls
        // (ConverterWizardBase injects them); honor them instead of pinning the defaults.
        const int numberOfPeriods = specJson.value("numberOfPeriods", 2);
        const int numberOfSteadyStatePeriods = specJson.value("numberOfSteadyStatePeriods", 10);
        return Kirchhoff::simulate_cmc_ideal_waveforms(d, inductance, parasiticCapPf, dvdtVPerNs,
                                                       numberOfPeriods, numberOfSteadyStatePeriods).dump();
    });
}

std::string simulate_cmc_lisn_waveforms(const std::string& spec, double inductance) {
    return guarded([&] {
        Kirchhoff::CmcDesign d = Kirchhoff::design_cmc(json::parse(spec));
        return Kirchhoff::simulate_cmc_lisn_waveforms(d, inductance).dump();
    });
}

std::string simulate_dmc_waveforms(const std::string& spec, double inductance, double capacitance) {
    return guarded([&] {
        Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(json::parse(spec));
        return Kirchhoff::simulate_dmc_waveforms(d, inductance, capacitance).dump();
    });
}

std::string verify_dmc_attenuation(const std::string& spec, double inductance, double capacitance) {
    return guarded([&] {
        Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(json::parse(spec));
        return Kirchhoff::verify_dmc_attenuation(d, inductance, capacitance).dump();
    });
}

// SPICE-button netlists for the two component wizards: the same decks their "Simulated" buttons run.
std::string generate_cmc_ngspice_circuit(const std::string& spec) {
    return guarded([&] {
        const json specJson = json::parse(spec);
        Kirchhoff::CmcDesign d = Kirchhoff::design_cmc(specJson);
        return Kirchhoff::generate_cmc_ngspice_netlist(d, specJson.value("numberOfPeriods", 2),
                                                       specJson.value("numberOfSteadyStatePeriods", 10));
    });
}

std::string generate_dmc_ngspice_circuit(const std::string& spec) {
    return guarded([&] {
        // design_dmc resolves the inductance exactly as the wizard's design does (the LC branch shared
        // with propose_dmc_design in help mode, the pinned minimumInductance in advanced mode).
        Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(json::parse(spec));
        return Kirchhoff::generate_dmc_ngspice_netlist(d, d.computedInductance, 0.0);
    });
}

std::string determine_pfc_mode(const std::string& spec, double inductance) {
    return guarded([&] {
        // Boundary (critical) inductance = the "crm" sizing branch of design_pfc, evaluated at the
        // line-voltage peak — the same formula MKF's calculate_inductance_crcm used. Force the mode on
        // a copy of the spec; the caller's requested mode is irrelevant to the boundary.
        json specJson = json::parse(spec);
        specJson["config"]["mode"] = "crm";
        const Kirchhoff::PfcDesign d = Kirchhoff::design_pfc(specJson);
        const double lCritical = d.boostInductance;
        // +-5 % band labels the result Critical (boundary) mode — a labelling convenience absorbing
        // floating-point/tolerance drift of the sizing formulas, consistent with TI SLUA479 fig. 6
        // (carried over verbatim from MKF PowerFactorCorrection::determine_actual_mode).
        const double tolerance = 0.05;
        std::string actualMode;
        if (inductance > lCritical * (1.0 + tolerance))      actualMode = "Continuous Conduction Mode";
        else if (inductance < lCritical * (1.0 - tolerance)) actualMode = "Discontinuous Conduction Mode";
        else                                                 actualMode = "Critical Conduction Mode";
        return json{{"actualMode", actualMode}, {"criticalInductance", lCritical}}.dump();
    });
}

std::string process_converter(const std::string& topology, const std::string& spec, const std::string& engine) {
    return guarded([&] {
        const json specJson = json::parse(spec);
        const Kirchhoff::cfg::SettingReads reads;
        json tas = build_tas_for(topology, specJson);
        const std::vector<std::string> unusedSettings = reads.unread(Kirchhoff::cfg::object_of(specJson));
        json analyticalWaveforms = captured_waveforms_json();
        json diag = Kirchhoff::diagnostics(tas);
        report_model_duty(diag, topology);   // reads this build's capture registry: before anything else runs
        MAS::Inputs mainInputs = Kirchhoff::main_magnetic_inputs(tas);
        MAS::OperatingPoint op = Kirchhoff::extract_operating_point(tas, engine_from(engine));
        json inputsJson = mainInputs;
        json opJson = op;
        add_duty_pin_diagnostics(diag, topology, specJson);
        diag["unusedSettings"] = unusedSettings;
        // The full TAS is returned, so every extra component (output inductor, resonant Lr/Cr, output Co)
        // is already present as its own stage — no separate extra-components extraction needed in HS.
        return json{
            {"topology", topology},
            {"inputs", std::move(inputsJson)},
            {"operatingPoint", std::move(opJson)},
            {"diagnostics", std::move(diag)},
            // Full analytical waveforms per magnetic (see design_tas_full) — out-of-band from the TAS.
            {"analyticalWaveforms", std::move(analyticalWaveforms)},
            {"tas", std::move(tas)},
        }.dump();
    });
}

}  // namespace api
}  // namespace Kirchhoff
