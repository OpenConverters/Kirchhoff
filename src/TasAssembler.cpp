#include "TasAssembler.hpp"
#include "ApiError.hpp"         // api::reason_name(CAS::EsrSource)
#include "RasConverter.hpp"
#include "CasConverter.hpp"
#include "SasConverter.hpp"
#include "AasConverter.hpp"
#include "CtasConverter.hpp"
#include "MasConverter.hpp"
#include "CiasConverter.hpp"
#include "CiasCircuitConverter.hpp"
#include "LoweringRequests.hpp"
#include "KirchhoffConfig.hpp"
#include "CatalogueResolver.hpp"
#include "EmbeddedSchema.hpp"     // ComponentNotSchemaConformant
#include "NgspiceRunner.hpp"   // kNgspiceMatrixSolverOption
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
#include <tuple>
#include <regex>
#include <functional>
#include <memory>

namespace Kirchhoff {

using nlohmann::json;

namespace {

// The nodes of an assembled ngspice netlist, flattened the way ngspice names them ("x<inst>.<net>" for a net inside an
// instance, nested as "x<a>.x<b>.<net>"; a subcircuit port is its parent's node), all lower-case. `all` holds every
// node an element touches; `withDiagonal` the nodes on which some element stamps a DIAGONAL entry of the MNA matrix.
// Ground ("0", and "gnd", which ngspice reads as 0) is left out. Reads only what the assembler emits: .subckt/.ends
// blocks, .model names, element lines, "+" continuations; other dot-cards are skipped. An X line whose subcircuit is
// not defined in the text is a logic error (throws).
//
// The diagonal table is ngspice's own: each device's setup (src/spicelib/devices/<dev>/<dev>set*.c, 45.2 / 47)
// allocates its matrix entries with TSTALLOC(row, column), and an entry (n, n) exists only when one of them names node
// n twice. With the KLU solver ngspice cannot add an entry later: CKTic (src/spicelib/analysis/cktic.c) looks up (n, n)
// for an .ic node with SMPfindElt and, when it is missing, prints "KLU mode cannot create a new element" and the run
// aborts at load (E_NOMEM). Per element letter:
//   R, C, D, W, J, Z, M, Q, O (LTRA): every terminal has (n, n)        (RES/CAP/DIO/CSW/JFET/MES/MOS/BJT/LTRA set*.c)
//   S: its two switched terminals; the two control nodes get no entry (SW reads them as state only)    (swsetup.c)
//   T (lossless line): its two positive terminals (TRApos1Pos1 / TRApos2Pos2); the negatives only branch entries
//   L, V, I, E, F, H, K: none -- branch rows/columns only, or no matrix entry at all (I)
//   G (linear): (out, ctrl) entries, so (n, n) when an output node is also a control node
//   B: the voltage form none (branch); the current form (I=) stamps (out, v) for every node v(.) in its expression, so
//      (n, n) when the expression reads its own output node
// An element letter outside the table (an XSPICE A device, POLY sources) is refused (logic_error): the rule cannot
// tell whether it stamps a diagonal.
struct NetlistNodes { std::set<std::string> all, withDiagonal; };

NetlistNodes netlist_nodes(const std::string& deck) {
    auto lower = [](std::string t) { for (char& ch : t) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return t; };
    // Join "+" continuation lines, drop comments and blank lines.
    std::vector<std::vector<std::string>> lines;
    {
        std::istringstream in(deck);
        std::string raw;
        while (std::getline(in, raw)) {
            if (!raw.empty() && raw.back() == '\r') raw.pop_back();
            const auto first = raw.find_first_not_of(" \t");
            if (first == std::string::npos || raw[first] == '*') continue;
            std::istringstream ts(raw.substr(first));
            std::vector<std::string> tok;
            for (std::string t; ts >> t;) tok.push_back(lower(t));
            if (tok.empty()) continue;
            if (tok.front() == "+" || tok.front().front() == '+') {
                if (lines.empty()) continue;
                if (tok.front() == "+") tok.erase(tok.begin()); else tok.front().erase(0, 1);
                lines.back().insert(lines.back().end(), tok.begin(), tok.end());
                continue;
            }
            lines.push_back(tok);
        }
    }
    struct Subckt { std::vector<std::string> ports; std::vector<std::vector<std::string>> body; };
    std::map<std::string, Subckt> subckts;
    std::set<std::string> models;   // every .model name (the node list of a semiconductor line ends at its model)
    std::vector<std::vector<std::string>> top;
    {
        Subckt* open = nullptr;
        for (auto& tok : lines) {
            if (tok.front() == ".subckt") {
                if (open || tok.size() < 2) throw std::logic_error("TasAssembler: malformed or nested .subckt in the deck");
                Subckt& sc = subckts[tok.at(1)];
                for (size_t i = 2; i < tok.size(); ++i) {
                    if (tok[i] == "params:" || tok[i].find('=') != std::string::npos) break;
                    sc.ports.push_back(tok[i]);
                }
                open = &sc;
            } else if (tok.front() == ".ends") {
                open = nullptr;
            } else if (tok.front() == ".model") {
                if (tok.size() >= 2) models.insert(tok[1]);
            } else if (tok.front().front() == '.') {
                continue;
            } else {
                (open ? open->body : top).push_back(tok);
            }
        }
    }
    static const std::regex kNodeRef(R"(\bv\(\s*([^,()\s]+)\s*(?:,\s*([^,()\s]+)\s*)?\))");
    NetlistNodes out;
    std::function<void(const std::vector<std::vector<std::string>>&, const std::string&,
                       const std::map<std::string, std::string>&)> walk;
    walk = [&](const std::vector<std::vector<std::string>>& body, const std::string& prefix,
               const std::map<std::string, std::string>& portMap) {
        auto node = [&](const std::string& n) {
            if (n == "0" || n == "gnd") return std::string("0");
            auto it = portMap.find(n);
            return it != portMap.end() ? it->second : prefix + n;
        };
        auto touch = [&](const std::string& n, bool diagonal) {
            if (n == "0") return;
            out.all.insert(n);
            if (diagonal) out.withDiagonal.insert(n);
        };
        // The leading node tokens of an element line: at most `maxNodes`, ending at a value / expression token or a
        // model name.
        auto node_tokens = [&](const std::vector<std::string>& tok, size_t maxNodes) {
            std::vector<std::string> nodes;
            for (size_t i = 1; i < tok.size() && nodes.size() < maxNodes; ++i) {
                const std::string& t = tok[i];
                if (t.find_first_of("=({") != std::string::npos || t == "poly" || t == "value" || models.count(t)) break;
                nodes.push_back(node(t));
            }
            return nodes;
        };
        for (const auto& tok : body) {
            const char kind = tok.front().front();
            if (kind == 'x') {
                std::vector<std::string> args;
                for (size_t i = 1; i < tok.size(); ++i) {
                    if (tok[i] == "params:" || tok[i].find('=') != std::string::npos) break;
                    args.push_back(tok[i]);
                }
                if (args.empty()) throw std::logic_error("TasAssembler: instance '" + tok.front() + "' names no subcircuit");
                const std::string name = args.back();
                args.pop_back();
                auto sc = subckts.find(name);
                if (sc == subckts.end())
                    throw std::logic_error("TasAssembler: instance '" + tok.front() + "' uses subcircuit '" + name +
                                           "', which the deck does not define");
                if (sc->second.ports.size() != args.size())
                    throw std::logic_error("TasAssembler: instance '" + tok.front() + "' wires " +
                                           std::to_string(args.size()) + " nodes to subcircuit '" + name + "' of " +
                                           std::to_string(sc->second.ports.size()) + " ports");
                std::map<std::string, std::string> inner;
                for (size_t i = 0; i < args.size(); ++i) {
                    inner[sc->second.ports[i]] = node(args[i]);
                    touch(node(args[i]), false);
                }
                walk(sc->second.body, prefix + tok.front() + ".", inner);
                continue;
            }
            std::string rest;   // the line after the element name, for the expression / POLY forms
            for (size_t i = 1; i < tok.size(); ++i) rest += tok[i] + " ";
            if ((kind == 'e' || kind == 'g' || kind == 'f' || kind == 'h') && rest.find("poly") != std::string::npos)
                throw std::logic_error("TasAssembler: the .ic rule has no matrix-stamp table for the POLY source '" +
                                       tok.front() + "'");
            switch (kind) {
                case 'r': case 'c': case 'd': case 'w': case 'j': case 'z':
                case 'm': case 'q': case 'o': {
                    static const std::map<char, size_t> kCount = {{'r', 2}, {'c', 2}, {'d', 2}, {'w', 2}, {'j', 3},
                                                                  {'z', 3}, {'m', 4}, {'q', 4}, {'o', 4}};
                    for (const auto& n : node_tokens(tok, kCount.at(kind))) touch(n, true);
                    break;
                }
                case 's': {
                    const auto n = node_tokens(tok, 4);
                    for (size_t i = 0; i < n.size(); ++i) touch(n[i], i < 2);
                    break;
                }
                case 't': {
                    const auto n = node_tokens(tok, 4);
                    for (size_t i = 0; i < n.size(); ++i) touch(n[i], i == 0 || i == 2);
                    break;
                }
                case 'l': case 'v': case 'i': case 'f': case 'h':
                    for (const auto& n : node_tokens(tok, 2)) touch(n, false);
                    break;
                case 'k':
                    break;
                case 'e': {
                    for (const auto& n : node_tokens(tok, 4)) touch(n, false);
                    break;
                }
                case 'g': case 'b': {
                    auto has_key = [&](const std::string& key) {   // a "key=..." token, or "key" followed by "="
                        for (size_t i = 1; i < tok.size(); ++i)
                            if (tok[i].rfind(key + "=", 0) == 0 || (tok[i] == key && i + 1 < tok.size() &&
                                                                    tok[i + 1].front() == '='))
                                return true;
                        return false;
                    };
                    const bool expression = kind == 'b' || has_key("value") || has_key("cur");
                    if (!expression) {   // linear G: out+ out- ctrl+ ctrl-
                        const auto n = node_tokens(tok, 4);
                        if (n.size() < 4) throw std::logic_error("TasAssembler: malformed G element '" + tok.front() + "'");
                        for (size_t i = 0; i < 2; ++i) touch(n[i], n[i] == n[2] || n[i] == n[3]);
                        touch(n[2], false);
                        touch(n[3], false);
                        break;
                    }
                    const auto n = node_tokens(tok, 2);
                    // B voltage form (V=) and E-like forms: branch entries only. Current form (B I=, G VALUE=): (out, v)
                    // for every node the expression reads.
                    const bool currentForm = kind == 'g' || has_key("i");
                    std::set<std::string> reads;
                    for (std::sregex_iterator it(rest.begin(), rest.end(), kNodeRef), end; it != end; ++it)
                        for (size_t g = 1; g <= 2; ++g)
                            if ((*it)[g].matched) reads.insert(node((*it)[g].str()));
                    for (const auto& o : n) touch(o, currentForm && reads.count(o) > 0);
                    break;
                }
                default:
                    throw std::logic_error("TasAssembler: the .ic rule has no matrix-stamp table for element '" +
                                           tok.front() + "'");
            }
        }
    };
    walk(top, "", {});
    return out;
}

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

// The absolute voltage tolerance (ngspice vntol, V) every TAS deck states in its .options line. CTAS takes it as the
// width of the transitions that replace steps in its lowerings (CtasContext::solverVoltageTolerance): one constant, so
// the deck's tolerance and the width it implies cannot drift apart.
constexpr double kDeckVoltageTolerance = 1e-6;

// The relative tolerance (ngspice reltol) of a TAS deck. ngspice accepts a node voltage once it moves by less than
// reltol times that voltage, while a diode's current changes e-fold per thermal voltage kT/q. On the three-phase
// rectifier's two bus halves the default 1e-3 is 0.2 V at 200 V, eight thermal voltages: diode solutions carrying
// thousands of amperes were accepted, and a bus capacitor lost half its voltage in one step every few ten line cycles.
// There the tolerance is at most one thermal voltage at the half-bus level.
constexpr const char* kDeckRelativeTolerance = "1e-3";
constexpr double kThermalVoltage = 0.02585;   // kT/q at ngspice's nominal 27 degC
std::string deck_relative_tolerance(const std::string& inputType, const json& dreq) {
    if (inputType != "acThreePhase") return kDeckRelativeTolerance;
    const double bus = PEAS::resolve_dimensional_values(dreq.at("outputs").at(0).at("voltage"));
    std::ostringstream text;
    text << std::min(std::stod(kDeckRelativeTolerance), kThermalVoltage / (0.5 * bus));
    return text.str();
}

// PEAS behavioral 'controlled' source (an ideal dependent source: a builder's ideal isolated gate driver) -> a
// one-atom CIAS leaf carrying the component's own behavioral block; the CIAS circuit converter realises it (a native
// E/G for a linear expression, a B-source otherwise). PEAS-native, so there is no family library: the leaf is the
// whole lowering. Its pins are the ones the block names: the two 'across' pins and every pin an expression
// v(p,q) / i(p,q) reads. The other behavioral natures have no lowering here and throw.
json behavioral_to_leaf(const json& data, const std::string& ref) {
    const json& b = data.at("behavioral");
    const std::string nature = b.at("nature").get<std::string>();
    if (nature != "controlled")
        throw AssemblerError(AssemblerErrorReason::UnsupportedFamily, {"behavioral.nature"},
                             "TasAssembler: behavioral component '" + ref + "' has nature '" + nature +
                             "'; only 'controlled' is lowered");
    const json& out = b.at("output");
    std::vector<std::string> pins;
    auto add = [&](const std::string& p) { if (std::find(pins.begin(), pins.end(), p) == pins.end()) pins.push_back(p); };
    for (const auto& a : out.at("across")) add(a.get<std::string>());
    const std::string expr = out.at("expression").get<std::string>();
    static const std::regex twoArg(R"(\b[vi]\s*\(\s*(\w+)\s*,\s*(\w+)\s*\))", std::regex::icase);
    for (auto it = std::sregex_iterator(expr.begin(), expr.end(), twoArg); it != std::sregex_iterator(); ++it) {
        add((*it)[1].str()); add((*it)[2].str());
    }
    json atom;
    atom["behavioral"] = b;
    atom["inputs"] = data.at("inputs");
    json leaf;
    leaf["name"] = "behavioral";
    leaf["ports"] = json::array();
    leaf["components"] = json::array({json{{"name", "B"}, {"data", atom}}});
    leaf["connections"] = json::array();
    for (const auto& p : pins) {
        leaf["ports"].push_back(json{{"name", p}});
        leaf["connections"].push_back(json{{"name", p}, {"endpoints", json::array({
            json{{"component", "B"}, {"pin", p}}, json{{"port", p}} })}});
    }
    return leaf;
}

// Run one family lowering of the TAS component (stage, component) and rethrow its typed refusal as Located<E> naming
// that component (ABT #3539; TasAssembler.hpp). A refusal already located keeps its innermost location. An untyped
// exception passes unchanged: it has no code to attach a location to.
template <class F>
decltype(auto) lowering_of(const std::string& stage, const std::string& component, F&& lower) {
    try {
        return std::forward<F>(lower)();
    } catch (const ComponentLocation&) {
        throw;
    } catch (const SAS::SasConversionError& e) {
        throw Located<SAS::SasConversionError>(e, stage, component);
    } catch (const CAS::CasConversionError& e) {
        throw Located<CAS::CasConversionError>(e, stage, component);
    } catch (const RAS::RasConversionError& e) {
        throw Located<RAS::RasConversionError>(e, stage, component);
    } catch (const MAS::MasConversionError& e) {
        throw Located<MAS::MasConversionError>(e, stage, component);
    } catch (const CTAS::CtasConversionError& e) {
        throw Located<CTAS::CtasConversionError>(e, stage, component);
    } catch (const CIAS::CiasConversionError& e) {
        throw Located<CIAS::CiasConversionError>(e, stage, component);
    } catch (const AAS::AasConversionError& e) {   // Alf ruling 256
        throw Located<AAS::AasConversionError>(e, stage, component);
    } catch (const AssemblerError& e) {
        throw Located<AssemblerError>(e, stage, component);
    }
}

// What a family lowering needs from the circuit around the component, beyond its own data.
struct LeafContext {
    std::string stage;                          // the TAS stage holding the component
    std::string ref;                            // the component's name in its brick
    std::optional<size_t> wiredSecondaries;     // magnetics: highest secondary{i} with a wired pin (0: none)
    std::optional<double> ambientTemperature;   // operatingPoints[0].ambientTemperature, degC (thermistors)
    MAS::LeakageOf leakageOf;                   // CMC leakage from the caller's provider (empty: none given)
    LoweringConditions lowering;                // what SAS / CAS requests state (LoweringRequests.hpp)
    CTAS::CtasContext ctas;                     // controllers: R_T / C_T found on the oscillator programming pin
    AssemblyReport* report = nullptr;           // where the lowering reports what it read (null: not asked for)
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
    if (data.contains("capacitor")) {
        const CAS::CasLoweringRequest request = cas_request(ctx.lowering, ctx.ref);
        CAS::CasLowering low = CAS::cas_lower(data, f, request);
        if (ctx.report && low.esr && low.esrSource)   // DATASHEET only: an ideal capacitor has no ESR
            ctx.report->capacitorEsr.push_back(CapacitorEsr{ctx.stage, ctx.ref, *low.esr, *low.esrSource,
                                                            low.esrFrequency, request.switchingFrequency()});
        return std::move(low.leaf);
    }
    if (data.contains("semiconductor")) {
        const SAS::SasLoweringRequest request = sas_request(ctx.lowering);
        SAS::SasLowering low = SAS::sas_lower(data, f, request);
        if (ctx.report && (low.bodyDiodeCard || low.diodeCard || low.diodePointCard))   // DATASHEET diode models only
            ctx.report->semiconductorModels.push_back(SemiconductorModel{ctx.stage, ctx.ref, request.standIn(),
                                                                         low.bodyDiodeCard, low.diodeCard,
                                                                         low.diodePointCard, low.printedMosfet});
        return std::move(low.leaf);
    }
    if (data.contains("magnetic")) {
        MAS::MasLowering low = MAS::mas_lower(data, f, "transformer", ctx.wiredSecondaries, ctx.leakageOf);
        if (ctx.report && low.chipBead)
            ctx.report->chipBeads.push_back(ChipBead{ctx.stage, ctx.ref, std::move(*low.chipBead)});
        return std::move(low.leaf);
    }
    if (data.contains("analog"))        return AAS::aas_to_cias(data, f);    // AAS analog block
    if (data.contains("controller")) {                                  // CTAS controller
        CTAS::CtasContext c = ctx.ctas;
        c.solverVoltageTolerance = kDeckVoltageTolerance;
        return CTAS::ctas_to_cias(data, f, "controller", c);
    }
    if (data.contains("timeBase"))      return timebase_to_leaf(data);       // TDAS time base
    if (data.contains("behavioral"))    return behavioral_to_leaf(data, ctx.ref);  // PEAS-native behavioral
    // No family the assembler lowers. fields() names the document's own keys (its PEAS discriminator when it has
    // one, e.g. "switch" for an EMAS mechanical switch, whose contact position no record states), so a caller can
    // tell which family it met; the location (stage, component) is attached by lowering_of. ABT #3049.
    std::vector<std::string> keys;
    if (data.is_object())
        for (const auto& [k, v] : data.items())
            if (k != "inputs" && k != "outputs" && k != "schemaVersion") keys.push_back(k);
    std::string listed;
    for (const auto& k : keys) listed += (listed.empty() ? "" : ", ") + k;
    throw AssemblerError(AssemblerErrorReason::UnsupportedFamily, keys,
                         "TasAssembler: component '" + ctx.ref + "' is a PEAS '" +
                             (listed.empty() ? std::string("(no discriminator)") : listed) +
                             "', a family the assembler has no lowering for (it lowers resistor/varistor/thermistor/"
                             "protection/capacitor/semiconductor/magnetic/analog/controller/timeBase/behavioral)");
}

double op_input_voltage(const json& inputs) {
    if (inputs.contains("operatingPoints") && !inputs.at("operatingPoints").empty())
        return inputs.at("operatingPoints").at(0).at("inputVoltage").get<double>();
    return PEAS::resolve_dimensional_values(inputs.at("designRequirements").at("inputVoltage"));
}

double num_or_nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }

// Which designRequirements.outputs[] entry an output terminal is (ABT #3586). Two spellings, never mixed in one design:
//   - the terminal carries the entry's own name (the TAS name-join; orp's designs, PMP20330 V5 / V3V3);
//   - Kirchhoff's own builders number their terminals: "Vout" is outputs[0], "Vout<n>" is outputs[n-1], whatever the spec
//     calls its outputs ("out" / "aux"). Read only when NO terminal carries an entry's name and the terminals are exactly
//     Vout, Vout2 .. Vout<N>; the number states the entry, so nothing is taken from the order the terminals are visited in.
// nullopt: neither spelling applies.
std::optional<size_t> output_index_of_terminal(const std::string& terminal, const std::set<std::string>& terminals,
                                               const json& outs) {
    const size_t n = outs.size();
    bool named = false;
    for (size_t i = 0; i < n; ++i) {
        const std::string name = outs.at(i).value("name", "");
        if (name == terminal) return i;
        named = named || terminals.count(name);
    }
    if (named || terminals.size() != n) return std::nullopt;
    std::optional<size_t> index;
    for (size_t i = 0; i < n; ++i) {
        const std::string numbered = i == 0 ? "Vout" : "Vout" + std::to_string(i + 1);
        if (!terminals.count(numbered)) return std::nullopt;
        if (numbered == terminal) index = i;
    }
    return index;
}

// The load is NOT a converter component — it is the boundary condition the converter drives,
// the dual of the input source. Synthesize the matching ngspice element from the per-operating-point
// output condition (TAS inputs.operatingPoints[k].outputs[i]): magnitude = current|power, behaviour =
// loadType (default 'resistive'). Vout = the OP voltage setpoint or the designRequirements nominal.
std::string emit_load_card(const std::string& node, const json& inputs, size_t outputIndex,
                           std::vector<UnloadedOutput>& unloaded) {
    const json& dr = inputs.at("designRequirements");
    double vout = num_or_nominal(dr.at("outputs").at(outputIndex).at("voltage"));

    std::string loadType = "resistive";
    bool hasCurrent = false, hasPower = false;
    double current = 0, power = 0;
    if (inputs.contains("operatingPoints") && !inputs.at("operatingPoints").empty()) {
        // The operating point's load for this output: joined by name when there are several (the schema name-joins
        // operatingPoints[].outputs to the requirement rails), else the one entry.
        const json& opOuts = inputs.at("operatingPoints").at(0).at("outputs");
        const json* opOutP = nullptr;
        // Entries that carry no name at all have nothing to join by: they are then the outputs[] in their own order.
        const bool unnamed = std::none_of(opOuts.begin(), opOuts.end(), [](const json& o) { return o.contains("name"); });
        if (dr.at("outputs").size() == 1) opOutP = &opOuts.at(0);
        else if (unnamed && opOuts.size() == dr.at("outputs").size()) opOutP = &opOuts.at(outputIndex);
        else {
            const std::string want = dr.at("outputs").at(outputIndex).value("name", "");
            for (const auto& o : opOuts) if (o.value("name", "") == want) opOutP = &o;
            if (!opOutP)
                throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.operatingPoints[0].outputs[" + want + "]"},
                                     "TasAssembler: operating point 0 states no load for output '" + want + "'");
        }
        const json& opOut = *opOutP;
        loadType = opOut.value("loadType", "resistive");
        if (opOut.contains("voltage")) vout = opOut.at("voltage").get<double>();
        if (opOut.contains("current")) { current = opOut.at("current").get<double>(); hasCurrent = true; }
        if (opOut.contains("power"))   { power   = opOut.at("power").get<double>();   hasPower = true; }
    }
    if (!hasCurrent && !hasPower)
        throw std::runtime_error("TasAssembler: output " + std::to_string(outputIndex) +
                                 " has neither current nor power to size the load");
    // Exactly 0 A means the rail has no load (TAS inputs.json, ABT #3049): no element, for every loadType (the sizes
    // below divide by the load). A 0 W load is not a spelling of it and is still refused.
    if (hasCurrent && current == 0) {
        const std::string name = dr.at("outputs").at(outputIndex).value("name", "");
        unloaded.push_back(UnloadedOutput{name, outputIndex, node});
        return "* no load on output " + (name.empty() ? std::to_string(outputIndex) : name) + " (0 A)\n";
    }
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

// The control law a controller states (CTAS docs/schema.md): manufacturerInfo.datasheetInfo.controlLaw of a catalogue part,
// the ideal controller.behavioral block of a controller without manufacturerInfo. nullptr: none. An ideal block on a part
// is not its law: CTAS refuses the part (DesignValueOnPart).
const json* controller_law(const json& data) {
    if (!data.is_object() || !data.contains("controller") || !data.at("controller").is_object()) return nullptr;
    const json& c = data.at("controller");
    if (!c.contains("manufacturerInfo")) return c.contains("behavioral") ? &c.at("behavioral") : nullptr;
    const json& m = c.at("manufacturerInfo");
    if (!m.is_object() || !m.contains("datasheetInfo") || !m.at("datasheetInfo").contains("controlLaw")) return nullptr;
    return &m.at("datasheetInfo").at("controlLaw");
}

// Where a controller without a law would state it.
std::string controller_law_path(const json& data) {
    return data.at("controller").contains("manufacturerInfo") ? "controller.manufacturerInfo.datasheetInfo.controlLaw"
                                                              : "controller.behavioral";
}

// The deck renders a controller that states a law. An ideal block on a part counts as one, so that the part reaches CTAS
// and is refused there instead of being left out as BOM-only.
bool states_control_law(const json& data) {
    return controller_law(data)
           || (data.is_object() && data.contains("controller") && data.at("controller").is_object()
               && data.at("controller").contains("behavioral"));
}

// A bound controller with no control law that CTAS lowers from its record (ABT #2705: the shunt regulator and
// the gate driver; every other category throws MissingBehavioralModel in CTAS).
bool controller_lowered_from_record(const json& data) {
    if (!data.is_object() || !data.contains("controller") || states_control_law(data)) return false;
    const auto cat = controller_category(data);
    return cat && (*cat == "shuntRegulator" || *cat == "gateDriver");
}

// A controller that is sourced for the BOM only while a pwm stimulus drives the gate: no control law and no
// record lowering (a PWM controller IC, or a controller seed).
bool controller_is_bom_only(const json& data) {
    return data.is_object() && data.contains("controller") && data.at("controller").is_object()
           && !states_control_law(data) && !controller_lowered_from_record(data);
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
        // A CTAS controller carrying its control law (controller_law, lowered by ctas_to_cias into AAS
        // blocks) is a gate driver too: the CLLC/CLLLC current-sensed synchronous rectifier, whose comparators
        // commutate the receiving bridge on the sign of its tank current (ABT #1525). A controller-IC seed
        // (controller + designRequirements, no law) stays BOM-only.
        if (states_control_law(data)) return true;
    }
    return false;
}

// ── the deck's nets across stages (ABT #2730) ─────────────────────────────────────────────────────────────────
//
// What a controller senses can sit in another stage than the controller (PMP7207: the CS filter in the control
// stage, the shunt in the power stage). DeckNets joins the nets the way tas_to_spice renders them: a brick
// connection exposing a stage port takes the inter-stage group of that port; every externalPort group whose name
// contains "gnd", and every brick net named "0", is the deck's node 0.
class DeckNets {
public:
    struct Terminal { std::string stage, component, pin; };

    explicit DeckNets(const json& tasDoc) {
        const json& topo = tasDoc.at("topology");
        for (const auto& ic : topo.value("interStageConnections", json::array())) {
            const std::string g = "G:" + ic.at("name").get<std::string>();
            if (ic.at("kind").get<std::string>() == "externalPort" && contains_ci(ic.at("name").get<std::string>(), "gnd"))
                unite(g, "0");
            if (ic.at("kind").get<std::string>() == "externalPort") externalPorts_.push_back(ic.at("name").get<std::string>());
            if (ic.at("kind").get<std::string>() == "externalPort" && ic.value("direction", "") == "output")
                outputPorts_.push_back(ic.at("name").get<std::string>());
            if (ic.at("kind").get<std::string>() == "externalPort" && ic.value("direction", "") == "input")
                inputPorts_.push_back(ic.at("name").get<std::string>());
            for (const auto& ep : ic.at("endpoints"))
                unite(g, "P:" + ep.at("stage").get<std::string>() + "/" + ep.at("port").get<std::string>());
        }
        for (const auto& stage : topo.at("stages")) {
            if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
            const std::string sname = stage.at("name").get<std::string>();
            for (const auto& conn : stage.at("circuit").value("connections", json::array())) {
                const std::string net = conn.at("name").get<std::string>();
                const std::string key = "N:" + sname + "/" + net;
                find(key);
                if (net == "0") unite(key, "0");
                for (const auto& ep : conn.at("endpoints")) {
                    if (ep.contains("port")) unite(key, "P:" + sname + "/" + ep.at("port").get<std::string>());
                    else if (ep.contains("component"))
                        pinKey_[{sname, ep.at("component").get<std::string>(), ep.at("pin").get<std::string>()}] = key;
                }
            }
        }
        for (const auto& [t, key] : pinKey_)
            onNet_[find(key)].push_back(Terminal{std::get<0>(t), std::get<1>(t), std::get<2>(t)});
        // A powerStage's inputPort (TAS topology.json: the variant with role in the power-chain enum and an inputPort
        // binding); interStageConnections have already joined it with the converter's input terminal / the previous
        // stage's output.
        static const std::set<std::string> powerRoles{"lineFilter", "rectifier", "pfc", "bulkStorage", "switchingCell",
                                                      "inverter", "outputRectifier", "outputFilter"};
        for (const auto& stage : topo.at("stages"))
            if (stage.contains("inputPort") && powerRoles.count(stage.value("role", "")))
                powerInputs_.push_back("P:" + stage.at("name").get<std::string>() + "/" +
                                       stage.at("inputPort").at("port").get<std::string>());
    }
    // The converter output terminals (externalPort, direction output) on this deck net, by connection name.
    std::vector<std::string> outputs_on(const std::string& net) const {
        std::vector<std::string> out;
        for (const auto& n : outputPorts_) if (find("G:" + n) == net) out.push_back(n);
        return out;
    }
    // Is this deck net a converter input terminal (externalPort, direction input) other than the ground?
    bool is_converter_input(const std::string& net) const {
        if (net == "0") return false;
        for (const auto& n : inputPorts_) if (find("G:" + n) == net) return true;
        return false;
    }
    // Is this deck net any externalPort's? An inter-stage "wire" group is not: it only continues a net from one
    // stage into another (ABT #3049: PMP15006's feedback net N_C5_2 is a stage port wired to the control stage).
    bool is_external(const std::string& net) const {
        for (const auto& n : externalPorts_) if (find("G:" + n) == net) return true;
        return false;
    }
    // Is this deck net a power-stage input port?
    bool is_power_input(const std::string& net) const {
        for (const auto& k : powerInputs_) if (find(k) == net) return true;
        return false;
    }
    // The deck net of a component pin, or "" when the brick does not wire it.
    std::string net_of(const std::string& stage, const std::string& comp, const std::string& pin) const {
        auto it = pinKey_.find({stage, comp, pin});
        return it == pinKey_.end() ? std::string() : find(it->second);
    }
    const std::vector<Terminal>& terminals_on(const std::string& net) const {
        static const std::vector<Terminal> none;
        auto it = onNet_.find(net);
        return it == onNet_.end() ? none : it->second;
    }
    // Every wired pin of one component: pin -> deck net.
    std::map<std::string, std::string> pins_of(const std::string& stage, const std::string& comp) const {
        std::map<std::string, std::string> out;
        for (auto it = pinKey_.lower_bound({stage, comp, std::string()});
             it != pinKey_.end() && std::get<0>(it->first) == stage && std::get<1>(it->first) == comp; ++it)
            out[std::get<2>(it->first)] = find(it->second);
        return out;
    }

private:
    std::string find(const std::string& k) const {
        auto it = parent_.find(k);
        if (it == parent_.end()) { parent_[k] = k; return k; }
        if (it->second == k) return k;
        const std::string r = find(it->second);
        parent_[k] = r;
        return r;
    }
    void unite(const std::string& a, const std::string& b) {
        const std::string ra = find(a), rb = find(b);
        if (ra == rb) return;
        // Node 0 stays its own root so the ground net is always named "0".
        if (ra == "0") parent_[rb] = ra; else parent_[ra] = rb;
    }
    mutable std::map<std::string, std::string> parent_;
    std::map<std::tuple<std::string, std::string, std::string>, std::string> pinKey_;
    std::map<std::string, std::vector<Terminal>> onNet_;
    std::vector<std::string> powerInputs_;
    std::vector<std::string> outputPorts_;
    std::vector<std::string> inputPorts_;
    std::vector<std::string> externalPorts_;
};

// Does this pin of a semiconductor carry the switch current (drain / source, collector / emitter)? A package pin
// designator maps through the record's pinout (SAS::leaf_port_for_pin, which throws its typed error when it
// cannot); an IGBT (no SAS leaf yet) is read by its pin name.
bool is_switch_current_terminal(const json& data, const std::string& pin) {
    if (!data.is_object() || !data.contains("semiconductor") || !data.at("semiconductor").is_object()) return false;
    const json& semi = data.at("semiconductor");
    std::string port = pin;
    if (semi.contains("mosfet") || semi.contains("bjt")) port = SAS::leaf_port_for_pin(data, pin);
    else if (!semi.contains("igbt")) return false;
    return port == "drain" || port == "source" || port == "collector" || port == "emitter";
}

// The shunt a controller's sense pair reads (ABT #3049): the resistors between one pair of nets, the far one a power-stage
// input port (high side: the current flows far -> near, Alf 2026-12-02) or the controller's ground (low side: near ->
// far), the near one carrying the sensed current on into a winding or a switch. The positive pin reaches the upstream
// net and the negative pin the downstream one through series filter resistors, without going through the shunt itself,
// through another rail or through node 0; a pair wired the other way round reads -R I and is not a match. Every pair of
// nets that qualifies is returned: the caller wants exactly one.
struct DifferentialShunt {
    std::vector<DeckNets::Terminal> shunts;   // all in parallel, far-net terminal
    std::vector<DeckNets::Terminal> filter;   // the series resistors from each pin to the shunt
    bool lowSide = false;
};
std::vector<DifferentialShunt> differential_shunts(
    const DeckNets& nets, const std::string& positive, const std::string& negative, const std::optional<std::string>& ground,
    const std::function<const json&(const DeckNets::Terminal&)>& dataOf,
    const std::function<bool(const DeckNets::Terminal&)>& isSwitchTerminal) {
    // The resistors on a net: {terminal here, net at the other end}.
    auto resistors_on = [&](const std::string& net) {
        std::vector<std::pair<DeckNets::Terminal, std::string>> out;
        for (const auto& t : nets.terminals_on(net)) {
            const json& d = dataOf(t);
            if (!d.is_object() || !d.contains("resistor")) continue;
            std::string other;
            for (const auto& [pin, n] : nets.pins_of(t.stage, t.component))
                if (pin != t.pin) other = n;
            if (!other.empty() && other != net) out.emplace_back(t, other);
        }
        return out;
    };
    auto is_rail = [&](const std::string& net) { return net == "0" || (ground && net == *ground) || nets.is_power_input(net); };
    struct Hop { std::string from; DeckNets::Terminal via; };
    // Every net the pin reaches without crossing the resistors between netA and netB, and the hop that reached it.
    auto reach = [&](const std::string& start, const std::string& netA, const std::string& netB) {
        std::map<std::string, std::optional<Hop>> seen{{start, std::nullopt}};
        std::vector<std::string> queue{start};
        for (size_t i = 0; i < queue.size(); ++i) {
            const std::string net = queue[i];
            if (is_rail(net)) continue;
            for (const auto& [t, other] : resistors_on(net)) {
                if ((net == netA && other == netB) || (net == netB && other == netA) || seen.count(other)) continue;
                seen[other] = Hop{net, t};
                queue.push_back(other);
            }
        }
        return seen;
    };
    auto carries_the_current = [&](const std::string& net) {
        for (const auto& t : nets.terminals_on(net)) {
            const json& d = dataOf(t);
            if (d.is_string())
                throw AssemblerError(AssemblerErrorReason::CatalogueDirectoryRequired, {},
                                     "TasAssembler: component '" + t.stage + "." + t.component +
                                     "' names a catalogue part by URI; pass the catalogue directory");
            if (d.is_object() && d.contains("magnetic")) return true;
            if (isSwitchTerminal(t)) return true;
        }
        return false;
    };
    std::set<std::string> nearNets;
    for (const auto& pin : {positive, negative})
        for (const auto& [net, hop] : reach(pin, "", ""))
            if (!is_rail(net)) nearNets.insert(net);
    std::vector<DifferentialShunt> out;
    for (const auto& near : nearNets) {
        if (!carries_the_current(near)) continue;
        std::map<std::string, std::vector<DeckNets::Terminal>> byFar;
        for (const auto& [t, other] : resistors_on(near))
            if (is_rail(other)) byFar[other].push_back(t);
        for (const auto& [far, shunts] : byFar) {
            const bool highSide = nets.is_power_input(far);
            const auto p = reach(positive, near, far), n = reach(negative, near, far);
            const std::string &pEnd = highSide ? far : near, &nEnd = highSide ? near : far;
            if (!p.count(pEnd) || !n.count(nEnd)) continue;
            DifferentialShunt s;
            s.shunts = shunts;
            s.lowSide = !highSide;
            for (const auto& [seen, end] : {std::pair{&p, pEnd}, std::pair{&n, nEnd}})
                for (std::string at = end; seen->at(at); at = seen->at(at)->from) s.filter.push_back(seen->at(at)->via);
            out.push_back(std::move(s));
        }
    }
    return out;
}

// The datasheet names of a controller's pins of one function (datasheetInfo.pins[].function).
std::vector<std::string> controller_pins_of(const json& data, const std::string& function) {
    std::vector<std::string> out;
    const json& c = data.at("controller");
    if (!c.contains("manufacturerInfo") || !c.at("manufacturerInfo").contains("datasheetInfo")) return out;
    const json& di = c.at("manufacturerInfo").at("datasheetInfo");
    for (const auto& p : di.value("pins", json::array()))
        if (p.value("function", "") == function && p.contains("name")) out.push_back(p.at("name").get<std::string>());
    return out;
}

// A converter IC's variable-frequency timing law (ABT #3541, CTAS 83ccfde): the constant-on-time part form's onTimeLaw
// or constantOffTime's offTimeLaw. Its steady-state frequency (CTAS steady_state_switching_frequency) is the clock the
// deck is sized at (Alf 2026-12-10 ruling 20).
bool has_part_law(const json& data) {
    const json* law = controller_law(data);
    if (!law) return false;
    const json& b = *law;
    const std::string scheme = b.value("controlScheme", "");
    return (scheme == "constantOnTime" && b.contains("onTimeLaw")) || (scheme == "constantOffTime" && b.contains("offTimeLaw"));
}


} // namespace

PEAS::Fidelity component_fidelity(const std::string& ref, const json& data, const PEAS::Fidelity& base) {
    return infer_fidelity(ref, data, base);
}

static json range_status_json(const std::optional<CTAS::FrequencyRangeStatus>& s) {
    if (!s) return json(nullptr);
    const char* name = api::reason_name(*s);
    if (!name) throw std::logic_error("range_status_json: unknown CTAS::FrequencyRangeStatus enumerator");
    return json(name);
}
// An optional circuit-context label (StrapTie, ModePinLevel) as its enumerator name; null when unset.
template <class E>
static json label_json(const std::optional<E>& v, const char* what) {
    if (!v) return json(nullptr);
    const char* name = api::reason_name(*v);
    if (!name) throw std::logic_error(std::string("label_json: unknown ") + what + " enumerator");
    return json(name);
}

// The printed slope ramp, with the fields its kind has (SI: V, A, V/V, V/s, V ohm / s).
static json slope_ramp_json(const CTAS::SlopeRamp& r) {
    const char* name = api::reason_name(r.kind);
    if (!name) throw std::logic_error("slope_ramp_json: unknown CTAS::SlopeRamp::Kind enumerator");
    json j{{"kind", name}};
    switch (r.kind) {
    case CTAS::SlopeRamp::Kind::None: break;
    case CTAS::SlopeRamp::Kind::PerCycle:
        j["amplitude"] = r.amplitude;
        if (r.pinCurrentAmplitude) j["pinCurrentAmplitude"] = *r.pinCurrentAmplitude;
        break;
    case CTAS::SlopeRamp::Kind::PerCycleFromPin: j["pin"] = r.pin; j["gain"] = r.gain; break;
    case CTAS::SlopeRamp::Kind::Slope: j["rate"] = r.rate; break;
    case CTAS::SlopeRamp::Kind::ProgrammedByResistor: j["pin"] = r.pin; j["k"] = r.k; break;
    case CTAS::SlopeRamp::Kind::CurrentRampByResistor: {
        j["pin"] = r.pin;
        j["k"] = r.k;
        const char* at = nullptr;
        switch (r.reachedAt) {
        case CTAS::SlopeRamp::ReachedAt::OscillatorOnTime: at = "oscillatorOnTime"; break;
        }
        if (!at) throw std::logic_error("slope_ramp_json: unknown CTAS::SlopeRamp::ReachedAt enumerator");
        j["reachedAt"] = at;
        break;
    }
    case CTAS::SlopeRamp::Kind::PinCurrentPerCycle:
        if (!r.pinCurrentAmplitude)
            throw std::logic_error("slope_ramp_json: a PinCurrentPerCycle ramp without its pinCurrentAmplitude");
        j["pin"] = r.pin;
        j["pinCurrentAmplitude"] = *r.pinCurrentAmplitude;
        break;
    }
    return j;
}

std::map<std::string, ControllerSettings> controller_settings_from_json(const json& j) {
    auto bad = [](const std::string& field) {
        return AssemblerError(AssemblerErrorReason::InvalidAssemblyOption, {field},
                              "TasAssembler: the controller setting '" + field + "' is not one of driveHigh, driveLow, "
                              "vendorModelValues, or has a value of another type");
    };
    if (!j.is_object()) throw bad("controllers");
    std::map<std::string, ControllerSettings> out;
    for (const auto& [ref, settings] : j.items()) {
        const std::string at = "controllers." + ref;
        if (!settings.is_object()) throw bad(at);
        ControllerSettings& c = out[ref];
        for (const auto& [k, v] : settings.items()) {
            if (k == "vendorModelValues" && v.is_object()) {
                for (const auto& [key, value] : v.items()) {
                    if (!value.is_number()) throw bad(at + ".vendorModelValues." + key);
                    c.vendorModelValues[key] = value.get<double>();
                }
            } else if ((k == "driveHigh" || k == "driveLow") && v.is_number()) {
                (k == "driveHigh" ? c.driveHigh : c.driveLow) = v.get<double>();
            } else {
                throw bad(at + "." + k);
            }
        }
    }
    return out;
}

static std::string to_lower(std::string s) { for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return s; }

static json unsimulated_pins_json(const std::vector<UnsimulatedPin>& pins) {
    json out = json::array();
    for (const auto& p : pins) {
        const char* name = api::reason_name(p.function);
        if (!name) throw std::logic_error("unsimulated_pins_json: unknown CTAS::UnsimulatedFunction enumerator");
        out.push_back(json{{"pin", p.pin}, {"function", name}});
    }
    return out;
}

// The straps read on a controller's configuration pins (ruling 218): [{pin, kind (enumerator name), resistor | null}].
static json configuration_straps_json(const std::vector<DerivedControllerValues::ConfigurationStrap>& straps) {
    json out = json::array();
    for (const auto& s : straps) {
        const char* kind = api::reason_name(s.kind);
        if (!kind) throw std::logic_error("configuration_straps_json: unknown CTAS::ConfigurationStrap::Kind enumerator");
        out.push_back(json{{"pin", s.pin}, {"kind", kind},
                           {"resistor", s.resistor ? json{{"stage", s.resistor->stage}, {"component", s.resistor->component},
                                                          {"value", s.resistor->value}}
                                                   : json(nullptr)}});
    }
    return out;
}

json to_json(const DerivedControllerValues& d) {
    auto opt = [](const std::optional<double>& v) { return v ? json(*v) : json(nullptr); };
    auto comp = [](const std::optional<CircuitComponentValue>& c) {
        return c ? json{{"stage", c->stage}, {"component", c->component}, {"value", c->value}} : json(nullptr);
    };
    auto comps = [&](const std::vector<CircuitComponentValue>& v) {
        json out = json::array();
        for (const auto& c : v) out.push_back(comp(c));
        return out;
    };
    auto str = [](const std::string& x) { return x.empty() ? json(nullptr) : json(x); };
    return json{{"stage", d.stage}, {"component", d.component},
                {"switchingFrequency", opt(d.switchingFrequency)},
                {"frequencyRangeStatus", range_status_json(d.frequencyRangeStatus)},
                {"oscillatorProgramming", str(d.oscillatorProgramming)},
                {"oscillatorSelectTie", label_json(d.oscillatorSelectTie, "CTAS::CtasContext::StrapTie")},
                {"modePinLevel", label_json(d.modePinLevel, "CTAS::CtasContext::ModePinLevel")},
                {"regulatedOutputVoltage", opt(d.regulatedOutputVoltage)},
                {"configurationStraps", configuration_straps_json(d.configurationStraps)},
                {"timingResistor", comp(d.timingResistor)}, {"timingCapacitor", comp(d.timingCapacitor)},
                {"currentSensePin", str(d.currentSensePin)}, {"internalGain", opt(d.internalGain)},
                {"shuntPlacement", str(d.shuntPlacement)}, {"shuntReferencePin", str(d.shuntReferencePin)},
                {"shunts", comps(d.shunts)}, {"shuntResistance", opt(d.shuntResistance)},
                {"senseFilterResistors", comps(d.senseFilterResistors)},
                {"currentSenseGain", opt(d.currentSenseGain)},
                {"rampKind", str(d.rampKind)}, {"rampAmplitude", opt(d.rampAmplitude)},
                {"rampFractionOfInput", opt(d.rampFractionOfInput)}, {"rampInputPin", str(d.rampInputPin)},
                {"slopeRamp", d.slopeRamp ? slope_ramp_json(*d.slopeRamp) : json(nullptr)},
                {"slopeResistor", comp(d.slopeResistor)}, {"emulatedRampPin", str(d.emulatedRampPin)},
                {"feedbackPin", str(d.feedbackPin)}, {"compensationPin", str(d.compensationPin)},
                {"errorAmplifierType", str(d.errorAmplifierType)},
                {"errorAmplifierGain", opt(d.errorAmplifierGain)}, {"errorAmplifierPole", opt(d.errorAmplifierPole)},
                {"errorAmplifierTransconductance", opt(d.errorAmplifierTransconductance)},
                {"errorAmplifierSourceCurrent", opt(d.errorAmplifierSourceCurrent)},
                {"errorAmplifierSinkCurrent", opt(d.errorAmplifierSinkCurrent)},
                {"errorAmplifierOutputHigh", opt(d.errorAmplifierOutputHigh)},
                {"errorAmplifierOutputLow", opt(d.errorAmplifierOutputLow)},
                {"errorAmplifierGuaranteedHigh", opt(d.errorAmplifierGuaranteedHigh)},
                {"errorAmplifierDisabledBy",
                 d.errorAmplifierDisabledBy ? json{{"pin", d.errorAmplifierDisabledBy->pin},
                                                   {"voltage", d.errorAmplifierDisabledBy->voltage},
                                                   {"threshold", d.errorAmplifierDisabledBy->threshold}}
                                            : json(nullptr)},
                {"referenceVoltage", opt(d.referenceVoltage)},
                {"amplifierReferencePin", str(d.amplifierReferencePin)},
                {"gateDriveLevels", str(d.gateDriveLevels)}, {"gateDrivePins", d.gateDrivePins},
                {"internalSupply", d.internalSupply
                     ? json{{"inputPin", d.internalSupply->inputPin}, {"outputPin", d.internalSupply->outputPin},
                            {"regulationVoltage", d.internalSupply->regulationVoltage}, {"uvloStart", d.internalSupply->uvloStart}}
                     : json(nullptr)},
                {"softStartPin", str(d.softStartPin)},
                {"enableInput", d.enableInput
                     ? json{{"pin", d.enableInput->pin}, {"startThreshold", d.enableInput->startThreshold},
                            {"stopThreshold", d.enableInput->stopThreshold},
                            {"hysteresisCurrent", opt(d.enableInput->hysteresisCurrent)},
                            {"standbyThreshold", opt(d.enableInput->standbyThreshold)}}
                     : json(nullptr)},
                {"disconnectSwitchGate", d.disconnectSwitchGate
                     ? json{{"gatePin", d.disconnectSwitchGate->gatePin}, {"supplyPin", d.disconnectSwitchGate->supplyPin},
                            {"chargeCurrent", d.disconnectSwitchGate->chargeCurrent},
                            {"levelAboveSupply", d.disconnectSwitchGate->levelAboveSupply}}
                     : json(nullptr)},
                {"bootstrapChargePump", d.bootstrapChargePump
                     ? json{{"bootPin", d.bootstrapChargePump->bootPin}, {"switchNodePin", d.bootstrapChargePump->switchNodePin},
                            {"chargeCurrent", d.bootstrapChargePump->chargeCurrent},
                            {"regulation", d.bootstrapChargePump->regulation}}
                     : json(nullptr)},
                {"zeroCrossThreshold", opt(d.zeroCrossThreshold)},
                {"unsimulatedPins", unsimulated_pins_json(d.unsimulatedPins)},
                {"synchronousGate", d.synchronousGate
                     ? json{{"mainSwitch", d.synchronousGate->mainSwitchHighSide ? "highSide" : "lowSide"},
                            {"gatePins", d.synchronousGate->gatePins}, {"levelPins", d.synchronousGate->levelPins},
                            {"highOffToLowOn", d.synchronousGate->highOffToLowOn},
                            {"lowOffToHighOn", d.synchronousGate->lowOffToHighOn}}
                     : json(nullptr)},
                {"slopeCapacitor", comp(d.slopeCapacitor)}, {"modeStrapResistor", comp(d.modeStrapResistor)},
                {"modeStrapTie", str(d.modeStrapTie)}, {"modeStrapVoltage", opt(d.modeStrapVoltage)},
                {"modeLightLoad", str(d.modeLightLoad)}, {"modeOverload", str(d.modeOverload)},
                {"ditherCapacitor", comp(d.ditherCapacitor)}, {"ditherDisabled", d.ditherDisabled},
                {"synchronizedTo", d.synchronizedTo ? json{{"stage", d.synchronizedTo->stage},
                                                            {"component", d.synchronizedTo->component},
                                                            {"pin", d.synchronizedTo->pin},
                                                            {"phaseDelay", d.synchronizedTo->phaseDelay},
                                                            {"leftOut", d.synchronizedTo->leftOut}}
                                                     : json(nullptr)},
                {"groundRail", d.groundRail ? json{{"net", d.groundRail->net}, {"voltage", d.groundRail->voltage},
                                                    {"source", to_string(d.groundRail->source)}}
                                             : json(nullptr)}};
}

json to_json(const BomOnlyController& b) {
    json j{{"stage", b.stage}, {"component", b.component}, {"reason", to_string(b.reason)}, {"missing", b.missing}};
    if (b.frequencyRangeStatus) j["frequencyRangeStatus"] = range_status_json(b.frequencyRangeStatus);
    return j;
}

json to_json(const DroppedInitialCondition& d) {
    if (d.winding)
        return json{{"stage", d.winding->stage}, {"component", d.winding->component}, {"winding", d.winding->index},
                    {"current", d.winding->current}, {"field", d.field}, {"reason", to_string(d.reason)}};
    return json{{"node", d.node}, {"field", d.field}, {"voltage", d.voltage}, {"reason", to_string(d.reason)}};
}

json to_json(const CapacitorEsr& c) {
    const char* source = api::reason_name(c.source);
    if (!source) throw std::logic_error("to_json(CapacitorEsr): unknown CAS::EsrSource enumerator");
    return json{{"stage", c.stage}, {"component", c.component}, {"esr", c.esr}, {"source", source},
                {"esrFrequency", c.esrFrequency ? json(*c.esrFrequency) : json(nullptr)},
                {"switchingFrequency", c.switchingFrequency}};
}

json to_json(const SemiconductorModel& m) {
    json j{{"stage", m.stage}, {"component", m.component}, {"standIn", nullptr}};
    if (m.standIn) {
        const char* name = api::reason_name(*m.standIn);
        if (!name) throw std::logic_error("to_json(SemiconductorModel): unknown SAS::SemiconductorStandIn enumerator");
        j["standIn"] = name;
    }
    const auto card = [](const SAS::DiodeCardFit& c) {
        const char* source = api::reason_name(c.ratedCurrentSource);
        if (!source) throw std::logic_error("to_json(SemiconductorModel): unknown SAS::FitCurrentSource enumerator");
        return json{{"forwardCurrentMin", c.currentMin}, {"forwardCurrentMax", c.currentMax}, {"currentSource", source},
                    {"curveTemperature", c.curveTemperature}, {"maxRelativeError", c.maxRelativeError},
                    {"saturationCurrent", c.saturationCurrent}, {"emissionCoefficient", c.cardEmissionCoefficient},
                    {"seriesResistance", c.seriesResistance}};
    };
    if (m.bodyDiodeCard) j["bodyDiode"] = card(*m.bodyDiodeCard);
    if (m.diodeCard) j["diode"] = card(*m.diodeCard);
    if (m.diodePointCard) {
        const SAS::DiodePointCard& p = *m.diodePointCard;
        j["diodePoint"] = json{{"forwardVoltage", p.forwardVoltage}, {"forwardCurrent", p.forwardCurrent},
                               {"saturationCurrent", p.saturationCurrent}, {"emissionCoefficient", p.emissionCoefficient},
                               {"seriesResistance", p.seriesResistance}};
    }
    if (m.printedMosfet) {
        const SAS::PrintedMosfetModel& p = *m.printedMosfet;
        json cgd = json::array();
        for (const auto& [v, c] : p.gateDrainCapacitance) cgd.push_back(json{{"voltage", v}, {"capacitance", c}});
        j["printedMosfet"] = json{{"thresholdVoltage", p.thresholdVoltage}, {"onResistance", p.onResistance},
                                  {"onResistanceVgs", p.onResistanceVgs}, {"transconductance", p.transconductance},
                                  {"inputCapacitance", p.inputCapacitance},
                                  {"reverseTransferCapacitance", p.reverseTransferCapacitance},
                                  {"capacitanceMeasurementVds", p.capacitanceMeasurementVds},
                                  {"gateSourceCapacitance", p.gateSourceCapacitance},
                                  {"gateResistance", p.gateResistance}, {"subthresholdSlope", p.subthresholdSlope},
                                  {"gateDrainCapacitance", cgd},
                                  {"minimumDrainSourceCapacitance", p.minimumDrainSourceCapacitance}};
    }
    return j;
}

json to_json(const ChipBead& b) {
    const MAS::ChipBeadModel& m = b.model;
    const char* effect = api::reason_name(m.dcCurrentEffect);
    const char* place = api::reason_name(m.capacitorPlace);
    const char* source = api::reason_name(m.dcResistanceSource);
    if (!effect || !place || !source) throw std::logic_error("to_json(ChipBead): unknown MAS bead enumerator");
    json sections = json::array();
    for (const auto& s : m.sections) sections.push_back(json{{"inductance", s.inductance}, {"resistance", s.resistance}});
    return json{{"stage", b.stage}, {"component", b.component}, {"dcResistance", m.dcResistance},
                {"dcResistanceSource", source}, {"sections", std::move(sections)}, {"capacitorPlace", place},
                {"capacitance", m.capacitance ? json(*m.capacitance) : json()}, {"impedancePoints", m.impedancePoints},
                {"resistanceOnlyPoints", m.resistanceOnlyPoints}, {"frequencyMin", m.frequencyMin},
                {"frequencyMax", m.frequencyMax}, {"impedanceFrequencyMax", m.impedanceFrequencyMax},
                {"cornersInsideCurve", m.cornersInsideCurve}, {"withinTarget", m.withinTarget},
                {"rmsImpedanceError", m.rmsImpedanceError}, {"maxImpedanceError", m.maxImpedanceError},
                {"dcCurrentEffect", effect}};
}

const char* to_string(InitialConditionDropReason reason) {
    switch (reason) {
        case InitialConditionDropReason::NoMatrixDiagonal: return "NoMatrixDiagonal";
        case InitialConditionDropReason::WindingInSubcircuit: return "WindingInSubcircuit";
    }
    throw std::logic_error("to_string(InitialConditionDropReason): unknown enumerator");
}

const char* to_string(RailVoltageSource source) {
    switch (source) {
        case RailVoltageSource::DeclaredOutput: return "DeclaredOutput";
        case RailVoltageSource::FeedbackDivider: return "FeedbackDivider";
    }
    throw std::logic_error("to_string(RailVoltageSource): unknown enumerator");
}

const char* to_string(BomOnlyReason reason) {
    switch (reason) {
        case BomOnlyReason::MissingBehavioralModel: return "MissingBehavioralModel";
    }
    throw std::logic_error("to_string(BomOnlyReason): unknown enumerator");
}

// junctionTemperature: the caller's analysis junction temperature (AssemblyOptions); unset = not stated, and SAS
// refuses every DATASHEET semiconductor then (no default).
static std::string tas_to_spice(const json& tasDoc, const PEAS::Fidelity& fidelity,
                                CIAS::SpiceDialect dialect, const AssemblyOptions& options,
                                AssemblyReport* report = nullptr) {
    const std::optional<double> junctionTemperature = options.junctionTemperature;
    const DeviceCurrents deviceCurrents = options.deviceCurrents;
    const LeakageProvider& leakageProvider = options.leakageProvider;
    std::set<std::string> unusedControllerSettings;   // keys of options.controllers no rendered part has read
    for (const auto& [ref, settings] : options.controllers) unusedControllerSettings.insert(ref);
    std::set<std::string> unusedStandIns;   // keys of options.semiconductorStandIns no lowered semiconductor has
    for (const auto& [ref, standIn] : options.semiconductorStandIns) unusedStandIns.insert(ref);
    // Every controller left out of the deck is recorded (ABT #2705 round 4: skip, but report it).
    // "stage.ref" of every controller left out of the deck (named by NoReferencePeriod when nothing else clocks it).
    std::vector<std::string> leftOutControllers;
    auto report_bom_only = [&](const std::string& stageName, const json& brick, bool lawlessOnly) {
        for (const auto& c : brick.value("components", json::array())) {
            if (!c.contains("data") || !c.at("data").is_object() || !c.at("data").contains("controller")) continue;
            if (lawlessOnly && !controller_is_bom_only(c.at("data"))) continue;
            leftOutControllers.push_back(stageName + "." + c.at("name").get<std::string>());
            if (!report) continue;
            report->bomOnlyControllers.push_back(BomOnlyController{
                stageName, c.at("name").get<std::string>(), BomOnlyReason::MissingBehavioralModel,
                {controller_law_path(c.at("data"))}});
        }
    };
    const bool lt = (dialect == CIAS::SpiceDialect::Ltspice);
    const json& topo = tasDoc.at("topology");
    const json& stages = topo.at("stages");
    const json interStage = topo.value("interStageConnections", json::array());
    const json sim = tasDoc.value("simulation", json::object());

    // --- 0. every component document parses into the generated structs its family converter will read it through ---
    // Before any lowering, so a document the build's schema pins reject is ONE typed refusal located on the component
    // (ComponentNotSchemaConformant), wherever in the assembly that component would first be read, instead of the
    // generated parser's untyped runtime_error escaping from whichever lowering reached it first.
    for (const auto& st : stages) {
        const json* circuit = st.contains("circuit") && st.at("circuit").is_object() ? &st.at("circuit") : nullptr;
        if (!circuit) continue;
        const std::string sname = st.at("name").get<std::string>();
        for (const auto& c : circuit->value("components", json::array())) {
            if (!c.contains("data") || !c.at("data").is_object()) continue;
            const std::string cname = c.at("name").get<std::string>();
            const json& data = c.at("data");
            if (auto bad = embedded_schema_rejection(data, infer_fidelity(cname, data, fidelity)))
                lowering_of(sname, cname, [&]() -> void {
                    throw AssemblerError(AssemblerErrorReason::ComponentNotSchemaConformant, {bad->path},
                                         "TasAssembler: component '" + cname + "' of stage '" + sname + "': its '" +
                                             bad->path + "' does not conform to the schemas this Kirchhoff build pins "
                                             "(the generated parser says: " + bad->detail + "); a record newer than the "
                                             "pins needs the pins advanced");
                });
        }
    }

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
    // The ngspice node of a component pin's net: its stage port's node, or the net inside the stage's subcircuit.
    auto deck_node_of = [&](const std::string& stage, const std::string& comp, const std::string& pin) -> std::string {
        for (const auto& st : topo.at("stages")) {
            if (st.at("name").get<std::string>() != stage) continue;
            for (const auto& conn : st.at("circuit").at("connections")) {
                std::string port;
                bool here = false;
                for (const auto& ep : conn.at("endpoints")) {
                    if (ep.contains("port")) port = ep.at("port").get<std::string>();
                    else if (ep.value("component", "") == comp && ep.value("pin", "") == pin) here = true;
                }
                if (here) return port.empty() ? "X" + sanitize(stage) + "." + conn.at("name").get<std::string>()
                                              : node_for_stage_port(stage, port);
            }
        }
        throw std::logic_error("TasAssembler: pin " + stage + "." + comp + "." + pin + " is on no net");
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
    std::set<std::pair<std::string, std::string>> magneticSubcircuits;   // (stage, component) lowered to one
    std::set<std::string> seenMagRefs;
    // (stage,component,pin) -> the stage port it is exposed on (for the stimulus to reach it).
    std::map<std::tuple<std::string, std::string, std::string>, std::string> pinPort;
    // Switching frequencies of the controllers rendered into the deck (an ideal block's switchingFrequency, which
    // CTAS has checked against the part's oscillator): the deck's timescale when no pwm stimulus sets one.
    std::set<double> controllerFrequencies;
    bool deckHasRealComponent = false;   // any real part (DATASHEET semi OR MKF_MODEL magnetic) -> gets rshunt
    bool deckHasPwmStimulus = false;
    {
        const json stimuli = sim.value("stimulus", json::array());
        for (size_t i = 0; i < stimuli.size(); ++i) {
            const json& st = stimuli.at(i);
            // A deck is one operating point (operatingPoints[0]) and the assembler has no selection of drives by
            // point: read as if the field were absent, one switch would get several drives.
            if (st.contains("operatingPoints")) {
                const std::string at = "simulation.stimulus[" + std::to_string(i) + "].operatingPoints";
                throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at},
                                     "TasAssembler: " + at + " limits a stimulus to some operating points; the "
                                     "emitter lowers only stimuli that apply at every one");
            }
            if (st.contains("waveform") && st.at("waveform").value("type", "") == "pwm") deckHasPwmStimulus = true;
        }
    }
    // The operating point's ambient (degC), which a thermistor's resistance depends on. Absent -> unset, and a
    // thermistor throws (RAS) rather than assume 25 degC.
    std::optional<double> ambient;
    {
        const json& in = tasDoc.at("inputs");
        if (in.contains("operatingPoints") && in.at("operatingPoints").is_array() && !in.at("operatingPoints").empty()
            && in.at("operatingPoints").at(0).contains("ambientTemperature"))
            ambient = PEAS::resolve_dimensional_values(in.at("operatingPoints").at(0).at("ambientTemperature"));
    }

    // The design's nets across stages and every component's data, for what a controller reads from the circuit
    // around it (ABT #2730: the shunt its CS pin senses may sit in another stage;
    // ABT #3539: so may the R_T / C_T on its oscillator programming pin).
    const DeckNets deckNets(tasDoc);
    std::map<std::pair<std::string, std::string>, const json*> deckData;   // (stage, ref) -> data
    // Pointers into the document itself: json::value() returns a copy, whose elements would dangle.
    for (const auto& stage : stages)
        if (stage.contains("circuit") && stage.at("circuit").is_object() && stage.at("circuit").contains("components"))
            for (const auto& comp : stage.at("circuit").at("components"))
                deckData[{stage.at("name").get<std::string>(), comp.at("name").get<std::string>()}] = &comp.at("data");

    // A behavioural controller's oscillator timing components (CTAS electrical.oscillator): the resistor / capacitor on
    // the part's programmingPin are the circuit's R_T / C_T, each valued by its own family converter (a capacitor's
    // capacitance only: not lowered, no frequency, no ESR; Alf 2026-12-08). The pin's net is the DECK net: R_T / C_T
    // may sit in another stage, joined by an interStageConnections wire (ABT #3539, PMP7207: TPS40200's RC net crosses
    // control -> power). nullopt for a part that is not resistor- / capacitor-programmed. The programming needs its
    // component on the pin: never a default value.
    struct OscillatorTiming {
        std::string programming, pin;                  // electrical.oscillator.programming / programmingPin
        std::optional<double> resistance, capacitance; // R_T [ohm], C_T [F]
        std::string resistor, capacitor;               // their refs in their bricks
        std::string resistorStage, capacitorStage;     // the stages holding them
        // Another controller's sync output that drives the pin instead (ABT #3049): the part runs at that controller's
        // clock. Empty when the pin carries its own R_T / C_T.
        std::string syncStage, syncController, syncPin;
        // programming resistorPair (CTAS 428f8d0, frequencyEquation onOffTimeR): the resistor from each time pin to the
        // controller's ground (UCC2897A RON / ROFF, LM25037 RT1 / RT2); onPin / offPin are the record's pins.
        std::string onPin, offPin;
        std::optional<double> onResistance, offResistance;
        // oscillator.pinSelection (CTAS 428f8d0): the selection pin and its tie; unprogrammed when the programming pin is
        // open or on the controller's ground (the selected setting's fixedFrequency).
        std::string selectPin;
        std::optional<CTAS::CtasContext::StrapTie> selectTie;
        bool unprogrammed = false;
    };
    // Does any controller of the design have a wired sync output?
    const bool hasSyncOutput = std::any_of(deckData.begin(), deckData.end(), [&](const auto& e) {
        const json& d = *e.second;
        if (!d.is_object() || !d.contains("controller") || !d.at("controller").is_object()) return false;
        for (const auto& p : controller_pins_of(d, "syncOut"))
            if (!deckNets.net_of(e.first.first, e.first.second, p).empty()) return true;
        return false;
    });
    // The sync outputs (pins[] function syncOut) of the other controllers on one deck net. Node 0 carries none.
    auto sync_outputs_on = [&](const std::string& sname, const std::string& cname, const std::string& net) {
        std::vector<DeckNets::Terminal> out;
        if (net.empty() || net == "0") return out;
        for (const auto& t : deckNets.terminals_on(net)) {
            if (t.stage == sname && t.component == cname) continue;
            const json& d = *deckData.at({t.stage, t.component});
            if (!d.is_object() || !d.contains("controller") || !d.at("controller").is_object()) continue;
            for (const auto& sp : controller_pins_of(d, "syncOut"))
                if (sp == t.pin) out.push_back(t);
        }
        return out;
    };
    // The sync outputs at the far end of a resistor / capacitor terminal: non-empty when that component couples another
    // controller's sync output into the net the terminal sits on.
    auto sync_outputs_across = [&](const std::string& sname, const std::string& cname, const DeckNets::Terminal& t) {
        std::vector<DeckNets::Terminal> out;
        const json& d = *deckData.at({t.stage, t.component});
        if (!d.is_object() || !(d.contains("resistor") || d.contains("capacitor"))) return out;
        for (const auto& [p, n] : deckNets.pins_of(t.stage, t.component))
            if (p != t.pin)
                for (const auto& o : sync_outputs_on(sname, cname, n)) out.push_back(o);
        return out;
    };
    // Is every other pin of the component at terminal t on a net that, besides it, carries only capacitor terminals (no
    // DC path: not node 0, not a converter terminal, nothing but capacitors)? Such a component carries no DC current.
    auto dc_blocked_far_end = [&](const DeckNets::Terminal& t) {
        bool any = false;
        for (const auto& [p, n] : deckNets.pins_of(t.stage, t.component)) {
            if (p == t.pin) continue;
            any = true;
            if (n == "0" || deckNets.is_external(n)) return false;
            bool capacitor = false;
            for (const auto& o : deckNets.terminals_on(n)) {
                if (o.stage == t.stage && o.component == t.component) continue;
                const json& od = *deckData.at({o.stage, o.component});
                if (!od.is_object() || !od.contains("capacitor")) return false;
                capacitor = true;
            }
            if (!capacitor) return false;
        }
        return any;
    };
    // oscillator.pinSelection (CTAS 428f8d0, 20179c7): the selection pin and the setting its tie picks: on one of the
    // controller's ground nets (pins[] ground / agnd / pgnd, or node 0) = low = AnalogGround, on the net of one of its
    // vin / vcc pins = high = BiasSupply. nullopt when the record has no pinSelection. A pin not wired: MissingField; on
    // any other net, or on both: ModeSelectLevelUnknown. Read for every pinSelection, the fixed-only one included.
    struct SelectTie { std::string pin; CTAS::CtasContext::StrapTie tie; };
    auto oscillator_select_tie = [&](const std::string& sname, const std::string& cname,
                                     const json& data) -> std::optional<SelectTie> {
        const std::optional<std::string> sp =
            lowering_of(sname, cname, [&] { return CTAS::oscillator_selection_pin(data); });
        if (!sp) return std::nullopt;
        const std::string snet = deckNets.net_of(sname, cname, *sp);
        if (snet.empty())
            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + *sp},
                                 "TasAssembler: the oscillator selection pin '" + *sp + "' of controller '" + cname +
                                 "' is not wired in its brick");
        std::set<std::string> grounds{"0"};
        for (const char* fn : {"ground", "agnd", "pgnd"})
            for (const auto& p : controller_pins_of(data, fn))
                if (const std::string n = deckNets.net_of(sname, cname, p); !n.empty()) grounds.insert(n);
        std::set<std::string> supplies;
        for (const char* fn : {"vin", "vcc"})
            for (const auto& p : controller_pins_of(data, fn))
                if (const std::string n = deckNets.net_of(sname, cname, p); !n.empty()) supplies.insert(n);
        // A 0 ohm resistor is a direct tie, as for the mode pin (Alf ruling 224; PMP20818: LM5141 OSC to GND through R7,
        // Vishay CRCW06030000Z0EA, resistance 0): the pin's net and every net 0 ohm resistors join to it, as far as the
        // first ground or supply. The value is the resistor's own (record, else BOM), never its name.
        bool low = false, high = false;
        std::set<std::string> seen{snet};
        std::vector<std::string> queue{snet};
        for (size_t qi = 0; qi < queue.size(); ++qi) {
            const std::string n = queue[qi];
            if (grounds.count(n)) low = true;
            if (supplies.count(n)) high = true;
            if (grounds.count(n) || supplies.count(n)) continue;
            for (const auto& t : deckNets.terminals_on(n)) {
                const json& d = *deckData.at({t.stage, t.component});
                if (!d.is_object() || !d.contains("resistor")) continue;
                const PEAS::Fidelity rf = infer_fidelity(t.component, d, fidelity);
                const std::optional<double> r = lowering_of(t.stage, t.component, [&] {
                    return passive_atom_value(RAS::ras_to_cias(d, rf), "resistor", "resistance"); });
                if (!r)
                    throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                         "TasAssembler: resistor '" + t.stage + "." + t.component + "' on the oscillator "
                                         "selection pin of controller '" + cname + "' has no single resistance");
                if (*r != 0.0) continue;
                for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component))
                    if (seen.insert(rn).second) queue.push_back(rn);
            }
        }
        if (low == high)
            throw AssemblerError(AssemblerErrorReason::ModeSelectLevelUnknown, {sname + "." + cname + "." + *sp},
                                 "TasAssembler: the oscillator selection pin '" + *sp + "' of controller '" + cname +
                                 "' sits on a net that is " + (low ? "both a ground and a supply" :
                                 "neither its ground nor a vin / vcc pin") + ", so its level cannot be told");
        return SelectTie{*sp, low ? CTAS::CtasContext::StrapTie::AnalogGround : CTAS::CtasContext::StrapTie::BiasSupply};
    };
    // requireLaw: only a controller with a control law (the one the deck renders); false also reads the
    // oscillator of a catalogue controller without one, whose clock is still the design's switching frequency (ABT
    // #3539, ruling 20 of ABT #3049).
    auto oscillator_timing = [&](const std::string& sname, const std::string& cname, const json& data,
                                 bool requireLaw = true) -> std::optional<OscillatorTiming> {
        if (!data.is_object() || !data.contains("controller") || !data.at("controller").is_object()
            || (requireLaw && !controller_law(data))
            || !data.at("controller").contains("manufacturerInfo")
            || !data.at("controller").at("manufacturerInfo").contains("datasheetInfo"))
            return std::nullopt;
        const json& di = data.at("controller").at("manufacturerInfo").at("datasheetInfo");
        if (!di.contains("electrical") || !di.at("electrical").contains("oscillator")) return std::nullopt;
        const json& osc = di.at("electrical").at("oscillator");
        OscillatorTiming t;
        t.programming = osc.value("programming", "");
        // The controller's ground nets (pins[] functions ground / agnd / pgnd, and node 0): the far end of a resistor that
        // programs a time, and the level a selection pin tied there reads as low.
        auto ground_nets = [&]() {
            std::set<std::string> g{"0"};
            for (const char* fn : {"ground", "agnd", "pgnd"})
                for (const auto& p : controller_pins_of(data, fn))
                    if (const std::string n = deckNets.net_of(sname, cname, p); !n.empty()) g.insert(n);
            return g;
        };
        if (t.programming == "resistorPair") {
            const std::optional<CTAS::OnOffTimeOscillator> o =
                lowering_of(sname, cname, [&] { return CTAS::on_off_time_oscillator(data); });
            if (!o) return std::nullopt;
            const std::set<std::string> gnets = ground_nets();
            // Exactly one resistor from the pin to the controller's ground: its value is that time's R.
            auto time_resistor = [&](const std::string& pin) -> double {
                const std::string pnet = deckNets.net_of(sname, cname, pin);
                if (pnet.empty())
                    throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                         "TasAssembler: the oscillator time pin '" + pin + "' of controller '" + cname +
                                         "' is not wired in its brick");
                std::vector<DeckNets::Terminal> found;
                for (const auto& term : deckNets.terminals_on(pnet)) {
                    if (term.stage == sname && term.component == cname) continue;
                    const json& nd = *deckData.at({term.stage, term.component});
                    if (!nd.is_object() || !nd.contains("resistor")) continue;
                    for (const auto& [rp, rn] : deckNets.pins_of(term.stage, term.component))
                        if (rp != term.pin && gnets.count(rn)) found.push_back(term);
                }
                if (found.size() > 1)
                    throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + pin},
                                         "TasAssembler: several resistors run from the oscillator time pin '" + pin +
                                         "' of controller '" + cname + "' to its ground");
                if (found.empty())
                    throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, {cname + "." + pin},
                                         "TasAssembler: no resistor runs from the oscillator time pin '" + pin +
                                         "' of controller '" + cname + "' to its ground");
                const DeckNets::Terminal& term = found.front();
                const json& nd = *deckData.at({term.stage, term.component});
                const PEAS::Fidelity nf = infer_fidelity(term.component, nd, fidelity);
                const std::optional<double> v = lowering_of(term.stage, term.component, [&] {
                    return passive_atom_value(RAS::ras_to_cias(nd, nf), "resistor", "resistance"); });
                if (!v)
                    throw AssemblerError(AssemblerErrorReason::MissingField, {term.stage + "." + term.component + ".resistance"},
                                         "TasAssembler: resistor '" + term.component + "' has no single resistance");
                return *v;
            };
            t.onPin = o->on.pin;
            t.offPin = o->off.pin;
            t.pin = o->on.pin;
            t.onResistance = time_resistor(o->on.pin);
            t.offResistance = time_resistor(o->off.pin);
            return t;
        }
        // A fixed-only pin selection (CTAS 20179c7, LM5140-Q1 OSC: every setting a printed fixedFrequency, no
        // programming pin): the selection pin's tie is the whole circuit context of the clock.
        if (t.programming == "fixed") {
            const std::optional<SelectTie> sel = oscillator_select_tie(sname, cname, data);
            if (!sel) return std::nullopt;
            t.selectPin = sel->pin;
            t.selectTie = sel->tie;
            return t;
        }
        if (t.programming != "resistor" && t.programming != "capacitor" && t.programming != "resistorCapacitor")
            return std::nullopt;
        if (const std::optional<SelectTie> sel = oscillator_select_tie(sname, cname, data)) {
            t.selectPin = sel->pin;
            t.selectTie = sel->tie;
        }
        if (!osc.contains("programmingPin"))
            throw AssemblerError(AssemblerErrorReason::MissingField, {"electrical.oscillator.programmingPin"},
                                 "TasAssembler: controller '" + cname + "' is " + t.programming +
                                 "-programmed and states no oscillator programmingPin");
        t.pin = osc.at("programmingPin").get<std::string>();
        const std::string pnet = deckNets.net_of(sname, cname, t.pin);
        // With a pin selection, a programming pin left open or tied to the ground runs the setting's fixedFrequency
        // (LM5141 Table 1; CTAS refuses a setting that states none).
        if (t.selectTie && (pnet.empty() || ground_nets().count(pnet))) {
            t.unprogrammed = true;
            return t;
        }
        if (pnet.empty())
            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + t.pin},
                                 "TasAssembler: the oscillator programming pin '" + t.pin + "' of "
                                 "controller '" + cname + "' is not wired in its brick");
        std::vector<DeckNets::Terminal> syncDrivers = sync_outputs_on(sname, cname, pnet);
        for (const auto& term : deckNets.terminals_on(pnet)) {
            if (term.stage == sname && term.component == cname) continue;
            const json& nd = *deckData.at({term.stage, term.component});
            const PEAS::Fidelity nf = infer_fidelity(term.component, nd, fidelity);
            auto set_once = [&](std::optional<double>& slot, std::optional<double> v, const char* what) {
                // A second R (or C) on the pin is ambiguous even at an equal value: two equal resistors in
                // parallel are R/2, so no single one of them is R_T.
                if (!v || slot)
                    throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + t.pin},
                                         std::string("TasAssembler: no single ") + what + " on the oscillator "
                                         "programming pin '" + t.pin + "' of controller '" + cname + "'");
                slot = v;
            };
            // Only the family the programming reads is a timing component: a resistor-programmed pin's capacitors
            // (a sync coupling or a noise filter, LM5175 RT/SYNC) and a capacitor-programmed pin's resistors are not
            // in the frequency law. ABT #3049.
            const bool readsR = t.programming == "resistor" || t.programming == "resistorCapacitor";
            const bool readsC = t.programming == "capacitor" || t.programming == "resistorCapacitor";
            // A component in series with another controller's sync output couples the sync signal (LM25122 SNVSAF0B
            // 7.3.11, Figures 23 / 24): it is not R_T / C_T.
            if (const auto across = sync_outputs_across(sname, cname, term); !across.empty()) {
                syncDrivers.insert(syncDrivers.end(), across.begin(), across.end());
                continue;
            }
            // A resistor whose far end reaches only capacitors carries no DC current from the pin, so it does not set
            // the programmed current: it is the series resistor of an AC-coupled sync input (TIDA-01096: TPS92513HV
            // RT/CLK, R5 191 k to ground = R_T, R29 4.02 k -> C34 470 pF -> SYNC_CLK) or of an RC filter. Read
            // from the netlist only. ABT #3049.
            if (readsR && nd.is_object() && nd.contains("resistor") && dc_blocked_far_end(term)) continue;
            if (readsR && nd.is_object() && nd.contains("resistor")) {
                set_once(t.resistance, lowering_of(term.stage, term.component, [&] {
                             return passive_atom_value(RAS::ras_to_cias(nd, nf), "resistor", "resistance");
                         }), "R_T");
                t.resistor = term.component;
                t.resistorStage = term.stage;
            } else if (readsC && nd.is_object() && nd.contains("capacitor")) {
                set_once(t.capacitance, lowering_of(term.stage, term.component, [&] {
                             return capacitor_capacitance(nd, nf, term.component);
                         }), "C_T");
                t.capacitor = term.component;
                t.capacitorStage = term.stage;
            }
        }
        const bool needR = t.programming == "resistor" || t.programming == "resistorCapacitor";
        const bool needC = t.programming == "capacitor" || t.programming == "resistorCapacitor";
        // No timing component of its own, and another controller's sync output drives the pin: the part takes that clock
        // (ABT #3049; PMP21112 / TIDA-01610: LM25122 U1.SYNCOUT -> U2.SYNCIN/RT). With R_T / C_T present the sync
        // output is not consumed and the driving pin stays PinNotExposed; a partial set refuses below.
        if (!t.resistance && !t.capacitance && !syncDrivers.empty()) {
            std::set<std::string> distinct;
            for (const auto& d : syncDrivers) distinct.insert(d.stage + "." + d.component + "." + d.pin);
            if (distinct.size() > 1) {
                std::vector<std::string> f{sname + "." + cname + "." + t.pin};
                f.insert(f.end(), distinct.begin(), distinct.end());
                throw AssemblerError(AssemblerErrorReason::SynchronizationSourceAmbiguous, f,
                                     "TasAssembler: the oscillator programming pin '" + t.pin + "' of controller '" +
                                     cname + "' has no timing component and is driven by " +
                                     std::to_string(distinct.size()) + " sync outputs");
            }
            t.syncStage = syncDrivers.front().stage;
            t.syncController = syncDrivers.front().component;
            t.syncPin = syncDrivers.front().pin;
            return t;
        }
        if ((needR && !t.resistance) || (needC && !t.capacitance))
            throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, {cname + "." + t.pin},
                                 "TasAssembler: controller '" + cname + "' is " + t.programming + "-programmed and "
                                 "no " + std::string(needR && !t.resistance ? "resistor" : "capacitor") +
                                 " sits on its oscillator programming pin '" + t.pin + "'");
        return t;
    };
    // The resistor a converter IC's timing law reads (CTAS law_programming, ABT #3541): exactly one resistor on the
    // law's programmingPin, its far end on the net of the law's farEndPin when the law ties it (onTimeLaw inverseInput:
    // t_ON = k R / V_IN assumes R is fed from V_IN). nullopt when the law reads no resistor. Never a default value.
    struct LawTiming { std::string pin, resistor; double resistance = 0.0; };
    auto law_timing = [&](const json& brick, const std::string& cname, const json& data) -> std::optional<LawTiming> {
        if (!controller_law(data)) return std::nullopt;
        const std::optional<CTAS::LawProgramming> lp = CTAS::law_programming(data);
        if (!lp) return std::nullopt;
        std::map<std::pair<std::string, std::string>, std::string> pinNet;   // (component, pin) -> net
        for (const auto& conn : brick.at("connections"))
            for (const auto& ep : conn.at("endpoints"))
                if (ep.contains("component"))
                    pinNet[{ep.at("component").get<std::string>(), ep.at("pin").get<std::string>()}] =
                        conn.at("name").get<std::string>();
        std::map<std::string, const json*> compData;
        for (const auto& comp : brick.at("components")) compData[comp.at("name").get<std::string>()] = &comp.at("data");
        const auto pit = pinNet.find({cname, lp->pin});
        if (pit == pinNet.end())
            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + lp->pin},
                                 "TasAssembler: the timing-law programming pin '" + lp->pin + "' of controller '" +
                                 cname + "' is not wired in its brick");
        std::string farNet;
        if (!lp->farEndPin.empty()) {
            const auto fit = pinNet.find({cname, lp->farEndPin});
            if (fit == pinNet.end())
                throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + lp->farEndPin},
                                     "TasAssembler: the timing law of controller '" + cname + "' reads its resistor "
                                     "from pin '" + lp->farEndPin + "', which is not wired in its brick");
            farNet = fit->second;
        }
        LawTiming t;
        t.pin = lp->pin;
        std::string resistorFar;
        for (const auto& [cp, net] : pinNet) {
            if (net != pit->second || cp.first == cname) continue;
            const json& nd = *compData.at(cp.first);
            if (!nd.is_object() || !nd.contains("resistor")) continue;
            if (!t.resistor.empty())
                throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + lp->pin},
                                     "TasAssembler: no single resistor on the timing-law programming pin '" + lp->pin +
                                     "' of controller '" + cname + "'");
            const std::optional<double> v = passive_atom_value(
                RAS::ras_to_cias(nd, infer_fidelity(cp.first, nd, fidelity)), "resistor", "resistance");
            if (!v)
                throw AssemblerError(AssemblerErrorReason::MissingField, {cp.first + ".resistance"},
                                     "TasAssembler: the timing-law resistor '" + cp.first + "' has no single resistance");
            t.resistor = cp.first;
            t.resistance = *v;
            for (const auto& [cp2, n2] : pinNet)
                if (cp2.first == cp.first && cp2.second != cp.second) resistorFar = n2;
        }
        if (t.resistor.empty() || (!farNet.empty() && resistorFar != farNet)) {
            std::vector<std::string> f{cname + "." + lp->pin};
            if (!farNet.empty()) f.push_back(cname + "." + lp->farEndPin);
            throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, f,
                                 "TasAssembler: no resistor sits on the timing-law programming pin '" + lp->pin +
                                 "' of controller '" + cname + "'" +
                                 (farNet.empty() ? std::string() : " with its far end on pin '" + lp->farEndPin + "'"));
        }
        return t;
    };
    // The input and output voltages a converter IC's timing law is solved at for its steady-state frequency, as the IC
    // sees them: across its own pins, relative to its ground (pins[] functions ground / agnd / pgnd).
    //
    // An IC whose ground is the converter's node 0 (a buck): the input is the operating point's input voltage and the
    // output is the converter's one output (designRequirements.outputs[0].voltage, resolved), or, when the design
    // states several outputs (a Fly-Buck's primary and isolated rails, ABT #3049), the one the controller regulates:
    // the output terminal its feedback pin reaches through resistors (its divider). The walk stops at node 0, at every
    // externalPort net and at the controller's other pins; an inter-stage wire only continues the net into the next
    // stage. No output: RegulatedOutputNotFound; several: RegulatedOutputAmbiguous. No outputs stated at all:
    // MissingField. The output is joined to designRequirements.outputs[] by name.
    //
    // An IC whose ground pins sit on another net G (an inverting Fly-Buck / buck-boost, ABT #3049: PMP10733's LM5160
    // AGND / PGND on the -15 V VPRI rail, PMP30165's on its -12 V rail): the feedback divider returns to G and its other
    // end F is node 0 or an output terminal, so the IC regulates V_F - V_G (LM5160 SNVSA03E: the FB comparator and the
    // error amplifier compare FB with V_REF, both relative to AGND). The buck the IC runs then switches between its VIN
    // pin and G, its output is F, and the datasheet's law reads those voltages: LM5160 Eq. 3 t_ON = 1e-10 R_ON / V_IN
    // and Eq. 4 f_SW = V_OUT / (1e-10 R_ON), both relative to the IC's ground. So
    //     V_in,IC = V_in - V_G,   V_out,IC = V_F - V_G
    // with V_F = 0 at node 0, else F's stated output voltage; V_G = G's stated output voltage when G is an output
    // terminal (PMP10733: VPRI -15 V), else read from the divider, the voltage the IC regulates G to:
    // V_F - V_G = V_REF (R_F + R_G) / R_G (LM5160 Eq. for V_OUT; PMP30165: 2.0 V x (49.9k + 9.31k) / 9.31k = 12.72 V),
    // which needs exactly one resistor from FB to G, one from FB to F, no other resistor on FB, and the record's
    // electrical.referenceVoltage. Refusals: the walk reaches G but no single F, or never reaches G:
    // RegulatedOutputNotFound / RegulatedOutputAmbiguous; G unstated and the divider not that two-resistor divider:
    // RegulatedRailVoltageUnknown; V_out,IC <= 0 (the IC's ground rail is not below the rail it regulates):
    // RegulatedVoltageNotPositive. Never a default.
    struct LawVoltages {
        double input = 0.0, output = 0.0;
        std::optional<DerivedRailVoltage> groundRail;   // the IC's ground rail, when it is not node 0
    };
    auto law_voltages = [&](const std::string& sname, const std::string& cname, const json& data) -> LawVoltages {
        const double vin = op_input_voltage(tasDoc.at("inputs"));
        const json& dr = tasDoc.at("inputs").at("designRequirements");
        if (!dr.contains("outputs") || !dr.at("outputs").is_array() || dr.at("outputs").empty())
            throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.outputs"},
                                 "TasAssembler: the steady-state frequency of a converter IC's timing law is solved at "
                                 "the converter's output voltage, and the design states no output");
        const std::map<std::string, std::string> ownPins = deckNets.pins_of(sname, cname);
        // The controller's own ground nets (pins[] functions ground / agnd / pgnd).
        std::set<std::string> groundNets;
        for (const char* fn : {"ground", "agnd", "pgnd"})
            for (const auto& p : controller_pins_of(data, fn))
                if (const auto it = ownPins.find(p); it != ownPins.end()) groundNets.insert(it->second);
        const bool floatingGround = !groundNets.empty() && !groundNets.count("0");
        if (floatingGround && groundNets.size() != 1) {
            std::vector<std::string> f;
            for (const char* fn : {"ground", "agnd", "pgnd"})
                for (const auto& p : controller_pins_of(data, fn))
                    if (ownPins.count(p)) f.push_back(sname + "." + cname + "." + p);
            throw AssemblerError(AssemblerErrorReason::ControllerGroundAmbiguous, f,
                                 "TasAssembler: the ground pins of controller '" + cname + "' sit on different nets, "
                                 "none of them the converter's ground: the voltages its timing law reads are undefined");
        }
        auto declared = [&](const std::string& name) -> double {
            for (const auto& o : dr.at("outputs"))
                if (o.value("name", "") == name) return PEAS::resolve_dimensional_values(o.at("voltage"));
            throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.outputs[" + name + "]"},
                                 "TasAssembler: controller '" + cname + "' regulates the output terminal '" + name +
                                 "', which no designRequirements.outputs[] entry names");
        };
        if (!floatingGround && dr.at("outputs").size() == 1)
            return {vin, PEAS::resolve_dimensional_values(dr.at("outputs").at(0).at("voltage")), std::nullopt};
        const std::optional<std::string> fixedSense = CTAS::fixed_output_sense_pin(data);
        const std::vector<std::string> fbPins =
            fixedSense ? std::vector<std::string>{*fixedSense} : controller_pins_of(data, "feedback");
        std::string fbPin, fbNet;
        for (const auto& p : fbPins) {
            const std::string n = deckNets.net_of(sname, cname, p);
            if (!n.empty()) { fbPin = p; fbNet = n; break; }
        }
        if (fbNet.empty()) {
            std::vector<std::string> f;
            for (const auto& p : fbPins) f.push_back(sname + "." + cname + "." + p);
            if (f.empty()) f.push_back("manufacturerInfo.datasheetInfo.pins");
            throw AssemblerError(AssemblerErrorReason::MissingField, f,
                                 "TasAssembler: controller '" + cname + "' wires no feedback pin to tell which output "
                                 "it regulates");
        }
        const std::string fbField = sname + "." + cname + "." + fbPin;
        // A divider returning to the IC's own ground is its reference, not an output it regulates, even when that net
        // is an output terminal: the walk neither counts nor crosses it, and records that it reached it.
        std::set<std::string> seen{fbNet}, reached;
        bool reachedGround = false, reachedZero = false;
        std::vector<std::string> todo{fbNet};
        while (!todo.empty()) {
            const std::string net = todo.back();
            todo.pop_back();
            if (net != fbNet && groundNets.count(net)) { reachedGround = true; continue; }
            for (const auto& o : deckNets.outputs_on(net)) reached.insert(o);
            if (net == "0") reachedZero = true;
            if (net == "0" || deckNets.is_external(net)) continue;
            bool otherPin = false;
            for (const auto& [p, n] : ownPins) if (n == net && p != fbPin) otherPin = true;
            if (otherPin && net != fbNet) continue;
            for (const auto& t : deckNets.terminals_on(net)) {
                if (t.stage == sname && t.component == cname) continue;
                const json& d = *deckData.at({t.stage, t.component});
                if (!d.is_object() || !d.contains("resistor")) continue;
                for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component))
                    if (rp != t.pin && seen.insert(rn).second) todo.push_back(rn);
            }
        }
        // The far end of the divider: the output terminals reached, and node 0 when the IC's ground is not node 0.
        std::set<std::string> far = reached;
        if (floatingGround && reachedZero) far.insert("0");
        if (far.size() != 1 || (floatingGround && !reachedGround)) {
            std::vector<std::string> f{fbField};
            f.insert(f.end(), far.begin(), far.end());
            throw AssemblerError(far.size() > 1 ? AssemblerErrorReason::RegulatedOutputAmbiguous
                                                : AssemblerErrorReason::RegulatedOutputNotFound, f,
                                 "TasAssembler: the feedback pin '" + fbPin + "' of controller '" + cname + "' reaches " +
                                 std::to_string(far.size()) + " output terminals through resistors" +
                                 (floatingGround ? std::string(" (and ") + (reachedGround ? "" : "not ") +
                                                       "its own ground net)" : std::string()) +
                                 "; the timing law is solved at the one output it regulates");
        }
        if (!floatingGround) return {vin, declared(*far.begin()), std::nullopt};
        const std::string farName = *far.begin();
        const double vFar = farName == "0" ? 0.0 : declared(farName);
        const std::string gNet = *groundNets.begin();
        const std::vector<std::string> gOutputs = deckNets.outputs_on(gNet);
        if (gOutputs.size() > 1) {
            std::vector<std::string> f{fbField};
            f.insert(f.end(), gOutputs.begin(), gOutputs.end());
            throw AssemblerError(AssemblerErrorReason::RegulatedOutputAmbiguous, f,
                                 "TasAssembler: the ground net of controller '" + cname + "' carries several output "
                                 "terminals");
        }
        double vGround = 0.0;
        if (gOutputs.size() == 1) {
            vGround = declared(gOutputs.front());
        } else {
            // G states no voltage: the one the IC regulates it to, from its two-resistor divider and V_REF.
            std::optional<double> rG, rF;
            bool plain = true;
            for (const auto& t : deckNets.terminals_on(fbNet)) {
                if (t.stage == sname && t.component == cname) continue;
                const json& d = *deckData.at({t.stage, t.component});
                if (!d.is_object() || !d.contains("resistor")) continue;
                std::string other;
                for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component)) if (rp != t.pin) other = rn;
                const std::vector<std::string> otherOutputs = deckNets.outputs_on(other);
                const bool toFar = farName == "0" ? other == "0"
                                                  : std::find(otherOutputs.begin(), otherOutputs.end(), farName) !=
                                                        otherOutputs.end();
                std::optional<double>* slot = other == gNet ? &rG : toFar ? &rF : nullptr;
                if (!slot || *slot) { plain = false; break; }
                *slot = lowering_of(t.stage, t.component, [&] {
                    return passive_atom_value(RAS::ras_to_cias(d, infer_fidelity(t.component, d, fidelity)),
                                              "resistor", "resistance");
                });
                if (!*slot) { plain = false; break; }
            }
            const json& ctl = data.at("controller");
            const json* el = ctl.contains("manufacturerInfo") && ctl.at("manufacturerInfo").contains("datasheetInfo") &&
                                     ctl.at("manufacturerInfo").at("datasheetInfo").contains("electrical")
                                 ? &ctl.at("manufacturerInfo").at("datasheetInfo").at("electrical")
                                 : nullptr;
            if (!plain || !rG || !rF)
                throw AssemblerError(AssemblerErrorReason::RegulatedRailVoltageUnknown, {fbField},
                                     "TasAssembler: the ground net of controller '" + cname + "' states no voltage, and "
                                     "its feedback pin '" + fbPin + "' is not one resistor to that net and one to '" +
                                     farName + "' to read the regulated voltage from");
            if (!el || !el->contains("referenceVoltage"))
                throw AssemblerError(AssemblerErrorReason::MissingField,
                                     {"manufacturerInfo.datasheetInfo.electrical.referenceVoltage"},
                                     "TasAssembler: the ground net of controller '" + cname + "' states no voltage, and "
                                     "the record prints no reference voltage to read it from its divider");
            const double vref = PEAS::resolve_dimensional_values(el->at("referenceVoltage"));
            vGround = vFar - vref * (*rF + *rG) / *rG;
        }
        const LawVoltages v{vin - vGround, vFar - vGround,
                            DerivedRailVoltage{gNet, vGround, gOutputs.empty() ? RailVoltageSource::FeedbackDivider
                                                                               : RailVoltageSource::DeclaredOutput}};
        if (!(v.output > 0.0)) {
            std::vector<std::string> f{fbField};
            f.insert(f.end(), gOutputs.begin(), gOutputs.end());
            throw AssemblerError(AssemblerErrorReason::RegulatedVoltageNotPositive, f,
                                 "TasAssembler: controller '" + cname + "' regulates '" + farName + "' relative to its "
                                 "own ground net, and that net is not below it (" + std::to_string(vFar) + " V vs " +
                                 std::to_string(vGround) + " V)");
        }
        return v;
    };
    // The output a converter IC regulates, relative to its own ground, as the circuit sets it (ruling 216: CTAS
    // onTimeLaw.outputVoltageFrom 'regulationSetpoint', CtasContext::regulatedOutputVoltage): V_REF x the divider on its
    // one wired feedback pin (pins[] function feedback), V_REF (R_top + R_bottom) / R_bottom with exactly one resistor from
    // FB to one of the IC's ground nets (pins[] ground / agnd / pgnd, or node 0) and one to any other net; or V_REF itself
    // when FB sits on an output terminal's net with no resistor on it. Capacitors on FB (a feed-forward or injection
    // capacitor) do not set the DC level and are not read. V_REF is the record's electrical.referenceVoltage (MissingField
    // when it is not printed). Anything else is RegulatedOutputVoltageUnknown: never a default, never the design's
    // requirement in its place.
    auto regulation_setpoint = [&](const std::string& sname, const std::string& cname, const json& data) -> double {
        const std::map<std::string, std::string> ownPins = deckNets.pins_of(sname, cname);
        const std::vector<std::string> fbPins = controller_pins_of(data, "feedback");
        std::vector<std::string> wired;
        for (const auto& p : fbPins) if (ownPins.count(p)) wired.push_back(p);
        if (wired.size() != 1) {
            std::vector<std::string> f;
            for (const auto& p : (wired.empty() ? fbPins : wired)) f.push_back(sname + "." + cname + "." + p);
            if (f.empty()) f.push_back("manufacturerInfo.datasheetInfo.pins");
            throw AssemblerError(AssemblerErrorReason::RegulatedOutputVoltageUnknown, f,
                                 "TasAssembler: controller '" + cname + "' reads V_OUT from its regulation setpoint and wires " +
                                 std::to_string(wired.size()) + " feedback pins; the setpoint is read from exactly one");
        }
        const std::string fbPin = wired.front(), fbNet = ownPins.at(fbPin);
        const std::vector<std::string> f{sname + "." + cname + "." + fbPin};
        std::set<std::string> grounds{"0"};
        for (const char* fn : {"ground", "agnd", "pgnd"})
            for (const auto& p : controller_pins_of(data, fn))
                if (const auto it = ownPins.find(p); it != ownPins.end()) grounds.insert(it->second);
        if (grounds.count(fbNet))
            throw AssemblerError(AssemblerErrorReason::RegulatedOutputVoltageUnknown, f,
                                 "TasAssembler: the feedback pin '" + fbPin + "' of controller '" + cname + "' sits on its "
                                 "ground net, so it regulates no output");
        std::vector<double> ups, downs;
        for (const auto& t : deckNets.terminals_on(fbNet)) {
            if (t.stage == sname && t.component == cname) continue;
            const json& d = *deckData.at({t.stage, t.component});
            if (!d.is_object() || !d.contains("resistor")) continue;
            std::string other;
            for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component)) if (rp != t.pin) other = rn;
            const std::optional<double> r = lowering_of(t.stage, t.component, [&] {
                return passive_atom_value(RAS::ras_to_cias(d, infer_fidelity(t.component, d, fidelity)), "resistor",
                                          "resistance");
            });
            if (!r)
                throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                     "TasAssembler: resistor '" + t.component + "' on the feedback pin of controller '" +
                                     cname + "' has no single resistance");
            (grounds.count(other) ? downs : ups).push_back(*r);
        }
        const json& ctl = data.at("controller");
        const json::json_pointer vp("/manufacturerInfo/datasheetInfo/electrical/referenceVoltage");
        auto vref = [&]() -> double {
            if (!ctl.contains(vp))
                throw AssemblerError(AssemblerErrorReason::MissingField,
                                     {"manufacturerInfo.datasheetInfo.electrical.referenceVoltage"},
                                     "TasAssembler: controller '" + cname + "' reads V_OUT from its regulation setpoint, "
                                     "and the record prints no reference voltage");
            return PEAS::resolve_dimensional_values(ctl.at(vp));
        };
        if (ups.empty() && downs.empty() && !deckNets.outputs_on(fbNet).empty()) return vref();
        if (ups.size() == 1 && downs.size() == 1 && downs.front() > 0.0)
            return vref() * (ups.front() + downs.front()) / downs.front();
        throw AssemblerError(AssemblerErrorReason::RegulatedOutputVoltageUnknown, f,
                             "TasAssembler: the feedback pin '" + fbPin + "' of controller '" + cname + "' carries " +
                             std::to_string(ups.size()) + " resistors to other nets and " + std::to_string(downs.size()) +
                             " to its ground; the regulation setpoint is read from one of each (bottom > 0 ohm), or from "
                             "a pin on an output with none");
    };
    // The strap on each electrical.configurationPins pin (Alf ruling 218), read from the circuit (assigned below, after
    // supply_voltage_floor, which it needs).
    std::function<std::vector<DerivedControllerValues::ConfigurationStrap>(const std::string&, const std::string&,
                                                                           const json&)> configuration_straps;
    auto straps_context = [](const std::vector<DerivedControllerValues::ConfigurationStrap>& read) {
        std::map<std::string, CTAS::ConfigurationStrap> out;
        for (const auto& r : read) {
            CTAS::ConfigurationStrap s;
            s.kind = r.kind;
            if (r.resistor) s.resistance = r.resistor->value;
            out[r.pin] = s;
        }
        return out;
    };
    // The steady-state frequency of a converter IC's timing law at the voltages the IC sees (ruling 20).
    auto part_law_frequency = [&](const json& brick, const std::string& sname, const std::string& cname,
                                  const json& data, CTAS::CtasContext c) -> std::optional<double> {
        if (const auto lt = law_timing(brick, cname, data)) c.lawProgrammingResistance = lt->resistance;
        // A configuration pin's strap selects the row whose switching frequency / on-time law is in force (ruling 218).
        if (c.configurationStraps.empty()) c.configurationStraps = straps_context(configuration_straps(sname, cname, data));
        // outputOverInputAtSwitchingFrequency runs at the fixed oscillator the selection pin's tie picks (ruling 216).
        if (!c.oscillatorSelectTie)
            if (const auto sel = oscillator_select_tie(sname, cname, data)) c.oscillatorSelectTie = sel->tie;
        const LawVoltages v = law_voltages(sname, cname, data);
        return CTAS::steady_state_switching_frequency(data, c, v.input, v.output);
    };
    // The clocks of the design's controllers (ABT #3539, ruling 20 of ABT #3049: the clock is derived from the
    // circuit's R_T / C_T before any part that needs f_SW is lowered, whatever the order of the stages). Every
    // controller of every stage counts, rendered or BOM-only: a capacitor's ESR is read at the frequency the real
    // converter switches at, which is its controller's clock whether or not the deck models the controller.
    //   * a part's control law: CTAS lowered_switching_frequency at its R_T / C_T; an ideal block: its
    //     switchingFrequency;
    //   * a catalogue controller without a control law: its datasheet oscillator (CTAS oscillator_frequency) at the
    //     R_T / C_T on its programming pin;
    //   * a controller CTAS lowers from its record (shunt regulator, gate driver) and a seed have no clock.
    // A controller whose clock cannot be read (programming component missing, out of curve, ...) refuses with its
    // own typed error. clockless: "stage.ref" of each catalogue controller with no clock (no oscillator, or a
    // 'variable' one). Computed once, when a lowering first needs it.
    struct ControllerClocks {
        std::map<double, std::vector<std::string>> clocks;   // frequency [Hz] -> "stage.ref" of the controllers at it
        std::vector<std::string> clockless;
    };
    std::map<std::string, const json*> stageByName;
    for (const auto& stage : stages) stageByName[stage.at("name").get<std::string>()] = &stage;
    // One controller's clock: its frequency, and how many degrees later than t = 0 its cycle starts (0 for a controller
    // that runs on its own oscillator).
    // fixed: false for a variable-frequency timing law, whose frequency is its steady state at the deck's voltages only.
    struct ControllerClock { double frequency = 0.0, phaseDelay = 0.0; bool fixed = true; };
    // Is a controller's pin at its own ground: on a ground net of the part, or joined to one by resistors only?
    auto pin_at_ground = [&](const std::string& sname, const std::string& cname, const json& data, const std::string& pin) {
        const std::map<std::string, std::string> pins = deckNets.pins_of(sname, cname);
        std::set<std::string> grounds{"0"};
        for (const char* fn : {"ground", "agnd", "pgnd"})
            for (const auto& g : controller_pins_of(data, fn))
                if (const auto it = pins.find(g); it != pins.end()) grounds.insert(it->second);
        const auto it = pins.find(pin);
        if (it == pins.end()) return false;   // open: no stated level
        if (grounds.count(it->second)) return true;
        bool joined = false;
        for (const auto& t : deckNets.terminals_on(it->second)) {
            if (t.stage == sname && t.component == cname && t.pin == pin) continue;
            const json& d = *deckData.at({t.stage, t.component});
            if (!d.is_object() || !d.contains("resistor")) return false;
            for (const auto& [p, n] : deckNets.pins_of(t.stage, t.component))
                if (p != t.pin) { if (!grounds.count(n)) return false; joined = true; }
        }
        return joined;
    };
    // Is a controller's pin on the net of one of its own vin / vcc pins?
    auto pin_at_supply = [&](const std::string& sname, const std::string& cname, const json& data, const std::string& pin) {
        const std::string net = deckNets.net_of(sname, cname, pin);
        if (net.empty()) return false;
        for (const char* fn : {"vin", "vcc"})
            for (const auto& p : controller_pins_of(data, fn))
                if (deckNets.net_of(sname, cname, p) == net) return true;
        return false;
    };
    // The controllers whose electrical.biasRegulator puts its output pin on a deck net.
    struct BiasSupply { std::string stage, component; CTAS::BiasRegulatorLevels levels; };
    auto bias_supplies_on = [&](const std::string& net) {
        std::vector<BiasSupply> out;
        for (const auto& t : deckNets.terminals_on(net)) {
            const json& d = *deckData.at({t.stage, t.component});
            if (!d.is_object() || !d.contains("controller")) continue;
            const auto b = lowering_of(t.stage, t.component, [&] { return CTAS::bias_regulator_levels(d); });
            if (b && b->outputPin == t.pin) out.push_back({t.stage, t.component, *b});
        }
        return out;
    };
    // The value of a two-terminal passive at its own fidelity: a resistor through its own family converter; a
    // capacitor's capacitance read without lowering it (capacitor_capacitance: no frequency, no ESR; Alf 2026-12-08).
    auto passive_value = [&](const std::string& ref, const json& d, const char* family) -> std::optional<double> {
        const PEAS::Fidelity pf = infer_fidelity(ref, d, fidelity);
        if (std::string(family) == "resistor")
            return passive_atom_value(RAS::ras_to_cias(d, pf), "resistor", "resistance");
        return capacitor_capacitance(d, pf, ref);
    };
    // The least steady voltage of a supply net above node 0, known before the converter runs (ABT #3049, a slave's
    // FB = VCC): a DC converter input, which the deck drives at op_input_voltage; or, for a bias
    // regulator whose source is itself known and whose ground is node 0, the lower of its printed minimum and what its
    // dropout leaves of the source (Alf 2026-12-14). nullopt otherwise: an
    // output rail (it is not up when the part starts), one whose auxiliary input is fed, or
    // one whose record prints no bounds or a dropout resistance without the current limit that bounds its drop.
    // The regulator's source may also sit behind a resistor (the RC filter on an LM5122's VIN, PMP21112 R29 and C35): when
    // nothing but capacitors and this part is on the net, the steady current through that resistor is the regulator's, at
    // most its printed current limit, and the source loses at most limit x resistance.
    struct FilteredSource { std::string net; double resistance; };
    auto behind_one_resistor = [&](const std::string& net, const BiasSupply& s) -> std::optional<FilteredSource> {
        std::optional<FilteredSource> out;
        for (const auto& t : deckNets.terminals_on(net)) {
            const json& d = *deckData.at({t.stage, t.component});
            if (t.stage == s.stage && t.component == s.component && t.pin == s.levels.inputPin) continue;
            if (!d.is_object()) return std::nullopt;
            if (d.contains("capacitor")) continue;
            if (!d.contains("resistor") || out) return std::nullopt;
            const std::optional<double> ohms =
                lowering_of(t.stage, t.component, [&] { return passive_value(t.component, d, "resistor"); });
            if (!ohms) return std::nullopt;
            std::string other;
            for (const auto& [pin, pn] : deckNets.pins_of(t.stage, t.component)) if (pin != t.pin) other = pn;
            if (other.empty() || other == net) return std::nullopt;
            out = FilteredSource{other, *ohms};
        }
        return out;
    };
    std::function<std::optional<double>(const std::string&, std::set<std::string>)> supply_voltage_floor =
        [&](const std::string& net, std::set<std::string> seen) -> std::optional<double> {
        if (!seen.insert(net).second) return std::nullopt;
        const json& in = tasDoc.at("inputs");
        if (deckNets.is_converter_input(net))
            return in.at("designRequirements").value("inputType", "dc") == "dc" ? std::optional<double>(op_input_voltage(in))
                                                                               : std::nullopt;
        std::optional<double> floor;
        for (const BiasSupply& s : bias_supplies_on(net)) {
            const CTAS::BiasRegulatorLevels& b = s.levels;
            const std::string source = deckNets.net_of(s.stage, s.component, b.inputPin);
            if (source.empty() || !b.minimum || !b.maximum || (b.dropoutResistance && !b.currentLimit)) continue;
            if (b.auxiliaryPin)   // unwired or at ground it never takes over
                if (const std::string aux = deckNets.net_of(s.stage, s.component, *b.auxiliaryPin); !aux.empty() && aux != "0") continue;
            bool grounded = false;
            for (const char* fn : {"agnd", "ground", "pgnd"})
                for (const auto& p : controller_pins_of(*deckData.at({s.stage, s.component}), fn))
                    if (deckNets.net_of(s.stage, s.component, p) == "0") grounded = true;
            std::optional<double> v = grounded ? supply_voltage_floor(source, seen) : std::nullopt;
            if (grounded && !v && b.currentLimit)
                if (const auto filter = behind_one_resistor(source, s))
                    if (const auto feed = supply_voltage_floor(filter->net, seen)) v = *feed - filter->resistance * *b.currentLimit;
            const double drop = b.dropoutResistance ? *b.dropoutResistance * *b.currentLimit : 0.0;
            if (!v || !(*v - drop > 0.0)) continue;
            const double least = std::min(*b.minimum, *v - drop);
            if (!floor || least > *floor) floor = least;
        }
        return floor;
    };
    // electrical.configurationPins (CTAS e71d7b6, Alf ruling 218): what the circuit puts on each configuration pin, the
    // strap CTAS selects the printed row by. The part reads the pin at start-up, so a rail counts by the level it is known
    // to hold before the converter runs (supply_voltage_floor). Per pin, in record order:
    //   not wired, or alone on its net                                   -> Open
    //   on the analog ground (agnd pins, else ground, else pgnd) / node 0 -> TiedLow
    //   on a supply rail (a converter input, a bias regulator's output, an output terminal, one of the part's vin / vcc
    //   pins) whose least level is >= the record's tiedHigh threshold for the pin -> TiedHigh; level not known, no
    //   threshold printed, or below it                                   -> StrapLevelUnknown
    //   exactly one resistor to the analog ground, nothing else on the net -> ResistorToGround, the resistor's nominal
    //   anything else (a divider, a resistor to a rail, several resistors, a capacitor beside it) -> UnsupportedStrap
    // A 0 ohm resistor is a direct tie, as for the mode pin (Alf ruling 224): when the pin's net is neither the ground
    // nor a rail, the nets 0 ohm resistors join to it are followed, as far as the first ground or rail. Reaching only the
    // analog ground -> TiedLow; reaching only one rail -> that rail's TiedHigh rule above; both, several rails, or
    // neither -> the rules above on the pin's own net.
    // Never a default: a strap that cannot be read is refused here, and one that matches no printed row is refused by CTAS
    // (StrapNotListed / AmbiguousStrap).
    configuration_straps = [&](const std::string& sname, const std::string& cname,
                               const json& data) -> std::vector<DerivedControllerValues::ConfigurationStrap> {
        using Kind = CTAS::ConfigurationStrap::Kind;
        std::vector<DerivedControllerValues::ConfigurationStrap> out;
        const std::vector<std::string> pins = lowering_of(sname, cname, [&] { return CTAS::configuration_pins(data); });
        if (pins.empty()) return out;
        const std::map<std::string, std::string> own = deckNets.pins_of(sname, cname);
        std::set<std::string> analogGround{"0"};
        for (const char* fn : {"agnd", "ground", "pgnd"}) {
            const std::vector<std::string> gp = controller_pins_of(data, fn);
            for (const auto& p : gp) if (const auto it = own.find(p); it != own.end()) analogGround.insert(it->second);
            if (!gp.empty()) break;
        }
        std::set<std::string> ownSupplies;
        for (const char* fn : {"vin", "vcc"})
            for (const auto& p : controller_pins_of(data, fn)) if (const auto it = own.find(p); it != own.end()) ownSupplies.insert(it->second);
        const json& cps = data.at("controller").at("manufacturerInfo").at("datasheetInfo").at("electrical").at("configurationPins");
        for (const std::string& pin : pins) {
            const std::string field = sname + "." + cname + "." + pin;
            DerivedControllerValues::ConfigurationStrap r;
            r.pin = pin;
            const auto nit = own.find(pin);
            std::vector<DeckNets::Terminal> others;
            if (nit != own.end() && nit->second != "0")
                for (const auto& t : deckNets.terminals_on(nit->second))
                    if (!(t.stage == sname && t.component == cname && t.pin == pin)) others.push_back(t);
            auto is_rail = [&](const std::string& n) {
                return deckNets.is_converter_input(n) || !bias_supplies_on(n).empty() || !deckNets.outputs_on(n).empty()
                       || ownSupplies.count(n) > 0;
            };
            const bool isOpen = nit == own.end() || (nit->second != "0" && others.empty());
            // The ground or the one rail the pin reaches through 0 ohm resistors only (ruling 224), when its own net is
            // neither.
            bool tiedLowThroughZero = false;
            std::optional<std::string> railThroughZero;
            if (!isOpen && !analogGround.count(nit->second) && !is_rail(nit->second)) {
                bool low = false;
                std::set<std::string> rails;
                std::set<std::string> seen{nit->second};
                std::vector<std::string> queue{nit->second};
                for (size_t qi = 0; qi < queue.size(); ++qi) {
                    const std::string n = queue[qi];
                    if (analogGround.count(n)) { low = true; continue; }
                    if (is_rail(n)) { rails.insert(n); continue; }
                    for (const auto& t : deckNets.terminals_on(n)) {
                        const json& d = *deckData.at({t.stage, t.component});
                        if (!d.is_object() || !d.contains("resistor")) continue;
                        const std::optional<double> rv = lowering_of(t.stage, t.component, [&] {
                            return passive_value(t.component, d, "resistor"); });
                        if (!rv)
                            throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                                 "TasAssembler: resistor '" + t.stage + "." + t.component + "' on the "
                                                 "configuration pin '" + pin + "' of controller '" + cname +
                                                 "' has no single resistance");
                        if (*rv != 0.0) continue;
                        for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component))
                            if (seen.insert(rn).second) queue.push_back(rn);
                    }
                }
                if (low && rails.empty()) tiedLowThroughZero = true;
                else if (!low && rails.size() == 1) railThroughZero = *rails.begin();
            }
            if (isOpen) {
                r.kind = Kind::Open;
            } else if (analogGround.count(nit->second) || tiedLowThroughZero) {
                r.kind = Kind::TiedLow;
            } else if (const std::string& net = railThroughZero ? *railThroughZero : nit->second; is_rail(net)) {
                // The printed tiedHigh threshold for this pin (the lowest pin voltage read high), at its largest stated
                // bound: a rail is high only when its least level clears it.
                std::optional<double> threshold;
                std::string blockPath;
                for (size_t i = 0; i < cps.size(); ++i) {
                    if (cps.at(i).value("pin", json()) != pin) continue;
                    blockPath = "manufacturerInfo.datasheetInfo.electrical.configurationPins[" + std::to_string(i) + "]";
                    for (const auto& row : cps.at(i).value("settings", json::array())) {
                        if (!row.contains("strap") || row.at("strap").value("kind", "") != "tiedHigh"
                            || !row.at("strap").contains("threshold"))
                            continue;
                        const double th = PEAS::resolve_dimensional_values(row.at("strap").at("threshold"),
                                                                           PEAS::DimensionalValues::MAXIMUM);
                        if (!threshold || th > *threshold) threshold = th;
                    }
                }
                if (!threshold)
                    throw AssemblerError(AssemblerErrorReason::StrapLevelUnknown, {field, blockPath},
                                         "TasAssembler: the configuration pin '" + pin + "' of controller '" + cname +
                                         "' is tied to a supply rail, and the record prints no tiedHigh threshold for it");
                const std::optional<double> level = supply_voltage_floor(net, {});
                if (!level)
                    throw AssemblerError(AssemblerErrorReason::StrapLevelUnknown, {field},
                                         "TasAssembler: the configuration pin '" + pin + "' of controller '" + cname +
                                         "' is tied to the rail '" + net + "', whose level before the part starts is not known");
                if (!(*level >= *threshold))
                    throw AssemblerError(AssemblerErrorReason::StrapLevelUnknown, {field},
                                         "TasAssembler: the configuration pin '" + pin + "' of controller '" + cname +
                                         "' is tied to the rail '" + net + "' (at least " + std::to_string(*level) +
                                         " V), below its tiedHigh threshold " + std::to_string(*threshold) + " V");
                r.kind = Kind::TiedHigh;
            } else {
                bool single = others.size() == 1;
                const DeckNets::Terminal* t = single ? &others.front() : nullptr;
                const json* d = t ? deckData.at({t->stage, t->component}) : nullptr;
                if (single) single = d->is_object() && d->contains("resistor");
                if (single) {
                    bool toGround = false;
                    for (const auto& [rp, rn] : deckNets.pins_of(t->stage, t->component))
                        if (rp != t->pin && analogGround.count(rn)) toGround = true;
                    single = toGround;
                }
                if (!single)
                    throw AssemblerError(AssemblerErrorReason::UnsupportedStrap, {field},
                                         "TasAssembler: the configuration pin '" + pin + "' of controller '" + cname +
                                         "' carries " + std::to_string(others.size()) + " other terminals on its net; a "
                                         "strap is read only as the analog ground, a supply rail, nothing, or exactly one "
                                         "resistor to the analog ground");
                const std::optional<double> v = lowering_of(t->stage, t->component, [&] {
                    return passive_value(t->component, *d, "resistor"); });
                if (!v)
                    throw AssemblerError(AssemblerErrorReason::MissingField, {t->stage + "." + t->component + ".resistance"},
                                         "TasAssembler: resistor '" + t->component + "' has no single resistance");
                r.kind = Kind::ResistorToGround;
                r.resistor = CircuitComponentValue{t->stage, t->component, *v};
            }
            out.push_back(r);
        }
        return out;
    };
    // Can anything charge a supply net from the converter's input while nothing switches yet? A path from a converter
    // input or another part's bias regulator through resistors, windings, diodes (anode to cathode) or any other part
    // that may conduct; never through a capacitor, a controller or the ground. It proves only that the net is not dead.
    auto net_may_be_supplied = [&](const std::string& start) {
        std::set<std::string> seen{start};
        std::vector<std::string> queue{start};
        for (size_t qi = 0; qi < queue.size(); ++qi) {
            const std::string net = queue[qi];
            if (net == "0") continue;
            if (deckNets.is_converter_input(net) || !bias_supplies_on(net).empty()) return true;
            for (const auto& t : deckNets.terminals_on(net)) {
                const json& d = *deckData.at({t.stage, t.component});
                if (!d.is_object()) return true;   // an unresolved part cannot be proven not to supply it
                if (d.contains("capacitor") || d.contains("controller")) continue;
                if (d.contains("semiconductor") && d.at("semiconductor").contains("diode")) {
                    const std::string end = t.pin == "anode" || t.pin == "cathode" ? t.pin
                        : lowering_of(t.stage, t.component, [&] { return SAS::leaf_port_for_pin(d, t.pin); });
                    if (end == "anode") continue;
                }
                // A winding conducts between its own two ends only.
                const auto winding = [&](const std::string& pin) {
                    return d.contains("magnetic") ? pin.substr(0, pin.rfind('_')) : std::string();
                };
                for (const auto& [pin, pn] : deckNets.pins_of(t.stage, t.component))
                    if (pin != t.pin && winding(pin) == winding(t.pin) && seen.insert(pn).second) queue.push_back(pn);
            }
        }
        return false;
    };
    // The .nodeset guesses of the controllers' own VCC regulators: (deck node, V).
    std::vector<std::pair<std::string, double>> supplyGuesses;
    // A synchronised part runs at the sync frequency only in the configuration its record describes. Refused
    // (SynchronizationFrequencyUnknown) when the circuit selects one whose sync-to-switching ratio the record does not
    // state: LM25122 Table 1 runs at f_SYNC in Slave1 (FB = VCC, OPT = GND) and at f_SYNC / 2 in Slave2 (OPT = VCC) and in
    // Master1 (FB regulating). The unstated straps are a pins[] modeSelect pin off ground that electrical.modePin does not
    // describe, and a masterSlave part that regulates its own feedback. The driving part's straps are
    // read the same way: in Master2 (OPT = VCC) its SYNCOUT is disabled; and so is the SYNCOUT of Slave1, so a masterSlave
    // part that is itself synchronised is not known to clock another. A stated frequencyMultiplier other than 1, on
    // either part, is not modelled and refuses too.
    auto check_sync_ratio = [&](const std::string& sname, const std::string& cname, const OscillatorTiming& t) {
        std::vector<std::string> why;
        const json& data = *deckData.at({sname, cname});
        const std::string at = sname + "." + cname;
        auto multiplied = [&](const std::string& st, const std::string& co) {
            const json& c = deckData.at({st, co})->at("controller");
            const json::json_pointer p("/manufacturerInfo/datasheetInfo/electrical/synchronization/frequencyMultiplier");
            if (c.contains(p) && c.at(p).get<double>() != 1.0)
                why.push_back(st + "." + co + ".electrical.synchronization.frequencyMultiplier");
        };
        multiplied(sname, cname);
        multiplied(t.syncStage, t.syncController);
        auto unstated_straps = [&](const std::string& st, const std::string& co) {
            const json& part = *deckData.at({st, co});
            const json& c = part.at("controller");
            const json::json_pointer mp("/manufacturerInfo/datasheetInfo/electrical/modePin/pin");
            const std::string described = c.contains(mp) ? c.at(mp).get<std::string>() : std::string();
            for (const auto& p : controller_pins_of(part, "modeSelect"))
                if (p != described && !pin_at_ground(st, co, part, p)) why.push_back(st + "." + co + "." + p);
        };
        auto master_slave = [&](const json& part) {
            const json::json_pointer p("/controller/manufacturerInfo/datasheetInfo/electrical/synchronization/role");
            return part.contains(p) && part.at(p).get<std::string>() == "masterSlave";
        };
        unstated_straps(sname, cname);
        unstated_straps(t.syncStage, t.syncController);
        const json& driver = *deckData.at({t.syncStage, t.syncController});
        if (master_slave(driver))
            if (const auto dt = oscillator_timing(t.syncStage, t.syncController, driver, false); dt && !dt->syncController.empty())
                why.push_back(t.syncStage + "." + t.syncController + "." + t.syncPin);
        if (master_slave(data))
            for (const auto& p : controller_pins_of(data, "feedback"))
                if (!deckNets.net_of(sname, cname, p).empty() && !pin_at_supply(sname, cname, data, p))
                    why.push_back(at + "." + p);
        if (!why.empty())
            throw AssemblerError(AssemblerErrorReason::SynchronizationFrequencyUnknown, why,
                                 "TasAssembler: controller '" + cname + "' is synchronised in a configuration whose ratio "
                                 "of sync to switching frequency its record does not state");
    };
    // The clock of one controller (see controller_clocks); nullopt: none. chain: the controllers whose clock is being
    // read through sync outputs, to refuse a loop (SynchronizationLoop).
    std::function<std::optional<ControllerClock>(const std::string&, const std::string&, std::vector<std::string>&)>
        controller_clock;
    // (stage, ref) of every controller whose clock was computed from its R_T / C_T -> where it lies in the sheet's range.
    std::map<std::pair<std::string, std::string>, CTAS::FrequencyRangeStatus> clockRangeStatus;
    // A time a controller programs by a resistor (CTAS TimingProgramming, e.g. an activeClamp delay): the one resistor from
    // the record's pin to one of its configurations' far ends (absent = the analog ground: agnd pins, else ground, else
    // pgnd, or node 0), exactly one resistor on exactly one configuration. Throws MissingField (pin not wired),
    // AmbiguousTimingComponent, ProgrammingComponentNotFound; never a default.
    auto programmed_timing = [&](const std::string& sname, const std::string& cname, const json& data,
                                 const CTAS::TimingProgramming& t) -> CTAS::CtasContext::ProgrammedTiming {
        const std::map<std::string, std::string> own = deckNets.pins_of(sname, cname);
        if (!own.count(t.pin))
            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + t.pin},
                                 "TasAssembler: the time of controller '" + cname + "' is programmed on its pin '" +
                                 t.pin + "', which is not wired");
        std::set<std::string> analogGround{"0"};
        for (const char* fn : {"agnd", "ground", "pgnd"}) {
            const std::vector<std::string> gp = controller_pins_of(data, fn);
            for (const auto& p : gp) if (const auto it = own.find(p); it != own.end()) analogGround.insert(it->second);
            if (!gp.empty()) break;
        }
        std::vector<std::pair<size_t, DeckNets::Terminal>> found;
        for (size_t i = 0; i < t.configurations.size(); ++i) {
            const std::string& fe = t.configurations[i].farEndPin;
            if (!fe.empty() && !own.count(fe)) continue;   // that far end is not wired: not this one
            for (const auto& term : deckNets.terminals_on(own.at(t.pin))) {
                if (term.stage == sname && term.component == cname) continue;
                const json& d = *deckData.at({term.stage, term.component});
                if (!d.is_object() || !d.contains("resistor")) continue;
                for (const auto& [rp, rn] : deckNets.pins_of(term.stage, term.component)) {
                    if (rp == term.pin) continue;
                    if (fe.empty() ? analogGround.count(rn) > 0 : rn == own.at(fe)) found.push_back({i, term});
                }
            }
        }
        std::vector<std::string> fields{sname + "." + cname + "." + t.pin};
        if (found.size() > 1)
            throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, fields,
                                 "TasAssembler: several resistors program the pin '" + t.pin + "' of controller '" +
                                 cname + "'");
        if (found.empty())
            throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, fields,
                                 "TasAssembler: no resistor runs from the pin '" + t.pin + "' of controller '" +
                                 cname + "' to a far end its record states");
        const DeckNets::Terminal& term = found.front().second;
        const std::optional<double> v = lowering_of(term.stage, term.component, [&] {
            return passive_value(term.component, *deckData.at({term.stage, term.component}), "resistor"); });
        if (!v)
            throw AssemblerError(AssemblerErrorReason::MissingField, {term.stage + "." + term.component + ".resistance"},
                                 "TasAssembler: resistor '" + term.component + "' has no single resistance");
        return {found.front().first, *v};
    };
    // The CtasContext of a controller's oscillator: the R_T / C_T on its programming pin, or the clock of the controller
    // whose sync output drives it (CtasContext::synchronizedFrequency). That controller has no clock, or a variable-
    // frequency law whose steady-state frequency no fixed clock can follow: SynchronizationSourceClockless.
    // The clock is delayed by the driving record's electrical.synchronization.phaseShift, on top of the driving
    // controller's own delay (a daisy chain); a record that does not state it: CTAS MissingDatasheetField, located on
    // the driving controller. Never an assumed phase.
    auto oscillator_context = [&](const std::string& sname, const std::string& cname, const OscillatorTiming& t, CTAS::CtasContext& c,
                                  std::vector<std::string>& chain) {
        c.oscillatorSelectTie = t.selectTie;
        c.timingPinUnprogrammed = t.unprogrammed;
        c.onTimeResistance = t.onResistance;
        c.offTimeResistance = t.offResistance;
        // An onOffTimeR law whose times are corrected by the activeClamp output delay (UCC2897A SLUS829G Eq 2-5): the
        // clock itself needs the delay resistor (CtasContext::clampDelayProgramming), not only the clamp output.
        if (c.onTimeResistance || c.offTimeResistance) {
            const json& data = *deckData.at({sname, cname});
            const std::optional<CTAS::OnOffTimeOscillator> o =
                lowering_of(sname, cname, [&] { return CTAS::on_off_time_oscillator(data); });
            if (o && (o->on.delaySign != 0 || o->off.delaySign != 0)) {
                const std::optional<CTAS::ActiveClampGateDrive> a =
                    lowering_of(sname, cname, [&] { return CTAS::active_clamp_gate_drive(data); });
                if (a && a->delayProgramming)
                    c.clampDelayProgramming = programmed_timing(sname, cname, data, *a->delayProgramming);
            }
        }
        if (t.syncController.empty()) {
            c.timingResistance = t.resistance;
            c.timingCapacitance = t.capacitance;
            return;
        }
        check_sync_ratio(sname, cname, t);
        const std::optional<ControllerClock> f = controller_clock(t.syncStage, t.syncController, chain);
        if (!f || !f->fixed)
            throw AssemblerError(AssemblerErrorReason::SynchronizationSourceClockless,
                                 {sname + "." + cname + "." + t.pin, t.syncStage + "." + t.syncController + "." + t.syncPin},
                                 "TasAssembler: controller '" + cname + "' takes its clock from the sync output '" +
                                 t.syncPin + "' of '" + t.syncController + "', which has no fixed clock");
        const double shift = lowering_of(t.syncStage, t.syncController, [&]() -> double {
            const json& driver = deckData.at({t.syncStage, t.syncController})->at("controller");
            const json::json_pointer p("/manufacturerInfo/datasheetInfo/electrical/synchronization/phaseShift");
            if (!driver.contains(p))
                throw CTAS::CtasConversionError(CTAS::CtasConversionReason::MissingDatasheetField,
                                                {"manufacturerInfo.datasheetInfo.electrical.synchronization.phaseShift"},
                                                "the sync output '" + t.syncPin + "' clocks controller '" + cname +
                                                "', and the record does not state its phase shift");
            return driver.at(p).get<double>();
        });
        c.synchronizedFrequency = f->frequency;
        double delay = std::fmod(f->phaseDelay + shift, 360.0);   // a phase: modulo one cycle, in [0, 360)
        if (delay < 0.0) delay += 360.0;
        c.clockPhaseDelay = delay;
    };
    controller_clock = [&](const std::string& sname, const std::string& cname,
                           std::vector<std::string>& chain) -> std::optional<ControllerClock> {
        const std::string at = sname + "." + cname;
        if (std::find(chain.begin(), chain.end(), at) != chain.end()) {
            std::vector<std::string> f = chain;
            f.push_back(at);
            throw AssemblerError(AssemblerErrorReason::SynchronizationLoop, f,
                                 "TasAssembler: the controllers' sync outputs and inputs form a loop: no clock");
        }
        chain.push_back(at);
        const json& data = *deckData.at({sname, cname});
        const json& ctl = data.at("controller");
        std::optional<double> f;
        auto take = [&](const std::optional<CTAS::ClockFrequency>& c) {
            if (!c) return;
            f = c->frequency;
            if (c->rangeStatus) clockRangeStatus[{sname, cname}] = *c->rangeStatus;
        };
        CTAS::CtasContext timing;
        if (states_control_law(data)) {
            if (lowering_of(sname, cname, [&] { return CTAS::uses_part_form(data); })) {
                if (const auto t = oscillator_timing(sname, cname, data)) oscillator_context(sname, cname, *t, timing, chain);
                take(lowering_of(sname, cname, [&] { return CTAS::lowered_clock(data, timing); }));
            } else if (controller_law(data)->contains("switchingFrequency")) {
                f = PEAS::resolve_dimensional_values(controller_law(data)->at("switchingFrequency"));
            }
        } else if (ctl.contains("manufacturerInfo")) {
            if (const auto t = oscillator_timing(sname, cname, data, false)) oscillator_context(sname, cname, *t, timing, chain);
            take(lowering_of(sname, cname, [&] { return CTAS::oscillator_clock(data, timing); }));
        }
        // A converter IC's variable-frequency timing law (ABT #3541): its steady-state frequency at the deck's voltages
        // is its clock (ruling 20). A behavioural block with no clock has none.
        const bool variable = !f && ctl.contains("manufacturerInfo") && has_part_law(data);
        if (variable) f = part_law_frequency(stageByName.at(sname)->at("circuit"), sname, cname, data, CTAS::CtasContext{});
        chain.pop_back();
        if (!f) return std::nullopt;
        return ControllerClock{*f, timing.clockPhaseDelay.value_or(0.0), !variable};   // unset: its own oscillator, t = 0
    };
    std::optional<ControllerClocks> controllerClocks;
    auto controller_clocks = [&]() -> const ControllerClocks& {
        if (controllerClocks) return *controllerClocks;
        ControllerClocks out;
        for (const auto& stage : stages) {
            if (!stage.contains("circuit") || !stage.at("circuit").is_object()) continue;
            const std::string sname = stage.at("name").get<std::string>();
            for (const auto& comp : stage.at("circuit").at("components")) {
                const json& data = comp.at("data");
                if (!data.is_object() || !data.contains("controller") || !data.at("controller").is_object()
                    || controller_lowered_from_record(data))
                    continue;
                const json& ctl = data.at("controller");
                if (!states_control_law(data) && !ctl.contains("manufacturerInfo")) continue;   // a seed: no clock
                const std::string cname = comp.at("name").get<std::string>();
                std::vector<std::string> chain;
                const std::optional<ControllerClock> f = controller_clock(sname, cname, chain);
                if (!f && ctl.contains("behavioral") && !ctl.contains("manufacturerInfo"))
                    continue;   // a behavioural block with no clock
                if (f) out.clocks[f->frequency].push_back(sname + "." + cname);
                else out.clockless.push_back(sname + "." + cname);
            }
        }
        controllerClocks = out;
        return *controllerClocks;
    };
    // The sync outputs some rendered controller takes its clock from, as {stage, component, pin}: each is the clock that
    // controller's leaf runs at, not a wire of the deck. Read from the whole design, so it does not depend on the order
    // the stages are rendered in. Computed once.
    // The deck drives none of the nets such a signal runs on (the output's and the driven pins'), so they must carry
    // nothing else: only those pins, and resistors / capacitors between these nets or from them to node 0 (a coupling
    // capacitor, a noise filter). Those parts are left out of the deck: a capacitor there would hang on a node without a
    // DC path (singular matrix). When anything else sits on the nets the output is not consumed, and the driving pin is
    // refused as PinNotExposed.
    struct SyncWiring {
        std::set<std::tuple<std::string, std::string, std::string>> outputs;
        std::map<std::pair<std::string, std::string>, std::vector<std::string>> parts;   // driven controller -> "stage.ref"
        std::set<std::pair<std::string, std::string>> leftOut;                            // (stage, ref)
    };
    std::optional<SyncWiring> syncWiring;
    auto sync_wiring = [&]() -> const SyncWiring& {
        if (syncWiring) return *syncWiring;
        SyncWiring w;
        using Pin = std::tuple<std::string, std::string, std::string>;
        std::map<Pin, std::vector<Pin>> driven;   // sync output -> the programming pins it clocks
        for (const auto& [at, d] : deckData)
            if (const auto t = oscillator_timing(at.first, at.second, *d); t && !t->syncController.empty())
                driven[{t->syncStage, t->syncController, t->syncPin}].push_back({at.first, at.second, t->pin});
        for (const auto& [out, pins] : driven) {
            std::set<Pin> signal(pins.begin(), pins.end());
            signal.insert(out);
            std::set<std::string> nets;
            for (const auto& [st, co, pin] : signal) nets.insert(deckNets.net_of(st, co, pin));
            bool closed = true;
            std::set<std::pair<std::string, std::string>> parts;
            for (const auto& n : nets)
                for (const auto& t : deckNets.terminals_on(n)) {
                    if (signal.count({t.stage, t.component, t.pin})) continue;
                    const json& d = *deckData.at({t.stage, t.component});
                    if (!d.is_object() || !(d.contains("resistor") || d.contains("capacitor"))) { closed = false; continue; }
                    for (const auto& [p, far] : deckNets.pins_of(t.stage, t.component))
                        if (far != "0" && !nets.count(far)) closed = false;
                    parts.insert({t.stage, t.component});
                }
            if (!closed) continue;
            w.outputs.insert(out);
            w.leftOut.insert(parts.begin(), parts.end());
            for (const auto& [st, co, pin] : pins)
                for (const auto& [ps, pc] : parts) w.parts[{st, co}].push_back(ps + "." + pc);
        }
        syncWiring = std::move(w);
        return *syncWiring;
    };

    // The converter's switching frequency: the stated design-wide switching frequency, else the pwm stimuli's
    // common frequency, else (no pwm stimulus at all) the one clock of the design's controllers, which CTAS
    // derives from the R_T / C_T in the circuit (TPS40200: 297.6 kHz; Alf 2026-12-08). The frequency a leakage
    // provider evaluates at (see LeakageProvider) and the one every CAS lowering request states
    // (LoweringRequests.hpp). Looked up only when a lowering needs it; never a default.
    auto deck_switching_frequency = [&]() -> std::optional<double> {
        const json& in = tasDoc.at("inputs");
        if (in.contains("designRequirements") && in.at("designRequirements").contains("switchingFrequency"))
            return PEAS::resolve_dimensional_values(in.at("designRequirements").at("switchingFrequency"));
        std::set<double> fs;
        for (const auto& st : sim.value("stimulus", json::array()))
            if (st.contains("waveform") && st.at("waveform").value("type", "") == "pwm")
                fs.insert(st.at("waveform").at("frequency").get<double>());
        if (fs.size() == 1) return *fs.begin();
        if (fs.empty()) {
            const ControllerClocks& c = controller_clocks();
            if (c.clocks.size() == 1) return c.clocks.begin()->first;
        }
        return std::nullopt;
    };
    // deck_switching_frequency, or the typed refusal saying why there is none: MissingField naming the design field
    // and every controller with no clock; AmbiguousSwitchingFrequency naming the clocked controllers when their
    // clocks differ.
    auto deck_switching_frequency_or_refuse = [&](const std::string& what) -> double {
        if (const auto f = deck_switching_frequency()) return *f;
        std::set<double> fs;
        for (const auto& st : sim.value("stimulus", json::array()))
            if (st.contains("waveform") && st.at("waveform").value("type", "") == "pwm")
                fs.insert(st.at("waveform").at("frequency").get<double>());
        const std::string field = "inputs.designRequirements.switchingFrequency";
        if (!fs.empty())
            throw AssemblerError(AssemblerErrorReason::MissingField, {field},
                                 "TasAssembler: " + what + " is lowered at the converter's switching frequency; the "
                                 "design states none and its pwm stimuli run at " + std::to_string(fs.size()) +
                                 " distinct frequencies");
        const ControllerClocks& c = controller_clocks();
        if (c.clocks.size() > 1) {
            std::vector<std::string> at;
            std::string list;
            for (const auto& [f, refs] : c.clocks)
                for (const auto& r : refs) {
                    at.push_back(r);
                    list += (list.empty() ? "" : ", ") + r + " " + std::to_string(f) + " Hz";
                }
            throw AssemblerError(AssemblerErrorReason::AmbiguousSwitchingFrequency, at,
                                 "TasAssembler: " + what + " is lowered at the converter's switching frequency; the "
                                 "design states none, drives no pwm stimulus, and its controllers' clocks differ (" +
                                 list + ")");
        }
        std::vector<std::string> fields{field};
        for (const auto& r : c.clockless) fields.push_back(r + ".manufacturerInfo.datasheetInfo.electrical.oscillator");
        throw AssemblerError(AssemblerErrorReason::MissingField, fields,
                             "TasAssembler: " + what + " is lowered at the converter's switching frequency; the "
                             "design states none (" + field + "), drives no pwm stimulus, and no controller's clock "
                             "can be derived" + (c.clockless.empty() ? std::string(" (no controller part)")
                                                                      : " (no oscillator: " + std::to_string(c.clockless.size()) +
                                                                            " controller(s))"));
    };
    // The analysis junction temperature is the caller's (AssemblyOptions::junctionTemperature, Alf 2026-12-08).
    auto lowering_conditions = [&](const std::string& ref) -> LoweringConditions {
        LoweringConditions c;
        c.junctionTemperature = junctionTemperature;
        if (const auto it = options.semiconductorStandIns.find(ref); it != options.semiconductorStandIns.end())
            c.semiconductorStandIn = it->second;
        c.deriveSwitchingFrequency = [&, ref] { return deck_switching_frequency_or_refuse("capacitor '" + ref + "'"); };
        return c;
    };
    auto leakage_frequency = [&]() -> double {
        return deck_switching_frequency_or_refuse("a common-mode choke's leakage (from the leakage provider)");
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

    // --- pwm stimuli: each states its drive (onLevel / offLevel, volts from `reference`) ---
    // The source runs from offLevel to onLevel between the gate's node and the reference node. A ground or
    // top-level node reference is emitted at deck level (the gate must then sit on a stage port); a
    // componentPin or "<stage>.<net>" reference is emitted INSIDE the stimulus's stage subcircuit, between the
    // two nets there, so neither needs a port (a P-FET's source behind a current-sense shunt).
    // A node stimulus (TAS nodeStimulus, signal "voltage", ruling 167 of ABT #3049) holds one net or component pin
    // of its stage at a constant voltage from its reference: a DC source emitted inside that stage's subcircuit
    // (on: the level; kind/refA/refB: the reference as for a pwm drive). Every other stimulus form the emitter
    // does not lower (a constant / pwmSchedule drive on a switch) is refused with UnsupportedStimulus naming
    // its waveform type: it used to be skipped silently, leaving the switch undriven.
    struct PwmDrive { double on, off; std::string kind, refA, refB; };   // refA/refB: node | component, pin
    std::vector<PwmDrive> pwmDrive;                                       // index = position in stimulus[]
    std::vector<bool> isNodeStimulus;                                     // index = position in stimulus[]
    std::set<size_t> emittedInStage;                                     // stimulus indices emitted in a subckt
    {
        const json stimuli = sim.value("stimulus", json::array());
        for (size_t i = 0; i < stimuli.size(); ++i) {
            const json& wf = stimuli.at(i).at("waveform");
            PwmDrive d{};
            const bool node = stimuli.at(i).value("signal", "") == "voltage";
            isNodeStimulus.push_back(node);
            const std::string type = wf.value("type", "");
            const std::string at = "simulation.stimulus[" + std::to_string(i) + "].waveform";
            if (node) {
                if (type != "constant")
                    throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at + ".type"},
                                         "TasAssembler: " + at + " is a '" + type + "' waveform on a node stimulus; "
                                         "the emitter lowers only a constant voltage there");
                for (const char* f : {"value", "reference"})
                    if (!wf.contains(f))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {at + "." + f},
                                             "TasAssembler: " + at + " states no " + f);
                d.on = d.off = wf.at("value").get<double>();
            } else if (type != "pwm") {
                throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at + ".type"},
                                     "TasAssembler: " + at + " is a '" + type + "' drive on a switch; the emitter "
                                     "lowers only pwm drives on a switch");
            }
            if (node) {
                const json& ref = wf.at("reference");
                d.kind = ref.value("kind", "");
                if (d.kind == "node") d.refA = ref.at("node").get<std::string>();
                else if (d.kind == "componentPin") {
                    d.refA = ref.at("component").get<std::string>();
                    d.refB = ref.at("pin").get<std::string>();
                } else if (d.kind != "ground")
                    throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at + ".reference.kind"},
                                         "TasAssembler: " + at + ".reference has kind '" + d.kind +
                                         "', which is none of ground / node / componentPin");
                // The source sits inside the stage's subcircuit, so a top-level node (an inter-stage connection or
                // external port) cannot be its reference there.
                if (d.kind == "node" && d.refA.find('.') == std::string::npos)
                    throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at + ".reference"},
                                         "TasAssembler: " + at + ".reference '" + d.refA + "' is a top-level node; "
                                         "a node stimulus is referenced to ground or to a net / pin of its own stage");
            }
            if (type == "pwm" && !node) {
                for (const char* f : {"onLevel", "offLevel", "reference"})
                    if (!wf.contains(f))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {at + "." + f},
                                             "TasAssembler: " + at + " states no " + f);
                d.on = wf.at("onLevel").get<double>();
                d.off = wf.at("offLevel").get<double>();
                if (d.on == d.off)
                    throw AssemblerError(AssemblerErrorReason::InvalidStimulus, {at + ".onLevel", at + ".offLevel"},
                                         "TasAssembler: " + at + " has onLevel == offLevel; that is not a drive");
                // TAS pwmWaveform.deadTime comes out of the commanded on-time dutyCycle / frequency; a held switch
                // (dutyCycle 0 or 1) has no turn-on edge to delay.
                {
                    const double duty = wf.at("dutyCycle").get<double>();
                    const double onTime = duty / wf.at("frequency").get<double>();
                    const double deadTime = wf.value("deadTime", 0.0);
                    if (duty > 0.0 && duty < 1.0 && deadTime >= onTime)
                        throw AssemblerError(AssemblerErrorReason::DeadTimeExceedsOnTime,
                                             {at + ".deadTime", at + ".dutyCycle"},
                                             "TasAssembler: " + at + " states a dead time of " +
                                                 std::to_string(deadTime) + " s, not shorter than its on-time "
                                                 "dutyCycle / frequency = " + std::to_string(onTime) +
                                                 " s: the switch would never turn on");
                }
                const json& ref = wf.at("reference");
                d.kind = ref.value("kind", "");
                if (d.kind == "node") d.refA = ref.at("node").get<std::string>();
                else if (d.kind == "componentPin") {
                    d.refA = ref.at("component").get<std::string>();
                    d.refB = ref.at("pin").get<std::string>();
                } else if (d.kind != "ground")
                    throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at + ".reference.kind"},
                                         "TasAssembler: " + at + ".reference has kind '" + d.kind +
                                         "', which is none of ground / node / componentPin");
            }
            pwmDrive.push_back(d);
        }
    }
    auto in_stage_reference = [&](const PwmDrive& d) {
        return d.kind == "componentPin" || (d.kind == "node" && d.refA.find('.') != std::string::npos);
    };
    // Every PULSE transition (start time within the period, and the period): used below to keep the
    // transient's stop time out of a gate edge.
    std::vector<PulseEdge> pulseEdges;
    // useIcDeck: the document states initial conditions; skipsOperatingPoint: the deck realises them with `.tran … uic`
    // (below), i.e. ngspice solves no operating point at t = 0 (AssemblyOptions::initialStateMode, ruling 165).
    const bool useIcDeck = !sim.value("initialConditions", json::array()).empty();
    const bool skipsOperatingPoint =
        useIcDeck && options.initialStateMode == InitialStateMode::SKIP_OPERATING_POINT;
    // Alf ruling 233: a soft start charged by a current source with no printed clampVoltage (CTAS SoftStartModel, ruling 225:
    // LM5117 / LM25117 7.3.6) rises without limit, so its pin has no DC operating point ("singular matrix" at the solve). A
    // deck that solves one (no initial conditions, hence no uic; or OPERATING_POINT_HELD) is refused; with uic it runs. A
    // resistive charge settles at its source and a clamped one at its clamp: both have one. pinField = "stage.ref.<pin>".
    auto refuse_clampless_soft_start = [&](const CTAS::SoftStartModel& ss, const std::string& pinField) {
        if (skipsOperatingPoint || ss.clampVoltage || ss.chargeResistance) return;
        throw AssemblerError(AssemblerErrorReason::ClamplessSoftStartNeedsInitialConditions,
                             {pinField, "simulation.initialConditions"},
                             "TasAssembler: the soft start on '" + pinField + "' charges at its printed current with no "
                             "clamp, so the pin has no DC operating point, and this deck would solve one: the document "
                             "states no simulation.initialConditions to start the transient from (uic), or "
                             "initialStateMode OPERATING_POINT_HELD solves the operating point first");
    };
    // The source card of one pwm stimulus. A statically-held switch (dutyCycle 1.0 / 0.0, e.g. an FSBB leg kept
    // ON in the buck/boost region, or a gate held OFF) is a constant DC drive: a PULSE with ton == period
    // glitches at every period boundary (fall coincident with the next rise), briefly opening the switch.
    auto pwm_card = [&](const std::string& stage, const std::string& comp, const std::string& gateNode,
                        const std::string& refNode, const json& wf, const PwmDrive& d) {
        std::ostringstream c;
        c.precision(10);
        const double fs = wf.at("frequency").get<double>();      // schema-required on a pwmWaveform
        const double duty = wf.at("dutyCycle").get<double>();    // schema-required on a pwmWaveform
        const double period = 1.0 / fs;
        // TAS pwmWaveform.deadTime: the delay before the turn-on edge (the edge into onLevel), taken out of the
        // commanded dutyCycle fraction: the edge moves later by deadTime and the on-time shortens by it. Absent
        // states none (the schema's reading, as for phase). A dead time that leaves no on-time was refused when
        // the stimuli were read (DeadTimeExceedsOnTime).
        const double deadTime = wf.value("deadTime", 0.0);
        const double ton = duty * period - deadTime;
        c << "Vstim_" << stage << "_" << comp << " " << gateNode << " " << refNode << " ";
        if (duty >= 1.0) {
            c << "DC " << d.on << "\n";
        } else if (duty <= 0.0) {
            c << "DC " << d.off << "\n";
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
            // The dead time delays the turn-on edge; the delay is taken modulo one period, into [0, period), so
            // a phase near 360 degrees plus a dead time (or a negative phase that cancels it) stays one edge per
            // period.
            double td = (phaseDeg / 360.0) * period + deadTime;
            if (deadTime > 0.0) {
                td = std::fmod(td, period);
                if (td < 0.0) td += period;
                // A phase of -deadTime/period*360 cancels the dead time (the main switch of a complementary pair,
                // whose turn-on edge sits at 0): the sum is 0 up to rounding, and a rounding just below 0 must not
                // become a full period, which would move the edge to the end of the first cycle.
                if (period - td <= 1e-9 * period) td = 0.0;
            }
            if (skipsOperatingPoint && td + ton > period) td -= period;
            c << "PULSE(" << d.off << " " << d.on << " " << td << " 1n 1n " << ton << " " << period << ")\n";
            pulseEdges.push_back({td, period});                          // edge into onLevel
            pulseEdges.push_back({td + kPulseEdgeTime + ton, period});   // edge back to offLevel
        }
        return c.str();
    };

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

        std::set<std::string> strippedNumericalAids;   // snubbers + redundant body diodes dropped for a real brick,
                                                       // and the parts of a consumed sync signal
        // Controllers that stay BOM-only in a rendered control stage while a pwm stimulus drives the gate (the
        // stage was rendered for a record-lowered shunt regulator / gate driver it also holds).
        std::set<std::string> bomOnly;
        // (component, pin) consumed as circuit context, not wired: a controller's oscillator programming pin that
        // its leaf does not expose (the R_T / C_T on it becomes the CtasContext).
        std::set<std::pair<std::string, std::string>> consumedPins;
        // (component, datasheet pin) -> the leaf port(s) it becomes (ABT #2730): a part-form controller's CS pin, its
        // ground pins and a high-side shunt's rail pin -> isenseP / isenseM; a feed-forward ramp's input pin and the
        // ground pins -> rampInP / rampInM.
        std::map<std::pair<std::string, std::string>, std::vector<std::string>> pinAlias;
        std::map<std::string, const json*> compData;
        for (const auto& comp : brick.at("components")) compData[comp.at("name").get<std::string>()] = &comp.at("data");
        for (const auto& comp : brick.at("components")) {
            const std::string cname = comp.at("name").get<std::string>();
            if (stage.value("role", "") == "control" && deckHasPwmStimulus && controller_is_bom_only(comp.at("data"))) {
                bomOnly.insert(cname);
                leftOutControllers.push_back(sname + "." + cname);
                if (report)
                    report->bomOnlyControllers.push_back(BomOnlyController{
                        sname, cname, BomOnlyReason::MissingBehavioralModel, {controller_law_path(comp.at("data"))}});
                continue;
            }
            if (stripSnubbers && is_numerical_snubber(comp.at("data"))) { strippedNumericalAids.insert(cname); continue; }
            if (isRedundantBodyDiode(cname, comp.at("data"))) { strippedNumericalAids.insert(cname); continue; }
            // A resistor / capacitor that only carries a consumed sync signal (sync_wiring).
            if (hasSyncOutput && sync_wiring().leftOut.count({sname, cname})) { strippedNumericalAids.insert(cname); continue; }
            const json& data = comp.at("data");
            const PEAS::Fidelity compFidelity = infer_fidelity(cname, data, fidelity);
            // Hoist a real magnetic's MKF subcircuit to the deck top level (once per reference); the
            // stage body (below) only emits the X instance that references it. Gated on the RESOLVED
            // per-component fidelity, not just data presence: a magnetic the user overrode to ideal
            // must not leave its (unreferenced) .subckt in the deck nor trigger the real-deck rshunt.
            if (compFidelity.origin == PEAS::Fidelity::Origin::MKF_MODEL
                && data.contains("magnetic") && data.at("magnetic").is_object()
                && data.contains("outputs")
                && data.at("outputs").is_object()
                && data.at("outputs").contains("spiceSubcircuit")) {
                deckHasRealComponent = true;   // an MKF_MODEL magnetic is a stiff real core -> needs rshunt too
                magneticSubcircuits.insert({sname, cname});
                const json& sk = data.at("outputs").at("spiceSubcircuit");
                if (seenMagRefs.insert(sk.at("reference").get<std::string>()).second) {
                    std::string text = sk.at("text").get<std::string>();
                    magSubckts << text;
                    if (text.empty() || text.back() != '\n') magSubckts << "\n";
                    magSubckts << "\n";
                }
            }
            LeafContext ctx;
            ctx.stage = sname;
            ctx.ref = cname;
            ctx.report = report;
            ctx.ambientTemperature = ambient;
            ctx.leakageOf = leakageOf;
            ctx.lowering = lowering_conditions(cname);
            if (data.contains("semiconductor")) unusedStandIns.erase(cname);
            // Oscillator programming (CTAS electrical.oscillator): the resistor / capacitor on the part's
            // programmingPin are the circuit's R_T / C_T, each valued by its own family converter. Read only for a
            // controller with a control law: one without is BOM-only or refused by CTAS, and no clock is built.
            std::optional<DerivedControllerValues> derived;
            const bool behaviouralController = states_control_law(data);
            bool partForm = false;   // CTAS part form: f_SW / R_i / ramp from the circuit
            if (behaviouralController) {
                // Also refuses an ideal block on a part (DesignValueOnPart), before anything below reads its law.
                partForm = lowering_of(sname, cname, [&] { return CTAS::uses_part_form(data); });
                derived = DerivedControllerValues{};
                derived->stage = sname;
                derived->component = cname;
            }
            if (const auto timing = oscillator_timing(sname, cname, data)) {
                if (!timing->pin.empty()) consumedPins.insert({cname, timing->pin});   // empty: fixed-only selection
                for (const std::string& p : {timing->offPin, timing->selectPin})   // resistorPair / pinSelection
                    if (!p.empty()) consumedPins.insert({cname, p});
                derived->oscillatorProgramming = timing->programming;
                derived->oscillatorSelectTie = timing->selectTie;
                std::vector<std::string> chain{sname + "." + cname};
                oscillator_context(sname, cname, *timing, ctx.ctas, chain);
                if (!timing->syncController.empty())
                    derived->synchronizedTo = ControllerSynchronization{
                        timing->syncStage, timing->syncController, timing->syncPin, *ctx.ctas.clockPhaseDelay,
                        [&] { const auto& p = sync_wiring().parts; const auto it = p.find({sname, cname});
                              return it == p.end() ? std::vector<std::string>{} : it->second; }()};
                if (timing->resistance)
                    derived->timingResistor =
                        CircuitComponentValue{timing->resistorStage, timing->resistor, *timing->resistance};
                if (timing->capacitance)
                    derived->timingCapacitor =
                        CircuitComponentValue{timing->capacitorStage, timing->capacitor, *timing->capacitance};
            }
            // A catalogue controller's datasheet pins (ABT #2730): the part form's CS / ramp pins, the internal error
            // amplifier's FB / COMP, the gate pin and the gate-drive level pins are found in the circuit.
            const bool catalogueController = behaviouralController && data.at("controller").contains("manufacturerInfo");
            const std::map<std::string, std::string> ctlPins =
                catalogueController ? deckNets.pins_of(sname, cname) : std::map<std::string, std::string>{};   // pin -> net
            // The controller's ground pins (Alf 2026-12-02): pins[] functions ground / agnd / pgnd. The amplifier and
            // reference return to agnd and the sense return is pgnd; a part with one kind of ground pin uses it for both.
            const std::vector<std::string> pinsGround = catalogueController ? controller_pins_of(data, "ground") : std::vector<std::string>{};
            const std::vector<std::string> pinsAgnd = catalogueController ? controller_pins_of(data, "agnd") : std::vector<std::string>{};
            const std::vector<std::string> pinsPgnd = catalogueController ? controller_pins_of(data, "pgnd") : std::vector<std::string>{};
            std::set<std::string> groundSet(pinsGround.begin(), pinsGround.end());
            groundSet.insert(pinsAgnd.begin(), pinsAgnd.end());
            groundSet.insert(pinsPgnd.begin(), pinsPgnd.end());
            if (catalogueController) {
                if (const auto set = options.controllers.find(sname + "." + cname); set != options.controllers.end()) {
                    ctx.ctas.driveHigh = set->second.driveHigh;
                    ctx.ctas.driveLow = set->second.driveLow;
                    ctx.ctas.vendorModelValues = set->second.vendorModelValues;
                    unusedControllerSettings.erase(set->first);
                }
                ctx.ctas.sampleTimeConstant = options.sampleTimeConstant;
                // ABT #3541: integrated-switch R_DS(on) rows are read at the operating point's ambient (Alf 2026-12-10
                // ruling 2, self-heating not modelled); the wired pins tell CTAS which bootstrap / VCC pins are used.
                ctx.ctas.junctionTemperature = ambient;
                for (const auto& [pin, net] : ctlPins) ctx.ctas.wiredPins.push_back(pin);
                for (const auto& sp : controller_pins_of(data, "syncOut"))
                    if (ctlPins.count(sp) && sync_wiring().outputs.count({sname, cname, sp})) consumedPins.insert({cname, sp});
            }
            enum class GroundRole { Analog, Power };
            // The ground pins of one role (analog: agnd, else ground, else pgnd; power: pgnd, else ground, else agnd),
            // all wired and on one net: {net, pins}.
            auto ground = [&](GroundRole role) -> std::pair<std::string, std::vector<std::string>> {
                const std::vector<std::string>& first = role == GroundRole::Analog ? pinsAgnd : pinsPgnd;
                const std::vector<std::string>& last = role == GroundRole::Analog ? pinsPgnd : pinsAgnd;
                const std::vector<std::string>& pins = !first.empty() ? first : !pinsGround.empty() ? pinsGround : last;
                if (pins.empty())
                    throw AssemblerError(AssemblerErrorReason::MissingField, {"manufacturerInfo.datasheetInfo.pins"},
                                         "TasAssembler: controller '" + cname + "' needs its ground pin, and its "
                                         "record lists no pins[] with function ground / agnd / pgnd");
                std::vector<std::string> wired;
                std::set<std::string> nets;
                for (const auto& g : pins) {
                    auto it = ctlPins.find(g);
                    if (it == ctlPins.end()) continue;
                    wired.push_back(g);
                    nets.insert(it->second);
                }
                if (wired.empty()) {
                    std::vector<std::string> f;
                    for (const auto& g : pins) f.push_back(cname + "." + g);
                    throw AssemblerError(AssemblerErrorReason::MissingField, f,
                                         "TasAssembler: no ground pin of controller '" + cname + "' is wired");
                }
                if (nets.size() > 1) {
                    std::vector<std::string> f;
                    for (const auto& g : wired) f.push_back(cname + "." + g);
                    throw AssemblerError(AssemblerErrorReason::ControllerGroundAmbiguous, f,
                                         "TasAssembler: the ground pins of controller '" + cname + "' sit on " +
                                         std::to_string(nets.size()) + " different nets");
                }
                return {*nets.begin(), wired};
            };
            auto no_direct_port = [&](const char* port) {
                if (!netOf(cname, port).empty())
                    throw AssemblerError(AssemblerErrorReason::ConflictingPinWiring, {cname + "." + port},
                                         "TasAssembler: controller '" + cname + "' is wired by its datasheet pins, and "
                                         "its brick also wires the leaf port '" + port + "'");
            };
            // A voltage the leaf reads between one of the part's pins and its analog ground.
            auto wire_to_analog_ground = [&](const std::string& pin, const char* plus, const char* minus) {
                no_direct_port(plus);
                no_direct_port(minus);
                const auto gnd = ground(GroundRole::Analog);
                pinAlias[{cname, pin}].push_back(plus);
                for (const auto& gp : gnd.second) pinAlias[{cname, gp}].push_back(minus);
            };
            // The two-terminal passives of one family on a pin's net (the controller itself excluded).
            auto passives_on = [&](const std::string& net, const char* family) {
                std::vector<DeckNets::Terminal> out;
                for (const auto& t : deckNets.terminals_on(net)) {
                    if (t.stage == sname && t.component == cname) continue;
                    const json& d = *deckData.at({t.stage, t.component});
                    if (d.is_object() && d.contains(family)) out.push_back(t);
                }
                return out;
            };
            // The one resistor from a programming pin to the analog ground.
            auto resistor_to_ground = [&](const std::string& pin, const std::string& agndNet) -> CircuitComponentValue {
                std::vector<DeckNets::Terminal> straps;
                for (const auto& t : passives_on(ctlPins.at(pin), "resistor"))
                    for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component))
                        if (rp != t.pin && (rn == agndNet || rn == "0")) straps.push_back(t);
                if (straps.size() > 1)
                    throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + pin},
                                         "TasAssembler: several resistors strap the pin '" + pin + "' of controller '" + cname +
                                         "' to its analog ground");
                if (straps.empty())
                    throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, {cname + "." + pin},
                                         "TasAssembler: no resistor straps the pin '" + pin + "' of controller '" + cname +
                                         "' to its analog ground");
                const DeckNets::Terminal& t = straps.front();
                const std::optional<double> v = lowering_of(t.stage, t.component, [&] {
                    return passive_value(t.component, *deckData.at({t.stage, t.component}), "resistor"); });
                if (!v)
                    throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                         "TasAssembler: resistor '" + t.component + "' has no single resistance");
                return CircuitComponentValue{t.stage, t.component, *v};
            };
            // Four-switch buck-boost (CTAS fourSwitchBuckBoost, ABT #3543): every pin the leaf reads is aliased onto its
            // port, and the design values CTAS needs are found on the strap / timing pins.
            const bool fourSwitch = catalogueController && CTAS::is_four_switch_buck_boost(data);
            std::vector<std::string> fourSwitchGateNets;   // its four gate outputs' nets (the amplifier check below)
            if (fourSwitch) {
                const CTAS::FourSwitchBuckBoostPins fp = CTAS::four_switch_buck_boost_pins(data);
                const std::string el = "manufacturerInfo.datasheetInfo.electrical.";
                // EN/UVLO: the four-switch leaf has no enable input (CTAS enableInput covers the one-gate and gate-pair
                // leaves), so a wired enable pin is refused rather than ignored.
                for (const auto& p : controller_pins_of(data, "enable"))
                    if (ctlPins.count(p))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {sname + "." + cname + "." + p, el + "enable"},
                                             "TasAssembler: controller '" + cname + "' wires its enable pin '" + p +
                                             "', and the four-switch leaf does not model the enable threshold");
                for (const auto& [pin, port] : fp.pinPorts) {
                    if (!ctlPins.count(pin))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                             "TasAssembler: the four-switch buck-boost '" + cname + "' reads its pin '" +
                                             pin + "', which is not wired");
                    no_direct_port(port.c_str());
                    pinAlias[{cname, pin}].push_back(port);
                }
                for (const char* p : {"gBuckH", "gBuckL", "gBoostH", "gBoostL"}) {
                    for (const auto& [pin, port] : fp.pinPorts)
                        if (port == p) fourSwitchGateNets.push_back(ctlPins.at(pin));
                }
                // Its leaf always charges the soft-start pin (CTAS four_switch_buck_boost: Iss on port ss).
                if (const auto ss = lowering_of(sname, cname, [&] { return CTAS::soft_start(data); }))
                    refuse_clampless_soft_start(*ss, sname + "." + cname + "." + ss->pin);
                const std::string agndNet = ground(GroundRole::Analog).first;
                std::string vccNet;
                for (const auto& [pin, port] : fp.pinPorts) if (port == "vcc") vccNet = ctlPins.at(pin);
                auto single_capacitor = [&](const std::string& pin) -> std::optional<CircuitComponentValue> {
                    const std::vector<DeckNets::Terminal> caps = passives_on(ctlPins.at(pin), "capacitor");
                    if (caps.empty()) return std::nullopt;
                    if (caps.size() > 1)
                        throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, {cname + "." + pin},
                                             "TasAssembler: several capacitors sit on pin '" + pin + "' of controller '" +
                                             cname + "'");
                    const std::optional<double> c = passive_value(caps.front().component,
                                                                  *deckData.at({caps.front().stage, caps.front().component}),
                                                                  "capacitor");
                    if (!c)
                        throw AssemblerError(AssemblerErrorReason::MissingField,
                                             {caps.front().stage + "." + caps.front().component + ".capacitance"},
                                             "TasAssembler: capacitor '" + caps.front().component + "' has no capacitance");
                    return CircuitComponentValue{caps.front().stage, caps.front().component, *c};
                };
                // C_SLOPE: the single capacitor on the slope pin (the pin is also aliased: the leaf drives it).
                if (const auto c = single_capacitor(fp.slopePin)) {
                    ctx.ctas.slopeCapacitance = c->value;
                    derived->slopeCapacitor = c;
                }
                // MODE: tied to the analog ground or the bias output, or strapped by one resistor to the analog ground.
                if (ctlPins.count(fp.modePin)) {
                    const std::string mnet = ctlPins.at(fp.modePin);
                    if (mnet == agndNet || mnet == "0") {
                        ctx.ctas.modeStrapTie = CTAS::CtasContext::StrapTie::AnalogGround;
                        derived->modeStrapTie = "analogGround";
                    } else if (mnet == vccNet) {
                        ctx.ctas.modeStrapTie = CTAS::CtasContext::StrapTie::BiasSupply;
                        derived->modeStrapTie = "biasSupply";
                    } else {
                        derived->modeStrapResistor = resistor_to_ground(fp.modePin, agndNet);
                        ctx.ctas.modeStrapResistance = derived->modeStrapResistor->value;
                    }
                    consumedPins.insert({cname, fp.modePin});
                    const CTAS::ModeStrapSelection sel = CTAS::mode_strap_selection(data, ctx.ctas);
                    derived->modeStrapVoltage = sel.voltage;
                    derived->modeLightLoad = sel.lightLoad == CTAS::ModeStrapSelection::LightLoad::Ccm ? "ccm" : "diodeEmulation";
                    switch (sel.overload) {
                    case CTAS::ModeStrapSelection::Overload::Hiccup: derived->modeOverload = "hiccup"; break;
                    case CTAS::ModeStrapSelection::Overload::CycleByCycle: derived->modeOverload = "cycleByCycle"; break;
                    case CTAS::ModeStrapSelection::Overload::Ambiguous: derived->modeOverload = "ambiguous"; break;
                    }
                }
                // DITH: tied to the analog ground (dither off), or a capacitor the leaf drives (aliased to dith).
                if (fp.ditherPin && ctlPins.count(*fp.ditherPin)) {
                    const std::string dnet = ctlPins.at(*fp.ditherPin);
                    if (dnet == agndNet || dnet == "0") {
                        ctx.ctas.ditherDisabled = true;
                        derived->ditherDisabled = true;
                        consumedPins.insert({cname, *fp.ditherPin});
                    } else if (const auto c = single_capacitor(*fp.ditherPin)) {
                        ctx.ctas.ditherCapacitance = c->value;
                        derived->ditherCapacitor = c;
                        no_direct_port("dith");
                        pinAlias[{cname, *fp.ditherPin}].push_back("dith");
                    }
                }
                // PGOOD (open drain, not modelled): consumed only while nothing but pull-up resistors reads it.
                for (const auto& p : controller_pins_of(data, "powerGood")) {
                    if (!ctlPins.count(p)) continue;
                    for (const auto& t : deckNets.terminals_on(ctlPins.at(p))) {
                        if (t.stage == sname && t.component == cname) continue;
                        const json& d = *deckData.at({t.stage, t.component});
                        if (!d.is_object() || !d.contains("resistor"))
                            throw AssemblerError(AssemblerErrorReason::PowerGoodNetLoaded, {sname + "." + cname + "." + p},
                                                 "TasAssembler: the power-good pin '" + p + "' of controller '" + cname +
                                                 "' drives '" + t.stage + "." + t.component + "', and the flag is not modelled");
                    }
                    consumedPins.insert({cname, p});
                }
                // The operating point must lie outside the unprinted transition region (single output only).
                const json& in = tasDoc.at("inputs");
                const json& dr = in.at("designRequirements");
                if (dr.at("outputs").size() != 1)
                    throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.outputs"},
                                         "TasAssembler: a four-switch buck-boost converter is lowered for one output only");
                double vout = PEAS::resolve_dimensional_values(dr.at("outputs").at(0).at("voltage"));
                if (in.contains("operatingPoints") && !in.at("operatingPoints").empty()) {
                    const json& oo = in.at("operatingPoints").at(0).at("outputs").at(0);
                    if (oo.contains("voltage")) vout = oo.at("voltage").get<double>();
                }
                CTAS::check_four_switch_operating_point(data, ctx.ctas, op_input_voltage(in), vout);
            }
            // Part form (CTAS c633e52 / c9bf2fb): the pins the leaf reads are found in the circuit (ABT #2730).
            std::optional<bool> shuntOnLowSide;   // set with derived->shuntPlacement
            if (partForm && !fourSwitch) {
                const json& beh = *controller_law(data);
                auto resistor_value = [&](const std::string& st, const std::string& ref) -> double {
                    const json& d = *deckData.at({st, ref});
                    const std::optional<double> v = lowering_of(st, ref, [&] { return passive_value(ref, d, "resistor"); });
                    if (!v)
                        throw AssemblerError(AssemblerErrorReason::MissingField, {st + "." + ref + ".resistance"},
                                             "TasAssembler: resistor '" + st + "." + ref + "' has no single resistance");
                    return *v;
                };
                // ABT #3049: a part with a sense PAIR (its record gives another wired pin the function currentSenseNegative)
                // senses the shunt between the two pins, wherever the shunt's current goes next (LM5122: input rail ->
                // shunt -> inductor). The single-ended search below wants the shunt on the switch's own net.
                std::vector<std::string> senseReturns;
                if (CTAS::uses_current_sense(data))
                    for (const auto& p : controller_pins_of(data, "currentSenseNegative"))
                        if (ctlPins.count(p) && p != beh.at("currentSense").value("pin", "")) senseReturns.push_back(p);
                if (senseReturns.size() == 1) {
                    const std::string csPin = beh.at("currentSense").value("pin", ""), csReturn = senseReturns.front();
                    if (!ctlPins.count(csPin))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + csPin},
                                             "TasAssembler: the current-sense pin '" + csPin + "' of controller '" +
                                             cname + "' is not wired");
                    no_direct_port("isenseP");
                    no_direct_port("isenseM");
                    std::optional<std::string> gndNet;
                    if (!groundSet.empty()) gndNet = ground(GroundRole::Power).first;
                    const std::vector<DifferentialShunt> found = differential_shunts(
                        deckNets, ctlPins.at(csPin), ctlPins.at(csReturn), gndNet,
                        [&](const DeckNets::Terminal& t) -> const json& { return *deckData.at({t.stage, t.component}); },
                        [&](const DeckNets::Terminal& t) {
                            return lowering_of(t.stage, t.component, [&] {
                                return is_switch_current_terminal(*deckData.at({t.stage, t.component}), t.pin); });
                        });
                    if (found.size() != 1)
                        throw AssemblerError(found.empty() ? AssemblerErrorReason::CurrentSenseShuntNotFound
                                                           : AssemblerErrorReason::CurrentSenseShuntAmbiguous,
                                             {cname + "." + csPin, cname + "." + csReturn},
                                             "TasAssembler: the current-sense pair '" + csPin + "' / '" + csReturn +
                                             "' of controller '" + cname + "' senses " + std::to_string(found.size()) +
                                             " shunts between a power-stage input (or its ground) and a winding or switch");
                    const DifferentialShunt& ds = found.front();
                    double g = 0.0;
                    for (const auto& t : ds.shunts) {
                        const double r = resistor_value(t.stage, t.component);
                        if (!(r > 0.0))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                                 "TasAssembler: shunt '" + t.stage + "." + t.component + "' is not > 0 ohm");
                        derived->shunts.push_back(CircuitComponentValue{t.stage, t.component, r});
                        g += 1.0 / r;
                    }
                    ctx.ctas.currentSenseResistance = 1.0 / g;   // parallel shunts combine
                    derived->shuntResistance = ctx.ctas.currentSenseResistance;
                    for (const auto& t : ds.filter)
                        derived->senseFilterResistors.push_back(
                            CircuitComponentValue{t.stage, t.component, resistor_value(t.stage, t.component)});
                    derived->currentSensePin = csPin;
                    derived->shuntReferencePin = csReturn;
                    derived->shuntPlacement = ds.lowSide ? "lowSide" : "highSide";
                    shuntOnLowSide = ds.lowSide;
                    const json& cs = beh.at("currentSense");
                    if (cs.contains("internalGain") && cs.at("internalGain").is_number())
                        derived->internalGain = cs.at("internalGain").get<double>();
                    pinAlias[{cname, csPin}].push_back("isenseP");
                    pinAlias[{cname, csReturn}].push_back("isenseM");
                } else if (CTAS::uses_current_sense(data)) {   // the external shunt form (ABT #3541: not the internal sense)
                    const json& cs = beh.at("currentSense");
                    if (!cs.is_object() || !cs.contains("pin") || !cs.at("pin").is_string())
                        throw AssemblerError(AssemblerErrorReason::MissingField, {"manufacturerInfo.datasheetInfo.controlLaw.currentSense.pin"},
                                             "TasAssembler: controller '" + cname + "' states no currentSense pin");
                    const std::string csPin = cs.at("pin").get<std::string>();
                    auto csIt = ctlPins.find(csPin);
                    if (csIt == ctlPins.end())
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + csPin},
                                             "TasAssembler: the current-sense pin '" + csPin + "' of controller '" +
                                             cname + "' is not wired");
                    no_direct_port("isenseP");
                    no_direct_port("isenseM");
                    // The sense return: the power ground (pgnd first).
                    std::optional<std::pair<std::string, std::vector<std::string>>> gnd;
                    if (!groundSet.empty()) gnd = ground(GroundRole::Power);
                    // Every other wired controller pin, by net: the far side of a shunt must be one of them (the
                    // ground, or the rail a high-side shunt is sensed against).
                    std::map<std::string, std::vector<std::string>> refPinsOnNet;
                    for (const auto& [pin, net] : ctlPins)
                        if (pin != csPin) refPinsOnNet[net].push_back(pin);
                    auto is_switch_net = [&](const std::string& net) {
                        for (const auto& t : deckNets.terminals_on(net)) {
                            const json& d = *deckData.at({t.stage, t.component});
                            if (d.is_string())
                                throw AssemblerError(AssemblerErrorReason::CatalogueDirectoryRequired, {},
                                                     "TasAssembler: component '" + t.stage + "." + t.component +
                                                     "' names a catalogue part by URI; pass the catalogue directory");
                            if (lowering_of(t.stage, t.component, [&] { return is_switch_current_terminal(d, t.pin); }))
                                return true;
                        }
                        return false;
                    };
                    struct Hop { std::string stage, ref, from; };
                    std::map<std::string, Hop> parent;            // net -> the filter resistor that reached it
                    std::set<std::string> visited{csIt->second};
                    std::vector<std::string> queue{csIt->second};
                    struct Candidate { std::string stage, ref, switchNet, farNet; };
                    std::vector<Candidate> found;
                    for (size_t qi = 0; qi < queue.size(); ++qi) {
                        const std::string net = queue[qi];
                        const bool sw = is_switch_net(net);
                        for (const auto& t : deckNets.terminals_on(net)) {
                            if (t.stage == sname && t.component == cname) continue;
                            const json& d = *deckData.at({t.stage, t.component});
                            if (!d.is_object() || !d.contains("resistor")) continue;
                            std::string other;
                            for (const auto& [pin, pn] : deckNets.pins_of(t.stage, t.component))
                                if (pin != t.pin) other = pn;
                            if (other.empty() || other == net) continue;
                            const bool farIsRef = refPinsOnNet.count(other) || (gnd && other == gnd->first);
                            if (sw) {   // a resistor from the switch-current net to a controller reference is a shunt
                                if (farIsRef) found.push_back(Candidate{t.stage, t.component, net, other});
                                continue;
                            }
                            // A filter node: follow series resistors, never into a reference net or node 0.
                            if (farIsRef || other == "0" || visited.count(other)) continue;
                            visited.insert(other);
                            parent[other] = Hop{t.stage, t.component, net};
                            queue.push_back(other);
                        }
                    }
                    if (found.empty())
                        throw AssemblerError(AssemblerErrorReason::CurrentSenseShuntNotFound, {cname + "." + csPin},
                                             "TasAssembler: the current-sense pin '" + csPin + "' of controller '" +
                                             cname + "' reaches no shunt from a switch-current net to the controller's "
                                             "ground or to a rail on another of its pins");
                    for (const auto& c : found)
                        if (c.switchNet != found.front().switchNet || c.farNet != found.front().farNet)
                            throw AssemblerError(AssemblerErrorReason::CurrentSenseShuntAmbiguous, {cname + "." + csPin},
                                                 "TasAssembler: the current-sense pin '" + csPin + "' of controller '" +
                                                 cname + "' reaches shunts on different nets");
                    const std::string farNet = found.front().farNet;
                    // Low side when the far net is the controller's sense return; otherwise a rail on another
                    // controller pin, which is a high-side shunt only when the record says that pin is not a ground.
                    const bool lowSide = gnd && farNet == gnd->first;
                    if (!lowSide && groundSet.empty())
                        throw AssemblerError(AssemblerErrorReason::MissingField, {"manufacturerInfo.datasheetInfo.pins"},
                                             "TasAssembler: the shunt of controller '" + cname + "' ends on its pin(s) " +
                                             refPinsOnNet[farNet].front() + ", and without the record's pins[] it "
                                             "cannot tell a ground (low-side) from a rail (high-side)");
                    double g = 0.0;
                    for (const auto& c : found) {
                        const double r = resistor_value(c.stage, c.ref);
                        if (!(r > 0.0))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {c.stage + "." + c.ref + ".resistance"},
                                                 "TasAssembler: shunt '" + c.stage + "." + c.ref + "' is not > 0 ohm");
                        derived->shunts.push_back(CircuitComponentValue{c.stage, c.ref, r});
                        g += 1.0 / r;
                    }
                    ctx.ctas.currentSenseResistance = 1.0 / g;   // parallel shunts combine
                    derived->shuntResistance = ctx.ctas.currentSenseResistance;
                    for (std::string n = found.front().switchNet; parent.count(n); n = parent.at(n).from)
                        derived->senseFilterResistors.push_back(CircuitComponentValue{
                            parent.at(n).stage, parent.at(n).ref, resistor_value(parent.at(n).stage, parent.at(n).ref)});
                    derived->currentSensePin = csPin;
                    derived->internalGain = cs.value("internalGain", json()).is_number()
                                                ? std::optional<double>(cs.at("internalGain").get<double>()) : std::nullopt;
                    derived->shuntPlacement = lowSide ? "lowSide" : "highSide";
                    shuntOnLowSide = lowSide;
                    if (lowSide) {
                        derived->shuntReferencePin = gnd->second.front();
                        pinAlias[{cname, csPin}].push_back("isenseP");
                        for (const auto& gp : gnd->second) pinAlias[{cname, gp}].push_back("isenseM");
                    } else {
                        for (const auto& rp : refPinsOnNet.at(farNet))
                            if (groundSet.count(rp))
                                throw AssemblerError(AssemblerErrorReason::CurrentSenseShuntAmbiguous, {cname + "." + rp},
                                                     "TasAssembler: the shunt of controller '" + cname + "' ends on a "
                                                     "net holding both a ground pin and a rail pin");
                        // High side only onto the converter's input rail (Alf 2026-12-02): the far side must be a
                        // power-stage input port; any other rail is refused.
                        if (!deckNets.is_power_input(farNet))
                            throw AssemblerError(AssemblerErrorReason::CurrentSenseShuntNotOnPowerInput,
                                                 {sname + "." + cname + "." + csPin,
                                                  found.front().stage + "." + found.front().ref},
                                                 "TasAssembler: the shunt '" + found.front().stage + "." +
                                                 found.front().ref + "' sensed by pin '" + csPin + "' of controller '" +
                                                 cname + "' ends neither on the controller's ground nor on a "
                                                 "power-stage input port");
                        derived->shuntReferencePin = refPinsOnNet.at(farNet).front();
                        // High side: the current flows rail -> shunt -> switch, so V(rail, CS) = R_shunt * I.
                        for (const auto& rp : refPinsOnNet.at(farNet)) pinAlias[{cname, rp}].push_back("isenseP");
                        pinAlias[{cname, csPin}].push_back("isenseM");
                    }
                }
                if (const std::optional<CTAS::RampSetting> ramp =
                        lowering_of(sname, cname, [&] { return CTAS::ramp_setting(data); })) {
                    derived->rampKind = ramp->kind == CTAS::RampSetting::Kind::Fixed ? "fixed"
                                      : ramp->kind == CTAS::RampSetting::Kind::RampPin ? "rampPin" : "inputFeedForward";
                    if (ramp->kind == CTAS::RampSetting::Kind::Fixed) derived->rampAmplitude = ramp->amplitude;
                    else if (ramp->kind == CTAS::RampSetting::Kind::RampPin) {
                        // The design's own ramp network on the RAMP pin (LM25037): the leaf compares V(pin, AGND) with
                        // COMP and discharges the pin in the clock's off time.
                        if (!ctlPins.count(ramp->pin))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + ramp->pin},
                                                 "TasAssembler: the ramp pin '" + ramp->pin + "' of controller '" +
                                                 cname + "' is not wired");
                        wire_to_analog_ground(ramp->pin, "rampP", "rampM");
                    } else {
                        derived->rampFractionOfInput = ramp->fractionOfInput;
                        derived->rampInputPin = ramp->inputPin;
                        if (!ctlPins.count(ramp->inputPin))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + ramp->inputPin},
                                                 "TasAssembler: the ramp input pin '" + ramp->inputPin + "' of controller '" +
                                                 cname + "' is not wired");
                        wire_to_analog_ground(ramp->inputPin, "rampInP", "rampInM");
                    }
                }
                // Emulated current (LM5117): the design's ramp capacitor sits on this pin, against the analog ground.
                if (const std::optional<std::string> rp =
                        lowering_of(sname, cname, [&] { return CTAS::emulated_current_ramp_pin(data); })) {
                    if (!ctlPins.count(*rp))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + *rp},
                                             "TasAssembler: the current-ramp pin '" + *rp + "' of controller '" + cname +
                                             "' is not wired");
                    wire_to_analog_ground(*rp, "rampP", "rampM");
                    derived->emulatedRampPin = *rp;
                }
                // The slope ramp of a peak-current part (electrical.slopeCompensation.ramp).
                if ((derived->slopeRamp = lowering_of(sname, cname, [&] { return CTAS::slope_ramp(data); }))) {
                    const CTAS::SlopeRamp& sr = *derived->slopeRamp;
                    if (sr.kind == CTAS::SlopeRamp::Kind::PerCycleFromPin
                        || sr.kind == CTAS::SlopeRamp::Kind::ProgrammedByResistor
                        || sr.kind == CTAS::SlopeRamp::Kind::CurrentRampByResistor
                        || sr.kind == CTAS::SlopeRamp::Kind::PinCurrentPerCycle) {
                        if (!ctlPins.count(sr.pin))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + sr.pin},
                                                 "TasAssembler: the slope-ramp pin '" + sr.pin + "' of controller '" + cname +
                                                 "' is not wired");
                    }
                    if (sr.kind == CTAS::SlopeRamp::Kind::PerCycleFromPin) wire_to_analog_ground(sr.pin, "rampInP", "rampInM");
                    // PinCurrentPerCycle (Alf ruling 235, LM5045 SLOPE): the ramp current flows out of the pin into the
                    // design's own network, which the leaf sees between the pin and the analog ground; no resistor is read.
                    if (sr.kind == CTAS::SlopeRamp::Kind::PinCurrentPerCycle)
                        wire_to_analog_ground(sr.pin, "slopeCurrentP", "slopeCurrentM");
                    // ProgrammedByResistor sets a voltage rate, CurrentRampByResistor (Alf ruling 230, UCC2897A RSLOPE) the
                    // current out of the current-sense pin: both read the one resistor from the pin to the analog ground.
                    if (sr.kind == CTAS::SlopeRamp::Kind::ProgrammedByResistor
                        || sr.kind == CTAS::SlopeRamp::Kind::CurrentRampByResistor) {
                        derived->slopeResistor = resistor_to_ground(sr.pin, ground(GroundRole::Analog).first);
                        ctx.ctas.slopeResistance = derived->slopeResistor->value;
                        consumedPins.insert({cname, sr.pin});
                    }
                }
            }
            // A converter IC (ABT #3541, CTAS 83ccfde): its switch pins and law pins become the leaf's sw<i>D / sw<i>S /
            // tonIn / tonOut / offIn / offOut (one pin may carry several ports: SW = sw0S and sw1D); the timing law's
            // resistor, the mode-select level and a thermal pad on the ground are consumed as circuit context.
            if (catalogueController) {
                for (const auto& [pin, port] : CTAS::integrated_pin_ports(data)) {
                    if (!ctlPins.count(pin))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                             "TasAssembler: pin '" + pin + "' of controller '" + cname + "' (leaf port " +
                                             port + ") is not wired");
                    no_direct_port(port.c_str());
                    pinAlias[{cname, pin}].push_back(port);
                }
                if (const auto lt = law_timing(brick, cname, data)) {
                    consumedPins.insert({cname, lt->pin});
                    ctx.ctas.lawProgrammingResistance = lt->resistance;
                }
                // An on-time law whose V_OUT is outputVoltageFrom 'regulationSetpoint' (ruling 216, TPS62821: no
                // output-sense pin): the output the circuit regulates, V_REF x the feedback divider, read from the real
                // circuit (CtasContext::regulatedOutputVoltage). RegulatedOutputVoltageUnknown when it cannot be read.
                if (const json* law = controller_law(data); law && law->contains("onTimeLaw")
                                                             && law->at("onTimeLaw").contains("outputVoltageFrom"))
                    derived->regulatedOutputVoltage = ctx.ctas.regulatedOutputVoltage = regulation_setpoint(sname, cname, data);
                const json& di = data.at("controller").at("manufacturerInfo").at("datasheetInfo");
                // electrical.modePin, the logic form (the strapped form states the pin's sourceCurrent: four-switch, above).
                if (di.contains("electrical") && di.at("electrical").contains("modePin")
                    && !di.at("electrical").at("modePin").contains("sourceCurrent")) {
                    const json& ms = di.at("electrical").at("modePin");
                    const std::string mp = ms.at("pin").get<std::string>();
                    // The level the circuit puts on the pin (ruling 216, CtasContext::modePinLevel): Low / High from its
                    // tie (directly or through 0 ohm straps) to the controller's ground or its vin / vcc; Open when the
                    // pin is not wired or nothing else sits on its net. CTAS reads it where a level selects the light-load
                    // mode or the ripple source (controlLaw.rippleSource 'selectedByModePin').
                    const auto mit = ctlPins.find(mp);
                    bool open = mit == ctlPins.end();
                    if (!open && mit->second != "0") {
                        open = true;
                        for (const auto& t : deckNets.terminals_on(mit->second))
                            if (!(t.stage == sname && t.component == cname && t.pin == mp)) open = false;
                    }
                    CTAS::CtasContext::ModePinLevel pinLevel = CTAS::CtasContext::ModePinLevel::Open;
                    if (!open) {
                        std::set<std::string> groundNets{"0"}, supplyNets;
                        for (const auto& g : groundSet) if (ctlPins.count(g)) groundNets.insert(ctlPins.at(g));
                        for (const char* fn : {"vin", "vcc"})
                            for (const auto& hp : controller_pins_of(data, fn)) if (ctlPins.count(hp)) supplyNets.insert(ctlPins.at(hp));
                        // The pin's net and every net a 0 ohm strap joins to it, as far as the first ground or supply.
                        bool low = false, high = false;
                        std::set<std::string> seen{mit->second};
                        std::vector<std::string> queue{mit->second};
                        for (size_t qi = 0; qi < queue.size(); ++qi) {
                            const std::string net = queue[qi];
                            if (groundNets.count(net)) low = true;
                            if (supplyNets.count(net)) high = true;
                            if (groundNets.count(net) || supplyNets.count(net)) continue;
                            for (const auto& t : deckNets.terminals_on(net)) {
                                const json& d = *deckData.at({t.stage, t.component});
                                if (!d.is_object() || !d.contains("resistor")) continue;
                                const std::optional<double> r = lowering_of(t.stage, t.component, [&] {
                                    return passive_value(t.component, d, "resistor"); });
                                if (!r)
                                    throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                                         "TasAssembler: resistor '" + t.stage + "." + t.component + "' on the mode-select "
                                                         "pin of controller '" + cname + "' has no single resistance");
                                if (*r != 0.0) continue;
                                for (const auto& [pin, pn] : deckNets.pins_of(t.stage, t.component))
                                    if (seen.insert(pn).second) queue.push_back(pn);
                            }
                        }
                        if (low == high)
                            throw AssemblerError(AssemblerErrorReason::ModeSelectLevelUnknown, {sname + "." + cname + "." + mp},
                                                 "TasAssembler: the mode-select pin '" + mp + "' of controller '" + cname +
                                                 "' sits on a net that is " + (low ? "both a ground and a supply" :
                                                 "neither its ground nor a vin / vcc pin") + ", so its level cannot be told");
                        pinLevel = low ? CTAS::CtasContext::ModePinLevel::Low : CTAS::CtasContext::ModePinLevel::High;
                    }
                    ctx.ctas.modePinLevel = pinLevel;
                    derived->modePinLevel = pinLevel;
                    // The light-load mode of that level, which the zero-cross wiring below reads: a tied pin's level, an
                    // open pin's modePin.openLevel when the sheet prints it. An open pin on a sheet that prints none
                    // leaves it to CTAS, which refuses it (MissingDatasheetField modePin.openLevel) where the level is
                    // read. CTAS also checks that the light-load mode and modePinLevel name the same level.
                    std::string logic;
                    if (pinLevel == CTAS::CtasContext::ModePinLevel::Low) logic = "low";
                    else if (pinLevel == CTAS::CtasContext::ModePinLevel::High) logic = "high";
                    else if (ms.contains("openLevel") && ms.at("openLevel").is_string()) logic = ms.at("openLevel").get<std::string>();
                    if (!logic.empty()) {
                        for (const auto& level : ms.at("levels")) {
                            if (level.value("logicLevel", "") != logic || !level.contains("lightLoad")) continue;
                            const std::string mode = level.at("lightLoad").get<std::string>();
                            if (mode == "autoLightLoad") ctx.ctas.lightLoadMode = CTAS::CtasContext::LightLoadMode::AutoLightLoad;
                            else if (mode == "forcedPwm") ctx.ctas.lightLoadMode = CTAS::CtasContext::LightLoadMode::ForcedPwm;
                        }
                        if (!ctx.ctas.lightLoadMode)
                            throw AssemblerError(AssemblerErrorReason::MissingField,
                                                 {"manufacturerInfo.datasheetInfo.electrical.modePin.levels"},
                                                 "TasAssembler: the record of controller '" + cname + "' states no light-load "
                                                 "mode for the " + logic + " level of its mode pin '" + mp + "'");
                    }
                    consumedPins.insert({cname, mp});
                }
                // electrical.configurationPins (Alf ruling 218): the strap on each pin is circuit context, not a port.
                derived->configurationStraps = configuration_straps(sname, cname, data);
                ctx.ctas.configurationStraps = straps_context(derived->configurationStraps);
                for (const auto& r : derived->configurationStraps)
                    if (ctlPins.count(r.pin)) consumedPins.insert({cname, r.pin});
                for (const auto& tp : controller_pins_of(data, "thermalPad")) {
                    const auto tit = ctlPins.find(tp);
                    if (tit == ctlPins.end()) continue;
                    bool onGround = tit->second == "0";
                    for (const auto& g : groundSet)
                        if (ctlPins.count(g) && ctlPins.at(g) == tit->second) onGround = true;
                    if (onGround) consumedPins.insert({cname, tp});   // electrically the ground: nothing to model
                }
            }
            // The gate output pin (pins[] function "gate") of a scheme with one gate output -> the leaf's "gate" port.
            std::vector<std::string> gateNets;   // the deck nets the controller's gate output drives
            gateNets.insert(gateNets.end(), fourSwitchGateNets.begin(), fourSwitchGateNets.end());
            if (catalogueController && !fourSwitch) {
                static const std::set<std::string> singleGate{"voltageModePWM", "peakCurrentMode", "constantOnTime",
                                                              "pfcAverageCurrentMode", "quasiResonant"};
                const json& beh = *controller_law(data);
                const std::optional<CTAS::GateDriveLevels> levels =
                    lowering_of(sname, cname, [&] { return CTAS::gate_drive_levels(data); });
                // With gateDrive.outputLevels the output pin(s) are the entry's (CTAS fd30421; CTAS checks they are
                // gate pins): single pin / split sourcePin -> gate, split sinkPin -> gateSink. Otherwise every gate pin.
                std::vector<std::string> wiredGatePins;
                if (levels) {
                    const std::string outPin = levels->output.kind == CTAS::GateDriveLevels::Output::Kind::Split
                                                   ? levels->output.sourcePin : levels->output.pin;
                    if (ctlPins.count(outPin)) wiredGatePins.push_back(outPin);
                } else {
                    // Both single-output gate-drive roles (Alf ruling 206, CTAS validate.py GATE_DRIVE_ROLES: LM5026 /
                    // LM25037 / UCC28C45 list theirs as pwmOutput). gateHighSide / gateLowSide / syncRectifierGate are
                    // one output of a pair, which only gateDrive.outputLevels (synchronous_gate_drive) assigns.
                    for (const char* fn : {"gate", "pwmOutput"})
                        for (const auto& p : controller_pins_of(data, fn)) if (ctlPins.count(p)) wiredGatePins.push_back(p);
                }
                // DRAFT outputArrangement (ruling 205 item 4 of ABT #3049): an alternating pair has no single "gate"; its
                // outputs are the leaf's gateA / gateB (levels is its first entry, named for gateA), wired below.
                const std::optional<CTAS::AlternatingGateDrive> alternating =
                    lowering_of(sname, cname, [&] { return CTAS::alternating_gate_drive(data); });
                const std::optional<CTAS::ActiveClampGateDrive> activeClamp =
                    lowering_of(sname, cname, [&] { return CTAS::active_clamp_gate_drive(data); });
                if (!alternating && !wiredGatePins.empty() && beh.contains("controlScheme")
                    && singleGate.count(beh.at("controlScheme").get<std::string>())) {
                    no_direct_port("gate");
                    for (const auto& p : wiredGatePins) {
                        pinAlias[{cname, p}].push_back("gate");
                        gateNets.push_back(ctlPins.at(p));
                    }
                }
                auto wire_gate_drive_pin = [&](const std::string& pin, const std::string& port) {
                    if (!ctlPins.count(pin))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                             "TasAssembler: the gate drive of controller '" + cname + "' follows its "
                                             "pin '" + pin + "', which is not wired");
                    no_direct_port(port.c_str());
                    pinAlias[{cname, pin}].push_back(port);
                };
                // Gate-drive levels on the part's pins (CTAS 404684e): each named pin -> its leaf rail port.
                if (levels) {
                    switch (levels->kind) {
                    case CTAS::GateDriveLevels::Kind::RailToRail: derived->gateDriveLevels = "railToRail"; break;
                    case CTAS::GateDriveLevels::Kind::BelowSupply: derived->gateDriveLevels = "belowSupply"; break;
                    case CTAS::GateDriveLevels::Kind::Regulated: derived->gateDriveLevels = "regulated"; break;
                    case CTAS::GateDriveLevels::Kind::RegulatedCappedBySupply:
                        derived->gateDriveLevels = "regulatedCappedBySupply"; break;
                    }
                    for (const auto& [pin, port] : levels->pinPorts) {
                        if (port == "gate") continue;   // the output pin, wired above
                        wire_gate_drive_pin(pin, port);
                        if (port == "gateA" || port == "gateASink") {   // an alternating output, not a level pin
                            gateNets.push_back(ctlPins.at(pin));
                            continue;
                        }
                        derived->gateDrivePins.push_back(pin);
                    }
                }
                // The second output of the arrangement: its output pin -> gateB / gateClamp, its rails -> that port's
                // DrvHigh / DrvLow / DrvSupply / DrvRef (level pins like the first output's).
                // A programmed time reads the resistor from the record's pin to one of its configurations' far ends
                // (absent = the analog ground): exactly one resistor, on exactly one configuration.
                auto programmed = [&](const CTAS::TimingProgramming& t) -> CTAS::CtasContext::ProgrammedTiming {
                    const CTAS::CtasContext::ProgrammedTiming p = programmed_timing(sname, cname, data, t);
                    consumedPins.insert({cname, t.pin});
                    return p;
                };
                auto wire_second = [&](const CTAS::GateDriveLevels& g, const std::string& outPort) {
                    for (const auto& [pin, port] : g.pinPorts) {
                        wire_gate_drive_pin(pin, port);
                        if (port == outPort || port == outPort + "Sink") gateNets.push_back(ctlPins.at(pin));
                        else derived->gateDrivePins.push_back(pin);
                    }
                };
                if (alternating) {
                    wire_second(alternating->b, "gateB");
                    if (alternating->forcedOffProgramming)
                        ctx.ctas.forcedOffProgramming = programmed(*alternating->forcedOffProgramming);
                }
                if (activeClamp) {
                    wire_second(activeClamp->clamp, "gateClamp");
                    if (activeClamp->delayProgramming)
                        ctx.ctas.clampDelayProgramming = programmed(*activeClamp->delayProgramming);
                }
                // A high-side / low-side pair (CTAS gateSync): the other output is the synchronous rectifier's gate.
                if (const std::optional<CTAS::SynchronousGateDrive> sync =
                        lowering_of(sname, cname, [&] { return CTAS::synchronous_gate_drive(data); })) {
                    const bool mainHigh = sync->mainSwitch == CTAS::SynchronousGateDrive::MainSwitch::HighSide;
                    // Peak current mode reads the main switch's current while it is on; a shunt in the low side carries
                    // the rectifier's current instead, which only the emulated current sense uses (it holds its valley).
                    if (mainHigh && shuntOnLowSide && *shuntOnLowSide && derived->emulatedRampPin.empty())
                        throw AssemblerError(AssemblerErrorReason::CurrentSenseShuntNotInMainSwitch,
                                             {sname + "." + cname + "." + derived->currentSensePin,
                                              derived->shunts.front().stage + "." + derived->shunts.front().component},
                                             "TasAssembler: the main switch of controller '" + cname + "' is the high side, "
                                             "and its current-sense shunt '" + derived->shunts.front().stage + "." +
                                             derived->shunts.front().component + "' is in the low side, which carries the "
                                             "synchronous rectifier's current");
                    const CTAS::GateDriveLevels& g = sync->synchronous;
                    const bool split = g.output.kind == CTAS::GateDriveLevels::Output::Kind::Split;
                    const std::string outPin = split ? g.output.sourcePin : g.output.pin;
                    derived->synchronousGate = SynchronousGateValues{mainHigh, {}, {}, sync->highOffToLowOn, sync->lowOffToHighOn};
                    for (const auto& [pin, port] : g.pinPorts) {
                        wire_gate_drive_pin(pin, port);
                        const bool output = pin == outPin || (split && pin == g.output.sinkPin);
                        (output ? derived->synchronousGate->gatePins : derived->synchronousGate->levelPins).push_back(pin);
                        if (output) gateNets.push_back(ctlPins.at(pin));
                    }
                }
            }
            for (const char* gp : {"gate", "gateSink", "gateSync", "gateSyncSink", "gateA", "gateASink", "gateB", "gateBSink",
                                   "gateClamp", "gateClampSink", "gA", "gB", "gE", "gF", "gG", "gH"})
                if (!netOf(cname, gp).empty()) gateNets.push_back(deckNets.net_of(sname, cname, gp));
            // The internal error amplifier (Alf 2026-12-02): when the brick wires the part's feedback pin, the leaf models
            // the amplifier from electrical.errorAmplifier, FB -> fb (inverting input), COMP -> comp (output, the
            // modulator's error), the analog ground -> ampRef. The compensation network on COMP stays as drawn.
            if (catalogueController) {
                std::string fbWired;
                for (const auto& p : controller_pins_of(data, "feedback")) if (ctlPins.count(p)) fbWired = p;
                // A fixed-output part senses its output on electrical.fixedOutput.sensePin (ABT #3541).
                const std::optional<std::string> fixedSense = CTAS::fixed_output_sense_pin(data);
                if (fixedSense) fbWired = ctlPins.count(*fixedSense) ? *fixedSense : std::string();
                const json& behFb = *controller_law(data);
                const bool cotPart = behFb.value("controlScheme", "") == "constantOnTime" && behFb.contains("onTimeLaw");
                const bool comparatorFb = (cotPart || !fbWired.empty())
                                          && CTAS::feedback_input(data) == CTAS::FeedbackInput::Comparator;
                // electrical.errorAmplifier.disable (ABT #3049, ruling 49): its pin on a supply net above the printed
                // maximum switches the amplifier off. A supply that does not settle it is refused; a pin on any other net
                // (a feedback divider) leaves the amplifier on.
                if (!comparatorFb && !fbWired.empty()) {
                    const std::optional<CTAS::ErrorAmplifierDisable> off =
                        lowering_of(sname, cname, [&] { return CTAS::error_amplifier_disable(data); });
                    const std::string net = off && ctlPins.count(off->pin) ? ctlPins.at(off->pin) : std::string();
                    if (!net.empty() && (pin_at_supply(sname, cname, data, off->pin) || deckNets.is_converter_input(net)
                                         || !bias_supplies_on(net).empty())) {
                        const std::optional<double> v =
                            ground(GroundRole::Analog).first == "0" ? supply_voltage_floor(net, {}) : std::nullopt;
                        if (!off->offAbove || !v || !(*v > *off->offAbove)) {
                            std::vector<std::string> f{sname + "." + cname + "." + off->pin};
                            if (!off->offAbove)
                                f.push_back("manufacturerInfo.datasheetInfo.electrical.errorAmplifier.disable."
                                            "aboveVoltage.maximum");
                            throw AssemblerError(AssemblerErrorReason::ErrorAmplifierDisableUndetermined, f,
                                                 "TasAssembler: controller '" + cname + "' ties its pin '" + off->pin +
                                                 "', which switches its error amplifier off, to a supply: " +
                                                 (!off->offAbove ? std::string("its record prints no maximum for that level")
                                                  : !v ? std::string("the supply's voltage is not known")
                                                       : std::to_string(*v) + " V is not above the printed maximum, " +
                                                             std::to_string(*off->offAbove) + " V"));
                        }
                        derived->errorAmplifierDisabledBy = ErrorAmplifierDisabled{off->pin, *v, *off->offAbove};
                    }
                }
                if (comparatorFb) {
                    // The constant-on-time part form compares FB with its reference directly (no amplifier, no COMP):
                    // FB -> fb, the analog ground -> ampRef.
                    if (fbWired.empty()) {
                        const std::vector<std::string> fbPins =
                            fixedSense ? std::vector<std::string>{*fixedSense} : controller_pins_of(data, "feedback");
                        std::vector<std::string> f;
                        for (const auto& p : fbPins) f.push_back(cname + "." + p);
                        if (f.empty()) f.push_back("manufacturerInfo.datasheetInfo.pins");
                        throw AssemblerError(AssemblerErrorReason::MissingField, f,
                                             "TasAssembler: the feedback comparator of controller '" + cname +
                                             "' reads its feedback pin, which is not wired");
                    }
                    for (const char* port : {"fb", "ampRef"}) no_direct_port(port);
                    const auto gnd = ground(GroundRole::Analog);
                    pinAlias[{cname, fbWired}].push_back("fb");
                    for (const auto& gp : gnd.second) pinAlias[{cname, gp}].push_back("ampRef");
                    derived->feedbackPin = fbWired;
                    derived->amplifierReferencePin = gnd.second.front();
                } else if (derived->errorAmplifierDisabledBy) {
                    // The amplifier is off and its output high impedance: it is left out, and the modulator reads the
                    // COMP net, which the circuit drives (a slave shares the master's), against the analog ground.
                    if (fourSwitch)
                        throw AssemblerError(AssemblerErrorReason::SlaveErrorAmplifierNotModelled,
                                             {sname + "." + cname + "." + fbWired},
                                             "TasAssembler: controller '" + cname + "' has its error amplifier switched "
                                             "off, and the four-switch leaf has no input for an outside COMP voltage");
                    const std::vector<std::string> compPins = controller_pins_of(data, "compensation");
                    if (compPins.size() != 1 || !ctlPins.count(compPins.front()))
                        throw AssemblerError(AssemblerErrorReason::MissingField,
                                             {compPins.size() != 1 ? std::string("manufacturerInfo.datasheetInfo.pins")
                                                                   : cname + "." + compPins.front()},
                                             "TasAssembler: controller '" + cname + "' has its error amplifier switched "
                                             "off and takes its COMP voltage from the circuit, and its one pin with "
                                             "function 'compensation' is not listed or not wired");
                    for (const char* port : {"errP", "errM", "fb", "comp", "ampRef"}) no_direct_port(port);
                    const auto gnd = ground(GroundRole::Analog);
                    pinAlias[{cname, compPins.front()}].push_back("errP");
                    for (const auto& gp : gnd.second) pinAlias[{cname, gp}].push_back("errM");
                    consumedPins.insert({cname, fbWired});
                    consumedPins.insert({cname, derived->errorAmplifierDisabledBy->pin});
                    derived->compensationPin = compPins.front();
                    // Its soft-start pin charges nothing and limits no reference (CTAS CtasContext::errorAmplifierDisabled);
                    // the master's current charges the capacitor they share. The leaf has the pin only to force diode
                    // emulation; a record without that level has nothing that reads it, and the pin draws no current.
                    ctx.ctas.errorAmplifierDisabled = true;
                    for (const auto& p : controller_pins_of(data, "softStart")) {
                        if (!ctlPins.count(p)) continue;
                        const auto ss = lowering_of(sname, cname, [&] { return CTAS::soft_start(data); });
                        if (!ss || ss->pin != p) continue;
                        if (!ss->diodeEmulationBelow) { consumedPins.insert({cname, p}); continue; }
                        no_direct_port("ss");
                        pinAlias[{cname, p}].push_back("ss");
                        ctx.ctas.softStart = true;
                    }
                } else if (!fbWired.empty()) {
                    // A synchronised controller with its feedback pin tied to its own supply is a slave: its error
                    // amplifier is disabled (LM25122 SNVSAF0B 7.4.4, Table 1) and COMP is the master's. This record does
                    // not state it, and the amplifier leaf would instead sink its full current from the shared COMP net.
                    if (derived->synchronizedTo && pin_at_supply(sname, cname, data, fbWired))
                        throw AssemblerError(AssemblerErrorReason::SlaveErrorAmplifierNotModelled,
                                             {sname + "." + cname + "." + fbWired},
                                             "TasAssembler: controller '" + cname + "' is a synchronised slave (its feedback "
                                             "pin '" + fbWired + "' is tied to its supply); its record does not state that "
                                             "this disables its error amplifier");
                    const std::vector<std::string> compPins = controller_pins_of(data, "compensation");
                    if (compPins.size() != 1)
                        throw AssemblerError(AssemblerErrorReason::MissingField, {"manufacturerInfo.datasheetInfo.pins"},
                                             "TasAssembler: controller '" + cname + "' wires its feedback pin '" +
                                             fbWired + "', and its record lists " + std::to_string(compPins.size()) +
                                             " pins with function 'compensation' (the amplifier's output needs one)");
                    for (const char* port : {"errP", "errM", "fb", "comp", "ampRef"}) no_direct_port(port);
                    const CTAS::ErrorAmplifierModel m =
                        lowering_of(sname, cname, [&] { return CTAS::error_amplifier(data); });
                    const bool gm = m.type == CTAS::ErrorAmplifierModel::Type::Transconductance;
                    // A transconductance output is a current: the design's COMP network is what gives it a voltage.
                    if (gm && !ctlPins.count(compPins.front()))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + compPins.front()},
                                             "TasAssembler: the transconductance amplifier of controller '" + cname +
                                             "' drives its COMP pin '" + compPins.front() + "', which is not wired");
                    // A switching loop through the amplifier needs the printed COMP levels to clamp to (Alf 2026-12-02);
                    // the record cannot state them yet. Switching = the gate output reaches a semiconductor or another
                    // controller, directly or through series resistors.
                    if (!m.outputHigh || !m.outputLow) {
                        std::set<std::string> seen;
                        std::vector<std::string> q;
                        for (const auto& n : gateNets) if (n != "0" && seen.insert(n).second) q.push_back(n);
                        // A converter IC's own switches always switch (ABT #3541).
                        bool switching = CTAS::has_integrated_switches(data);
                        for (size_t qi = 0; qi < q.size() && !switching; ++qi)
                            for (const auto& t : deckNets.terminals_on(q[qi])) {
                                if (t.stage == sname && t.component == cname) continue;
                                const json& d = *deckData.at({t.stage, t.component});
                                if (!d.is_object() || d.contains("semiconductor") || d.contains("controller")) {
                                    switching = true;   // a catalogue URI is a part too: it cannot be proven passive
                                    break;
                                }
                                if (!d.contains("resistor")) continue;
                                for (const auto& [pin, pn] : deckNets.pins_of(t.stage, t.component))
                                    if (pin != t.pin && pn != "0" && seen.insert(pn).second) q.push_back(pn);
                            }
                        // The field names the side the record does not print (both: outputLevels itself).
                        const std::string olf = "manufacturerInfo.datasheetInfo.electrical.errorAmplifier.outputLevels";
                        if (switching)
                            throw AssemblerError(AssemblerErrorReason::ErrorAmplifierOutputUnclamped,
                                                 {sname + "." + cname + "." + compPins.front(),
                                                  !m.outputHigh && !m.outputLow ? olf : olf + (m.outputHigh ? ".low" : ".high")},
                                                 "TasAssembler: controller '" + cname + "' closes a switching loop "
                                                 "through its internal error amplifier, and its record prints no COMP "
                                                 "output levels to clamp it to");
                    }
                    const auto gnd = ground(GroundRole::Analog);
                    ctx.ctas.internalErrorAmplifier = true;
                    // The soft-start pin limits this amplifier's reference (CTAS soft_start; the four-switch leaf aliases
                    // its own). A wired pin the record does not describe stays PinNotExposed.
                    if (!fourSwitch)
                        for (const auto& p : controller_pins_of(data, "softStart")) {
                            if (!ctlPins.count(p)) continue;
                            const auto ss = lowering_of(sname, cname, [&] { return CTAS::soft_start(data); });
                            if (!ss || ss->pin != p) continue;
                            refuse_clampless_soft_start(*ss, sname + "." + cname + "." + p);
                            no_direct_port("ss");
                            pinAlias[{cname, p}].push_back("ss");
                            ctx.ctas.softStart = true;
                            derived->softStartPin = p;
                            // A resistive charge (CTAS 428f8d0: TPS40210 430 kohm from BP) reads its source pin: port ssSrc.
                            if (!ss->chargeSourcePin.empty()) {
                                if (!ctlPins.count(ss->chargeSourcePin))
                                    throw AssemblerError(AssemblerErrorReason::MissingField,
                                                         {sname + "." + cname + "." + ss->chargeSourcePin},
                                                         "TasAssembler: the soft start of controller '" + cname + "' charges "
                                                         "from its pin '" + ss->chargeSourcePin + "', which is not wired");
                                no_direct_port("ssSrc");
                                pinAlias[{cname, ss->chargeSourcePin}].push_back("ssSrc");
                            }
                        }
                    pinAlias[{cname, fbWired}].push_back("fb");
                    if (ctlPins.count(compPins.front())) pinAlias[{cname, compPins.front()}].push_back("comp");
                    for (const auto& gp : gnd.second) pinAlias[{cname, gp}].push_back("ampRef");
                    // The printed COMP levels follow their reference pins (CTAS 3abdfaa).
                    for (const auto& [pin, port] : m.pinPorts) {
                        if (!ctlPins.count(pin))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                                 "TasAssembler: the error-amplifier output levels of controller '" + cname +
                                                 "' are printed from its pin '" + pin + "', which is not wired");
                        no_direct_port(port.c_str());
                        pinAlias[{cname, pin}].push_back(port);
                    }
                    if (m.outputHigh) derived->errorAmplifierOutputHigh = m.outputHigh->level;
                    if (m.outputHigh) derived->errorAmplifierGuaranteedHigh = m.outputHigh->guaranteed;
                    if (m.outputLow) derived->errorAmplifierOutputLow = m.outputLow->level;
                    derived->feedbackPin = fbWired;
                    derived->compensationPin = compPins.front();
                    derived->amplifierReferencePin = gnd.second.front();
                    derived->errorAmplifierType = gm ? "transconductance" : "voltage";
                    if (gm) derived->errorAmplifierTransconductance = m.transconductance;
                    else {
                        derived->errorAmplifierGain = m.openLoopGain;
                        derived->errorAmplifierPole = m.dominantPole;
                    }
                    derived->errorAmplifierSourceCurrent = m.sourceCurrent;
                    derived->errorAmplifierSinkCurrent = m.sinkCurrent;
                    derived->referenceVoltage = m.referenceVoltage;
                }
            }
            // The supply pins (pins[] vin / vcc) the gate outputs swing to. The output of the part's own regulator (CTAS
            // internal_supply, ABT #2730) is modelled in the leaf as the four-switch parts model theirs, unless the deck
            // puts the converter's input on it; any other supply net must not be dead, or no gate would ever rise. A deck
            // started from stated initial conditions has its supplies from them.
            if (catalogueController && !fourSwitch) {
                std::vector<std::string> level = derived->gateDrivePins;
                if (derived->synchronousGate)
                    level.insert(level.end(), derived->synchronousGate->levelPins.begin(), derived->synchronousGate->levelPins.end());
                for (const char* fn : {"vin", "vcc"})
                    for (const auto& p : controller_pins_of(data, fn)) {
                        if (std::find(level.begin(), level.end(), p) == level.end()) continue;
                        const std::string net = ctlPins.at(p);
                        if (deckNets.is_converter_input(net)) continue;
                        const auto printed = lowering_of(sname, cname, [&] { return CTAS::bias_regulator_levels(data); });
                        if (printed && printed->outputPin == p) {
                            const auto supply = *lowering_of(sname, cname, [&] { return CTAS::internal_supply(data); });
                            for (const auto& [pin, port] : supply.pinPorts) {
                                if (!ctlPins.count(pin))
                                    throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                                         "TasAssembler: the internal supply of controller '" + cname +
                                                         "' uses its pin '" + pin + "', which is not wired");
                                no_direct_port(port.c_str());
                                pinAlias[{cname, pin}].push_back(port);
                            }
                            ctx.ctas.internalSupply = true;
                            derived->internalSupply = InternalSupplyValues{supply.regulator.inputPin, supply.regulator.outputPin,
                                                                           supply.regulator.regulationVoltage, supply.uvloStart};
                            // The first guess of a deck that starts from a DC operating point (.nodeset, below): just under
                            // the level the regulator can hold, on the sloping part of its law.
                            double guess = supply.regulator.regulationVoltage - 0.5 * kDeckVoltageTolerance;
                            const json& in = tasDoc.at("inputs");
                            if (deckNets.is_converter_input(ctlPins.at(supply.regulator.inputPin))
                                && in.at("designRequirements").value("inputType", "dc") == "dc")
                                guess = std::min(guess, op_input_voltage(in) - 0.5 * supply.regulator.dropoutResistance
                                                                                   * supply.regulator.currentLimit);
                            supplyGuesses.push_back({deck_node_of(sname, cname, p), guess});
                            continue;
                        }
                        if (!useIcDeck && !net_may_be_supplied(net))
                            throw AssemblerError(AssemblerErrorReason::GateSupplyNotDriven, {sname + "." + cname + "." + p},
                                                 "TasAssembler: the gate outputs of controller '" + cname + "' swing to its "
                                                 "supply pin '" + p + "', nothing in the circuit charges that net from the "
                                                 "converter's input, and the record states no regulator that drives it");
                    }
            }
            // Controller gaps 1-8 (CTAS 428f8d0) read from the circuit around a one-gate / gate-pair catalogue controller.
            if (catalogueController && !fourSwitch) {
                // A two-resistor divider onto `pin`: the one resistor from the pin to a net `top` accepts and the one to the
                // analog ground; {R_top, R_bottom}. Any other resistor on the pin's net makes the ratio unreadable.
                auto divider_on = [&](const std::string& pin, const std::function<bool(const std::string&)>& top,
                                      const std::string& what) -> std::pair<double, double> {
                    const std::string agndNet = ground(GroundRole::Analog).first;
                    std::vector<DeckNets::Terminal> ups, downs, others;
                    for (const auto& t : passives_on(ctlPins.at(pin), "resistor"))
                        for (const auto& [rp, rn] : deckNets.pins_of(t.stage, t.component)) {
                            if (rp == t.pin) continue;
                            if (rn == agndNet || rn == "0") downs.push_back(t);
                            else if (top(rn)) ups.push_back(t);
                            else others.push_back(t);
                        }
                    const std::vector<std::string> f{sname + "." + cname + "." + pin};
                    if (ups.size() > 1 || downs.size() > 1 || !others.empty())
                        throw AssemblerError(AssemblerErrorReason::AmbiguousTimingComponent, f,
                                             "TasAssembler: the " + what + " pin '" + pin + "' of controller '" + cname +
                                             "' carries resistors other than one divider, so its ratio cannot be read");
                    if (ups.empty() || downs.empty())
                        throw AssemblerError(AssemblerErrorReason::ProgrammingComponentNotFound, f,
                                             "TasAssembler: no two-resistor divider sets the " + what + " pin '" + pin +
                                             "' of controller '" + cname + "'");
                    auto value = [&](const DeckNets::Terminal& t) {
                        const std::optional<double> v = lowering_of(t.stage, t.component, [&] {
                            return passive_value(t.component, *deckData.at({t.stage, t.component}), "resistor"); });
                        if (!v)
                            throw AssemblerError(AssemblerErrorReason::MissingField, {t.stage + "." + t.component + ".resistance"},
                                                 "TasAssembler: resistor '" + t.component + "' has no single resistance");
                        return *v;
                    };
                    return {value(ups.front()), value(downs.front())};
                };
                // dutyCycleClamp pinRatio (LM5026 DCL): D_max = fraction V(pin) / V(referencePin). The pin tied to the
                // reference pin: ratio 1; a divider from the reference pin to the analog ground: R_low / (R_high + R_low).
                if (const auto dcl = lowering_of(sname, cname, [&] { return CTAS::duty_cycle_clamp(data); })) {
                    if (!ctlPins.count(dcl->pin) || !ctlPins.count(dcl->referencePin))
                        throw AssemblerError(AssemblerErrorReason::MissingField,
                                             {sname + "." + cname + "." + (ctlPins.count(dcl->pin) ? dcl->referencePin : dcl->pin)},
                                             "TasAssembler: the duty-cycle clamp of controller '" + cname + "' reads its "
                                             "pins '" + dcl->pin + "' and '" + dcl->referencePin + "', and one is not wired");
                    const std::string refNet = ctlPins.at(dcl->referencePin);
                    if (ctlPins.at(dcl->pin) == refNet) {
                        ctx.ctas.dutyClampPinRatio = 1.0;
                    } else {
                        const auto [rh, rl] = divider_on(dcl->pin, [&](const std::string& n) { return n == refNet; },
                                                         "duty-cycle clamp");
                        ctx.ctas.dutyClampPinRatio = rl / (rh + rl);
                    }
                    consumedPins.insert({cname, dcl->pin});
                }
                // lineDutyLimiter (LM5026 UVLO): the leaf follows V(pin, AGND) (ports lineP / lineM); CTAS refuses an
                // operating range whose pin voltage leaves the printed rows. That range is the divider from the
                // converter's input times the design's input voltages (designRequirements min / nominal / max and every
                // operating point's).
                if (const auto ldl = lowering_of(sname, cname, [&] { return CTAS::line_duty_limiter(data); })) {
                    if (!ctlPins.count(ldl->pin))
                        throw AssemblerError(AssemblerErrorReason::MissingField, {sname + "." + cname + "." + ldl->pin},
                                             "TasAssembler: the line duty limiter of controller '" + cname + "' reads its "
                                             "pin '" + ldl->pin + "', which is not wired");
                    std::set<std::string> vinNets;
                    for (const auto& p : controller_pins_of(data, "vin")) if (ctlPins.count(p)) vinNets.insert(ctlPins.at(p));
                    const auto [rh, rl] = divider_on(ldl->pin, [&](const std::string& n) {
                        return deckNets.is_power_input(n) || vinNets.count(n) > 0; }, "line duty limiter");
                    const json& in = tasDoc.at("inputs");
                    std::vector<double> vins;
                    const json& dv = in.at("designRequirements").at("inputVoltage");
                    if (dv.is_number()) vins.push_back(dv.get<double>());
                    else for (const char* k : {"minimum", "nominal", "maximum"}) if (dv.contains(k)) vins.push_back(dv.at(k).get<double>());
                    if (in.contains("operatingPoints"))
                        for (const auto& op : in.at("operatingPoints"))
                            if (op.contains("inputVoltage")) vins.push_back(op.at("inputVoltage").get<double>());
                    if (vins.empty())
                        throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.inputVoltage"},
                                             "TasAssembler: the design states no input voltage for the line duty limiter");
                    const double k = rl / (rh + rl);
                    const auto [lo, hi] = std::minmax_element(vins.begin(), vins.end());
                    ctx.ctas.lineLimiterPinVoltage = CTAS::CtasContext::VoltageRange{k * *lo, k * *hi};
                    wire_to_analog_ground(ldl->pin, "lineP", "lineM");
                }
                // electrical.lineUvlo (a second run gate beside the enable pin) and electrical.disable (active high), each on
                // the pin its block names, against the analog ground (ports lineUvlo / lineUvloRef, dis / disRef). The
                // enable loop below skips a pin read here (TPS40210 DIS/EN is listed as an enable pin).
                for (const bool inverted : {false, true}) {
                    const std::optional<CTAS::EnableInput> g = lowering_of(sname, cname, [&] {
                        return inverted ? CTAS::disable_input(data) : CTAS::line_uvlo_input(data); });
                    if (!g || !ctlPins.count(g->pin)) continue;
                    const std::string port = inverted ? "dis" : "lineUvlo", ref = port + "Ref";
                    no_direct_port(port.c_str());
                    no_direct_port(ref.c_str());
                    pinAlias[{cname, g->pin}].push_back(port);
                    for (const auto& gp : ground(GroundRole::Analog).second) pinAlias[{cname, gp}].push_back(ref);
                    (inverted ? ctx.ctas.disableInput : ctx.ctas.lineUvloInput) = true;
                    consumedPins.insert({cname, g->pin});
                }
            }
            // The enable / line-UVLO pin (CTAS enable_input, ABT #2730): the circuit's divider on it holds the gates off.
            // consumedPins: an enable pin the record also names as its mode pin was read above.
            if (catalogueController && !fourSwitch)
                for (const auto& p : controller_pins_of(data, "enable")) {
                    if (!ctlPins.count(p) || consumedPins.count({cname, p})) continue;
                    const auto enable = lowering_of(sname, cname, [&] { return CTAS::enable_input(data); });
                    if (!enable || enable->pin != p)
                        throw AssemblerError(AssemblerErrorReason::MissingField,
                                             {sname + "." + cname + "." + p, "manufacturerInfo.datasheetInfo.electrical.enable"},
                                             "TasAssembler: controller '" + cname + "' wires its enable pin '" + p +
                                             "', and its record states no enable threshold for it");
                    for (const char* port : {"en", "enRef"}) no_direct_port(port);
                    pinAlias[{cname, p}].push_back("en");
                    for (const auto& gp : ground(GroundRole::Analog).second) pinAlias[{cname, gp}].push_back("enRef");
                    ctx.ctas.enableInput = true;
                    derived->enableInput = EnableInputValues{p, enable->startThreshold, enable->stopThreshold,
                                                             enable->hysteresisCurrent, enable->standbyThreshold};
                }
            // Diode emulation, selected by the mode pin or forced by the part while its soft-start pin is low (CTAS
            // softStart.diodeEmulationBelow): the pins whose difference turns the synchronous rectifier off. A record
            // without them is refused by CTAS (MissingDatasheetField, electrical.zeroCrossDetection).
            if (derived && derived->synchronousGate
                && (ctx.ctas.lightLoadMode == CTAS::CtasContext::LightLoadMode::AutoLightLoad
                    || (ctx.ctas.softStart
                        && lowering_of(sname, cname, [&] { return CTAS::soft_start(data); })->diodeEmulationBelow)))
                if (const auto zc = lowering_of(sname, cname, [&] { return CTAS::zero_cross_detection(data); })) {
                    for (const auto& [pin, port] : zc->pinPorts) {
                        if (!ctlPins.count(pin))
                            throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                                 "TasAssembler: the zero-cross detection of controller '" + cname +
                                                 "' reads its pin '" + pin + "', which is not wired");
                        no_direct_port(port.c_str());
                        pinAlias[{cname, pin}].push_back(port);
                    }
                    derived->zeroCrossThreshold = zc->threshold;
                }
            // The gate of the part's disconnect switch (CTAS disconnect_switch_gate), from the pins the record names. Its source
            // pin is read only by functions the leaf does not simulate, so it draws nothing. Those functions are reported
            // here, the gate pin's next to the model it does have. A record without the block leaves the pins PinNotExposed.
            if (catalogueController && !fourSwitch)
                if (const auto dsg = lowering_of(sname, cname, [&] { return CTAS::disconnect_switch_gate(data); })) {
                    if (ctlPins.count(dsg->gatePin)) {
                        for (const auto& [pin, port] : dsg->pinPorts) {
                            if (!ctlPins.count(pin))
                                throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                                     "TasAssembler: the disconnect-switch gate of controller '" + cname +
                                                     "' is raised above its pin '" + pin + "', which is not wired");
                            no_direct_port(port.c_str());
                            pinAlias[{cname, pin}].push_back(port);
                        }
                        ctx.ctas.disconnectSwitchGate = true;
                        derived->disconnectSwitchGate = DisconnectSwitchGateValues{dsg->gatePin, dsg->supplyPin,
                                                                                   dsg->chargeCurrent, dsg->levelAboveSupply};
                    }
                    if (ctlPins.count(dsg->sourcePin) && !pinAlias.count({cname, dsg->sourcePin}))
                        consumedPins.insert({cname, dsg->sourcePin});
                    for (const auto& [pin, function] : dsg->unsimulated)
                        if (ctlPins.count(pin)) derived->unsimulatedPins.push_back({pin, function});
                }
            // The part's bootstrap charge pump (CTAS bootstrap_charge_pump, rulings 175, 182), when the circuit wires its bootstrap
            // pin. It adds its own ports beside the high-side driver's rail ports on the same pins. The four-switch leaf has none:
            // CTAS refuses it there (Unsupported), so the flag is set for it too.
            if (catalogueController)
                if (const auto bcp = lowering_of(sname, cname, [&] { return CTAS::bootstrap_charge_pump(data); }))
                    if (ctlPins.count(bcp->bootPin)) {
                        for (const auto& [pin, port] : bcp->pinPorts) {
                            if (!ctlPins.count(pin))
                                throw AssemblerError(AssemblerErrorReason::MissingField, {cname + "." + pin},
                                                     "TasAssembler: the bootstrap charge pump of controller '" + cname +
                                                     "' regulates above its pin '" + pin + "', which is not wired");
                            no_direct_port(port.c_str());
                            pinAlias[{cname, pin}].push_back(port);
                        }
                        ctx.ctas.bootstrapChargePump = true;
                        derived->bootstrapChargePump = BootstrapChargePumpValues{bcp->bootPin, bcp->switchNodePin,
                                                                                 bcp->chargeCurrent, bcp->regulation};
                    }
            // Wired pins whose function is outside normal running and is not simulated: reported, never dropped silently.
            if (catalogueController)
                for (const auto& [pin, function] : CTAS::unsimulated_pins(data)) {
                    if (!ctlPins.count(pin) || pinAlias.count({cname, pin}) || consumedPins.count({cname, pin})) continue;
                    consumedPins.insert({cname, pin});
                    derived->unsimulatedPins.push_back({pin, function});
                }
            // A ground pin no modelled function uses, wired to node 0: the leaf's internal references ARE node 0, so the
            // pin is consumed exactly. On any other net it stays unexposed (PinNotExposed).
            for (const auto& g : groundSet) {
                auto it = ctlPins.find(g);
                if (it != ctlPins.end() && it->second == "0" && !pinAlias.count({cname, g})) consumedPins.insert({cname, g});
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
            json leaf = lowering_of(sname, cname, [&] { return component_to_leaf(data, compFidelity, ctx); });
            if (derived && derived->errorAmplifierDisabledBy) {
                std::set<std::string> ports;
                for (const auto& p : leaf.at("ports")) ports.insert(p.at("name").get<std::string>());
                if (!ports.count("errP") || !ports.count("errM"))
                    throw AssemblerError(AssemblerErrorReason::SlaveErrorAmplifierNotModelled,
                                         {sname + "." + cname + "." + derived->errorAmplifierDisabledBy->pin},
                                         "TasAssembler: controller '" + cname + "' has its error amplifier switched off, "
                                         "and its scheme's leaf has no input for an outside COMP voltage");
            }
            if (partForm) {
                // The clock the part's oscillator runs at in this circuit (CTAS has just lowered it).
                if (const auto clock = lowering_of(sname, cname, [&] { return CTAS::lowered_clock(data, ctx.ctas); })) {
                    derived->switchingFrequency = clock->frequency;
                    derived->frequencyRangeStatus = clock->rangeStatus;
                }
                if (derived->switchingFrequency) controllerFrequencies.insert(*derived->switchingFrequency);
                derived->currentSenseGain =
                    lowering_of(sname, cname, [&] { return CTAS::current_sense_gain(data, ctx.ctas); });
            } else if (behaviouralController && controller_law(data)->contains("switchingFrequency")) {
                derived->switchingFrequency = PEAS::resolve_dimensional_values(controller_law(data)->at("switchingFrequency"));
                controllerFrequencies.insert(*derived->switchingFrequency);
            }
            // A converter IC's timing law: its steady-state frequency at the deck's voltages (ruling 20).
            if (behaviouralController && !derived->switchingFrequency && has_part_law(data)) {
                derived->switchingFrequency = part_law_frequency(brick, sname, cname, data, ctx.ctas);
                derived->groundRail = law_voltages(sname, cname, data).groundRail;
                if (derived->switchingFrequency) controllerFrequencies.insert(*derived->switchingFrequency);
            }
            if (derived && report) report->derivedControllerValues.push_back(*derived);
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
                    // A leaf net named "0" is the CIAS SPICE-ground idiom (the leaf's internal references): it stays
                    // node 0. Renamed per component it would float (ABT #2730: the leaf's clock, latch and gate-drive
                    // references sat on a node with no DC path to ground).
                    const std::string ln = lconn.at("name").get<std::string>();
                    json ic; ic["name"] = ln == "0" ? std::string("0") : cname + "__" + ln;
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
                || states_control_law(comp.at("data")))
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
                    if (strippedNumericalAids.count(cn)) continue;   // endpoint of a component left out of the deck
                    if (bomOnly.count(cn)) continue;                 // a BOM-only controller is not instantiated
                    const std::string rawPin = ep.at("pin").get<std::string>();
                    std::string pn = rawPin;
                    auto cit = portToAtomPin.find(cn);
                    auto alias = pinAlias.find({cn, rawPin});
                    if (alias != pinAlias.end() && cit != portToAtomPin.end()) {
                        // A part-form controller's datasheet pin -> the leaf port(s) it becomes.
                        for (const auto& lp : alias->second) {
                            if (!cit->second.count(lp))
                                throw std::logic_error("TasAssembler: leaf of " + sname + "." + cn + " lacks port " + lp);
                            for (const auto& ap : cit->second.at(lp))
                                c["endpoints"].push_back(json{{"component", ap.first}, {"pin", ap.second}});
                        }
                        if (!exposedPort.empty()) pinPort[{sname, cn, rawPin}] = exposedPort;
                        continue;
                    }
                    if (cit != portToAtomPin.end() && !cit->second.count(pn)) {
                        const json& cd = *compData.at(cn);
                        if (consumedPins.count({cn, pn})) continue;  // oscillator programming pin -> CtasContext
                        // A package pin designator ('1', '2', ...) of a semiconductor maps to its leaf port through
                        // the record's mechanical.pinout (SAS; throws SasConversionError PinoutRequired / UnknownPin /
                        // PinoutInconsistent when it cannot).
                        if (cd.is_object() && cd.contains("semiconductor"))
                            pn = lowering_of(sname, cn, [&] { return SAS::leaf_port_for_pin(cd, pn); });
                        // A polarised capacitor's terminals named by polarity: its leaf (C, ESR, ESL in series) is the same
                        // either way round, so "+" is its terminal 1 and "-" its terminal 2 (ABT #3049).
                        if (cd.is_object() && cd.contains("capacitor") && (pn == "+" || pn == "-")) pn = pn == "+" ? "1" : "2";
                    }
                    if (cit == portToAtomPin.end() || !cit->second.count(pn))
                        throw AssemblerError(AssemblerErrorReason::PinNotExposed, {sname + "." + cn + "." + rawPin},
                                             "TasAssembler: pin '" + pn + "' of " + sname + "." + cn +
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
        // serializer names a magnetic's windings L<comp>_pri, L<comp>_sec1, ... A magnetic lowered to a real part's
        // own subcircuit has no such line: its start current is left out, named in a deck comment and reported
        // (droppedInitialConditions, WindingInSubcircuit). Any other winding without a line is an error.
        if (tasDoc.contains("simulation") && tasDoc.at("simulation").contains("initialConditions")) {
            const json& stated = tasDoc.at("simulation").at("initialConditions");
            for (size_t icIndex = 0; icIndex < stated.size(); ++icIndex) {
                const json& ic = stated.at(icIndex);
                if (!ic.contains("current")) continue;
                if (ic.at("stage").get<std::string>() != sname) continue;
                const std::string comp = ic.at("component").get<std::string>();
                const int winding = ic.value("winding", 0);
                if (magneticSubcircuits.count({sname, comp})) {
                    const double current = ic.at("current").get<double>();
                    subcktText = "* start current of " + sname + "." + comp + " winding " + std::to_string(winding) +
                                 " not stated: the magnetic is a subcircuit\n" + subcktText;
                    if (report) {
                        DroppedInitialCondition dropped{"", "simulation.initialConditions[" + std::to_string(icIndex) + "].current",
                                                        0.0, InitialConditionDropReason::WindingInSubcircuit};
                        dropped.winding = DroppedInitialCondition::Winding{sname, comp, winding, current};
                        report->droppedInitialConditions.push_back(dropped);
                    }
                    continue;
                }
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
        // pwm stimuli of this stage referenced to one of its own nets, and every node stimulus of this stage: the
        // source goes inside the subckt.
        {
            // (component, brick pin) -> its net's node name inside the subckt (the port name if the net is
            // exposed, else the connection name); connection name -> node name, for "<stage>.<net>".
            std::map<std::pair<std::string, std::string>, std::string> pinNet;
            std::map<std::string, std::string> connNet;
            for (const auto& conn : brick.at("connections")) {
                std::string node = conn.at("name").get<std::string>();
                for (const auto& ep : conn.at("endpoints"))
                    if (ep.contains("port")) node = sanitize(ep.at("port").get<std::string>());
                connNet[conn.at("name").get<std::string>()] = node;
                for (const auto& ep : conn.at("endpoints"))
                    if (ep.contains("component"))
                        pinNet[{ep.at("component").get<std::string>(), ep.at("pin").get<std::string>()}] = node;
            }
            std::string cards;
            const json stimuli = sim.value("stimulus", json::array());
            for (size_t i = 0; i < stimuli.size(); ++i) {
                const json& st = stimuli.at(i);
                const PwmDrive& d = pwmDrive.at(i);
                if (!isNodeStimulus.at(i) && !in_stage_reference(d)) continue;   // pwm drives only reach here
                if (st.at("stage").get<std::string>() != sname) continue;
                const std::string at = "simulation.stimulus[" + std::to_string(i) + "].waveform.reference";
                std::string refNode;
                if (d.kind == "ground") {   // a node stimulus only: node 0 is global inside a subcircuit too
                    refNode = "0";
                } else if (d.kind == "componentPin") {
                    auto r = pinNet.find({d.refA, d.refB});
                    if (r == pinNet.end())
                        throw AssemblerError(AssemblerErrorReason::StimulusReferenceNotFound, {at},
                                             "TasAssembler: " + at + " names " + d.refA + "." + d.refB +
                                             ", which no connection of stage '" + sname + "' wires");
                    refNode = r->second;
                } else {   // "<stage>.<net>"
                    const auto dot = d.refA.find('.');
                    if (d.refA.substr(0, dot) != sname)
                        throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {at},
                                             "TasAssembler: " + at + " '" + d.refA + "' is a net of another stage "
                                             "than the stimulus's own ('" + sname + "'); the emitter places an "
                                             "in-stage reference inside that one stage's subcircuit");
                    auto r = connNet.find(d.refA.substr(dot + 1));
                    if (r == connNet.end())
                        throw AssemblerError(AssemblerErrorReason::StimulusReferenceNotFound, {at},
                                             "TasAssembler: " + at + " '" + d.refA + "' names no connection of "
                                             "stage '" + sname + "'");
                    refNode = r->second;
                }
                if (isNodeStimulus.at(i)) {
                    // The target: a connection of this stage, or a component pin. A pin no connection wires keeps
                    // the CIAS emitter's own name for an open pin (CiasCircuitConverter::emit_peas_cards,
                    // "nfloat_<component>_<pin>"); it must then appear on a card of this subcircuit, so a pin the
                    // component does not have is refused, not given a node of its own.
                    const json& t = st.at("target");   // schema-required on a nodeStimulus
                    const std::string tat = "simulation.stimulus[" + std::to_string(i) + "].target";
                    const std::string tkind = t.value("kind", "");
                    std::string targetNode, label;
                    if (tkind == "net") {
                        const std::string n = t.at("net").get<std::string>();
                        auto r = connNet.find(n);
                        if (r == connNet.end())
                            throw AssemblerError(AssemblerErrorReason::StimulusTargetNotFound, {tat},
                                                 "TasAssembler: " + tat + " names net '" + n +
                                                 "', which is no connection of stage '" + sname + "'");
                        targetNode = r->second;
                        label = n;
                    } else if (tkind == "componentPin") {
                        const std::string tc = t.at("component").get<std::string>();
                        const std::string tp = t.at("pin").get<std::string>();
                        auto r = pinNet.find({tc, tp});
                        if (r != pinNet.end()) {
                            targetNode = r->second;
                        } else {
                            const std::string open = "nfloat_" + tc + "_" + tp;
                            bool onCard = false;   // a whole-word node token of some card
                            for (size_t at2 = subcktText.find(open); at2 != std::string::npos && !onCard;
                                 at2 = subcktText.find(open, at2 + 1)) {
                                const size_t e = at2 + open.size();
                                onCard = at2 > 0 && (subcktText[at2 - 1] == ' ' || subcktText[at2 - 1] == '\t') &&
                                         (e == subcktText.size() || std::isspace(static_cast<unsigned char>(subcktText[e])));
                            }
                            if (!onCard)
                                throw AssemblerError(AssemblerErrorReason::StimulusTargetNotFound, {tat},
                                                     "TasAssembler: " + tat + " names " + tc + "." + tp +
                                                     ", which no connection of stage '" + sname +
                                                     "' wires and no card of its subcircuit uses");
                            targetNode = open;
                        }
                        label = tc + "_" + tp;
                    } else {
                        throw AssemblerError(AssemblerErrorReason::UnsupportedStimulus, {tat + ".kind"},
                                             "TasAssembler: " + tat + " has kind '" + tkind +
                                             "', which is neither net nor componentPin");
                    }
                    std::ostringstream c;
                    c.precision(10);   // as the pwm card
                    c << "Vnode_" << sanitize(label) << " " << targetNode << " " << refNode << " DC " << d.on << "\n";
                    cards += c.str();
                    emittedInStage.insert(i);
                    continue;
                }
                const std::string comp = st.at("component").get<std::string>();
                const std::string sig = st.at("signal").get<std::string>();
                auto g = pinNet.find({comp, sig});
                if (g == pinNet.end())
                    throw AssemblerError(AssemblerErrorReason::PinNotExposed, {sname + "." + comp + "." + sig},
                                         "TasAssembler: stimulus target " + sname + "." + comp + "." + sig +
                                         " is wired by no connection of its stage");
                cards += pwm_card(sname, comp, g->second, refNode, st.at("waveform"), d);
                emittedInStage.insert(i);
            }
            if (!cards.empty()) {
                const auto ends = subcktText.rfind("\n.ends ");
                if (ends == std::string::npos)
                    throw std::logic_error("TasAssembler: stage '" + sname + "' subcircuit has no .ends line");
                subcktText.insert(ends + 1, cards);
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
    std::set<std::string> outputTerminals;
    for (const auto& [g, kind] : groupKind)
        if (kind == "externalPort" && groupDir[g] == "output" && group_node(g) != "0") outputTerminals.insert(g);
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
            // Several outputs: the terminal is joined to its outputs[] entry (and operating-point load) BY NAME, as the
            // TAS schema name-joins rails; the external ports are visited in name order, which need not be the
            // declared order (PMP20330 V5 / V3V3, ABT #3049). The load element takes the outputs[] index, so Rload<i>
            // is outputs[i]. One output: the one terminal is that output, whatever its name.
            size_t k = 0;
            if (nOutputs > 1) {
                const std::optional<size_t> joined = output_index_of_terminal(g, outputTerminals, dreq.at("outputs"));
                if (joined) k = *joined;
                else
                    throw AssemblerError(AssemblerErrorReason::MissingField, {"inputs.designRequirements.outputs[" + g + "]"},
                                         "TasAssembler: the design states several outputs, and none is named after the "
                                         "output terminal '" + g + "' (nor are the terminals numbered Vout, Vout2, ...)");
            }
            if (k == 0) outputNode = node;   // primary output (outputs[0]) drives the vout meas
            std::vector<UnloadedOutput> unloaded;
            os << emit_load_card(node, tasDoc.at("inputs"), k, unloaded);
            if (report) report->unloadedOutputs.insert(report->unloadedOutputs.end(), unloaded.begin(), unloaded.end());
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
    {
        const json stimuli = sim.value("stimulus", json::array());
        for (size_t i = 0; i < stimuli.size(); ++i) {
            const json& st = stimuli.at(i);
            const json& wf = st.at("waveform");
            if (isNodeStimulus.at(i)) {
                if (!emittedInStage.count(i))   // its stage was not rendered into the deck
                    throw AssemblerError(AssemblerErrorReason::StimulusTargetNotFound,
                                         {"simulation.stimulus[" + std::to_string(i) + "].target"},
                                         "TasAssembler: node stimulus of stage '" + st.at("stage").get<std::string>() +
                                         "' targets a stage rendered into no subcircuit of the deck");
                continue;
            }
            const std::string stage = st.at("stage").get<std::string>();
            const std::string comp = st.at("component").get<std::string>();
            const std::string sig = st.at("signal").get<std::string>();   // schema-required on a stimulus
            fsw = wf.at("frequency").get<double>();          // schema-required on a pwmWaveform
            fswKnown = true;
            const PwmDrive& d = pwmDrive.at(i);
            if (in_stage_reference(d)) {
                if (!emittedInStage.count(i))   // its stage was not rendered into the deck
                    throw AssemblerError(AssemblerErrorReason::PinNotExposed, {stage + "." + comp + "." + sig},
                                         "TasAssembler: stimulus target " + stage + "." + comp + "." + sig +
                                         " is in no stage rendered into the deck");
                continue;
            }
            auto it = pinPort.find({stage, comp, sig});
            if (it == pinPort.end())
                throw AssemblerError(AssemblerErrorReason::PinNotExposed, {stage + "." + comp + "." + sig},
                                     "TasAssembler: stimulus target " + stage + "." + comp + "." + sig +
                                     " is not exposed on a stage port");
            std::string refNode = "0";
            if (d.kind == "node") {
                if (!groupKind.count(d.refA))
                    throw AssemblerError(AssemblerErrorReason::StimulusReferenceNotFound,
                                         {"simulation.stimulus[" + std::to_string(i) + "].waveform.reference"},
                                         "TasAssembler: stimulus reference node '" + d.refA + "' names no "
                                         "inter-stage connection or external port");
                refNode = group_node(d.refA);
            }
            os << pwm_card(stage, comp, node_for_stage_port(stage, it->second), refNode, wf, d);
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
        throw AssemblerError(AssemblerErrorReason::NoReferencePeriod, leftOutControllers,
                             "TasAssembler: cannot determine a reference period — the deck has no pwm "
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
    // AssemblyOptions::initialStateMode (ruling 165): OPERATING_POINT_HELD states the same .ic lines without uic, so ngspice
    // solves the operating point with those nodes held, then runs the transient from it.
    if (options.initialStateMode == InitialStateMode::OPERATING_POINT_HELD && !useIc)
        throw AssemblerError(AssemblerErrorReason::InvalidAssemblyOption, {"initialStateMode"},
                             "TasAssembler: initialStateMode OPERATING_POINT_HELD needs initial conditions to hold, and the "
                             "document states none");
    if (options.initialStateMode == InitialStateMode::OPERATING_POINT_HELD)
        for (size_t i = 0; i < initialConditions.size(); ++i)
            if (initialConditions.at(i).contains("current"))
                throw AssemblerError(AssemblerErrorReason::InvalidAssemblyOption,
                                     {"simulation.initialConditions[" + std::to_string(i) + "].current"},
                                     "TasAssembler: under initialStateMode OPERATING_POINT_HELD ngspice solves the operating "
                                     "point and reads no winding's IC=; a stated winding current would be left out");
    if (useIc && report) report->initialStateMode = options.initialStateMode;
    // A part's own VCC regulator is a limited current: above its level and at its limit the law has no slope, and with
    // only capacitors on the net ngspice accepts a DC operating point at any voltage (-4.5e10 V was seen). .nodeset is the
    // first guess of that solve only; under uic there is no such solve.
    if (!skipsOperatingPoint)
        for (const auto& [node, voltage] : supplyGuesses) {
            std::ostringstream v;
            v.precision(17);   // the guess sits half a tolerance under the regulated level
            v << ".nodeset v(" << node << ")=" << voltage << "\n";
            os << v.str();
        }
    // A node is either an inter-stage group / external-port name, or "<stage>.<net>" for a net INSIDE a
    // stage's subcircuit (e.g. an isolated rail that has no external port): the stage is instantiated as
    // X<stage>, and ngspice addresses its internal node as X<stage>.<net>.
    // The .ic rule (Alf 2026-12-05 / 2026-12-06, with the KLU solver): an ngspice deck states a node's .ic only when
    // the node owns a DIAGONAL entry of the MNA matrix. For every .ic node ngspice needs that entry (CKTic); Sparse
    // creates it when missing, KLU (kNgspiceMatrixSolverOption) cannot ("KLU mode cannot create a new element ... for
    // .ic") and the run aborts at load. Which nodes have one is decided from the assembled netlist with ngspice's own
    // device stamps (netlist_nodes): a node any R / C / diode / switch / semiconductor terminal touches has it (the
    // input rail, a switch node, a diode-only node); a node reached only through inductors, voltage sources and
    // controlled-source branches does not (the CLLC's pri_top / sec_p, between two inductors). A real deck's rshunt
    // option (options card below) puts a resistor on EVERY node, so there every node has
    // one. What a dropped .ic loses: under uic ngspice computes no operating point and reads a node's .ic only as the
    // devices' initial state (capacitor, diode, semiconductor junction voltages -- all diagonal-owning devices) and as
    // the first Newton guess; a node without a diagonal entry feeds no such initial state. A dropped node is named in
    // a deck comment AND listed in AssemblyReport::droppedInitialConditions with the typed reason (NoMatrixDiagonal).
    // The LTspice dialect has no KLU and keeps every .ic. A current through an inductor is stated as the inductor's IC=
    // (initial currents, above), never as node voltages. A node named by the TAS (or an input-source node) that the
    // netlist does not have is refused (InitialConditionNodeNotFound): ngspice would create a dangling node for it.
    const NetlistNodes deckNodes = useIc ? netlist_nodes(os.str()) : NetlistNodes{};
    const bool everyNodeHasDiagonal = lt || deckHasRealComponent;   // LTspice: no KLU; real: rshunt on every node
    auto emit_ic = [&](const std::string& deckNode, double voltage, const std::string& field) {
        const std::string key = to_lower(deckNode);
        if (deckNodes.all.count(key) == 0)
            throw AssemblerError(AssemblerErrorReason::InitialConditionNodeNotFound, {field},
                                 "TasAssembler: " + field + " names node '" + deckNode + "', which the assembled "
                                 "netlist does not have");
        if (everyNodeHasDiagonal || deckNodes.withDiagonal.count(key)) {
            os << ".ic v(" << deckNode << ")=" << voltage << "\n";
            return;
        }
        os << "* .ic v(" << deckNode << ")=" << voltage
           << " not stated: the node has no diagonal matrix entry (TasAssembler .ic rule)\n";
        if (report)
            report->droppedInitialConditions.push_back(
                DroppedInitialCondition{deckNode, field, voltage, InitialConditionDropReason::NoMatrixDiagonal});
    };
    for (size_t icIndex = 0; icIndex < initialConditions.size(); ++icIndex) {
        const json& ic = initialConditions.at(icIndex);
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
        emit_ic(deckNode, ic.at("voltage").get<double>(),
                "simulation.initialConditions[" + std::to_string(icIndex) + "].node");
    }
    // Under uic ngspice computes no operating point: every capacitor starts at the difference of the .ic
    // values of its two nodes, and a node without one counts as 0 V — a DC SOURCE node included. A cap from
    // the input rail (the AHB's blocking cap Cb, Vin to cb_mid) then started at −V(cb_mid) instead of
    // Vin − V(cb_mid). State every DC source's level, as the ngspice manual prescribes for uic.
    if (skipsOperatingPoint)
        for (const auto& n : dcSourceNodes) emit_ic(n, vin, "inputs.designRequirements.inputVoltage (source node " + n + ")");

    // Gear integration + tight tolerances tame the stiff ideal diodes; both ngspice and LTspice accept these
    // option names + the Gear method.
    os << ".options reltol=" << deck_relative_tolerance(inputType, dreq) << " abstol=1e-9 vntol=" << kDeckVoltageTolerance << " method=gear";
    // DeviceCurrents::SAVED: every device's terminal current as an @dev[key] vector (@s.<inst>.<sw>[i], @d...[id],
    // @c...[i], @r...[i], @l...[i], @m...[id]) — the data the per-component waveform extraction reads. Written as
    // explicit `.save` lines after this card (device_current_saves), not `.options savecurrents`, which also asks a
    // VDMOS for the ib it does not have (ruling 177 of ABT #3049). ngspice-only.
    const bool saveDeviceCurrents = !lt && deviceCurrents == DeviceCurrents::SAVED;
    const std::vector<std::string> deviceCurrentSaves =
        saveDeviceCurrents ? device_current_saves(os.str()) : std::vector<std::string>{};
    // The KLU matrix solver (kNgspiceMatrixSolverOption): ngspice-only, LTspice rejects it.
    if (!lt) os << " " << kNgspiceMatrixSolverOption;
    // SRC: the full-bridge rectifier's secondary floats on its junctions while the diodes are off (cfg::
    // kSrcJunctionGmin). Keyed on the topology the components declare, like PSHB's shunt below; gmin is a
    // per-circuit option and goes away with the circuit.
    if (deck_declares_topology(tasDoc, "seriesResonantConverter")) os << " gmin=" << cfg::kSrcJunctionGmin;
    if (deckHasRealComponent) {
        // Real-deck convergence aids (ABT #33): rshunt = node-to-ground DC
        // reference that breaks a stiff MKF_MODEL core's near-singular branch; itl4 lets
        // the transient grind through a hard point instead of collapsing to "timestep too small". These apply
        // to the whole deck (every node), so a topology that needs a per-node DC path on its IDEAL deck must
        // NOT bolt them on here — it would detune the pinned ideal results; use a deck-local bleed resistor in
        // the brick instead (see e.g. Psfb). No cshunt is emitted: the ABT #3512 sweep showed every real
        // deck settles without it.
        const json in = cfg::object_of(tasDoc.at("inputs"));
        os << " rshunt=" << cfg::node_shunt_res(in)
           << " itl4="   << cfg::tran_iter_limit(in);
    }
    os << "\n";
    if (saveDeviceCurrents) {
        // `.save all` keeps every node voltage and branch current, as savecurrents did when the deck had no .save
        os << ".save all\n";
        // one line per device, as savecurrents wrote them: .save @m.x1.m1[id] @m.x1.m1[is] @m.x1.m1[ig]
        std::string device;
        for (const auto& v : deviceCurrentSaves) {
            const std::string d = v.substr(0, v.find('['));
            if (d != device) { os << (device.empty() ? "" : "\n") << ".save"; device = d; }
            os << " " << v;
        }
        if (!device.empty()) os << "\n";
    }
    os << ".tran " << maxStep << " " << stopTime << " 0 " << maxStep << (skipsOperatingPoint ? " uic" : "") << "\n";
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
    if (!unusedControllerSettings.empty()) {
        std::vector<std::string> f;
        for (const auto& ref : unusedControllerSettings) f.push_back("controllers." + ref);
        throw AssemblerError(AssemblerErrorReason::InvalidAssemblyOption, f,
                             "TasAssembler: the controller settings name no catalogue controller this deck renders");
    }
    if (!unusedStandIns.empty()) {
        std::vector<std::string> f;
        for (const auto& ref : unusedStandIns) f.push_back("semiconductorStandIns." + ref);
        throw AssemblerError(AssemblerErrorReason::InvalidAssemblyOption, f,
                             "TasAssembler: the semiconductor stand-ins name no semiconductor this deck lowers");
    }
    if (report)
        for (auto& b : report->bomOnlyControllers)
            if (const auto it = clockRangeStatus.find({b.stage, b.component}); it != clockRangeStatus.end())
                b.frequencyRangeStatus = it->second;
    return os.str();
}

// ---- device_current_saves (ruling 177 of ABT #3049) ---------------------------------------------------------------
namespace {

struct NetlistScope {
    std::vector<std::vector<std::string>> lines;            // this level's cards, tokenised, lower case
    std::map<std::string, const NetlistScope*> subckts;     // subcircuits defined at this level
    std::map<std::string, std::string> models;              // .model cards at this level: name -> lower-case card
    const NetlistScope* parent = nullptr;
    std::vector<std::unique_ptr<NetlistScope>> owned;
};

std::vector<std::string> netlist_tokens(const std::string& card) {
    // a '(' / ')' / '=' / ',' separates like blanks (`.model m vdmos(vto=1` -> m vdmos vto 1)
    std::vector<std::string> t;
    std::string cur;
    for (char ch : card) {
        if (std::isspace(static_cast<unsigned char>(ch)) || ch == '(' || ch == ')' || ch == ',') {
            if (!cur.empty()) t.push_back(cur);
            cur.clear();
        } else {
            cur += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
    }
    if (!cur.empty()) t.push_back(cur);
    return t;
}

const std::string* find_model(const NetlistScope* s, const std::string& name) {
    for (; s; s = s->parent) {
        auto it = s->models.find(name);
        if (it != s->models.end()) return &it->second;
    }
    return nullptr;
}

const NetlistScope* find_subckt(const NetlistScope* s, const std::string& name) {
    for (; s; s = s->parent) {
        auto it = s->subckts.find(name);
        if (it != s->subckts.end()) return it->second;
    }
    return nullptr;
}

[[noreturn]] void device_currents_unknown(const std::string& device, const std::string& why) {
    throw AssemblerError(AssemblerErrorReason::DeviceCurrentsUnknown, {device},
                         "TasAssembler: the terminal currents of '" + device + "' cannot be saved: " + why);
}

// The current keys ngspice's ask table offers for an m-device with this model card (`.model name type params`).
std::vector<const char*> mos_current_keys(const std::string& device, const std::string& model) {
    const auto t = netlist_tokens(model);
    if (t.size() < 3) device_currents_unknown(device, "its .model card states no type");
    const std::string& type = t[2];
    if (type == "vdmos") return {"id", "is", "ig"};   // vdmos.c: no ib
    if (type != "nmos" && type != "pmos") device_currents_unknown(device, "model type '" + type + "' is not a MOSFET type");
    int level = 1;   // ngspice's default MOS level
    static const std::regex levelRe(R"((?:^|[\s(,])level\s*=\s*([0-9.eE+-]+))");
    std::smatch m;
    if (std::regex_search(model, m, levelRe)) {
        try { level = static_cast<int>(std::stod(m[1].str())); }
        catch (const std::exception&) { device_currents_unknown(device, "its model's level '" + m[1].str() + "' is not a number"); }
    }
    switch (level) {
        case 1: case 2: case 3: case 6: case 9: return {"id", "is", "ig", "ib"};   // mos1/2/3/6/9
        case 8: case 49: case 14: case 54: return {"id"};                          // bsim3 / bsim4
        default: device_currents_unknown(device, "MOS model level " + std::to_string(level) + " is not mapped");
    }
}

// The model name of an m-device card: the first token after at least three nodes that names a .model in scope.
const std::string* mos_model_of(const std::vector<std::string>& card, const NetlistScope* scope,
                                             const std::string& device) {
    for (size_t k = 4; k < card.size(); ++k) {
        if (card[k].find('=') != std::string::npos) break;
        if (const auto* m = find_model(scope, card[k])) return m;
    }
    device_currents_unknown(device, "no .model card of its model is in the netlist");
}

// The subcircuit an x-card instantiates: the last token before any `params:` / name=value token.
std::string subckt_of(const std::vector<std::string>& card) {
    size_t end = card.size();
    for (size_t k = 1; k < card.size(); ++k)
        if (card[k] == "params:" || card[k].find('=') != std::string::npos) { end = k; break; }
    // `name = value` tokenises as name, =value / = : drop a trailing parameter name
    while (end > 1 && end < card.size() && (card[end].front() == '=')) --end;
    return end >= 2 ? card[end - 1] : std::string();
}

void collect_device_saves(const NetlistScope* scope, const std::string& path, std::vector<std::string>& out,
                          int depth) {
    if (depth > 64) device_currents_unknown(path, "subcircuits nest deeper than 64 levels (a recursive definition?)");
    for (const auto& card : scope->lines) {
        const std::string& name = card[0];
        const char letter = name[0];
        // ngspice's flattened name: first letter, '.', the instance path, '.', the card's own name
        const std::string flat = path.empty() ? name : std::string(1, letter) + "." + path + "." + name;
        auto save = [&](std::initializer_list<const char*> keys) {
            for (const char* k : keys) out.push_back("@" + flat + "[" + k + "]");
        };
        switch (letter) {
            case 'x': {
                const std::string sub = subckt_of(card);
                const NetlistScope* def = find_subckt(scope, sub);
                if (!def) device_currents_unknown(flat, "it instantiates subcircuit '" + sub + "', which the netlist does not define");
                collect_device_saves(def, path.empty() ? name : path + "." + name, out, depth + 1);
                break;
            }
            case 'm':
                for (const char* k : mos_current_keys(flat, *mos_model_of(card, scope, flat)))
                    out.push_back("@" + flat + "[" + k + "]");
                break;
            case 'j': save({"id", "is", "ig", "igd"}); break;
            case 'q': save({"ic", "ie", "ib", "is"}); break;
            case 'd': save({"id"}); break;
            case 'r': case 'c': case 'l': case 'b': case 'f': case 'g': case 'w': case 's': save({"i"}); break;
            case 'i': save({"current"}); break;
            default: break;   // v, e, h, k, a, t, ...: savecurrents saves nothing for them either
        }
    }
}

} // namespace

std::vector<std::string> device_current_saves(const std::string& netlist) {
    // cards: continuation lines joined, comments and the .control block dropped
    std::vector<std::string> cards;
    {
        std::istringstream in(netlist);
        std::string line;
        bool first = true, control = false;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (first) { first = false; continue; }   // the title
            const auto b = line.find_first_not_of(" \t");
            if (b == std::string::npos) continue;
            line = line.substr(b);
            std::string low = line;
            std::transform(low.begin(), low.end(), low.begin(), [](unsigned char ch) { return std::tolower(ch); });
            if (control) { if (low.rfind(".endc", 0) == 0) control = false; continue; }
            if (low.rfind(".control", 0) == 0) { control = true; continue; }
            if (line[0] == '*') continue;
            if (line[0] == '+') {
                if (cards.empty()) throw std::runtime_error("device_current_saves: a continuation line opens the netlist");
                cards.back() += " " + line.substr(1);
                continue;
            }
            cards.push_back(line);
        }
    }
    NetlistScope root;
    std::vector<NetlistScope*> stack{&root};
    for (const auto& c : cards) {
        auto t = netlist_tokens(c);
        if (t.empty()) continue;
        NetlistScope* cur = stack.back();
        const std::string& w = t[0];
        if (w == ".subckt") {
            if (t.size() < 2) throw std::runtime_error("device_current_saves: a .subckt card names no subcircuit");
            cur->owned.push_back(std::make_unique<NetlistScope>());
            NetlistScope* s = cur->owned.back().get();
            s->parent = cur;
            cur->subckts[t[1]] = s;
            stack.push_back(s);
        } else if (w == ".ends") {
            if (stack.size() == 1) throw std::runtime_error("device_current_saves: .ends without .subckt");
            stack.pop_back();
        } else if (w == ".include" || w == ".inc" || w == ".lib") {
            device_currents_unknown(c, "the netlist pulls in a file whose devices it cannot see");
        } else if (w == ".model") {
            if (t.size() < 3) throw std::runtime_error("device_current_saves: a .model card states no name and type");
            std::string low = c;
            std::transform(low.begin(), low.end(), low.begin(), [](unsigned char ch) { return std::tolower(ch); });
            cur->models[t[1]] = low;
        } else if (w[0] == '.') {
            continue;
        } else {
            cur->lines.push_back(std::move(t));
        }
    }
    if (stack.size() != 1) throw std::runtime_error("device_current_saves: a .subckt has no .ends");
    std::vector<std::string> out;
    collect_device_saves(&root, "", out, 0);
    return out;
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity) {
    return tas_to_spice(tasDoc, fidelity, CIAS::SpiceDialect::Ngspice, AssemblyOptions{});
}

// The catalogue URIs are resolved in memory, for this call only (ABT #2705): the resolved document is a
// local here and is neither written nor returned.
std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const std::string& catalogueDir) {
    if (catalogueDir.empty()) return tas_to_ngspice(tasDoc, fidelity);
    return tas_to_spice(resolve_catalogue_uris(tasDoc, catalogueDir), fidelity, CIAS::SpiceDialect::Ngspice,
                        AssemblyOptions{});
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const std::string& catalogueDir) {
    if (catalogueDir.empty()) return tas_to_ltspice(tasDoc, fidelity);
    return tas_to_spice(resolve_catalogue_uris(tasDoc, catalogueDir), fidelity, CIAS::SpiceDialect::Ltspice,
                        AssemblyOptions{});
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options) {
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ngspice, options);
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options) {
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ltspice, options);
}

std::string tas_to_ngspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report) {
    report = AssemblyReport{};
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ngspice, options,
                        &report);
}

std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity, const AssemblyOptions& options,
                           AssemblyReport& report) {
    report = AssemblyReport{};
    const json doc = options.catalogueDir.empty() ? tasDoc : resolve_catalogue_uris(tasDoc, options.catalogueDir);
    return tas_to_spice(doc, fidelity, CIAS::SpiceDialect::Ltspice, options,
                        &report);
}

// Second backend: the SAME assembled circuit rendered in the LTspice dialect. Proves the CIAS→backend
// boundary is simulator-agnostic, not ngspice-shaped (see tests/test_ltspice_backend.cpp).
std::string tas_to_ltspice(const json& tasDoc, const PEAS::Fidelity& fidelity) {
    return tas_to_spice(tasDoc, fidelity, CIAS::SpiceDialect::Ltspice, AssemblyOptions{});
}

} // namespace Kirchhoff
