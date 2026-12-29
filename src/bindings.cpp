// PyKirchhoff — pybind11 module exposing the Kirchhoff orchestrator (design + generic TAS->deck assembly).
#include <pybind11/pybind11.h>
#include <pybind11_json/pybind11_json.hpp>
#include "Kirchhoff.hpp"     // umbrella: most design_<topo>/build_<topo>_tas + the TAS assembler
#include "FidelityJson.hpp"
// Topologies whose headers are not (yet) pulled into the Kirchhoff.hpp umbrella:
#include "Clllc.hpp"
#include "Pfc.hpp"
#include "Vienna.hpp"
#include "NgspiceRunner.hpp" // in-process libngspice runner (run_ngspice_console)
#include "KirchhoffApi.hpp" // string/JSON facade (run_ngspice_ac)
#include "Cmc.hpp"           // common-mode choke — component designer (MAS::Inputs, no TAS)
#include "Dmc.hpp"           // differential-mode choke — component designer + LC propose
#include "OfflineInput.hpp"
#include "CurrentTransformer.hpp"  // current transformer — component designer
#include "ConverterExtract.hpp"  // main_magnetic_inputs — the adviser's MAS::Inputs from a TAS
#include "JsonUtil.hpp"      // strip_nulls — schema-valid serialization of typed MAS objects
#include "KirchhoffApi.hpp"  // api::select_components / api::bind_part (Kelvin sourcing facade)
#include "CrossRef.hpp"      // kelvin::crossref — deterministic substitute ranker (no LLM)
#include "CatalogueResolver.hpp"  // CatalogueUriException -> PyKirchhoff.CatalogueUriError
#include "ApiError.hpp"      // the api's coded error envelope + KirchhoffError

#include <cstring>
#include <optional>
#include <type_traits>

namespace py = pybind11;
using json = nlohmann::json;

namespace {

// PyKirchhoff.KirchhoffError: every Kirchhoff refusal reaches Python as this one class, carrying the api error
// envelope's fields as attributes: code (KirchhoffErrorCode name, "UNCLASSIFIED" for an uncoded exception),
// codeNumber (its number), data (dict of the code's numeric fields) and message. str(exc) is the message.
// It subclasses RuntimeError (what a string-api refusal raised before) AND ValueError (what pybind11 raised for
// a typed binding's std::invalid_argument, KirchhoffError's C++ base), so existing except clauses still catch it.
// Created once, never freed: a static py::object would be destroyed after the interpreter.
py::handle kirchhoff_error_type;

void set_kirchhoff_error(const json& err) {
    py::object exc = py::reinterpret_borrow<py::object>(kirchhoff_error_type)(err.at("message").get<std::string>());
    exc.attr("code") = err.at("code").get<std::string>();
    exc.attr("codeNumber") = err.at("codeNumber").get<int>();
    exc.attr("data") = err.at("data");
    exc.attr("message") = err.at("message").get<std::string>();
    PyErr_SetObject(kirchhoff_error_type.ptr(), exc.ptr());
}

// A string-api result: the parsed JSON, or a raised KirchhoffError built from the "Exception: {error}" envelope.
json unwrap_api(const std::string& r) {
    if (r.rfind(Kirchhoff::api::kErrorPrefix, 0) == 0) {
        set_kirchhoff_error(json::parse(r.substr(std::strlen(Kirchhoff::api::kErrorPrefix))).at("error"));
        throw py::error_already_set();
    }
    return json::parse(r);
}

}  // namespace

// Bind design_<name>_tas(spec) -> TAS document, mirroring the C++
// build_<name>_tas(design_<name>(spec)) pipeline. One line per topology.
#define BIND_DESIGN(name)                                                                     \
    m.def("design_" #name "_tas",                                                             \
          [](const json& tasInputs) {                                                         \
              return Kirchhoff::build_##name##_tas(Kirchhoff::design_##name(tasInputs));       \
          },                                                                                   \
          py::arg("tas_inputs"),                                                              \
          "Design a " #name " for the given spec and return its full TAS topology document "  \
          "(dict). Pass the result to tas_to_ngspice() to get a runnable deck.")

// semiconductor_stand_ins: {component: SemiconductorStandIn}; a key that is not a str or a value that is not a
// SemiconductorStandIn raises (pybind11 cast error), never dropped.
static std::map<std::string, SAS::SemiconductorStandIn> py_stand_ins(const py::dict& d) {
    std::map<std::string, SAS::SemiconductorStandIn> out;
    for (const auto& [k, v] : d) out.emplace(k.cast<std::string>(), v.cast<SAS::SemiconductorStandIn>());
    return out;
}

PYBIND11_MODULE(PyKirchhoff, m) {
    m.doc() = R"pbdoc(
PyKirchhoff — design and simulate power converters from a high-level spec.

Workflow (JSON in, JSON / text out):

    import PyKirchhoff, subprocess
    spec = {
        "designRequirements": {
            "efficiency": 1.0,
            "inputVoltage": {"minimum": 45.6, "nominal": 48, "maximum": 50.4},
            "switchingFrequency": {"nominal": 100000},
            "outputs": [{"name": "out", "voltage": {"nominal": 12}}],
        },
        "operatingPoints": [{"inputVoltage": 48, "outputs": [{"power": 24}]}],
    }
    tas  = PyKirchhoff.design_flyback_tas(spec)                  # 1+2: design & assemble
    deck = PyKirchhoff.tas_to_ngspice(tas, {"origin": "REQUIREMENTS"})  # 3: ngspice deck
    open("flyback.cir", "w").write(deck)
    subprocess.run(["ngspice", "-b", "flyback.cir"])            # prints the measured Vout

All quantities are SI units (V, A, W, Hz). The deck is self-contained: it runs
the transient analysis and measures the output, so `ngspice -b deck.cir` prints Vout.
There is one design_<topology>_tas(spec) per supported topology (see below); the
assembly/simulate steps (tas_to_ngspice / tas_to_ltspice) are topology-agnostic.
)pbdoc";

    {
        py::module_ builtins = py::module_::import("builtins");
        py::dict ns;
        ns["__module__"] = "PyKirchhoff";
        ns["__doc__"] = "A Kirchhoff refusal. Switch on .code (KirchhoffErrorCode name; 'UNCLASSIFIED' for an\n"
                        "uncoded one) or .codeNumber and read .data (the code's numeric fields; for a *_REFUSAL code\n"
                        "{'reason': the family's reason name, e.g. AssemblerErrorReason.NoReferencePeriod.name,\n"
                        "'fields': [...]}); .message is for people.";
        kirchhoff_error_type = builtins.attr("type")("KirchhoffError",
            py::make_tuple(builtins.attr("RuntimeError"), builtins.attr("ValueError")), ns).release();
        m.attr("KirchhoffError") = py::reinterpret_borrow<py::object>(kirchhoff_error_type);
        // A typed binding (design_<topo>_tas, ...) that throws a C++ KirchhoffError raises the same class.
        // A family's typed refusal (AssemblerError, CtasConversionError, CAS / SAS / RAS / MAS / CIAS conversion errors) raises
        // it too, with code *_REFUSAL and data {'reason': enumerator name, 'fields': [...]} (ABT #2730). A typed
        // binding's CatalogueUriException keeps raising PyKirchhoff.CatalogueUriError (its translator runs first).
        py::register_exception_translator([](std::exception_ptr p) {
            try {
                if (p) std::rethrow_exception(p);
            } catch (...) {
                std::optional<json> err = Kirchhoff::api::coded_error();
                if (!err) throw;
                set_kirchhoff_error(*err);
            }
        });
        // The reason enums, so a script compares e.data['reason'] with a named constant (Enum.Value.name).
        auto bind_reasons = [&](const char* pyName, auto* tag) {
            using E = std::remove_pointer_t<decltype(tag)>;
            py::enum_<E> en(m, pyName);
            for (const auto& [name, value] : Kirchhoff::api::reason_values(tag)) en.value(name, value);
        };
        bind_reasons("AssemblerErrorReason", static_cast<Kirchhoff::AssemblerErrorReason*>(nullptr));
        bind_reasons("CtasConversionReason", static_cast<CTAS::CtasConversionReason*>(nullptr));
        bind_reasons("FrequencyRangeStatus", static_cast<CTAS::FrequencyRangeStatus*>(nullptr));   // derivedControllerValues[]
        bind_reasons("StrapTie", static_cast<CTAS::CtasContext::StrapTie*>(nullptr));   // derivedControllerValues[].oscillatorSelectTie
        bind_reasons("ModePinLevel", static_cast<CTAS::CtasContext::ModePinLevel*>(nullptr));   // derivedControllerValues[].modePinLevel
        bind_reasons("ConfigurationStrapKind", static_cast<CTAS::ConfigurationStrap::Kind*>(nullptr));   // derivedControllerValues[].configurationStraps[].kind
        bind_reasons("SlopeRampKind", static_cast<CTAS::SlopeRamp::Kind*>(nullptr));   // derivedControllerValues[].slopeRamp.kind
        bind_reasons("UnsimulatedFunction", static_cast<CTAS::UnsimulatedFunction*>(nullptr));   // derivedControllerValues[].unsimulatedPins
        bind_reasons("AasConversionReason", static_cast<AAS::AasConversionReason*>(nullptr));   // ANALOG_CONVERSION_REFUSAL
        bind_reasons("CasErrorReason", static_cast<CAS::CasErrorReason*>(nullptr));
        bind_reasons("EsrSource", static_cast<CAS::EsrSource*>(nullptr));   // assemble_ngspice()['capacitorEsr'][].source
        bind_reasons("SasErrorReason", static_cast<SAS::SasErrorReason*>(nullptr));
        // assemble_ngspice()['semiconductorModels'][].bodyDiode / .diode .currentSource, and [].standIn
        bind_reasons("FitCurrentSource", static_cast<SAS::FitCurrentSource*>(nullptr));
        bind_reasons("SemiconductorStandIn", static_cast<SAS::SemiconductorStandIn*>(nullptr));
        // tas_to_ngspice / assemble_ngspice initial_state_mode, and assemble_ngspice()['initialStateMode'] (ruling 165)
        bind_reasons("InitialStateMode", static_cast<Kirchhoff::InitialStateMode*>(nullptr));
        bind_reasons("RasErrorReason", static_cast<RAS::RasErrorReason*>(nullptr));
        bind_reasons("MasErrorReason", static_cast<MAS::MasErrorReason*>(nullptr));
        // ['chipBeads'][].dcCurrentEffect, .capacitorPlace, .dcResistanceSource
        bind_reasons("BeadDcCurrentEffect", static_cast<MAS::BeadDcCurrentEffect*>(nullptr));
        bind_reasons("BeadCapacitorPlace", static_cast<MAS::BeadCapacitorPlace*>(nullptr));
        bind_reasons("BeadDcResistanceSource", static_cast<MAS::BeadDcResistanceSource*>(nullptr));
        bind_reasons("CiasConversionReason", static_cast<CIAS::CiasConversionReason*>(nullptr));
        bind_reasons("CatalogueUriReason", static_cast<Kirchhoff::CatalogueUriError*>(nullptr));
        bind_reasons("KirchhoffErrorCode", static_cast<Kirchhoff::KirchhoffErrorCode*>(nullptr));
    }

    // --- design_<topology>_tas: every topology with a design + build_tas pair ---
    BIND_DESIGN(flyback);
    BIND_DESIGN(boost);
    BIND_DESIGN(buck);
    BIND_DESIGN(forward);
    BIND_DESIGN(two_switch_forward);
    BIND_DESIGN(sepic);
    BIND_DESIGN(cuk);
    BIND_DESIGN(inverting_buck_boost);
    BIND_DESIGN(two_switch_flyback);
    BIND_DESIGN(active_clamp_flyback);
    BIND_DESIGN(half_bridge);
    BIND_DESIGN(full_bridge);
    BIND_DESIGN(lcc);
    BIND_DESIGN(zeta);
    BIND_DESIGN(push_pull);
    BIND_DESIGN(psfb);
    BIND_DESIGN(ahb);
    BIND_DESIGN(acf);
    BIND_DESIGN(fsbb);
    BIND_DESIGN(llc);
    BIND_DESIGN(cllc);
    BIND_DESIGN(clllc);
    BIND_DESIGN(src);
    BIND_DESIGN(dab);
    BIND_DESIGN(isolated_buck);
    BIND_DESIGN(isolated_buck_boost);
    BIND_DESIGN(weinberg);
    BIND_DESIGN(pfc);
    BIND_DESIGN(vienna);
    BIND_DESIGN(pshb);

    // --- generic, topology-agnostic assemble -> deck (two SPICE dialects) ---
    // A catalogue URI the assembler cannot resolve raises PyKirchhoff.CatalogueUriError (a RuntimeError)
    // carrying .reason (the first failure's reason: Malformed / UnknownCatalogue / NotFound / Ambiguous) and
    // .failures ([{component, uri, reason, matches}], every unresolved URI of the document).
    static py::object catalogueUriError =
        py::reinterpret_borrow<py::object>(py::exception<Kirchhoff::CatalogueUriException>(
            m, "CatalogueUriError", PyExc_RuntimeError));
    py::register_exception_translator([](std::exception_ptr p) {
        try {
            if (p) std::rethrow_exception(p);
        } catch (const Kirchhoff::CatalogueUriException& e) {
            py::list fails;
            for (const auto& f : e.failures()) {
                py::dict d;
                d["component"] = f.component; d["uri"] = f.uri;
                d["reason"] = Kirchhoff::to_string(f.reason); d["matches"] = f.matches;
                fails.append(d);
            }
            py::object inst = catalogueUriError(e.what());
            inst.attr("reason") = Kirchhoff::to_string(e.reason());
            inst.attr("failures") = fails;
            PyErr_SetObject(catalogueUriError.ptr(), inst.ptr());
        }
    });

    // A Python leakage provider (ABT #2705): callable(record: dict, frequency: float) -> list[float], one
    // primary-referred short-circuit leakage per secondary; it raises when it cannot compute. None -> no provider.
    // scripts/pyom_leakage.py builds one from PyOpenMagnetics.
    static auto py_values = [](const py::object& r) {
        std::vector<double> v;
        for (const py::handle& x : py::iter(r)) v.push_back(x.cast<double>());
        return v;
    };
    // The analysis junction temperature [degC] a DATASHEET semiconductor is lowered at (AssemblyOptions). The caller
    // states it; None = not stated (no default temperature): SAS then refuses every DATASHEET semiconductor
    // (SasErrorReason JunctionTemperatureNotStated). Ideal semiconductors never read it.
    static auto py_optional_number = [](const py::object& t) -> std::optional<double> {
        if (t.is_none()) return std::nullopt;
        return t.cast<double>();
    };
    auto py_leakage_provider = [](const py::object& f) -> Kirchhoff::LeakageProvider {
        if (f.is_none()) return {};
        return [f](const json& record, double hz) { return py_values(f(record, hz)); };
    };

    m.def("tas_to_ngspice",
          [py_leakage_provider](const json& tas, const json& fidelity, const std::string& catalogueDir,
                                const py::object& leakageProvider, const py::object& junctionTemperature,
                                const py::object& sampleTimeConstant, const json& controllerSettings,
                                const py::dict& standIns, Kirchhoff::InitialStateMode initialStateMode) {
              Kirchhoff::AssemblyOptions o{catalogueDir, py_leakage_provider(leakageProvider),
                                           py_optional_number(junctionTemperature)};
              o.sampleTimeConstant = py_optional_number(sampleTimeConstant);
              o.controllers = Kirchhoff::controller_settings_from_json(controllerSettings);
              o.semiconductorStandIns = py_stand_ins(standIns);
              o.initialStateMode = initialStateMode;
              return Kirchhoff::tas_to_ngspice(tas, PEAS::fidelity_from_json(fidelity), o);
          },
          py::arg("tas"), py::arg("fidelity"), py::arg("catalogue_dir") = std::string(),
          py::arg("leakage_provider") = py::none(), py::arg("junction_temperature") = py::none(),
          py::arg("sample_time_constant") = py::none(), py::arg("controller_settings") = json::object(),
          py::arg("semiconductor_stand_ins") = py::dict(),
          py::arg("initial_state_mode") = Kirchhoff::InitialStateMode::SKIP_OPERATING_POINT,
          "Assemble any TAS topology document into a runnable ngspice deck (string).\n"
          "fidelity selects the component models, e.g. {\"origin\": \"REQUIREMENTS\"} for an\n"
          "ideal-component deck (other origins: \"DATASHEET\", \"MKF_MODEL\").\n"
          "catalogue_dir: directory of the catalogue NDJSON files; brick components whose data is a URI\n"
          "'TAS/data/<catalogue>.ndjson?partNumber=<pn>[&manufacturer=<name>]' are resolved against it in\n"
          "memory (exact match on partNumber or reference, and on manufacturerInfo.name when stated). Raises CatalogueUriError when a URI cannot be resolved.\n"
          "leakage_provider: callable(record, frequency) -> [leakage per secondary, H, primary-referred\n"
          "short-circuit value], used for a common-mode choke that states no leakage (scripts/pyom_leakage.py).\n"
          "junction_temperature: the analysis junction temperature (degC) DATASHEET semiconductors are lowered\n"
          "at. No default: None states none, and a DATASHEET semiconductor is then refused (SAS\n"
          "JunctionTemperatureNotStated). Ideal semiconductors never read it.\n"
          "sample_time_constant: s, how fast the sample-and-hold of an emulated current sense (LM5117) follows its\n"
          "input. No default: None is refused for such a part (CTAS MissingSimulationSetting).\n"
          "controller_settings: {'<stage>.<component>': {'driveHigh': V, 'driveLow': V, 'vendorModelValues':\n"
          "{'<CTAS key>': value}}}, what neither a catalogue controller's record nor the circuit states.\n"
          "semiconductor_stand_ins: {'<component>': SemiconductorStandIn}, the stand-in a semiconductor runs with\n"
          "(DIODE_FORWARD_POINT: a diode without a forward curve, through its printed V_F at I_F; MOSFET_PRINTED_VALUES:\n"
          "a DATASHEET MOSFET as the VDMOS card from its printed V_GS(th), R_DS(on), R_G, C_iss/C_rss plus a gate-drain\n"
          "capacitor from its C_rss curve, rulings 142/169/171). SAS refuses one\n"
          "that does not apply to the part; a component no lowered semiconductor has raises AssemblerErrorReason\n"
          "InvalidAssemblyOption.\n"
          "initial_state_mode: an InitialStateMode, how a document with simulation.initialConditions starts.\n"
          "SKIP_OPERATING_POINT (default): .ic + uic, no operating point. OPERATING_POINT_HELD: the same .ic without uic;\n"
          "ngspice solves the operating point with those nodes held, then runs the transient (a failed solve fails the\n"
          "run, no fallback to uic). OPERATING_POINT_HELD without initial conditions, or with a stated winding current,\n"
          "raises AssemblerErrorReason InvalidAssemblyOption.");

    m.def("assemble_ngspice",
          [py_leakage_provider](const json& tas, const json& fidelity, const std::string& catalogueDir,
                                const py::object& leakageProvider, const py::object& junctionTemperature,
                                const py::object& sampleTimeConstant, const json& controllerSettings,
                                const py::dict& standIns, Kirchhoff::InitialStateMode initialStateMode) {
              Kirchhoff::AssemblyOptions o{catalogueDir, py_leakage_provider(leakageProvider),
                                           py_optional_number(junctionTemperature)};
              o.sampleTimeConstant = py_optional_number(sampleTimeConstant);
              o.controllers = Kirchhoff::controller_settings_from_json(controllerSettings);
              o.semiconductorStandIns = py_stand_ins(standIns);
              o.initialStateMode = initialStateMode;
              Kirchhoff::AssemblyReport report;
              std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::fidelity_from_json(fidelity), o, report);
              json list = json::array();
              for (const auto& b : report.bomOnlyControllers)
                  list.push_back(Kirchhoff::to_json(b));
              json derived = json::array();
              for (const auto& d : report.derivedControllerValues) derived.push_back(Kirchhoff::to_json(d));
              json dropped = json::array();
              for (const auto& d : report.droppedInitialConditions) dropped.push_back(Kirchhoff::to_json(d));
              json esr = json::array();
              for (const auto& c : report.capacitorEsr) esr.push_back(Kirchhoff::to_json(c));
              json beads = json::array();
              for (const auto& b : report.chipBeads) beads.push_back(Kirchhoff::to_json(b));
              json semis = json::array();
              for (const auto& m : report.semiconductorModels) semis.push_back(Kirchhoff::to_json(m));
              json unloaded = json::array();
              for (const auto& u : report.unloadedOutputs)
                  unloaded.push_back(json{{"output", u.name}, {"outputIndex", u.index}, {"node", u.node}});
              return json{{"deck", std::move(deck)}, {"bomOnlyControllers", std::move(list)},
                          {"derivedControllerValues", std::move(derived)},
                          {"droppedInitialConditions", std::move(dropped)},
                          {"capacitorEsr", std::move(esr)}, {"chipBeads", std::move(beads)},
                          {"semiconductorModels", std::move(semis)},
                          {"unloadedOutputs", std::move(unloaded)},
                          {"initialStateMode", report.initialStateMode
                                                   ? json(Kirchhoff::api::reason_name(*report.initialStateMode))
                                                   : json(nullptr)}};
          },
          py::arg("tas"), py::arg("fidelity"), py::arg("catalogue_dir") = std::string(),
          py::arg("leakage_provider") = py::none(), py::arg("junction_temperature") = py::none(),
          py::arg("sample_time_constant") = py::none(), py::arg("controller_settings") = json::object(),
          py::arg("semiconductor_stand_ins") = py::dict(),
          py::arg("initial_state_mode") = Kirchhoff::InitialStateMode::SKIP_OPERATING_POINT,
          "tas_to_ngspice that also reports what the assembly left out of the deck:\n"
          "{'deck': str, 'bomOnlyControllers': [{'stage', 'component', 'reason', 'missing'}]}.\n"
          "A role:control stage whose controllers cannot be lowered (no control law, not a shunt\n"
          "regulator / gate driver lowered from its record) is skipped and listed here; reason is the\n"
          "Kirchhoff BomOnlyReason name ('MissingBehavioralModel'). simulate_ngspice returns the same list.\n"
          "'derivedControllerValues': per rendered behavioural controller, the values read from the circuit\n"
          "(switchingFrequency, timing R/C, current-sense shunt(s) and R_i, a voltage-mode part's ramp).\n"
          "frequencyRangeStatus, in both lists, is a FrequencyRangeStatus name: 'OutsideRecommendedRange' when the clock the\n"
          "timing R/C give lies outside the sheet's range by less than its own printed frequency tolerance,\n"
          "'FrequencyRangeNotPrinted' when the sheet prints the equation but no range (computed, not checked).\n"
          "A bomOnlyControllers entry has it only when that controller's clock was read.\n"
          "derivedControllerValues[] also has 'oscillatorSelectTie' (a StrapTie name), 'modePinLevel' (a ModePinLevel\n"
          "name) and 'regulatedOutputVoltage' (V_REF x the feedback divider, V); null when not read.\n"
          "'configurationStraps': [{'pin', 'kind', 'resistor'}], the strap on each electrical.configurationPins pin\n"
          "(kind a ConfigurationStrapKind name; resistor {'stage', 'component', 'value'} for ResistorToGround, else null).\n"
          "'droppedInitialConditions': [{'node', 'field', 'voltage', 'reason'}], each node voltage the .ic rule\n"
          "did not state; reason is the Kirchhoff InitialConditionDropReason name ('NoMatrixDiagonal').\n"
          "'capacitorEsr': [{'stage', 'component', 'esr', 'source', 'esrFrequency', 'switchingFrequency'}], the ESR\n"
          "each DATASHEET capacitor was lowered with; source is an EsrSource name (ESR_FROM_DF: the maker's\n"
          "dissipation factor at esrFrequency, not a value at the switching frequency).\n"
          "'chipBeads': [{'stage', 'component', 'dcResistance', 'dcResistanceSource', 'sections': [{'inductance',\n"
          "'resistance'}], 'capacitorPlace', 'capacitance', 'impedancePoints', 'resistanceOnlyPoints', 'frequencyMin',\n"
          "'frequencyMax', 'impedanceFrequencyMax', 'cornersInsideCurve', 'withinTarget', 'rmsImpedanceError',\n"
          "'maxImpedanceError', 'dcCurrentEffect'}], the model each DATASHEET chip bead was fitted with and its relative\n"
          "|Z| error over the maker's whole curve. capacitorPlace is a BeadCapacitorPlace name (NONE: capacitance None),\n"
          "dcResistanceSource a BeadDcResistanceSource name, dcCurrentEffect a BeadDcCurrentEffect name.\n"
          "'semiconductorModels': [{'stage', 'component', 'standIn', 'bodyDiode', 'diode', 'diodePoint'}], the diode model\n"
          "each DATASHEET semiconductor was lowered with. bodyDiode / diode (present when fitted): {'forwardCurrentMin',\n"
          "'forwardCurrentMax', 'currentSource' (a FitCurrentSource name; BODY_DIODE_CURVE_LAST_POINT: the curve's last\n"
          "drawn point, the record states no body-diode current), 'curveTemperature', 'maxRelativeError',\n"
          "'saturationCurrent', 'emissionCoefficient', 'seriesResistance'}. diodePoint (the DIODE_FORWARD_POINT stand-in):\n"
          "{'forwardVoltage', 'forwardCurrent', 'saturationCurrent', 'emissionCoefficient', 'seriesResistance'}; standIn\n"
          "is a SemiconductorStandIn name or None. printedMosfet (the MOSFET_PRINTED_VALUES stand-in): {'thresholdVoltage',\n"
          "'onResistance', 'onResistanceVgs', 'transconductance', 'inputCapacitance', 'reverseTransferCapacitance',\n"
          "'capacitanceMeasurementVds', 'gateSourceCapacitance', 'gateResistance', 'subthresholdSlope',\n"
          "'gateDrainCapacitance': [{'voltage' (V_DG), 'capacitance'}], 'minimumDrainSourceCapacitance'}.\n"
          "'unloadedOutputs': [{'output', 'outputIndex', 'node'}], each output whose operating point states 0 A: no\n"
          "load element; node is where its voltage is read.\n"
          "'initialStateMode': the InitialStateMode name the deck starts with when it states initial conditions\n"
          "(initial_state_mode), None for a deck without any.");

    py::enum_<Kirchhoff::NgspiceRunStatus>(m, "NgspiceRunStatus",
                                           "How an ngspice run ended (decide on this, never on the console text).")
        .value("COMPLETED", Kirchhoff::NgspiceRunStatus::COMPLETED)
        .value("TIMESTEP_TOO_SMALL", Kirchhoff::NgspiceRunStatus::TIMESTEP_TOO_SMALL)
        .value("SINGULAR_MATRIX", Kirchhoff::NgspiceRunStatus::SINGULAR_MATRIX)
        .value("ABORTED", Kirchhoff::NgspiceRunStatus::ABORTED)
        .value("FATAL_ERROR", Kirchhoff::NgspiceRunStatus::FATAL_ERROR)
        .value("EXITED_WITH_ERROR", Kirchhoff::NgspiceRunStatus::EXITED_WITH_ERROR)
        .value("TIMED_OUT", Kirchhoff::NgspiceRunStatus::TIMED_OUT)
        .value("NO_DATA", Kirchhoff::NgspiceRunStatus::NO_DATA)
        .value("STATE_RESET_FAILED", Kirchhoff::NgspiceRunStatus::STATE_RESET_FAILED)
        .value("DECK_LOAD_FAILED", Kirchhoff::NgspiceRunStatus::DECK_LOAD_FAILED);

    // A run that stops short raises NgspiceRunError (a RuntimeError) carrying .status and .console.
    static py::object ngspiceRunError =
        py::reinterpret_borrow<py::object>(py::exception<Kirchhoff::NgspiceRunError>(
            m, "NgspiceRunError", PyExc_RuntimeError));
    py::register_exception_translator([](std::exception_ptr p) {
        try {
            if (p) std::rethrow_exception(p);
        } catch (const Kirchhoff::NgspiceRunError& e) {
            py::object inst = ngspiceRunError(e.what());
            inst.attr("status") = py::cast(e.status());
            inst.attr("console") = e.console();
            PyErr_SetObject(ngspiceRunError.ptr(), inst.ptr());
        }
    });

    m.def("run_ngspice_console",
          [](const std::string& deck, double timeout) {
              return Kirchhoff::run_ngspice_console(deck, timeout);
          },
          py::arg("deck"), py::arg("timeout") = 600.0,
          "Run an ngspice deck IN-PROCESS via the integrated libngspice, executing its\n"
          "`.control … .endc` block (run/meas/wrdata), and return the captured console\n"
          "output. The in-process replacement for `ngspice -b <deck>` — no external\n"
          "binary. Parse `.meas` results from the returned text. Raises NgspiceRunError\n"
          "(with .status, a NgspiceRunStatus, and .console) when the run did not complete:\n"
          "ngspice still prints .meas values over a window an aborted run never reached.");

    m.def("run_ngspice_console_run",
          [](const std::string& deck, double timeout) {
              Kirchhoff::NgspiceConsoleRun r = Kirchhoff::run_ngspice_console_run(deck, timeout);
              py::dict d;
              d["status"] = py::cast(r.status);
              d["message"] = r.message;
              d["console"] = r.console;
              return d;
          },
          py::arg("deck"), py::arg("timeout") = 600.0,
          "Like run_ngspice_console, but a run that stops short is returned, not raised:\n"
          "{'status': NgspiceRunStatus, 'message': str, 'console': str}. Read .meas values\n"
          "only when status is COMPLETED.");

    m.def("run_ngspice_ac",
          [](const std::string& deck) { return unwrap_api(Kirchhoff::api::run_ngspice_ac(deck)); },
          py::arg("deck"),
          "Run a RAW .ac deck IN-PROCESS via the integrated libngspice and return the\n"
          "complex sweep: {success, error, frequenciesHz, vectors:{name:{re,im}}}.\n"
          "Cross-engine verification entry (Hertz ABT #299).");

    // --- the adviser's magnetic inputs from an assembled TAS: MAS::Inputs (designRequirements +
    //     operatingPoints) for the main magnetic. Feed to PyOpenMagnetics.calculate_advised_magnetics[_fast]
    //     to get a designed core+coil. This is the KH-native replacement for MKF's deleted
    //     design_magnetics_from_converter (design_<topo>_tas -> main_magnetic_inputs -> adviser). ---
    m.def("main_magnetic_inputs",
          [](const json& tas, const std::string& magnetic) {
              return Kirchhoff::strip_nulls(json(Kirchhoff::main_magnetic_inputs(tas, magnetic)));
          },
          py::arg("tas"), py::arg("magnetic") = std::string(""),
          "Extract a magnetic's MAS Inputs (designRequirements + operatingPoints) from an assembled TAS\n"
          "document (any design_<topo>_tas result). `magnetic` names which one (component name / BOM ref);\n"
          "'' picks the main magnetic (most windings). Multi-magnetic topologies (LLC/CLLC/CLLLC,\n"
          "SEPIC/Cuk/Zeta, PSFB/DAB) expose each magnetic separately. Pass the result to\n"
          "PyOpenMagnetics.calculate_advised_magnetics_fast(inputs, N, mode) to design a core+coil.");

    // --- per-magnetic FULL-waveform inputs (real ≥2-point time-domain samples), one entry per magnetic.
    //     main_magnetic_inputs carries processed stats only (waveform: null); for a 'custom'-shaped
    //     excitation (QRM valley-switching, resonant/bridge transformer legs) the adviser needs the real
    //     samples spliced in. This is the source the web BOM enriches from (analyticalWaveforms). Parity
    //     with the embind topology_waveforms. ---
    m.def("topology_waveforms",
          [](const json& tas) {
              json out = json::array();
              for (auto& m : Kirchhoff::topology_waveforms(tas))
                  out.push_back(json{{"name", m.name}, {"isMain", m.isMain},
                                     {"inputs", Kirchhoff::strip_nulls(json(m.inputs))}});
              return out;
          },
          py::arg("tas"),
          "Full-waveform MAS Inputs for EVERY magnetic in an assembled TAS: a list of\n"
          "{name, isMain, inputs} with real time-domain waveforms (unlike main_magnetic_inputs, which\n"
          "carries processed stats only). Use inputs.operatingPoints[].excitationsPerWinding to enrich a\n"
          "'custom'-shaped excitation before advising.");

    // --- common-mode choke: a COMPONENT designer, not a topology (no TAS document) ---
    m.def("design_cmc_inputs",
          [](const json& spec) {
              Kirchhoff::CmcDesign d = Kirchhoff::design_cmc(spec);
              json inputs = Kirchhoff::strip_nulls(json(Kirchhoff::build_cmc_inputs(d)));
              json diag;
              diag["computedInductance"] = d.computedInductance;
              diag["dominantFrequency"] = d.dominantFrequency;
              diag["dominantImpedance"] = d.dominantImpedance;
              return json{{"inputs", std::move(inputs)}, {"cmcDiagnostics", std::move(diag)}};
          },
          py::arg("spec"),
          "Design a common-mode choke from the wizard spec (operatingVoltage, operatingCurrent,\n"
          "lineFrequency, ambientTemperature, and one of: minimumImpedance[], targetInsertionLoss[],\n"
          "parasiticCap_pF+dvdt_V_ns, or desiredInductance). Returns {'inputs': <MAS Inputs dict\n"
          "(designRequirements + CM operating point) for the MagneticAdviser>, 'cmcDiagnostics':\n"
          "{computedInductance, dominantFrequency, dominantImpedance}}.");

    // --- differential-mode choke: component designer + LC "help me" sizing ---
    m.def("design_dmc_inputs",
          [](const json& spec) {
              Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
              json inputs = Kirchhoff::strip_nulls(json(Kirchhoff::build_dmc_inputs(d)));
              json diag;
              diag["computedInductance"] = d.computedInductance;
              diag["computedMinFrequency"] = d.computedMinFrequency;
              diag["computedMaxFrequency"] = d.computedMaxFrequency;
              diag["impedanceAtMinFrequency"] = d.computedImpedanceAtMinFreq;
              diag["numberWindings"] = d.numberOfWindings;
              return json{{"inputs", std::move(inputs)}, {"dmcDiagnostics", std::move(diag)}};
          },
          py::arg("spec"),
          "Design a differential-mode choke from the wizard spec (configuration, inputVoltage,\n"
          "operatingCurrent, lineFrequency, switchingFrequency?, ambientTemperature, and one of\n"
          "minimumImpedance[] / minimumInductance). Returns {'inputs': <MAS Inputs dict>,\n"
          "'dmcDiagnostics': {computedInductance, computedMin/MaxFrequency, impedanceAtMinFrequency,\n"
          "numberWindings}}.");
    m.def("propose_dmc_design", &Kirchhoff::propose_dmc_design, py::arg("spec"),
          "DMC 'help me with the design' LC sizing → {inductance, capacitance, cutoffFrequency,\n"
          "targetAttenuation_dB, peakCurrent, ...}. Re-call design_dmc_inputs with the proposed\n"
          "inductance as minimumInductance.");

    // --- current transformer: burden-resistor sensing 2-winding transformer ---
    m.def("design_offline_input", &Kirchhoff::design_offline_input, py::arg("spec"),
          "The DC range an off-line converter is designed for: {lineVoltage: {minimum, nominal, maximum} [V rms],\n"
          "lineFrequency, outputPower, efficiency} and one of bulkCapacitance / busRippleRatio ->\n"
          "{busVoltage: {minimum, nominal, maximum}, bulkCapacitance, busRippleRatio}.");
    m.def("design_current_transformer_inputs",
          [](const json& spec) {
              return Kirchhoff::strip_nulls(json(Kirchhoff::design_current_transformer(spec)));
          },
          py::arg("spec"),
          "Design a current transformer from the spec (waveformLabel, maximumPrimaryCurrentPeak,\n"
          "frequency, turnsRatio, burdenResistor, ambientTemperature, +optional secondaryDcResistance/\n"
          "dutyCycle/diodeVoltageDrop). Returns the MAS Inputs dict (2-winding transformer + sensing op).");

    // --- CMC EMI/waveform ngspice sims (require an ngspice-enabled build) ---
    m.def("simulate_cmc_ideal_waveforms",
          [](const json& spec, double inductance, double parasiticCap_pF, double dvdt_V_ns) {
              return Kirchhoff::simulate_cmc_ideal_waveforms(
                  Kirchhoff::design_cmc(spec), inductance, parasiticCap_pF, dvdt_V_ns);
          },
          py::arg("spec"), py::arg("inductance"), py::arg("parasitic_capacitance_pF") = 10.0,
          py::arg("dvdt_V_per_ns") = 50.0,
          "Per-winding CM ideal-waveform sim → {success, inputs:{operatingPoints}, converterWaveforms:[],\n"
          "cmcDiagnostics}. success:false (not a throw) when built without libngspice.");
    m.def("simulate_cmc_lisn_waveforms",
          [](const json& spec, double inductance) {
              return Kirchhoff::simulate_cmc_lisn_waveforms(Kirchhoff::design_cmc(spec), inductance);
          },
          py::arg("spec"), py::arg("inductance"),
          "CISPR LISN sweep over the spec impedance frequencies → {success, converterWaveforms:[{frequency,\n"
          "time, inputVoltage, windingCurrents, lisnVoltage, commonModeAttenuation, commonModeImpedance,\n"
          "theoreticalImpedance}]}.");
    m.def("simulate_dmc_waveforms",
          [](const json& spec, double inductance, double capacitance) {
              return Kirchhoff::simulate_dmc_waveforms(Kirchhoff::design_dmc(spec), inductance, capacitance);
          },
          py::arg("spec"), py::arg("inductance"), py::arg("capacitance") = 0.0,
          "DMC LC low-pass sim over the test frequencies (one SHARED filter cap: capacitance arg, else\n"
          "spec filterCapacitance, else fc = fsw/10 auto-size) → {success, converterWaveforms:[{frequency,\n"
          "time, inputVoltage, outputVoltage, inductorCurrent, dmAttenuation}], failedFrequencies?}.");
    m.def("verify_dmc_attenuation",
          [](const json& spec, double inductance, double capacitance) {
              return Kirchhoff::verify_dmc_attenuation(Kirchhoff::design_dmc(spec), inductance, capacitance);
          },
          py::arg("spec"), py::arg("inductance"), py::arg("capacitance") = 0.0,
          "Verify a DMC + filter cap meets the required attenuation (same filter as the sim) →\n"
          "[{frequency, requiredAttenuation, measuredAttenuation|None, theoreticalAttenuation, simulated,\n"
          "passed, message}]. capacitance 0 = auto-size from spec filterCapacitance / fsw.");

    m.def("tas_to_ltspice",
          [py_leakage_provider](const json& tas, const json& fidelity, const std::string& catalogueDir,
                                const py::object& leakageProvider, const py::object& junctionTemperature,
                                const py::object& sampleTimeConstant, const json& controllerSettings) {
              Kirchhoff::AssemblyOptions o{catalogueDir, py_leakage_provider(leakageProvider),
                                           py_optional_number(junctionTemperature)};
              o.sampleTimeConstant = py_optional_number(sampleTimeConstant);
              o.controllers = Kirchhoff::controller_settings_from_json(controllerSettings);
              return Kirchhoff::tas_to_ltspice(tas, PEAS::fidelity_from_json(fidelity), o);
          },
          py::arg("tas"), py::arg("fidelity"), py::arg("catalogue_dir") = std::string(),
          py::arg("leakage_provider") = py::none(), py::arg("junction_temperature") = py::none(),
          py::arg("sample_time_constant") = py::none(), py::arg("controller_settings") = json::object(),
          "Same assembly rendered in the LTspice dialect (a second SPICE backend).");

    // --- Kelvin component sourcing (real parts from the TAS DB, via the shared selector) ---
    auto unwrap = [](const std::string& r) -> json { return unwrap_api(r); };
    m.def("select_components",
          [unwrap](const json& tas, const std::string& data_dir, const std::string& cache_dir,
                   const json& options) {
              return unwrap(Kirchhoff::api::select_components(
                  tas.dump(), data_dir, cache_dir, options.is_null() ? "" : options.dump()));
          },
          py::arg("tas"), py::arg("data_dir"), py::arg("cache_dir") = std::string(),
          py::arg("options") = json::object(),
          "Kelvin sourcing: ranked candidate list per fillable component seed. Returns\n"
          "{components:[{ref,family,kind?,filled,mpn?|deferred?|error?,selection?}]}.");
    m.def("bind_part",
          [unwrap](const json& tas, const std::string& ref, const json& envelope) {
              return unwrap(Kirchhoff::api::bind_part(tas.dump(), ref, envelope.dump()));
          },
          py::arg("tas"), py::arg("ref"), py::arg("envelope"),
          "Stamp a chosen candidate envelope into a component (DATASHEET fidelity).");

    // --- parity with the embind surface the web app drives (web/src/kh.js) ---
    // These were reachable only from WASM, so a Python consumer (the MCP server)
    // could not offer the flows the browser already has. All four are thin
    // wrappers over the same KirchhoffApi facade embind calls.
    m.def("process_converter",
          [unwrap](const std::string& topology, const json& spec, const std::string& engine) {
              return unwrap(Kirchhoff::api::process_converter(topology, spec.dump(), engine));
          },
          py::arg("topology"), py::arg("spec"), py::arg("engine") = std::string("analytical"),
          "One-shot design: spec -> {topology, inputs, operatingPoint, diagnostics, tas}.\n"
          "Topology-dispatching entry point — the generic form of design_<topo>_tas.");

    m.def("simulate_ngspice",
          [unwrap](const json& tas, const json& fidelity, const std::string& catalogueDir,
                   const py::object& leakageProvider, const py::object& junctionTemperature) {
              Kirchhoff::api::LeakageProviderJson lp;
              if (!leakageProvider.is_none())
                  lp = [leakageProvider](const std::string& record, double hz) {
                      return py_values(leakageProvider(json::parse(record), hz));
                  };
              return unwrap(Kirchhoff::api::simulate_ngspice(tas.dump(), fidelity.dump(), catalogueDir, lp,
                                                             py_optional_number(junctionTemperature)));
          },
          py::arg("tas"), py::arg("fidelity") = json{{"origin", "REQUIREMENTS"}},
          py::arg("catalogue_dir") = std::string(), py::arg("leakage_provider") = py::none(),
          py::arg("junction_temperature") = py::none(),
          "Assemble and run a TAS through the IN-PROCESS libngspice, returning the parsed\n"
          "transient result rather than raw console text. catalogue_dir resolves catalogue URIs in\n"
          "memory (see tas_to_ngspice); an unresolved URI returns success False with\n"
          "catalogueUriFailures [{component, uri, reason, matches}].");

    m.def("component_waveforms",
          [unwrap](const json& tas, const json& fidelity, const json& window, const py::object& junctionTemperature) {
              return unwrap(Kirchhoff::api::component_waveforms(tas.dump(), fidelity.dump(), window.dump(),
                                                                py_optional_number(junctionTemperature)));
          },
          py::arg("tas"), py::arg("fidelity") = json{{"origin", "REQUIREMENTS"}},
          py::arg("window") = json::object(), py::arg("junction_temperature") = py::none(),
          "Per-component V/I (switches, diodes, caps, resistors) from ONE ngspice run →\n"
          "{engine, referencePeriod, components:[...]}. junction_temperature: as tas_to_ngspice's\n"
          "(degC, None = not stated: DATASHEET semiconductors are refused).");

    m.def("realize_tas",
          [unwrap](const json& tas) { return unwrap(Kirchhoff::api::realize_tas(tas.dump())); },
          py::arg("tas"),
          "Add requirements-derived datasheet models (real Rds(on)/Vf) to every semiconductor\n"
          "so a DATASHEET-fidelity deck renders real-conduction devices. Returns the new TAS.");

    m.def("extract_operating_point",
          [unwrap](const json& tas, const std::string& engine, const std::string& magnetic,
                   const json& fidelity, const py::object& junctionTemperature) {
              return unwrap(Kirchhoff::api::extract_operating_point(tas.dump(), engine, magnetic,
                                                                    fidelity.dump(),
                                                                    py_optional_number(junctionTemperature)));
          },
          py::arg("tas"), py::arg("engine") = std::string("analytical"),
          py::arg("magnetic") = std::string(""),
          py::arg("fidelity") = json{{"origin", "REQUIREMENTS"}},
          py::arg("junction_temperature") = py::none(),
          "A magnetic's MAS operating point, computed analytically or from an ngspice run.\n"
          "engine in {'analytical','ngspice'}; magnetic '' picks the main one. junction_temperature:\n"
          "as tas_to_ngspice's (degC, None = not stated: DATASHEET semiconductors are refused).");

    m.def("diagnostics", [unwrap](const json& tas) {
              return unwrap(Kirchhoff::api::diagnostics(tas.dump()));
          },
          py::arg("tas"), "Design diagnostics for an assembled TAS.");

    // Kelvin's per-COMPONENT selector (the entry point web/src/kh.js drives):
    // load a family's prebuilt index shard once, then rank against one
    // component's design requirements with converter context. Distinct from
    // select_components, which walks a whole TAS off the raw NDJSON catalogue.
    m.def("kelvin_load_shard",
          [unwrap](const std::string& family, const py::bytes& shard) {
              return unwrap(Kirchhoff::api::kelvin_load_shard(family, std::string(shard)));
          },
          py::arg("family"), py::arg("shard_bytes"),
          "Load a prebuilt .kidx index shard for a component family →\n"
          "{family, rowCount, buildId}. Required before kelvin_select on that family.");
    m.def("kelvin_select",
          [unwrap](const std::string& category, const json& requirements, const json& options) {
              return unwrap(Kirchhoff::api::kelvin_select(category, requirements.dump(),
                                                          options.dump()));
          },
          py::arg("category"), py::arg("requirements"), py::arg("options") = json::object(),
          "Rank one family's parts against the caller's requirements (forwarded to Kelvin\n"
          "untouched: a key Kelvin does not read is refused) → SelectionResult, or\n"
          "{error:'NoCandidates', rejections, ...}. Candidates carry the record's byte span,\n"
          "not the full envelope. For a component of a Kirchhoff TAS pass kelvin_seed_request.");
    m.def("kelvin_seed_request",
          [unwrap](const json& tas, const std::string& ref) {
              return unwrap(Kirchhoff::api::kelvin_seed_request(tas.dump(), ref));
          },
          py::arg("tas"), py::arg("ref"),
          "The Kelvin search requirements Kirchhoff builds from component `ref`'s seed in a TAS\n"
          "it designed (the seed without the keys that stay in the TAS for the simulation).");

    m.def("design_magnetic_inputs",
          [unwrap](const std::string& topology, const json& spec) {
              return unwrap(Kirchhoff::api::design_magnetic_inputs(topology, spec.dump()));
          },
          py::arg("topology"), py::arg("spec"),
          "spec -> the magnetic's MAS Inputs for ANY topology, WITHOUT carrying a TAS —\n"
          "the entry point the OpenMagnetics wizards consume.");

    m.def("design_magnetics",
          [unwrap](const std::string& topology, const json& spec, const std::string& engine) {
              return unwrap(Kirchhoff::api::design_magnetics(topology, spec.dump(), engine));
          },
          py::arg("topology"), py::arg("spec"), py::arg("engine"),
          "spec -> EVERY magnetic as complete MAS Inputs, with waveforms on every winding from the stated engine\n"
          "('analytical' | 'ngspice'): {topology, engine, unusedSettings, magnetics:[{name, isMain, inputs,\n"
          "waveformSamples, analyticalCurrentRms}]}. Refusals carry DESIGN_REFUSED, WAVEFORM_EXTRACTION_FAILED or\n"
          "WAVEFORM_MISSING, or a more specific code.");

    m.def("design_tas_full",
          [unwrap](const std::string& topology, const json& spec) {
              return unwrap(Kirchhoff::api::design_tas_full(topology, spec.dump()));
          },
          py::arg("topology"), py::arg("spec"),
          "Design and assemble in one call, returning the full document set.");

    m.def("unused_settings",
          [unwrap](const std::string& topology, const json& spec) {
              return unwrap(Kirchhoff::api::unused_settings(topology, spec.dump()));
          },
          py::arg("topology"), py::arg("spec"),
          "The names in spec['config'] this design never reads: it is made without them.\n"
          "An unknown name or a value of the wrong type raises instead (UNKNOWN_SETTING, SETTING_WRONG_TYPE).");

    m.def("determine_pfc_mode",
          [unwrap](const json& spec, double inductance) {
              return unwrap(Kirchhoff::api::determine_pfc_mode(spec.dump(), inductance));
          },
          py::arg("spec"), py::arg("inductance"),
          "Conduction mode (CCM/BCM/DCM) a PFC stage runs in for a given boost inductor.");

    // Kelvin's deterministic cross-reference ranker (no LLM) — header-only, and
    // Kelvin's own pybind module self-disables inside the Kirchhoff build, so it
    // is surfaced here rather than left WASM-only.
    m.def("cross_reference",
          [](const std::string& category, const json& original, const json& candidates,
             const json& options) {
              return kelvin::crossref::cross_reference_json(category, original, candidates, options);
          },
          py::arg("category"), py::arg("original"), py::arg("candidates"),
          py::arg("options") = json::object(),
          "Scored drop-in substitutes for an original part, ranked best-first →\n"
          "{category, original_verified, candidates:[{mpn, status, penalty, params, ...}]}.\n"
          "options: {original_verified: bool, max_results: int}.");
}

#undef BIND_DESIGN
