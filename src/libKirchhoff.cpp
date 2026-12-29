// libKirchhoff — the Emscripten/embind WASM surface for Kirchhoff. A THIN binding layer: every function
// is Kirchhoff::api::* (the shared string-in/string-out JSON facade in KirchhoffApi.hpp). The same facade
// is what MKF / WebLibMKF link natively, so the browser module and the native consumers expose the exact
// same methods with the exact same JSON contract — one API, two front-ends.
//
// Build: emscripten only. CMake target `libKirchhoff` (KIRCHHOFF_BUILD_WASM). ngspice is linked into this
// module (ENABLE_NGSPICE=ON) so the browser can both design AND simulate.

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <optional>
#include <stdexcept>
#include <string>

#include "KirchhoffApi.hpp"

namespace {

// A Uint8Array copied into a std::string ONCE: a typed_memory_view over the string's own buffer and a
// single TypedArray.set(), i.e. one bulk memcpy across the JS/WASM boundary. em::vecFromJSArray went
// element by element (one JS->WASM round trip per byte, ~74 ns/byte: ~15 s for the 202.7 MB capacitor
// shard) and was then copied twice more (vector -> string). Mirrors Kelvin's bytes_of (libKelvin.cpp,
// Kelvin b86fe3f), which is file-local there and so cannot be reused from a header.
std::string bytes_of(const emscripten::val& bytes) {
    const size_t n = bytes["length"].as<size_t>();
    std::string out(n, '\0');
    emscripten::val view(emscripten::typed_memory_view(n, reinterpret_cast<unsigned char*>(out.data())));
    view.call<void>("set", bytes);
    return out;
}

// The analysis junction temperature [degC] a DATASHEET semiconductor is lowered at
// (Kirchhoff::AssemblyOptions::junctionTemperature), as JS passes it: a number states it; null / undefined state none
// (no default temperature: SAS then refuses every DATASHEET semiconductor, SasErrorReason
// JunctionTemperatureNotStated, reported in the api's coded "Exception: ..." envelope). Anything else is a caller
// error and throws.
std::optional<double> junction_temperature_of(const emscripten::val& t) {
    if (t.isNull() || t.isUndefined()) return std::nullopt;
    if (!t.isNumber())
        throw std::invalid_argument("junctionTemperature must be a number (degC), null or undefined");
    return t.as<double>();
}

}  // namespace

EMSCRIPTEN_BINDINGS(kirchhoff) {
    namespace em = emscripten;
    namespace api = Kirchhoff::api;
    // per-topology design entry point (topology passed as an arg — the whole 24-row table in one binding)
    em::function("design_tas", &api::design_tas);
    // design + the FULL analytical waveforms (per-magnetic MAS::OperatingPoint, out-of-band from the TAS)
    em::function("design_tas_full", &api::design_tas_full);
    em::function("unused_settings", &api::unused_settings);
    // generic assemble -> deck, and run the deck (ngspice-in-wasm)
    // Each run-or-assemble export has a second form (embind overloads by argument count) whose LAST argument is the
    // analysis junction temperature (junction_temperature_of): the forms without it state none.
    em::function("generate_ngspice_circuit",
                 static_cast<std::string (*)(const std::string&, const std::string&)>(&api::generate_ngspice_circuit));
    em::function("generate_ngspice_circuit",
                 em::optional_override([](std::string tas, std::string fidelity, em::val junctionTemperature) {
                     return api::generate_ngspice_circuit(tas, fidelity, std::string(), api::LeakageProviderJson(),
                                                          junction_temperature_of(junctionTemperature));
                 }));
    em::function("generate_ltspice_circuit", &api::generate_ltspice_circuit);
    em::function("simulate_ngspice",
                 static_cast<std::string (*)(const std::string&, const std::string&)>(&api::simulate_ngspice));
    em::function("simulate_ngspice",
                 em::optional_override([](std::string tas, std::string fidelity, em::val junctionTemperature) {
                     return api::simulate_ngspice(tas, fidelity, std::string(), api::LeakageProviderJson(),
                                                  junction_temperature_of(junctionTemperature));
                 }));
    // raw .ac deck -> complex sweep (cross-engine verification, Hertz ABT #299)
    em::function("run_ngspice_ac", &api::run_ngspice_ac);
    // the extract surface (MKF simulate_and_extract trio replacement) + diagnostics + the adviser's Inputs
    em::function("extract_operating_point",
                 static_cast<std::string (*)(const std::string&, const std::string&, const std::string&,
                                             const std::string&)>(&api::extract_operating_point));
    em::function("extract_operating_point",
                 em::optional_override([](std::string tas, std::string engine, std::string magnetic,
                                          std::string fidelity, em::val junctionTemperature) {
                     return api::extract_operating_point(tas, engine, magnetic, fidelity,
                                                         junction_temperature_of(junctionTemperature));
                 }));
    em::function("topology_waveforms", &api::topology_waveforms);
    // per-component V/I (switches, diodes, caps, resistors) from one ngspice run
    em::function("component_waveforms",
                 static_cast<std::string (*)(const std::string&, const std::string&, const std::string&)>(
                     &api::component_waveforms));
    em::function("component_waveforms",
                 em::optional_override([](std::string tas, std::string fidelity, std::string window,
                                          em::val junctionTemperature) {
                     return api::component_waveforms(tas, fidelity, window,
                                                     junction_temperature_of(junctionTemperature));
                 }));
    // realize requirements-derived datasheet models (real conduction) onto a spec-designed TAS
    em::function("realize_tas", &api::realize_tas);
    // Kelvin component sourcing: candidate lists per seed + bind a chosen part (DATASHEET fidelity).
    em::function("select_components", &api::select_components);
    em::function("bind_part", &api::bind_part);
    // Browser sourcing (no FS): load prebuilt shard bytes, then select over the loaded families.
    // Shard bytes are BINARY, so kelvin_load_shard takes a Uint8Array (not a std::string, whose
    // embind marshalling is UTF-8 and would corrupt bytes >= 0x80). kelvin_select args are UTF-8
    // JSON, so plain strings are fine.
    em::function("kelvin_load_shard",
                 em::optional_override([](std::string family, em::val bytes) {
                     return api::kelvin_load_shard(family, bytes_of(bytes));
                 }));
    em::function("kelvin_shard_format_version", &api::kelvin_shard_format_version);
    em::function("kelvin_select", &api::kelvin_select);
    em::function("kelvin_seed_request", &api::kelvin_seed_request);  // kh.kelvinSeedRequest (ABT #3693)
    em::function("cross_reference_string", &api::cross_reference_string);  // kh.crossReference
    em::function("diagnostics", &api::diagnostics);
    em::function("main_magnetic_inputs", &api::main_magnetic_inputs);
    // the one-shot Wizard entry point
    em::function("process_converter", &api::process_converter);
    // spec -> magnetic MAS::Inputs for any topology (incl. "common_mode_choke"), no TAS round-trip
    em::function("design_magnetic_inputs", &api::design_magnetic_inputs);
    em::function("design_magnetics", &api::design_magnetics);
    // the CMC one-shot (calculate_cmc_inputs replacement): {"inputs", "cmcDiagnostics"}
    em::function("design_cmc", &api::design_cmc);
    // the DMC one-shot (calculate_dmc_inputs) + its "help me" LC sizing (propose_dmc_design)
    em::function("design_dmc", &api::design_dmc);
    em::function("propose_dmc_design", &api::propose_dmc_design);
    // PFC "I know the design" conduction-mode hint (legacy webMKF determine_pfc_mode)
    em::function("determine_pfc_mode", &api::determine_pfc_mode);
    // the current-transformer one-shot (process_current_transformer replacement)
    em::function("design_current_transformer", &api::design_current_transformer);
    // AC line range + bulk capacitor (or its ripple) -> the DC range an off-line converter is designed for
    em::function("design_offline_input", &api::design_offline_input);
    // CMC EMI/waveform sims (simulate_cmc_ideal_waveforms + simulate_cmc_lisn_waveforms)
    em::function("simulate_cmc_ideal_waveforms", &api::simulate_cmc_ideal_waveforms);
    em::function("simulate_cmc_lisn_waveforms", &api::simulate_cmc_lisn_waveforms);
    // DMC EMI/attenuation sims (simulate_dmc_waveforms + verify_dmc_attenuation)
    em::function("simulate_dmc_waveforms", &api::simulate_dmc_waveforms);
    em::function("verify_dmc_attenuation", &api::verify_dmc_attenuation);
    em::function("generate_cmc_ngspice_circuit", &api::generate_cmc_ngspice_circuit);
    em::function("generate_dmc_ngspice_circuit", &api::generate_dmc_ngspice_circuit);
}
