cmake_minimum_required(VERSION 3.15)
project(Kirchhoff VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (NOT CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
else()
    # For every target, the converter libraries of deps/ included: M_PI (off by default in MSVC's <cmath>), UTF-8
    # sources, and object files with more sections than the default limit (the generated types' templates).
    add_compile_definitions(_USE_MATH_DEFINES)
    add_compile_options(/utf-8 /bigobj)
endif()

# Emscripten disables C++ exception CATCHING by default (throws still abort). libKirchhoff's guarded()
# wrapper must actually catch, and it must be consistent across every TU (this lib + the submodule deps),
# so enable it globally for the WASM build at both compile and link. Applied before add_subdirectory so
# the submodule targets pick it up too. We use the NATIVE wasm EH (-fwasm-exceptions), NOT the legacy
# JS-based -fexceptions, because the in-browser ngspice (ENABLE_NGSPICE for wasm) is built with
# -fwasm-exceptions + -sSUPPORT_LONGJMP=wasm (WebLibMKF's recipe) and the two EH models cannot be mixed in
# one module — matching it here is what lets KH's wasm build link libngspice and simulate in the browser.
if (EMSCRIPTEN)
    add_compile_options(-fwasm-exceptions)
    add_link_options(-fwasm-exceptions -sSUPPORT_LONGJMP=wasm)
endif()

# PSMA-org sibling repos (PEAS/RAS/CAS/SAS/MAS/CIAS) are git submodules under deps/.
# After cloning Kirchhoff: `git submodule update --init` to fetch them.
set(PSMA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/deps" CACHE PATH "Directory holding the PSMA-org sibling repos (submodules)")

# Pull in the per-family converter libs + the CIAS circuit converter (tests/pybind off here).
# CTAS_BUILD_TESTS / AAS_BUILD_TESTS must be OFF: the latest CTAS builds its round-trip tests by
# add_subdirectory("../CIAS"), which would define the CIAS target a SECOND time (Kirchhoff adds CIAS
# itself below) → "target CIAS already exists". Kirchhoff doesn't run the sibling repos' own test suites.
foreach(opt RAS_BUILD_TESTS RAS_BUILD_PYBIND CAS_BUILD_TESTS CAS_BUILD_PYBIND
            SAS_BUILD_TESTS SAS_BUILD_PYBIND MAS_BUILD_PYBIND CIAS_BUILD_TESTS CIAS_BUILD_PYBIND
            AAS_BUILD_TESTS CTAS_BUILD_TESTS)
    set(${opt} OFF CACHE BOOL "" FORCE)
endforeach()

include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/PinnedQuicktype.cmake")
add_subdirectory("${PSMA_ROOT}/RAS"      "${CMAKE_BINARY_DIR}/RAS")
add_subdirectory("${PSMA_ROOT}/CAS"      "${CMAKE_BINARY_DIR}/CAS")
add_subdirectory("${PSMA_ROOT}/SAS"      "${CMAKE_BINARY_DIR}/SAS")
add_subdirectory("${PSMA_ROOT}/AAS"      "${CMAKE_BINARY_DIR}/AAS")
add_subdirectory("${PSMA_ROOT}/CTAS"     "${CMAKE_BINARY_DIR}/CTAS")
add_subdirectory("${PSMA_ROOT}/MAS/kirchhoff" "${CMAKE_BINARY_DIR}/MAS")
add_subdirectory("${PSMA_ROOT}/CIAS"     "${CMAKE_BINARY_DIR}/CIAS")

# Kelvin — the shared TAS component selector (KH consumes it via src/KelvinBridge.cpp). Embedded
# build: only its `kelvin` static lib (tests/CLI/pybind self-disable when not top-level). It reuses
# the nlohmann target created above and PEAS from deps/. Location overridable with -DKELVIN_DIR.
set(KELVIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/deps/Kelvin" CACHE PATH "Path to the Kelvin checkout")
if (NOT EXISTS "${KELVIN_DIR}/CMakeLists.txt")
    set(KELVIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Kelvin")  # sibling checkout fallback
endif()
set(KELVIN_PEAS_DIR "${PSMA_ROOT}/PEAS/src" CACHE PATH "" FORCE)
add_subdirectory("${KELVIN_DIR}" "${CMAKE_BINARY_DIR}/Kelvin")

# In-process ngspice runner (libngspice shared-library API, src/NgspiceRunner.cpp with ENABLE_NGSPICE).
# Always Kirchhoff's own bundled ngspice (cmake/BundledNgspice.cmake: ngspice 47, KLU + XSPICE, patches/ngspice/),
# never a system or prebuilt libngspice: NGSPICE_LIB / NGSPICE_INCLUDE_DIR are a configure error.
# NATIVE: ON by default, linked as a shared library with an RPATH. WASM (emscripten): OFF by default (the plain
# kirchhoff.js has no simulator); -DENABLE_NGSPICE=ON builds the same ngspice with emconfigure and links it
# statically into kirchhoff.js (the web engine, build-wasm-ng). -DENABLE_NGSPICE=OFF: the runner throws.
if (EMSCRIPTEN)
    option(ENABLE_NGSPICE "Build the in-process libngspice runner (bundled ngspice, compiled to WASM)" OFF)
else()
    option(ENABLE_NGSPICE "Build the in-process libngspice runner (bundled ngspice)" ON)
endif()
# The bundled ngspice is built with its autotools configure and linked as libngspice.so (cmake/BundledNgspice.cmake):
# a Linux, Windows (MSVC, with the DLL itself built by MSYS2's MinGW-w64) or emscripten build. Elsewhere stop at configure instead of failing half-way through the build.
if (ENABLE_NGSPICE AND NOT EMSCRIPTEN AND NOT WIN32 AND NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "ENABLE_NGSPICE=ON builds Kirchhoff's bundled ngspice, which is supported on Linux, Windows "
                        "and emscripten only; this target is ${CMAKE_SYSTEM_NAME}. Configure with -DENABLE_NGSPICE=OFF "
                        "(the in-process runner then throws \"built without libngspice\").")
endif()
if (DEFINED NGSPICE_LIB OR DEFINED NGSPICE_INCLUDE_DIR)
    message(FATAL_ERROR "NGSPICE_LIB / NGSPICE_INCLUDE_DIR are not used: Kirchhoff builds and links its own "
                        "ngspice (cmake/BundledNgspice.cmake), native and WASM. Drop them (and remove a stale "
                        "CMakeCache.txt that carries them).")
endif()
if (ENABLE_NGSPICE)
    include(cmake/BundledNgspice.cmake)
endif()

# The converter-waveform DSP (FFT, create_waveform, sampled/processed/harmonics, complete_excitation)
# is NOT re-implemented in Kirchhoff — it lives once in MKF's self-contained WaveformProcessor (extracted
# out of Inputs.cpp; depends only on the MAS types + std, no magnetics/Settings). Kirchhoff compiles that
# single file directly (no dependency on the rest of MKF). MKF is vendored as the deps/MKF git submodule
# (pinned to a specific OpenMagnetics/MKF commit) so a fresh clone is reproducible: run
#   git submodule update --init deps/MKF
# MKF_DIR defaults to that submodule but stays overridable — point it at a live local MKF checkout for
# co-development (e.g. -DMKF_DIR=/home/alf/OpenMagnetics/MKF).
set(MKF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/deps/MKF" CACHE PATH "Path to the MKF checkout (for the shared WaveformProcessor)")
set(MKF_WAVEFORM_PROCESSOR "${MKF_DIR}/src/processors/WaveformProcessor.cpp")
# Fail configure with a clear message instead of a cryptic mid-compile "file not found" when MKF_DIR does
# not point at a real checkout (e.g. the submodule was never initialised).
if (NOT EXISTS "${MKF_WAVEFORM_PROCESSOR}")
    message(FATAL_ERROR
        "MKF WaveformProcessor not found:\n  ${MKF_WAVEFORM_PROCESSOR}\n"
        "Kirchhoff compiles this one self-contained MKF file for its converter-waveform DSP. "
        "Initialise the submodule ('git submodule update --init deps/MKF') or point "
        "-DMKF_DIR=<path-to-MKF-checkout> at a local MKF clone.")
endif()

# The core is compiled ONCE as object files and archived twice (ABT #3015):
#   * kirchhoff       = core + the in-process ngspice runner: every native test/demo and external static
#                       consumer (Faraday links libkirchhoff.a) keeps the whole library, unchanged.
#   * kirchhoff_core  = core WITHOUT the runner: linked by libKirchhoffApi (which compiles the runner itself and
#                       EXPORTS it) and by the PyKirchhoff extension (which takes the runner from libKirchhoffApi).
# So in a Python process there is ONE runner -- one set of libngspice callbacks, one initialisation state and one
# run lock -- however many modules (PyKirchhoff, PyOpenMagnetics) reach the one libngspice.
# kirchhoff_usage carries the usage requirements both archives (and their objects) share.
add_library(kirchhoff_usage INTERFACE)
add_library(kirchhoff_core_objs OBJECT src/Flyback.cpp src/Boost.cpp src/Buck.cpp src/Forward.cpp src/TwoSwitchForward.cpp src/Sepic.cpp src/Cuk.cpp src/Zeta.cpp src/InvertingBuckBoost.cpp src/Interleave.cpp src/TwoSwitchFlyback.cpp src/ActiveClampFlyback.cpp src/HardSwitchedBridge.cpp src/Lcc.cpp src/Fcml.cpp src/PushPull.cpp src/Psfb.cpp src/Ahb.cpp src/Acf.cpp src/Fsbb.cpp src/Pshb.cpp src/Dab.cpp src/IsolatedBuck.cpp src/IsolatedBuckBoost.cpp src/Weinberg.cpp src/Llc.cpp src/Src.cpp src/Cllc.cpp src/Clllc.cpp src/RangeTurnsRatio.cpp src/Pfc.cpp src/Vienna.cpp src/Cmc.cpp src/CmcSim.cpp src/Dmc.cpp src/DmcSim.cpp src/CurrentTransformer.cpp src/OfflineInput.cpp src/TasAssembler.cpp src/EmbeddedSchema.cpp src/EmbeddedSchemaRas.cpp src/EmbeddedSchemaCas.cpp src/EmbeddedSchemaSas.cpp src/RectifierDiode.cpp src/CatalogueResolver.cpp src/Analytical.cpp src/ConverterAnalytical.cpp src/ConverterExtract.cpp src/PeriodicState.cpp src/ComponentWaveforms.cpp src/DatasheetModels.cpp src/KelvinBridge.cpp src/WaveformCompare.cpp "${MKF_WAVEFORM_PROCESSOR}")
target_link_libraries(kirchhoff_core_objs PUBLIC kirchhoff_usage)
add_library(kirchhoff_ngspice_runner_objs OBJECT src/NgspiceRunner.cpp)
target_link_libraries(kirchhoff_ngspice_runner_objs PUBLIC kirchhoff_usage)
# Only the runner's public API (KH_RUNNER_API in NgspiceRunner.hpp) leaves libKirchhoffApi; the rest stays hidden.
set_target_properties(kirchhoff_ngspice_runner_objs PROPERTIES
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON POSITION_INDEPENDENT_CODE ON)
set_target_properties(kirchhoff_core_objs PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(kirchhoff_core STATIC $<TARGET_OBJECTS:kirchhoff_core_objs>)
target_link_libraries(kirchhoff_core PUBLIC kirchhoff_usage)
add_library(kirchhoff STATIC $<TARGET_OBJECTS:kirchhoff_core_objs> $<TARGET_OBJECTS:kirchhoff_ngspice_runner_objs>)
target_link_libraries(kirchhoff PUBLIC kirchhoff_usage)
set_target_properties(kirchhoff_core kirchhoff PROPERTIES LINKER_LANGUAGE CXX)
target_include_directories(kirchhoff_usage INTERFACE src)
# The PSMA/MAS/json dependency headers are marked SYSTEM so the -Wall/-Wextra enabled below reports only
# Kirchhoff's OWN code, not warnings inside generated/vendored dependency headers (e.g. MAS.hpp).
target_include_directories(kirchhoff_usage SYSTEM INTERFACE
    "${PSMA_ROOT}/PEAS/src"
    "${PSMA_ROOT}/RAS/src" "${PSMA_ROOT}/CAS/src" "${PSMA_ROOT}/SAS/src"
    "${PSMA_ROOT}/AAS/src" "${PSMA_ROOT}/CTAS/src"
    "${PSMA_ROOT}/MAS/src" "${PSMA_ROOT}/CIAS/src"
    # MAS.hpp (the single generated MAS::Topology enum, used by src/Topology.hpp) is exported by
    # MAS_kirchhoff but does `#include "json.hpp"`, so consumers also need the nlohmann single-header
    # dir on the path (MAS_kirchhoff keeps that PRIVATE).
    "${nlohmann_json_SOURCE_DIR}/include/nlohmann")
# MKF's src/ — only for the shared WaveformProcessor's own includes ("processors/WaveformProcessor.h",
# "support/Exceptions.h"), both self-contained (MAS types + std). PRIVATE so it's on the path for
# kirchhoff's own TUs (ConverterAnalytical.cpp + WaveformProcessor.cpp) but does NOT propagate to test
# binaries (no risk of an MKF header shadowing a Kirchhoff one).
target_include_directories(kirchhoff_core_objs SYSTEM PRIVATE "${MKF_DIR}/src")
target_link_libraries(kirchhoff_usage INTERFACE RAS CAS SAS AAS CTAS MAS_kirchhoff CIAS kelvin nlohmann_json::nlohmann_json)
# MSVC's <cmath> only defines M_PI et al. when _USE_MATH_DEFINES is set. Define it PUBLICly (harmless /
# ignored on GCC/Clang) so every TU that includes <cmath> — here and in anything linking kirchhoff — sees
# the math constants, instead of sprinkling fragile per-file `#define _USE_MATH_DEFINES` that must precede
# every include of <cmath>.
target_compile_definitions(kirchhoff_usage INTERFACE _USE_MATH_DEFINES)
# Compile Kirchhoff's OWN sources with -Wall -Wextra (dep headers are SYSTEM above, so this flags only our
# code). The vendored MKF WaveformProcessor is not ours to clean — suppress its warnings with a trailing -w.
if (NOT MSVC)
    target_compile_options(kirchhoff_core_objs PRIVATE -Wall -Wextra)
    target_compile_options(kirchhoff_ngspice_runner_objs PRIVATE -Wall -Wextra)
    set_source_files_properties("${MKF_WAVEFORM_PROCESSOR}" PROPERTIES COMPILE_OPTIONS "-w")
endif()
if (ENABLE_NGSPICE)
    target_compile_definitions(kirchhoff_usage INTERFACE ENABLE_NGSPICE)
    # libngspice is linked only where the runner is: the runner objects (headers), the full archive, and
    # libKirchhoffApi -- never kirchhoff_core, so the PyKirchhoff extension does not link it itself.
    target_link_libraries(kirchhoff_ngspice_runner_objs PRIVATE kh_ngspice)
    target_link_libraries(kirchhoff PUBLIC kh_ngspice)
    message(STATUS "Kirchhoff: in-process libngspice runner ENABLED (bundled ${KH_NGSPICE_LIBRARY})")
else()
    message(STATUS "Kirchhoff: in-process libngspice runner disabled (ENABLE_NGSPICE=OFF)")
endif()

add_executable(flyback_demo examples/flyback_demo.cpp)
target_link_libraries(flyback_demo PRIVATE kirchhoff)

add_executable(tas_flyback_demo examples/tas_flyback_demo.cpp)
target_link_libraries(tas_flyback_demo PRIVATE kirchhoff)

add_executable(boost_demo examples/boost_demo.cpp)
target_link_libraries(boost_demo PRIVATE kirchhoff)

add_executable(psfb_demo examples/psfb_demo.cpp)
target_link_libraries(psfb_demo PRIVATE kirchhoff)

add_executable(ahb_demo examples/ahb_demo.cpp)
target_link_libraries(ahb_demo PRIVATE kirchhoff)

add_executable(acf_demo examples/acf_demo.cpp)
target_link_libraries(acf_demo PRIVATE kirchhoff)

add_executable(fsbb_demo examples/fsbb_demo.cpp)
target_link_libraries(fsbb_demo PRIVATE kirchhoff)

add_executable(pshb_demo examples/pshb_demo.cpp)
target_link_libraries(pshb_demo PRIVATE kirchhoff)

# Catch2 (house test framework) — shared by all Kirchhoff C++ tests.
include(FetchContent)
FetchContent_Declare(Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.8.1)
FetchContent_MakeAvailable(Catch2)

add_executable(test_mkf_equivalence tests/test_mkf_equivalence.cpp)
target_compile_definitions(test_mkf_equivalence PRIVATE KIRCHHOFF_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests")
target_link_libraries(test_mkf_equivalence PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_real_fidelity tests/test_real_fidelity.cpp)
target_link_libraries(test_real_fidelity PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_real_fidelity PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")   # TAS catalogue parts

add_executable(test_real_magnetic tests/test_real_magnetic.cpp)
target_link_libraries(test_real_magnetic PRIVATE kirchhoff Catch2::Catch2WithMain)

enable_testing()
# Tests are Catch2 (house standard). The *_demo executables above are illustrative EXAMPLES, not
# tests — they stay buildable (so an API break fails the build) but are NOT registered with ctest;
# their behavior (boost/flyback design -> assemble -> simulate) is covered with tighter assertions by
# the Catch2 mkf_equivalence suite. (tas_schema_valid below is intentionally Python — it uses jsonschema.)
add_test(NAME mkf_equivalence COMMAND test_mkf_equivalence)
add_test(NAME real_fidelity COMMAND test_real_fidelity)
add_test(NAME real_magnetic COMMAND test_real_magnetic)

# --- PyKirchhoff: pybind11 module for the orchestrator ---
option(KIRCHHOFF_BUILD_PYBIND "Build the PyKirchhoff pybind11 module" ON)
if (KIRCHHOFF_BUILD_PYBIND AND NOT EMSCRIPTEN)
    include(FetchContent)
    FetchContent_Declare(pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git GIT_TAG v2.13.6)
    FetchContent_Declare(pybind11_json
        GIT_REPOSITORY https://github.com/pybind/pybind11_json.git GIT_TAG 0.2.15)
    FetchContent_MakeAvailable(pybind11 pybind11_json)
    pybind11_add_module(PyKirchhoff src/bindings.cpp src/KirchhoffApi.cpp)
    target_include_directories(PyKirchhoff PRIVATE "${pybind11_json_SOURCE_DIR}/include")
    # With libKirchhoffApi built (Linux, ngspice on: the PyKirchhoff wheel) the extension carries the core
    # WITHOUT the ngspice runner and takes the runner from libKirchhoffApi, the library PyOpenMagnetics also
    # loads -- so a process holds ONE runner (one libngspice initialisation state, one run lock) whichever
    # module runs a deck (ABT #3015). Typed internals stay compiled in: libKirchhoffApi hides them on purpose
    # (Kirchhoff's MAS:: types would collide with MKF's), so only the runner crosses. The link itself is set
    # after the libKirchhoffApi block below, where TARGET KirchhoffApi is known.
    # Schema-conformance of Kirchhoff's generated TAS docs (needs jsonschema + referencing).
    add_test(NAME tas_schema_valid
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_tas_schema.py)
    set_tests_properties(tas_schema_valid PROPERTIES
        ENVIRONMENT "PYTHONPATH=${CMAKE_BINARY_DIR};KIRCHHOFF_PSMA_ROOT=${PSMA_ROOT}")
endif()

# --- libKirchhoff: the Emscripten/embind WASM module (the WebLibMKF converter-surface replacement) ---
# Built only under emscripten (emcmake cmake ...). Thin embind over Kirchhoff::api (KirchhoffApi.cpp is
# compiled directly here — it is NOT in the static core lib, so it can also go into the hidden-visibility
# shared lib below without a duplicate symbol).
if (EMSCRIPTEN)
    add_executable(libKirchhoff src/libKirchhoff.cpp src/KirchhoffApi.cpp)
    # tas_to_spice is one function of about 3,800 lines, and a browser compiles it whole on the first simulation: at -O3
    # that costs V8 0.3 s and 0.26 GB (emscripten 3.1.51), 1.1 s and 1.05 GB (7.0.5); at -Os 0.1 s and 0.06 GB, with the
    # same results to the last bit.
    set_source_files_properties(src/TasAssembler.cpp PROPERTIES COMPILE_OPTIONS "-Os")
    target_link_libraries(libKirchhoff PRIVATE kirchhoff)
    set_target_properties(libKirchhoff PROPERTIES OUTPUT_NAME "kirchhoff")
    target_link_options(libKirchhoff PRIVATE
        "--bind"
        "-sMODULARIZE=1" "-sEXPORT_NAME=createKirchhoffModule"
        "-sENVIRONMENT=web,worker,node" "-sALLOW_MEMORY_GROWTH=1"
        "-sEXPORT_ES6=1" "-sSINGLE_FILE=1"
        # No eval()/new Function() anywhere in the glue: embind generates its
        # invokers without dynamic code so the module loads under a strict CSP
        # (script-src 'self' 'wasm-unsafe-eval'). Hertz embeds this engine for the
        # ngspice round-trip and its vhost enforces exactly that policy — without
        # this the module dies at load with a CSP violation, not a warning.
        "-sDYNAMIC_EXECUTION=0"
        # ngspice is stack- and memory-hungry: match WebLibMKF's proven sizing (the emscripten default
        # 64 KB stack blows out mid-simulation -> "memory access out of bounds"). Harmless when ngspice
        # is off, required when it is on.
        "-sSTACK_SIZE=67108864" "-sINITIAL_MEMORY=134217728" "-sMAXIMUM_MEMORY=4gb")
endif()

# --- libKirchhoffApi: a native SHARED library exposing ONLY Kirchhoff::api (the string/JSON facade) with
# hidden internals. This is how MKF / WebLibMKF link Kirchhoff WITHOUT a symbol clash: KH and MKF BOTH
# generate their types into `namespace MAS`, so linking KH's objects directly into MKF would collide. Here
# the whole typed core + all deps are bundled into the .so and compiled -fvisibility=hidden; only the
# KH_API-marked string functions are exported, so KH's MAS:: symbols never cross the library boundary.
# Off by default (native tests/demos don't need it); MKF's ExternalProject turns it ON.
option(KIRCHHOFF_BUILD_SHARED_API "Build libKirchhoffApi.so (string API only, hidden internals)" OFF)
if (KIRCHHOFF_BUILD_SHARED_API AND NOT EMSCRIPTEN)
    # The in-process ngspice runner is compiled in as OBJECTS (not from an archive, so --exclude-libs does not
    # localize it) and its KH_RUNNER_API surface is exported: the PyKirchhoff extension links this library and
    # uses THIS runner instead of carrying its own (ABT #3015: one runner, one run lock per process).
    add_library(KirchhoffApi SHARED src/KirchhoffApi.cpp $<TARGET_OBJECTS:kirchhoff_ngspice_runner_objs>)
    target_compile_definitions(KirchhoffApi PRIVATE KIRCHHOFF_API_EXPORTS)
    if (NOT MSVC)   # a DLL exports only what is marked __declspec(dllexport)
        target_compile_options(KirchhoffApi PRIVATE -fvisibility=hidden -fvisibility-inlines-hidden)
    endif()
    # Pull the ENTIRE static core (+ its deps) into the .so so nothing dangles, but keep it all hidden.
    # The linker spellings differ per platform:
    #   * GNU ld / lld (Linux): --whole-archive/--no-whole-archive, and --exclude-libs,ALL to localize every
    #     symbol pulled from the linked archives.
    #   * Apple ld (macOS): no --whole-archive / --exclude-libs. -force_load takes the archive path, and the
    #     export surface is cut with -exported_symbols_list (only the C++ mangled Kirchhoff::api names).
    # Every non-Apple platform keeps the original GNU spelling unchanged.
    if (APPLE)
        target_link_libraries(KirchhoffApi PRIVATE
            kirchhoff_core RAS CAS SAS AAS CTAS MAS_kirchhoff CIAS nlohmann_json::nlohmann_json)
        set(KIRCHHOFF_EXPORTS_LIST "${CMAKE_CURRENT_BINARY_DIR}/KirchhoffApi.exports")
        file(WRITE "${KIRCHHOFF_EXPORTS_LIST}" "__ZN9Kirchhoff3api*\n")
        target_link_options(KirchhoffApi PRIVATE
            "LINKER:-force_load,$<TARGET_FILE:kirchhoff_core>"
            "LINKER:-exported_symbols_list,${KIRCHHOFF_EXPORTS_LIST}")
        set_property(TARGET KirchhoffApi APPEND PROPERTY LINK_DEPENDS "${KIRCHHOFF_EXPORTS_LIST}")
    elseif (MSVC)
        # Nothing to hide: only the KH_API functions are exported, and the linker takes from the static core
        # whatever they reach.
        target_link_libraries(KirchhoffApi PRIVATE
            kirchhoff_core RAS CAS SAS AAS CTAS MAS_kirchhoff CIAS nlohmann_json::nlohmann_json)
    else()
        target_link_libraries(KirchhoffApi PRIVATE
            -Wl,--whole-archive kirchhoff_core -Wl,--no-whole-archive
            RAS CAS SAS AAS CTAS MAS_kirchhoff CIAS nlohmann_json::nlohmann_json)
        # the static core was compiled WITHOUT -fvisibility=hidden, so hide its symbols at link with a version
        # script that exports only the C++ mangled Kirchhoff::api names (and the std/global new/delete the .so
        # must still export for its own allocations are kept local via the default localizer).
        target_link_options(KirchhoffApi PRIVATE
            "-Wl,--exclude-libs,ALL")   # localize every symbol pulled from the linked static archives
    endif()
    if (ENABLE_NGSPICE)
        target_link_libraries(KirchhoffApi PRIVATE kh_ngspice)
    endif()
endif()

# PyKirchhoff's link (see the pybind block above for why the runner comes from libKirchhoffApi).
if (TARGET PyKirchhoff)
    if (TARGET KirchhoffApi AND ENABLE_NGSPICE AND NOT APPLE AND NOT WIN32)
        target_link_libraries(PyKirchhoff PRIVATE KirchhoffApi kirchhoff_core)
    else()
        target_link_libraries(PyKirchhoff PRIVATE kirchhoff)
    endif()
endif()

# --- The PyKirchhoff wheel (pyproject.toml, scikit-build-core; ABT #3015) ---
# ONE Python package per environment holds PyKirchhoff, libKirchhoffApi and the ONLY libngspice: other wheels
# (PyOpenMagnetics) depend on it and load its libKirchhoffApi instead of bundling their own Kirchhoff/ngspice.
# A wheel missing any of the three would break that contract, so the build refuses it instead of shipping it.
if (SKBUILD)
    if (NOT ENABLE_NGSPICE OR NOT KIRCHHOFF_BUILD_PYBIND OR NOT KIRCHHOFF_BUILD_SHARED_API)
        message(FATAL_ERROR "The PyKirchhoff wheel needs ENABLE_NGSPICE, KIRCHHOFF_BUILD_PYBIND and "
                            "KIRCHHOFF_BUILD_SHARED_API all ON (got ${ENABLE_NGSPICE}/${KIRCHHOFF_BUILD_PYBIND}/"
                            "${KIRCHHOFF_BUILD_SHARED_API}); it is the environment's only ngspice + Kirchhoff runtime.")
    endif()
endif()

# --- Install: a relocatable runtime tree (ABT #3015) ---
# In the build tree PyKirchhoff / libKirchhoffApi RUNPATH the bundled ngspice's _deps/.../install/lib, so a
# copied module would load whatever libngspice.so.0 the target machine has (Debian ships 42 under the same
# SONAME) or nothing at all. `cmake --install <build> --component Kirchhoff_Runtime --prefix <p>` instead puts
# PyKirchhoff, libKirchhoffApi (when built) and the bundled libngspice (under its SONAME libngspice.so.0) in ONE
# private directory, <p>/${CMAKE_INSTALL_LIBDIR}/kirchhoff, and gives the Kirchhoff modules the RUNPATH $ORIGIN:
# the tree can be moved anywhere and still loads its own ngspice, never a system or build-tree copy. The
# directory is Kirchhoff's own (never the system lib dir, so installing to /usr cannot replace the system
# libngspice). Python: PYTHONPATH=<p>/${CMAKE_INSTALL_LIBDIR}/kirchhoff. The ngspice headers go to
# <p>/${CMAKE_INSTALL_INCLUDEDIR}/kirchhoff/ngspice. Check: tests/test_install_relocatable.py.
# Build-tree RUNPATHs are unchanged (INSTALL_RPATH applies to the installed copies only).
if (NOT EMSCRIPTEN)
    include(GNUInstallDirs)
    set(KIRCHHOFF_INSTALL_RUNTIME_DIR "${CMAKE_INSTALL_LIBDIR}/kirchhoff" CACHE STRING
        "Install directory (relative to the prefix) of PyKirchhoff, libKirchhoffApi and the bundled libngspice")
    set(_kh_runtime_targets "")
    if (TARGET PyKirchhoff)
        list(APPEND _kh_runtime_targets PyKirchhoff)
    endif()
    if (TARGET KirchhoffApi)
        list(APPEND _kh_runtime_targets KirchhoffApi)
    endif()
    if (_kh_runtime_targets)
        set_target_properties(${_kh_runtime_targets} PROPERTIES INSTALL_RPATH "$ORIGIN")
        install(TARGETS ${_kh_runtime_targets}
                LIBRARY DESTINATION "${KIRCHHOFF_INSTALL_RUNTIME_DIR}" COMPONENT Kirchhoff_Runtime
                # Windows: the DLL and its import library, side by side.
                RUNTIME DESTINATION "${KIRCHHOFF_INSTALL_RUNTIME_DIR}" COMPONENT Kirchhoff_Runtime
                ARCHIVE DESTINATION "${KIRCHHOFF_INSTALL_RUNTIME_DIR}" COMPONENT Kirchhoff_Runtime)
    endif()
    set(KIRCHHOFF_INSTALL_INCLUDE_DIR "${CMAKE_INSTALL_INCLUDEDIR}/kirchhoff" CACHE STRING
        "Install directory (relative to the prefix) of KirchhoffApi.hpp and the bundled ngspice's headers (ngspice/)")
    if (TARGET KirchhoffApi)
        # The string facade's only header (std-library includes only), so a consumer (PyOpenMagnetics) can compile
        # and link against an INSTALLED libKirchhoffApi (e.g. the PyKirchhoff wheel's) without the source tree.
        install(FILES src/KirchhoffApi.hpp DESTINATION "${KIRCHHOFF_INSTALL_INCLUDE_DIR}" COMPONENT Kirchhoff_Runtime)
    endif()
    if (ENABLE_NGSPICE)
        if (WIN32)
            install(FILES "${KH_NGSPICE_LIBRARY_FILE}" "${KH_NGSPICE_IMPORT_LIBRARY}"
                    DESTINATION "${KIRCHHOFF_INSTALL_RUNTIME_DIR}" COMPONENT Kirchhoff_Runtime)
        else()
            install(FILES "${KH_NGSPICE_LIBRARY_FILE}" DESTINATION "${KIRCHHOFF_INSTALL_RUNTIME_DIR}"
                    RENAME "libngspice.so.0" COMPONENT Kirchhoff_Runtime
                    PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE
                                WORLD_READ WORLD_EXECUTE)
        endif()
        # The bundled ngspice's API headers (ngspice/sharedspice.h), so a consumer (MKF_tests, Faraday) compiles
        # against the SAME ngspice it links from the runtime directory: -I<p>/${CMAKE_INSTALL_INCLUDEDIR}/kirchhoff,
        # #include <ngspice/sharedspice.h>, link <p>/${CMAKE_INSTALL_LIBDIR}/kirchhoff/libngspice.so.0.
        install(DIRECTORY "${KH_NGSPICE_INSTALL_DIR}/include/ngspice" DESTINATION "${KIRCHHOFF_INSTALL_INCLUDE_DIR}"
                COMPONENT Kirchhoff_Runtime)
    endif()
endif()

add_executable(clllc_demo examples/clllc_demo.cpp)
target_link_libraries(clllc_demo PRIVATE kirchhoff)

add_executable(test_control_stage tests/test_control_stage.cpp)
target_link_libraries(test_control_stage PRIVATE kirchhoff Catch2::Catch2WithMain)

# ABT #2705: catalogue-URI resolution + the parts real reference designs contain. Its fixtures are real records of
# the TAS catalogue directory (TAS/data); the tests FAIL when it is not given, they never skip.
set(KH_TAS_CATALOGUE_DIR "" CACHE PATH "TAS catalogue directory (TAS/data) for test_abt2705")
add_executable(test_abt2705 tests/test_abt2705.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_abt2705 PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_abt2705 PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}"
                           KH_PSMA_ROOT="${PSMA_ROOT}")

# ABT #2730: a catalogue controller's design values from the circuit (CTAS part form), its internal error amplifier.
add_executable(test_abt2730 tests/test_abt2730.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_abt2730 PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_abt2730 PRIVATE KH_PSMA_ROOT="${PSMA_ROOT}")
# ABT #3541: converter ICs with integrated switches (CTAS 83ccfde), the LM5017 constant-on-time part form.
add_executable(test_abt3541 tests/test_abt3541.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_abt3541 PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_abt3541 PRIVATE KH_PSMA_ROOT="${PSMA_ROOT}")

# ABT #3543: the four-switch buck-boost controller (CTAS fourSwitchBuckBoost). Its record is the pinned CTAS example.
add_executable(test_abt3543 tests/test_abt3543.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_abt3543 PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_abt3543 PRIVATE KH_CTAS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/deps/CTAS")
add_executable(test_ctas_gaps1221 tests/test_ctas_gaps1221.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_ctas_gaps1221 PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_ctas_gaps1221 PRIVATE KH_CTAS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/deps/CTAS")
# The CTAS slope ramps that are currents (Alf rulings 230, 235): UCC2897A from the TAS catalogue row, LM5045 from the pinned
# CTAS fixture. The catalogue directory is required (KH_TAS_CATALOGUE_DIR); the tests FAIL without it, they never skip.
add_executable(test_slope_ramp_kinds tests/test_slope_ramp_kinds.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_slope_ramp_kinds PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_slope_ramp_kinds PRIVATE KH_CTAS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/deps/CTAS"
                           KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")

# The api's coded error envelope: every family reason enumerator crosses by name; the report never throws.
add_executable(test_api_error tests/test_api_error.cpp)
target_link_libraries(test_api_error PRIVATE kirchhoff Catch2::Catch2WithMain)

# PSMA wp0a2 lowering requests at Kirchhoff's call sites (src/LoweringRequests.hpp): real TAS catalogue parts, like
# test_abt2705 (FAILS without KH_TAS_CATALOGUE_DIR, never skips).
add_executable(test_lowering_requests tests/test_lowering_requests.cpp src/KirchhoffApi.cpp)  # api Tj paths
target_link_libraries(test_lowering_requests PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_lowering_requests PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")

add_executable(test_chip_bead tests/test_chip_bead.cpp src/KirchhoffApi.cpp)  # api "chipBeads"
target_link_libraries(test_chip_bead PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_chip_bead PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")

add_executable(pfc_demo examples/pfc_demo.cpp)
target_link_libraries(pfc_demo PRIVATE kirchhoff)

add_executable(test_pfc tests/test_pfc.cpp src/KirchhoffApi.cpp)  # api::determine_pfc_mode test
target_link_libraries(test_pfc PRIVATE kirchhoff Catch2::Catch2WithMain)
# CrM/DCM boost-inductor current vs each conduction mode's closed form (ABT #2143).
add_executable(test_pfc_conduction tests/test_pfc_conduction.cpp)
target_link_libraries(test_pfc_conduction PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_ngspice_runner tests/test_ngspice_runner.cpp)
target_link_libraries(test_ngspice_runner PRIVATE kirchhoff Catch2::Catch2WithMain)
if (ENABLE_NGSPICE AND NOT EMSCRIPTEN)
    target_compile_definitions(test_ngspice_runner PRIVATE KH_BUNDLED_NGSPICE_LIBRARY="${KH_NGSPICE_LIBRARY}")
endif()
# The bundled ngspice's KLU refinement patch (patches/ngspice/0002) on the SEPIC deck that needs it (ABT #3012).
add_executable(test_klu_refinement tests/test_klu_refinement.cpp)
target_link_libraries(test_klu_refinement PRIVATE kirchhoff Catch2::Catch2WithMain)
# The bundled ngspice's save patch (patches/ngspice/0004): a saved device parameter that never gets a value
# (savecurrents' @m[ib] on a VDMOS, @c1[i] in .ac) no longer crashes the in-process library.
add_executable(test_ngspice_save_currents tests/test_ngspice_save_currents.cpp)
target_link_libraries(test_ngspice_save_currents PRIVATE kirchhoff Catch2::Catch2WithMain)
# DeviceCurrents::SAVED writes explicit .save lines per device type, not .options savecurrents (ruling 177).
add_executable(test_device_current_saves tests/test_device_current_saves.cpp)
target_link_libraries(test_device_current_saves PRIVATE kirchhoff Catch2::Catch2WithMain)
# The runner reads neither spinit nor a user's .spiceinit (ABT #3015). Its own binary: ngSpice_Init runs once per
# process, so the hostile .spiceinit must be in place before the process's first simulation.
if (ENABLE_NGSPICE)
    add_executable(test_no_init_files tests/test_no_init_files.cpp)
    target_link_libraries(test_no_init_files PRIVATE kirchhoff Catch2::Catch2WithMain)
endif()

# A pwm stimulus states its drive levels and reference node (TAS pwmWaveform onLevel / offLevel / reference).
add_executable(test_stimulus_drive tests/test_stimulus_drive.cpp)
target_link_libraries(test_stimulus_drive PRIVATE kirchhoff Catch2::Catch2WithMain)

# The assembler's .ic rule: .ic only on a node that owns a diagonal matrix entry (KLU), dropped nodes reported.
add_executable(test_ic_rule tests/test_ic_rule.cpp)
target_link_libraries(test_ic_rule PRIVATE kirchhoff Catch2::Catch2WithMain)
# CIAS piecewiseLinearCharge (Coss) simulated in-process: RC step vs an ODE reference, and a cuk that must run to the end.
add_executable(test_cias_pwlcharge tests/test_cias_pwlcharge.cpp)
target_link_libraries(test_cias_pwlcharge PRIVATE kirchhoff Catch2::Catch2WithMain)
# CIAS charge/flux natures and the datasheet L(I) flux table, simulated in-process against ODE references.
add_executable(test_cias_natures tests/test_cias_natures.cpp)
target_link_libraries(test_cias_natures PRIVATE kirchhoff Catch2::Catch2WithMain)
# CIAS piecewiseLinearCapacitance (continuous Coss) on real TAS MOSFETs lowered through SAS, in-process libngspice
# (FAILS without KH_TAS_CATALOGUE_DIR, never skips).
add_executable(test_cias_pwlcap tests/test_cias_pwlcap.cpp)
target_link_libraries(test_cias_pwlcap PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_cias_pwlcap PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")

add_executable(test_analytical tests/test_analytical.cpp)
target_link_libraries(test_analytical PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_offline_input tests/test_offline_input.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_offline_input PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_ptp tests/test_ptp.cpp)
target_link_libraries(test_ptp PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_negative_rails tests/test_negative_rails.cpp)
target_link_libraries(test_negative_rails PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_converter_analytical tests/test_converter_analytical.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_converter_analytical PRIVATE kirchhoff Catch2::Catch2WithMain)

# MAS excitation convention guard (dot-reference voltages, passive primary / source secondary currents,
# ampere-turn + Faraday consistency) for every multi-winding analytical converter model.
add_executable(test_winding_convention tests/test_winding_convention.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_winding_convention PRIVATE kirchhoff Catch2::Catch2WithMain)
# MAS topology-schema fields Kirchhoff honours natively (fixed diode drop, stress limits, leakage folds, ...).
add_executable(test_schema_knobs tests/test_schema_knobs.cpp)
target_link_libraries(test_schema_knobs PRIVATE kirchhoff Catch2::Catch2WithMain)
# config names: unknown and mistyped ones refused, unread ones reported (ABT #3971).
add_executable(test_config_settings tests/test_config_settings.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_config_settings PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_config_settings PRIVATE KH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src")

# Shared waveform comparison methods (common grid, edge-aware, periodic, decimation, phase wrap; ABT #2721).
add_executable(test_waveform_compare tests/test_waveform_compare.cpp)
target_link_libraries(test_waveform_compare PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_nrmse_gate tests/test_nrmse_gate.cpp)
target_link_libraries(test_nrmse_gate PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_resonant_validation tests/test_resonant_validation.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_resonant_validation PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_extract tests/test_extract.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_extract PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_design_magnetics tests/test_design_magnetics.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_design_magnetics PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_cmc tests/test_cmc.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_cmc PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_dmc_ct tests/test_dmc_ct.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_dmc_ct PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_component_waveforms tests/test_component_waveforms.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_component_waveforms PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_component_waveforms PRIVATE KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")   # TAS catalogue parts

# Kelvin component sourcing (select_components + bind_part) end-to-end against the TAS DB. It reads the configured,
# fixed catalogue (KH_TAS_CATALOGUE_DIR, as the other catalogue tests), never a live working copy that other processes
# rewrite while it runs (Alf ruling 224).
add_executable(test_kelvin_sourcing tests/test_kelvin_sourcing.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_kelvin_sourcing PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_kelvin_sourcing PRIVATE KELVIN_TAS_DATA_DIR="${KH_TAS_CATALOGUE_DIR}")

add_executable(test_advanced tests/test_advanced.cpp)
target_link_libraries(test_advanced PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_diagnostics tests/test_diagnostics.cpp)
target_link_libraries(test_diagnostics PRIVATE kirchhoff Catch2::Catch2WithMain)

add_executable(test_settings tests/test_settings.cpp)
target_link_libraries(test_settings PRIVATE kirchhoff Catch2::Catch2WithMain)

# Spec validation at the api choke point: impossible requirements refused, multi-output requests on a
# single-output cell refused rather than silently reduced (ABT #747, #752).
# KirchhoffApi.cpp is not part of libkirchhoff (it is compiled into the wasm/pybind targets), so the
# test compiles it in directly — the point is to exercise the api choke point every caller passes through.
add_executable(test_spec_validation tests/test_spec_validation.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_spec_validation PRIVATE kirchhoff Catch2::Catch2WithMain)
# "I know the design I want" duty / dead-time pins (ABT #2134), through the same api choke point.
add_executable(test_duty_pin tests/test_duty_pin.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_duty_pin PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_input_range_sizing tests/test_input_range_sizing.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_input_range_sizing PRIVATE kirchhoff Catch2::Catch2WithMain)
# Forward family (forward, two-switch forward, active-clamp forward): design, deck and analytical model agree.
add_executable(test_forward_family tests/test_forward_family.cpp src/KirchhoffApi.cpp)
target_link_libraries(test_forward_family PRIVATE kirchhoff Catch2::Catch2WithMain)
# Lets the test locate the independent Python averaged-model oracle (tests/averaged_model.py).
target_compile_definitions(test_pfc PRIVATE KIRCHHOFF_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests")

add_executable(vienna_demo examples/vienna_demo.cpp)
target_link_libraries(vienna_demo PRIVATE kirchhoff)

add_executable(test_vienna tests/test_vienna.cpp)
target_link_libraries(test_vienna PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_vienna PRIVATE KIRCHHOFF_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests")

# New topologies without an MKF reference (ABT #1432-#1440): standalone design + analytical-vs-ngspice gates.
add_executable(test_inverting_buck_boost tests/test_inverting_buck_boost.cpp)
target_link_libraries(test_inverting_buck_boost PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_interleaved tests/test_interleaved.cpp)
target_link_libraries(test_interleaved PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_two_switch_flyback tests/test_two_switch_flyback.cpp)
target_link_libraries(test_two_switch_flyback PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_flyback_modes tests/test_flyback_modes.cpp)
target_link_libraries(test_flyback_modes PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_promises tests/test_promises.cpp)
target_link_libraries(test_promises PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_active_clamp_flyback tests/test_active_clamp_flyback.cpp)
target_link_libraries(test_active_clamp_flyback PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_hard_switched_bridge tests/test_hard_switched_bridge.cpp)
target_link_libraries(test_hard_switched_bridge PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_lcc tests/test_lcc.cpp)
target_link_libraries(test_lcc PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_fcml tests/test_fcml.cpp)
target_link_libraries(test_fcml PRIVATE kirchhoff Catch2::Catch2WithMain)

# Second-backend (#2): CIAS -> LTspice dialect, structural + (Wine-gated) execution cross-check.
add_executable(test_ltspice_backend tests/test_ltspice_backend.cpp)
target_link_libraries(test_ltspice_backend PRIVATE kirchhoff Catch2::Catch2WithMain)

# Requirements-conformance gate: every topology must deliver its spec'd output voltage + power.
add_executable(test_initial_state_mode tests/test_initial_state_mode.cpp)   # ruling 165
target_link_libraries(test_initial_state_mode PRIVATE kirchhoff Catch2::Catch2WithMain)
add_executable(test_requirements tests/test_requirements.cpp)
target_link_libraries(test_requirements PRIVATE kirchhoff Catch2::Catch2WithMain)
target_compile_definitions(test_requirements PRIVATE KIRCHHOFF_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests"
                           KH_TAS_CATALOGUE_DIR="${KH_TAS_CATALOGUE_DIR}")   # real-deck cases: TAS catalogue parts


# Native consumer of libKirchhoffApi.so (mimics MKF's bridge: string header only, no MAS types) — a
# regression guard that the isolated shared-API link keeps working. Built with the shared API.
if (KIRCHHOFF_BUILD_SHARED_API AND NOT EMSCRIPTEN)
    add_executable(api_consumer examples/api_consumer.cpp)
    target_include_directories(api_consumer PRIVATE src "${PSMA_ROOT}/PEAS/src")
    target_link_libraries(api_consumer PRIVATE KirchhoffApi)
endif()

# Enforce -Wall -Wextra on Kirchhoff's own tests + example demos too (their sources are already clean —
# this keeps them so). Dependency headers are marked SYSTEM above and Catch2 is external, so only our code
# is flagged. The binding modules (PyKirchhoff / libKirchhoff / KirchhoffApi) are intentionally excluded —
# their pybind11 / embind headers are noisy under -Wextra and carry no converter logic.
if (NOT MSVC)
    foreach(_kh_warn_target
            test_advanced test_analytical test_control_stage test_converter_analytical test_diagnostics
            test_extract test_ic_rule test_klu_refinement test_ltspice_backend test_mkf_equivalence test_ngspice_runner test_ngspice_save_currents test_device_current_saves test_no_init_files test_cias_pwlcharge test_cias_natures test_cias_pwlcap test_nrmse_gate test_offline_input
            test_pfc test_pfc_conduction test_ptp test_real_fidelity test_real_magnetic test_requirements
            test_resonant_validation test_settings test_vienna test_waveform_compare
            flyback_demo tas_flyback_demo boost_demo psfb_demo ahb_demo acf_demo fsbb_demo pshb_demo
            clllc_demo pfc_demo vienna_demo api_consumer)
        if (TARGET ${_kh_warn_target})
            target_compile_options(${_kh_warn_target} PRIVATE -Wall -Wextra)
        endif()
    endforeach()
endif()
