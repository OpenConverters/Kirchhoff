// Validate the in-process libngspice runner (src/NgspiceRunner.cpp) against the ngspice CLI: the SAME
// deck, run both ways, must measure the same output. This is the native half of MKF-migration item 4.
//
// Built/run only when Kirchhoff was configured with libngspice (-DENABLE_NGSPICE=ON, auto-on when the
// library is present). Without it the runner stub throws and this test is a no-op skip (surfaced, not
// silently passed).

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "Kirchhoff.hpp"
#include "NgspiceRunner.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>

using nlohmann::json;

namespace {

// std::to_string uses %f (6 decimals) and collapses small values like 5e-8 to "0.000000" — useless for
// SPICE timesteps. Format with full precision instead.
std::string num(double v) { std::ostringstream o; o.precision(12); o << v; return o.str(); }

// A minimal, self-contained RC step deck with a known DC settling value — proves the runner loads,
// runs, and reads back a node vector independently of any topology. 10 V source, R=1k, C=1u to gnd;
// after ~10 RC (10 ms) v(out) -> 10 V.
std::string rc_deck() {
    return
        "Vsrc in 0 DC 10\n"
        "R1 in out 1k\n"
        "C1 out 0 1u\n"
        ".options reltol=1e-4\n"
        ".tran 1u 10m 0\n"
        ".end\n";
}

// Remove an existing `.control … .endc` block (and trailing `.end`) so we can append our own single
// measurement block — otherwise the deck would carry two control blocks.
std::string strip_control_and_end(std::string deck) {
    auto cpos = deck.find(".control");
    if (cpos != std::string::npos) {
        auto epos = deck.find(".endc", cpos);
        if (epos != std::string::npos) deck = deck.substr(0, cpos) + deck.substr(epos + 5);
    }
    auto endpos = deck.rfind("\n.end");
    if (endpos != std::string::npos) deck = deck.substr(0, endpos);
    return deck;
}

} // namespace

TEST_CASE("in-process libngspice runner reads back a simple RC deck", "[ngspice][runner]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");
    Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(rc_deck());
    REQUIRE(r.success);
    REQUIRE_FALSE(r.time.empty());
    auto vout = r.average("v(out)", 9.5e-3, 10e-3);   // last 0.5 ms — settled
    REQUIRE(vout.has_value());
    CHECK(*vout == Catch::Approx(10.0).margin(0.05));   // RC charged to the 10 V rail
}

#if defined(ENABLE_NGSPICE) && !defined(__EMSCRIPTEN__)
#ifndef KH_BUNDLED_NGSPICE_LIBRARY
#error "a native ENABLE_NGSPICE build must define KH_BUNDLED_NGSPICE_LIBRARY (CMakeLists.txt, test_ngspice_runner)"
#endif
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#include <filesystem>
#include <ngspice/sharedspice.h>

// ABT #3011: the native build links Kirchhoff's own ngspice (cmake/BundledNgspice.cmake), never the system
// libngspice. The library that actually provides ngSpice_Init at run time must be that file.
TEST_CASE("the in-process runner resolves Kirchhoff's bundled libngspice", "[ngspice][runner][bundled]") {
#if defined(_WIN32)
    HMODULE module = nullptr;
    REQUIRE(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                               reinterpret_cast<LPCWSTR>(&ngSpice_Init), &module) != 0);
    std::wstring loaded(32768, L'\0');
    const DWORD length = GetModuleFileNameW(module, loaded.data(), static_cast<DWORD>(loaded.size()));
    REQUIRE(length > 0);
    REQUIRE(length < loaded.size());
    loaded.resize(length);
#else
    Dl_info info{};
    REQUIRE(dladdr(reinterpret_cast<void*>(&ngSpice_Init), &info) != 0);
    REQUIRE(info.dli_fname != nullptr);
    const std::string loaded = info.dli_fname;
#endif
    CHECK(std::filesystem::canonical(loaded).string() ==
          std::filesystem::canonical(KH_BUNDLED_NGSPICE_LIBRARY).string());
}
#endif

TEST_CASE("in-process runner matches the ngspice CLI on a converter deck", "[ngspice][runner]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice — in-process vs CLI equivalence not exercised");
    // Design a boost converter, emit its ideal deck, and run it both ways over the same window.
    json spec;
    spec["designRequirements"]["efficiency"] = 1.0;
    spec["designRequirements"]["inputVoltage"] = {{"minimum",10.8},{"nominal",12},{"maximum",13.2}};
    spec["designRequirements"]["switchingFrequency"]["nominal"] = 100000;
    spec["designRequirements"]["outputs"] = json::array({ {{"name","out"},{"voltage",{{"nominal",24}}}} });
    spec["operatingPoints"] = json::array({ {{"inputVoltage",12},{"outputs",json::array({{{"power",24}}})}} });

    Kirchhoff::BoostDesign d = Kirchhoff::design_boost(spec);
    json tas = Kirchhoff::build_boost_tas(d);
    PEAS::Fidelity ideal(PEAS::Fidelity::Origin::REQUIREMENTS);
    std::string deck = Kirchhoff::tas_to_ngspice(tas, ideal);

    // Settle window: a few RC of the output filter, expressed in whole switching periods.
    const double period = 1.0 / 100000.0;
    const double rc = d.loadResistance * d.outputCapacitance;
    const double tstop = std::ceil(30.0 * rc / period) * period;
    const double tstep = period / 200.0;
    deck = std::regex_replace(deck, std::regex(R"(\.tran\s+\S+\s+\S+\s+\S+\s+\S+)"),
                              ".tran " + num(tstep) + " " + num(tstop) + " 0 " + num(tstep));
    const double from = tstop - period;

    // STORED REFERENCE: recorded once from system ngspice-42 on 2026-12-09 at base 865dfc7 -- the Vout that
    // `meas tran val AVG v(Vout)` printed over [from, tstop] for this exact deck. The test does not run
    // the external binary.
    const double cli = 23.9595;
    Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck);
    REQUIRE(r.success);
    auto inproc = r.average("v(Vout)", from, tstop);
    REQUIRE(inproc.has_value());
    INFO("boost Vout: in-process=" << *inproc << "  CLI=" << cli);
    // Same deck, same engine — they must agree closely (small numeric diff from meas-vs-trapezoid).
    CHECK(*inproc == Catch::Approx(cli).epsilon(0.02));
}

TEST_CASE("an .ac deck returns complex vectors with the frequency sweep", "[ngspice][ac]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        SKIP("built without libngspice");
    }
    // RC low-pass, f_c = 1/(2 pi R C) = 1 kHz: |V(out)| must be -3.01 dB at the corner
    const std::string deck =
        "* rc lowpass ac probe\n"
        "V1 in 0 AC 1\n"
        "R1 in out 1k\n"
        "C1 out 0 159.155n\n"
        ".ac dec 20 100 100k\n"
        ".end\n";
    auto r = Kirchhoff::run_ngspice_in_process(deck);
    REQUIRE(r.success);
    REQUIRE(r.time.empty());                       // .ac has no time axis
    REQUIRE(r.vectors.count("frequency") == 1);
    REQUIRE(r.vectors.count("out") == 1);
    REQUIRE(r.vectorsImag.count("out") == 1);      // complex data captured
    const auto& f = r.vectors.at("frequency");
    const auto& re = r.vectors.at("out");
    const auto& im = r.vectorsImag.at("out");
    REQUIRE(re.size() == f.size());
    REQUIRE(im.size() == f.size());
    size_t corner = 0;
    for (size_t i = 1; i < f.size(); ++i)
        if (std::abs(f[i] - 1000.0) < std::abs(f[corner] - 1000.0)) corner = i;
    double db = 20.0 * std::log10(std::hypot(re[corner], im[corner]));
    CHECK(db == Catch::Approx(-3.01).margin(0.1));
}

// ABT #2705 (decision 5.2b): libngspice keeps one interpreter per process, and a deck can write its global
// variables — `.options cshunt=` (cshunt_value), `.temp` (temp), `.control set`. remcirc frees none of
// them, so a deck run after an option-setting deck silently ran with that deck's settings. Each case runs
// deck X, then a deck that sets something, then X again: the two X results must be identical.
namespace {
double console_value(const std::string& console, const std::string& name) {
    std::smatch sm;
    std::string text = console;
    double v = 0.0;
    bool found = false;
    const std::regex re(name + R"(\s*=\s*([-+0-9.eE]+))");
    while (std::regex_search(text, sm, re)) { v = std::stod(sm[1].str()); found = true; text = sm.suffix(); }
    REQUIRE(found);
    return v;
}
} // namespace

TEST_CASE("an option-setting deck does not change the next in-process run", "[ngspice][options]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");

    SECTION("cshunt from .options (run_ngspice_in_process)") {
        // A divider fed by a 1 V step at t = 0: with no node capacitance V(mid) is 0.5 V at once; a
        // 1 uF cshunt on every node makes it climb with tau ~ 0.5 ms, so its 1-10 us mean is far below.
        const std::string x =
            "V1 in 0 PULSE(0 1 0 1n 1n 1 2)\n"
            "R1 in mid 1k\n"
            "R2 mid 0 1k\n"
            ".tran 10n 10u 0 10n\n"
            ".end\n";
        const std::string withCshunt =
            "V1 in 0 PULSE(0 1 0 1n 1n 1 2)\n"
            "R1 in mid 1k\n"
            "R2 mid 0 1k\n"
            ".options cshunt=1e-6\n"
            ".tran 10n 10u 0 10n\n"
            ".end\n";
        auto mean = [](const Kirchhoff::NgspiceRunResult& r) {
            REQUIRE(r.success);
            auto v = r.average("v(mid)", 1e-6, 10e-6);
            REQUIRE(v.has_value());
            return *v;
        };
        const double first = mean(Kirchhoff::run_ngspice_in_process(x));
        const double shunted = mean(Kirchhoff::run_ngspice_in_process(withCshunt));
        const double again = mean(Kirchhoff::run_ngspice_in_process(x));
        CHECK(first == Catch::Approx(0.5).margin(1e-6));
        CHECK(shunted < 0.1);                         // the option did act on its own deck
        CHECK(again == first);
    }

    SECTION(".temp (run_ngspice_in_process)") {
        // R2 has tc1 = 0.01/K: at the default 27 degC it is 1 k (V(mid) = 0.5 V); at .temp 127 it is 2 k.
        const std::string body =
            "V1 in 0 DC 1\n"
            "R1 in mid 1k\n"
            "R2 mid 0 1k tc1=0.01\n";
        const std::string tail = ".tran 1u 10u\n.end\n";
        auto mean = [](const Kirchhoff::NgspiceRunResult& r) {
            REQUIRE(r.success);
            auto v = r.average("v(mid)", 1e-6, 10e-6);
            REQUIRE(v.has_value());
            return *v;
        };
        const double first = mean(Kirchhoff::run_ngspice_in_process(body + tail));
        const double hot = mean(Kirchhoff::run_ngspice_in_process(body + ".temp 127\n" + tail));
        const double again = mean(Kirchhoff::run_ngspice_in_process(body + tail));
        CHECK(first == Catch::Approx(0.5).margin(1e-6));
        CHECK(hot == Catch::Approx(2.0 / 3.0).margin(1e-3));
        CHECK(again == first);
    }

    SECTION("a .control `set` (run_ngspice_console)") {
        const std::string probe =
            "* probe\nV1 a 0 DC 1\nR1 a 0 1k\n.control\n"
            "if $?kh_probe_variable\necho KH_PROBE=1\nelse\necho KH_PROBE=0\nend\n"
            ".endc\n.end\n";
        const std::string setter =
            "* setter\nV1 a 0 DC 1\nR1 a 0 1k\n.control\nset kh_probe_variable=1\n.endc\n.end\n";
        CHECK(console_value(Kirchhoff::run_ngspice_console(probe), "KH_PROBE") == 0.0);
        Kirchhoff::run_ngspice_console(setter);
        CHECK(console_value(Kirchhoff::run_ngspice_console(probe), "KH_PROBE") == 0.0);
    }

    SECTION("the TL431 control-stage deck of decision 5.2b (run_ngspice_console)") {
        // Agent A4's deck: an ideal switch + a TL431-style shunt law with a 1 kohm cathode resistor. Run
        // alone it averages 2.496 V; with `.options cshunt=1e-12` it averages 2.076 V; before the fix the
        // plain deck run after that one gave 2.078 V.
        const std::string deck =
            "* tl431 stage\n"
            ".subckt pwr VIN VOUT GND GATE\n"
            "SQ1 VOUT GND GATE 0 SW_Q1\n"
            ".model SW_Q1 SW(Vt=2.5 Vh=0.5 Ron=0.01 Roff=1e6)\n"
            "RR2 VIN VOUT 1000\n"
            ".ends pwr\n"
            ".subckt ctl VS VSUP GND GATE\n"
            "BU4 k GND I=max(0,(V(ref,GND)-(2.495))/(0.2))\n"
            "RRk VS k 1000\n"
            "RRt VS ref 10000\n"
            "RRb ref GND 10000\n"
            ".ends ctl\n"
            "Xpwr Vin Vout 0 gate pwr\n"
            "Xctl Vout Vin 0 gate ctl\n"
            "VVin Vin 0 DC 12\n"
            "Rload Vout 0 25000\n"
            "Vstim_pwr_Q1 gate 0 PULSE(0 5 0 1n 1n 5e-06 1e-05)\n"
            ".options reltol=1e-3 abstol=1e-9 vntol=1e-6 method=gear savecurrents%s\n"
            ".tran 5e-08 0.000200002 0 5e-08\n"
            ".control\nrun\nmeas tran vout AVG v(Vout) from=0 to=0.000200002\nprint vout\n.endc\n.end\n";
        auto with = [&](const std::string& extra) {
            const auto at = deck.find("%s");
            return deck.substr(0, at) + extra + deck.substr(at + 2);
        };
        const double first = console_value(Kirchhoff::run_ngspice_console(with(""), 120.0), "vout");
        const double shunted = console_value(Kirchhoff::run_ngspice_console(with(" cshunt=1e-12"), 120.0), "vout");
        const double again = console_value(Kirchhoff::run_ngspice_console(with(""), 120.0), "vout");
        CHECK(first == Catch::Approx(2.496).margin(0.002));
        CHECK(shunted == Catch::Approx(2.076).margin(0.005));
        CHECK(again == first);
    }
}

// ABT #3532: the frontend state a deck leaves behind (cshunt_value and every other option-carrying variable)
// must not reach the next deck. Deck B is an RC step whose waveform every option below moves clearly (cshunt adds
// a capacitor to every node, rshunt a resistor, a hot .temp changes R). B is run first (fresh state), then
// deck A (which sets the options), then B again: B's whole waveform must be identical sample by sample, and A must
// have acted on its own run (so the comparison is not vacuous).
TEST_CASE("a deck's options never reach the next deck in the same process", "[ngspice][options][state-reset]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");

    const std::string body =
        "V1 in 0 PULSE(0 1 0 1n 1n 1 2)\n"
        "R1 in out 1k tc1=0.01\n"
        "C1 out 0 1n\n";
    const std::string tran = ".tran 10n 5u\n.end\n";
    const std::string deckB = body + tran;

    auto run = [](const std::string& deck) {
        auto r = Kirchhoff::run_ngspice_in_process(deck);
        REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
        REQUIRE(r.vectors.count("out") == 1);
        REQUIRE(r.time.size() > 100);
        return r;
    };
    auto same_waveform = [](const Kirchhoff::NgspiceRunResult& x, const Kirchhoff::NgspiceRunResult& y) {
        REQUIRE(x.time.size() == y.time.size());
        double worst = 0.0;
        for (size_t i = 0; i < x.time.size(); ++i) {
            worst = std::max(worst, std::abs(x.time[i] - y.time[i]));
            worst = std::max(worst, std::abs(x.vectors.at("out")[i] - y.vectors.at("out")[i]));
        }
        return worst;
    };
    auto settled_mean = [](const Kirchhoff::NgspiceRunResult& r) { return *r.average("out", 3e-6, 5e-6); };

    auto check = [&](const std::string& options, const std::string& extraCards) {
        const auto before = run(deckB);
        const auto a = run(body + extraCards + options + "\n" + tran);
        const auto after = run(deckB);
        // A acted on its own deck: its out node is far from B's.
        CHECK(std::abs(settled_mean(a) - settled_mean(before)) > 0.01);
        // B after A is B alone, bit for bit.
        CHECK(same_waveform(before, after) == 0.0);
        // and B alone is the analytic RC step: tau = R C = 1 us.
        CHECK(settled_mean(before) == Catch::Approx(0.9785).margin(0.005));
    };

    SECTION("cshunt and reltol (the ticket's case)") { check(".options cshunt=1e-9 reltol=0.2", ""); }
    SECTION("rshunt, gmin, abstol, method") { check(".options rshunt=2k gmin=1e-6 abstol=1e-6 method=gear", ""); }
    SECTION(".temp") { check(".temp 127", ""); }
    SECTION("cshunt then a deck with the option removed, three times in a row") {
        const auto before = run(deckB);
        for (int i = 0; i < 3; ++i) {
            run(body + ".options cshunt=1e-9\n" + tran);
            CHECK(same_waveform(before, run(deckB)) == 0.0);
        }
    }
}

// Hidden (run by name): the per-call cost of a run of a trivial deck, in-process over many calls. Compare a build
// with and without the per-run variable reset (ABT #3532) to get the reset's cost.
TEST_CASE("per-call cost of an in-process run", "[.state-reset-timing]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");
    const std::string deck = "V1 in 0 DC 1\nR1 in out 1k\nC1 out 0 1n\n.tran 100n 1u\n.end\n";
    for (int i = 0; i < 50; ++i) Kirchhoff::run_ngspice_in_process(deck);   // warm up
    const int n = 2000;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) Kirchhoff::run_ngspice_in_process(deck);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("TIMING per run_ngspice_in_process call: %.4f ms (%d calls)\n", ms, n);
    SUCCEED();
}

#if defined(__GLIBC__)
#include <malloc.h>
// Bytes currently handed out by malloc: mallinfo2 sums every arena (libngspice may allocate from a
// thread arena), uordblks = in-use arena bytes, hblkhd = bytes in mmapped (large) blocks.
static size_t heap_in_use_bytes() {
    const struct mallinfo2 mi = mallinfo2();
    return mi.uordblks + mi.hblkhd;
}

// Every in-process run used to leave its plot (all simulated vectors) inside libngspice: `remcirc`
// frees the circuit but not the plot, so the heap grew by the full waveform size per run — ~100 MB per
// push-pull run in the browser, until the WASM worker died with std::bad_alloc. A run must leave the
// heap where it found it.
TEST_CASE("repeated in-process runs do not grow the heap", "[ngspice][leak]") {
    if (!Kirchhoff::ngspice_in_process_available()) {
        SKIP("built without libngspice");
    }
    // ~200k timepoints x (time + 2 node vectors + 1 branch) doubles: a few MB of plot per run.
    const std::string deck =
        "Vsrc in 0 PULSE(0 10 0 1n 1n 5u 10u)\n"
        "R1 in out 1k\n"
        "C1 out 0 1n\n"
        ".options reltol=1e-4\n"
        ".tran 50n 10m 0 50n\n"
        ".end\n";
    auto first = Kirchhoff::run_ngspice_in_process(deck);          // warm-up: one-time ngspice state
    REQUIRE(first.success);
    REQUIRE(first.time.size() > 100000);
    const size_t plotBytes = first.time.size() * sizeof(double) * (1 + first.vectors.size());
    first = Kirchhoff::NgspiceRunResult{};                          // release our own copy
    auto second = Kirchhoff::run_ngspice_in_process(deck);
    REQUIRE(second.success);
    const size_t samples = second.time.size();
    second = Kirchhoff::NgspiceRunResult{};

    const size_t before = heap_in_use_bytes();
    constexpr int runs = 10;
    for (int i = 0; i < runs; ++i) {
        auto r = Kirchhoff::run_ngspice_in_process(deck);
        REQUIRE(r.success);
        REQUIRE(r.time.size() == samples);
    }
    const size_t after = heap_in_use_bytes();
    const double grownPerRun = (static_cast<double>(after) - static_cast<double>(before)) / runs;
    INFO("plot size per run " << plotBytes << " B, heap growth per run " << grownPerRun << " B");
    // A leaked plot costs ~plotBytes (7 MB here) per run, and re-initialising libngspice per run cost
    // ~120 kB; what remains (~1.5 kB/run) is ngspice's own interpreter keeping each command's control
    // record (frontend/control.c, "TODO: free old structure"). 16 kB/run separates the two.
    CHECK(grownPerRun < 16.0 * 1024.0);
}
#endif

// ABT #2729: a run that stops short must not be readable as a measurement. After "Timestep too small" ngspice
// still runs the deck's .meas over a window the transient never reached and prints a number (it printed
// "vout = 0.000000e+00" for an aborted LLC deck, read as a rectifier delivering 0 V). The console runner reports
// the abort as a typed status and run_ngspice_console throws.
namespace {
// A 100 V step into an inductor shorted by an ideal switch that closes on its own voltage: the switch toggles at the
// step edge (t = 10 us) and the time step collapses to ~1e-18 s ("Timestep too small ... trouble with sw1-instance
// s1"), long before the 0.9-1 ms window, over which ngspice then prints "vlate = 0" (from=0.9m to=1.001e-05).
std::string aborting_deck() {
    return "* inductor into a self-gated ideal switch\n"
           "V1 in 0 PULSE(0 100 10u 0 0 1 2)\n"
           "L1 in c 1m\n"
           "S1 c 0 c 0 sw1\n"
           ".model sw1 SW(Ron=1e-6 Roff=1e15 Vt=1 Vh=0)\n"
           ".tran 1u 1m 0 1u\n"
           ".control\n"
           "run\n"
           "meas tran vlate AVG v(c) from=0.9m to=1m\n"
           ".endc\n"
           ".end\n";
}
}  // namespace

TEST_CASE("a transient that stops short reports a typed status, never a measurement", "[ngspice][runner][abort]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");

    const Kirchhoff::NgspiceConsoleRun run = Kirchhoff::run_ngspice_console_run(aborting_deck(), 60.0);
    INFO(run.console);
    CHECK(run.status == Kirchhoff::NgspiceRunStatus::TIMESTEP_TOO_SMALL);
    CHECK_FALSE(run.message.empty());

    try {
        (void)Kirchhoff::run_ngspice_console(aborting_deck(), 60.0);
        FAIL("run_ngspice_console returned the console of a run that stopped short");
    } catch (const Kirchhoff::NgspiceRunError& e) {
        CHECK(e.status() == Kirchhoff::NgspiceRunStatus::TIMESTEP_TOO_SMALL);
        CHECK_FALSE(e.console().empty());
    }

    // The in-process (vector) runner classifies the same abort the same way.
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(aborting_deck(), 60.0);
    CHECK_FALSE(r.success);
    CHECK(r.status == Kirchhoff::NgspiceRunStatus::TIMESTEP_TOO_SMALL);

    // A deck that completes still reads as COMPLETED, and the next run is not tainted by the abort.
    const Kirchhoff::NgspiceConsoleRun ok = Kirchhoff::run_ngspice_console_run(
        strip_control_and_end(rc_deck()) +
            "\n.control\nrun\nmeas tran v_end AVG v(out) from=9.5m to=10m\n.endc\n.end\n", 60.0);
    CHECK(ok.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    CHECK(ok.message.empty());
    CHECK(ok.console.find("v_end") != std::string::npos);
}

// Alf ruling 246: a deck ngspice cannot load (an instance of a subcircuit or a model the deck never defines) is
// DECK_LOAD_FAILED from every runner, at once. ngSpice_Circ accepted such a deck and kept no circuit; the in-process
// run then waited out its whole time limit and reported TIMED_OUT ("timeout after 300 s" in the CTAS PSR decks), and
// a console run, whose .control block never ran, reported COMPLETED.
TEST_CASE("a deck that does not load is DECK_LOAD_FAILED, not a timeout", "[ngspice][runner][load]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");
    using Kirchhoff::NgspiceRunStatus;
    const double limit = 20.0;   // s: a run that waits for it is the bug
    const std::string undefinedSubcircuit = "V1 a 0 1\nX1 a 0 NOSUCH\nR1 a 0 1k\n.tran 1u 100u\n.end\n";
    const std::string undefinedModel = "V1 d 0 1\nM1 d d 0 0 NOMODEL\nR1 d 0 1k\n.tran 1u 100u\n.end\n";
    for (const std::string& deck : {undefinedSubcircuit, undefinedModel}) {
        INFO(deck);
        const auto t0 = std::chrono::steady_clock::now();
        const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(deck, limit);
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        CHECK(r.status == NgspiceRunStatus::DECK_LOAD_FAILED);
        CHECK_FALSE(r.success);
        CHECK(r.time.empty());
        CHECK_FALSE(r.error.empty());
        CHECK(seconds < limit / 4);

        const Kirchhoff::NgspiceRunResult c = Kirchhoff::run_ngspice_in_process_chunked(
            deck, 10e-6, 0.0, [](Kirchhoff::NgspiceRunResult&) { return true; }, limit);
        CHECK(c.status == NgspiceRunStatus::DECK_LOAD_FAILED);

        const std::string consoleDeck = deck.substr(0, deck.rfind(".end")) + ".control\nrun\n.endc\n.end\n";
        const Kirchhoff::NgspiceConsoleRun k = Kirchhoff::run_ngspice_console_run(consoleDeck, limit);
        CHECK(k.status == NgspiceRunStatus::DECK_LOAD_FAILED);
        try {
            (void)Kirchhoff::run_ngspice_console(consoleDeck, limit);
            FAIL("run_ngspice_console returned the console of a deck that did not load");
        } catch (const Kirchhoff::NgspiceRunError& e) {
            CHECK(e.status() == NgspiceRunStatus::DECK_LOAD_FAILED);
        }
    }
    // The next deck loads and runs: a failed load leaves nothing behind.
    const Kirchhoff::NgspiceRunResult ok = Kirchhoff::run_ngspice_in_process(rc_deck(), 60.0);
    CHECK(ok.status == NgspiceRunStatus::COMPLETED);
    CHECK_FALSE(ok.time.empty());
}

// Alf ruling 255: a console run's time limit stops the run. The block's `run` used to execute in the foreground inside
// ngSpice_Circ, where the watchdog's bg_halt (which stops only ngspice's background thread) could not reach it: the
// run went on to its end and only then was labelled TIMED_OUT (PMP20093 9 V: 2,333 s against an 1,800 s limit).
// TEST INPUT: an RC transient held to a 1 ns step for 20 ms of simulated time, 2e7 steps (about 50 s on this machine
// at load 20), against a 2 s limit. The margin is bg_halt's own wait of up to ~1 s for the block to finish, plus slack
// for a loaded machine.
TEST_CASE("a console run is stopped at its time limit, and the next deck still runs", "[ngspice][runner][timeout]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");
    using Kirchhoff::NgspiceRunStatus;
    const double limit = 2.0;
    const std::string slow = "Vsrc in 0 DC 10\nR1 in out 1k\nC1 out 0 1u\n.tran 1n 20m 0 1n\n"
                             ".control\nrun\nmeas tran v_early AVG v(out) from=0 to=1u\necho KH_BLOCK_DONE\n.endc\n.end\n";
    auto seconds_since = [](std::chrono::steady_clock::time_point t0) {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    auto t0 = std::chrono::steady_clock::now();
    const Kirchhoff::NgspiceConsoleRun run = Kirchhoff::run_ngspice_console_run(slow, limit);
    const double took = seconds_since(t0);
    INFO(run.console);
    CHECK(run.status == NgspiceRunStatus::TIMED_OUT);
    CHECK_FALSE(run.message.empty());
    CHECK(took < limit + 4.0);
    // The halt interrupts the analysis, not the block: what follows `run` still runs, on what was simulated.
    CHECK(run.console.find("KH_BLOCK_DONE") != std::string::npos);

    t0 = std::chrono::steady_clock::now();
    try {
        (void)Kirchhoff::run_ngspice_console(slow, limit);
        FAIL("run_ngspice_console returned the console of a run that hit its time limit");
    } catch (const Kirchhoff::NgspiceRunError& e) {
        CHECK(e.status() == NgspiceRunStatus::TIMED_OUT);
    }
    CHECK(seconds_since(t0) < limit + 4.0);

    // The next decks run in full: the halted run leaves nothing behind.
    const Kirchhoff::NgspiceConsoleRun ok = Kirchhoff::run_ngspice_console_run(
        strip_control_and_end(rc_deck()) +
            "\n.control\nrun\nmeas tran v_end AVG v(out) from=9.5m to=10m\n.endc\n.end\n", 60.0);
    CHECK(ok.status == NgspiceRunStatus::COMPLETED);
    CHECK(console_value(ok.console, "v_end") == Catch::Approx(10.0).margin(1e-2));
    const Kirchhoff::NgspiceRunResult vectors = Kirchhoff::run_ngspice_in_process(rc_deck(), 60.0);
    CHECK(vectors.status == NgspiceRunStatus::COMPLETED);
}

// Alf ruling 255 (2026-12-28): run_ngspice_in_process's time limit stops the run too. Its `run` executed in the
// calling thread, and the wait after it stopped as soon as samples existed: an overlong run went on to its end and was
// reported COMPLETED, its limit ignored (63.6 s against 2 s). TEST INPUT: the same 1 ns-step RC transient as the
// console case above (about 50 s), against a 2 s limit; the margin is bg_halt's own wait of up to ~1 s plus slack for
// a loaded machine.
TEST_CASE("an in-process run is stopped at its time limit, and the next deck still runs", "[ngspice][runner][timeout]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");
    using Kirchhoff::NgspiceRunStatus;
    const double limit = 2.0;
    const std::string slow = "Vsrc in 0 DC 10\nR1 in out 1k\nC1 out 0 1u\n.tran 1n 20m 0 1n\n.end\n";
    const auto t0 = std::chrono::steady_clock::now();
    const Kirchhoff::NgspiceRunResult run = Kirchhoff::run_ngspice_in_process(slow, limit);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    INFO("took " << took << " s");
    CHECK(run.status == NgspiceRunStatus::TIMED_OUT);
    CHECK_FALSE(run.success);
    CHECK_FALSE(run.error.empty());
    CHECK(took < limit + 4.0);

    // The next decks run in full: the halted run leaves nothing behind.
    const Kirchhoff::NgspiceRunResult ok = Kirchhoff::run_ngspice_in_process(rc_deck(), 60.0);
    REQUIRE(ok.status == NgspiceRunStatus::COMPLETED);
    REQUIRE_FALSE(ok.time.empty());
    CHECK(ok.time.back() == Catch::Approx(10e-3).epsilon(1e-6));
    const Kirchhoff::NgspiceConsoleRun console = Kirchhoff::run_ngspice_console_run(
        strip_control_and_end(rc_deck()) +
            "\n.control\nrun\nmeas tran v_end AVG v(out) from=9.5m to=10m\n.endc\n.end\n", 60.0);
    CHECK(console.status == NgspiceRunStatus::COMPLETED);
    CHECK(console_value(console.console, "v_end") == Catch::Approx(10.0).margin(1e-2));
}

// ABT #2731: a transient run in chunks (ngspice breakpoints, `resume`) is the same run as a straight one, keeps
// streaming every saved vector after each pause (the device currents of .options savecurrents live in the same
// debug list as the breakpoint: deleting it with `delete all` silently dropped them), and ends where the caller says.
TEST_CASE("a chunked transient is the straight run, keeps every vector, and stops on request", "[ngspice][runner][chunked]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — in-process runner not exercised");
    const std::string deck = std::regex_replace(rc_deck(), std::regex(R"(\.options reltol=1e-4)"),
                                                ".options reltol=1e-4 savecurrents");
    const Kirchhoff::NgspiceRunResult straight = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    REQUIRE(straight.success);
    const std::string resistorCurrent = "@r1[i]";
    REQUIRE(straight.vectors.count(resistorCurrent));

    int pauses = 0;
    const Kirchhoff::NgspiceRunResult chunked = Kirchhoff::run_ngspice_in_process_chunked(
        deck, 1e-3, 1e-6, [&](Kirchhoff::NgspiceRunResult& part) {
            ++pauses;
            CHECK(part.vectors.count(resistorCurrent) == 1);   // still saved after every pause
            return true;
        }, 60.0);
    REQUIRE(chunked.success);
    CHECK(pauses >= 9);
    CHECK(chunked.time.back() == Catch::Approx(straight.time.back()).epsilon(1e-9));
    REQUIRE(chunked.vectors.count(resistorCurrent));
    CHECK(chunked.vectors.at(resistorCurrent).size() == chunked.time.size());
    CHECK(*chunked.average("v(out)", 9.5e-3, 10e-3) == Catch::Approx(*straight.average("v(out)", 9.5e-3, 10e-3)).epsilon(1e-4));

    // stop after the third pause: the run ends there, COMPLETED, and the next run is not left paused
    int seen = 0;
    const Kirchhoff::NgspiceRunResult early = Kirchhoff::run_ngspice_in_process_chunked(
        deck, 1e-3, 1e-6, [&](Kirchhoff::NgspiceRunResult&) { return ++seen < 3; }, 60.0);
    CHECK(early.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    CHECK(early.time.back() > 3e-3);
    CHECK(early.time.back() < 3.2e-3);
    const Kirchhoff::NgspiceRunResult after = Kirchhoff::run_ngspice_in_process(deck, 60.0);
    CHECK(after.success);
    CHECK(after.time.back() == Catch::Approx(straight.time.back()).epsilon(1e-9));
}

#if defined(ENABLE_NGSPICE) && !defined(__EMSCRIPTEN__)
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
// Two RC decks that differ only in R (settle at different rates), so a run that picked up the other thread's
// circuit or samples cannot pass for its own.
std::string rc_deck_r(const char* r) {
    return std::string("Vsrc in 0 PULSE(0 10 0 1n 1n 1 2)\nR1 in out ") + r + "\nC1 out 0 1u\n.options reltol=1e-4\n.tran 1u 4m 0\n.end\n";
}
std::string rc_console_deck_r(const char* r) {
    return std::string("rc\nV1 in 0 PULSE(0 10 0 1n 1n 1 2)\nR1 in out ") + r + "\nC1 out 0 1u\n.tran 1u 4m\n.control\nrun\n"
           "meas tran vend FIND v(out) AT=1m\n.endc\n.end\n";
}
std::string vend_line(const std::string& console) {
    std::istringstream in(console);
    for (std::string l; std::getline(in, l);)
        if (l.find("vend") != std::string::npos && l.find('=') != std::string::npos) return l;
    return "";
}
} // namespace

// ABT #3015: libngspice holds one interpreter per process and the runner one run state, so runs from two threads
// (in Python: a PyOpenMagnetics thread with the GIL released and a PyKirchhoff thread) must queue on the runner's
// run lock. Each thread's results must equal the same deck run alone, bit for bit.
TEST_CASE("in-process runs from two threads equal the same runs made one at a time", "[ngspice][runner][threads]") {
    const std::string deckA = rc_deck_r("1k"), deckB = rc_deck_r("330");
    const std::string consA = rc_console_deck_r("1k"), consB = rc_console_deck_r("330");
    const Kirchhoff::NgspiceRunResult refA = Kirchhoff::run_ngspice_in_process(deckA, 60.0);
    const Kirchhoff::NgspiceRunResult refB = Kirchhoff::run_ngspice_in_process(deckB, 60.0);
    const std::string vendA = vend_line(Kirchhoff::run_ngspice_console(consA, 60.0));
    const std::string vendB = vend_line(Kirchhoff::run_ngspice_console(consB, 60.0));
    REQUIRE(refA.success);
    REQUIRE(refB.success);
    REQUIRE_FALSE(vendA.empty());
    REQUIRE_FALSE(vendB.empty());
    REQUIRE(vendA != vendB);
    REQUIRE(refA.vectors != refB.vectors);

    constexpr int kRounds = 6;
    std::vector<Kirchhoff::NgspiceRunResult> gotA(kRounds), gotB(kRounds);
    std::vector<std::string> vendGotA(kRounds), vendGotB(kRounds);
    std::vector<std::string> errors;
    std::mutex errMtx;
    auto worker = [&](const std::string& deck, const std::string& cons, std::vector<Kirchhoff::NgspiceRunResult>& got,
                      std::vector<std::string>& vends) {
        try {
            for (int i = 0; i < kRounds; ++i) {
                got[i] = Kirchhoff::run_ngspice_in_process(deck, 60.0);
                vends[i] = vend_line(Kirchhoff::run_ngspice_console(cons, 60.0));
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lk(errMtx);
            errors.emplace_back(e.what());
        }
    };
    std::thread ta(worker, std::cref(deckA), std::cref(consA), std::ref(gotA), std::ref(vendGotA));
    std::thread tb(worker, std::cref(deckB), std::cref(consB), std::ref(gotB), std::ref(vendGotB));
    ta.join();
    tb.join();
    INFO((errors.empty() ? std::string() : errors.front()));
    REQUIRE(errors.empty());
    for (int i = 0; i < kRounds; ++i) {
        INFO("round " << i);
        CHECK(gotA[i].success);
        CHECK(gotB[i].success);
        CHECK(gotA[i].time == refA.time);
        CHECK(gotB[i].time == refB.time);
        CHECK(gotA[i].vectors == refA.vectors);
        CHECK(gotB[i].vectors == refB.vectors);
        CHECK(vendGotA[i] == vendA);
        CHECK(vendGotB[i] == vendB);
    }
}

// A run started from inside a run on the same thread cannot queue behind itself: it is refused with a typed error.
TEST_CASE("a run started from inside a run is refused, not deadlocked", "[ngspice][runner][threads]") {
    bool threw = false;
    const Kirchhoff::NgspiceRunResult outer = Kirchhoff::run_ngspice_in_process_chunked(
        rc_deck_r("1k"), 1e-3, 1e-6, [&](Kirchhoff::NgspiceRunResult&) {
            try {
                Kirchhoff::run_ngspice_in_process(rc_deck_r("330"), 60.0);
            } catch (const std::logic_error&) {
                threw = true;
            }
            return false;
        }, 60.0);
    CHECK(threw);
    CHECK(outer.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    CHECK(Kirchhoff::run_ngspice_in_process(rc_deck_r("330"), 60.0).success);   // the lock was released
}
#endif
