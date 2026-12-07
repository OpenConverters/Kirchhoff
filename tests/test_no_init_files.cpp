// ABT #3015: the in-process runner reads no ngspice start-up script, natively as in WASM.
//
// libngspice runs two scripts inside ngSpice_Init unless told not to:
//  * spinit, from the data directory compiled into the library. For a build-tree library that directory exists
//    (it sets x11lineararcs and num_threads and loads the XSPICE code-model plug-ins from the build tree); for an
//    installed or relocated library and in WASM it does not.
//  * .spiceinit, from the working directory, else the user's home directory: any interpreter commands a user
//    put there, applied to every deck. ngspice 47 reads it on <pwd.h> hosts even after ngSpice_nospiceinit()
//    (patches/ngspice/0003 fixes that).
// The runner calls ngSpice_nospinit() and ngSpice_nospiceinit() before ngSpice_Init, so neither script runs.
//
// ngSpice_Init runs once per process, at the first simulation, so this binary holds ONE test case that sets up
// the hostile environment before anything touches libngspice: a fresh directory, made the working directory
// and $HOME, whose .spiceinit
//  * sets `cshunt_value`, the variable `.options cshunt=` sets: a 1 uF capacitor from every node to ground in
//    every deck loaded afterwards, which pulls the divider below from 0.5 V to well under 0.1 V on average;
//  * sets a marker variable a .control probe can see.
// (On a <pwd.h> host the home directory comes from getpwuid, not $HOME; the working-directory file is read first
// and through the same branch, so it exercises the same code. The real home directory is never written.)

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "NgspiceRunner.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <regex>
#include <string>

#include <unistd.h>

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

TEST_CASE("no spinit and no .spiceinit reach a deck", "[ngspice][runner][init-files]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());

    char tmpl[] = "/tmp/kh_no_init_files_XXXXXX";
    REQUIRE(mkdtemp(tmpl) != nullptr);
    const std::filesystem::path dir(tmpl);
    {
        std::ofstream init(dir / ".spiceinit");
        init << "* hostile user start-up script (test_no_init_files)\n"
                "set cshunt_value=1e-6\n"
                "set kh_spiceinit_was_read\n";
        REQUIRE(init.good());
    }
    REQUIRE(setenv("HOME", tmpl, 1) == 0);
    const std::filesystem::path previous = std::filesystem::current_path();
    std::filesystem::current_path(dir);

    // The first run of the process: ngSpice_Init happens here, with the script in place.
    const std::string divider =
        "* divider\n"
        "V1 in 0 PULSE(0 1 0 1n 1n 1 2)\n"
        "R1 in mid 1k\n"
        "R2 mid 0 1k\n"
        ".tran 10n 10u 0 10n\n"
        ".end\n";
    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(divider);
    const std::string probe =
        "* probe\nV1 a 0 DC 1\nR1 a 0 1k\n.control\n"
        "if $?kh_spiceinit_was_read\necho KH_SPICEINIT=1\nelse\necho KH_SPICEINIT=0\nend\n"
        "if $?x11lineararcs\necho KH_SPINIT=1\nelse\necho KH_SPINIT=0\nend\n"
        ".endc\n.end\n";
    const std::string console = Kirchhoff::run_ngspice_console(probe);

    std::filesystem::current_path(previous);
    std::filesystem::remove_all(dir);

    REQUIRE(r.success);
    const auto mid = r.average("v(mid)", 1e-6, 10e-6);
    REQUIRE(mid.has_value());
    CHECK(*mid == Catch::Approx(0.5).margin(1e-6));      // no shunt capacitors: .spiceinit did not run
    CHECK(console_value(console, "KH_SPICEINIT") == 0.0);
    CHECK(console_value(console, "KH_SPINIT") == 0.0);   // spinit (it sets x11lineararcs) did not run
}
