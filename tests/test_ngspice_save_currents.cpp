// Kirchhoff's bundled ngspice 47 carries patches/ngspice/0004-shared-unknown-device-parameter-save.patch. Without it the
// in-process libngspice dies with SIGSEGV in sh_ExecutePerLoop() at the first saved point when a saved device
// parameter never receives a value and a valid special vector was saved after it:
//   - `.options savecurrents` saves @m[ib] for every m-device, and a VDMOS has no ib output (vdmos.c: id, is, ig);
//   - an explicit `.save @m1[ib]` on a VDMOS does the same;
//   - @c1[i] gets no value at any point of an .ac analysis (capask.c returns E_ASKCURRENT there).
// Each case below crashes this binary without the patch (revert check: drop the patch, rebuild ngspice, run).
//   case 1 guards the whole chain (inp.c savecurrents + outitf.c refusal; either alone keeps it alive),
//   case 2 guards outitf.c (an unknown device parameter is not saved at all),
//   case 3 guards sharedspice.c (a vector without a value at a point is sent as NaN, never read through NULL).

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "NgspiceRunner.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace {

// The smallest deck that crashed (scratchpad dg171/mini15.cir): a VDMOS low-side switch whose source is NOT ground
// (Rs to ground), so a valid device current (@rs[i]) is saved after the VDMOS's own currents. Gate on 2-7 us.
const char* vdmos_deck_body() {
    return "* vdmos low-side switch, source through Rs\n"
           "V1 d 0 DC 5\n"
           "Vg g 0 PULSE(0 10 1u 1u 1u 5u 20u)\n"
           "R1 d dd 10\n"
           "M1 dd g s MX\n"
           "Rs s 0 0.1\n"
           ".model MX VDMOS(vto=1.5 kp=100)\n";
}

const std::vector<double>& vec(const Kirchhoff::NgspiceRunResult& r, const std::string& name) {
    INFO("vector " << name);
    REQUIRE(r.vectors.count(name) == 1);
    return r.vectors.at(name);
}

// In the steady on-state (4-6 us: gate at 10 V since 3 us, capacitor currents gone) the VDMOS drain current equals
// R1's current (v(d) - v(dd)) / 10 and its source current equals minus Rs's current v(s) / 0.1: Kirchhoff's current
// law at the two series resistors, independent of the device model. Tolerance 0.5 %: the device reports its current
// from the last Newton iterate, which the deck's default reltol (1e-3) leaves that far from the converged node voltages.
void check_on_state_currents(const Kirchhoff::NgspiceRunResult& r) {
    const auto& t = r.time;
    const auto& id = vec(r, "@m1[id]");
    const auto& is = vec(r, "@m1[is]");
    const auto& vd = vec(r, "d");
    const auto& vdd = vec(r, "dd");
    const auto& vs = vec(r, "s");
    REQUIRE(id.size() == t.size());
    REQUIRE(is.size() == t.size());
    int checked = 0;
    for (size_t k = 0; k < t.size(); ++k) {
        if (t[k] < 4e-6 || t[k] > 6e-6) continue;
        INFO("t = " << t[k]);
        CHECK(id[k] == Catch::Approx((vd[k] - vdd[k]) / 10.0).epsilon(5e-3));
        CHECK(is[k] == Catch::Approx(-vs[k] / 0.1).epsilon(5e-3));
        CHECK(id[k] > 0.4);   // ~5 V / 10.1 ohm: the switch is really on
        ++checked;
    }
    REQUIRE(checked > 0);
}

} // namespace

TEST_CASE("savecurrents on a VDMOS whose source is not ground saves id, is, ig and no ib", "[ngspice][savecurrents]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");
    const std::string deck = std::string(vdmos_deck_body()) +
                             ".options savecurrents\n"
                             ".tran 10n 20u\n"
                             ".end\n";
    auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(r.error);
    REQUIRE(r.success);
    REQUIRE(!r.time.empty());
    CHECK(vec(r, "@m1[ig]").size() == r.time.size());
    CHECK(vec(r, "@rs[i]").size() == r.time.size());
    CHECK(r.vectors.count("@m1[ib]") == 0);
    check_on_state_currents(r);
}

TEST_CASE("an explicit save of a VDMOS parameter it does not have is not saved, the others are", "[ngspice][savecurrents]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");
    const std::string deck = std::string(vdmos_deck_body()) +
                             ".save v(d) v(dd) v(s) @m1[id] @m1[is] @m1[ib] @rs[i]\n"
                             ".tran 10n 20u\n"
                             ".end\n";
    auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(r.error);
    REQUIRE(r.success);
    REQUIRE(!r.time.empty());
    CHECK(r.vectors.count("@m1[ib]") == 0);
    CHECK(vec(r, "@rs[i]").size() == r.time.size());
    check_on_state_currents(r);
}

TEST_CASE("a saved device current with no value in .ac is sent as NaN, the next one is intact", "[ngspice][savecurrents]") {
    if (!Kirchhoff::ngspice_in_process_available()) SKIP("built without libngspice");
    // @c1[i] gets no value at any .ac point; @r1[resistance] is saved after it, so it heads ngspice's vector list.
    const std::string deck =
        "* rc lowpass, a capacitor current saved in .ac\n"
        "V1 in 0 AC 1\n"
        "R1 in out 1k\n"
        "C1 out 0 159.155n\n"
        ".save v(out) @c1[i] @r1[resistance]\n"
        ".ac dec 10 100 10k\n"
        ".end\n";
    auto r = Kirchhoff::run_ngspice_in_process(deck);
    INFO(r.error);
    REQUIRE(r.success);
    const auto& f = vec(r, "frequency");
    const auto& res = vec(r, "@r1[resistance]");
    const auto& ic = vec(r, "@c1[i]");
    REQUIRE(f.size() == 21);   // dec 10 over two decades, both ends included
    REQUIRE(res.size() == f.size());
    REQUIRE(ic.size() == f.size());
    for (size_t k = 0; k < f.size(); ++k) {
        CHECK(res[k] == Catch::Approx(1000.0));
        CHECK(std::isnan(ic[k]));
    }
}
