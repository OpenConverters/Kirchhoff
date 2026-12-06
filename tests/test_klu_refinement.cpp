// ABT #3012: Kirchhoff's bundled ngspice 47 carries patches/ngspice/0002-klu-one-step-iterative-refinement.patch
// (one step of iterative refinement, long-double residual, after every real KLU solve). This test pins the deck that
// made the patch necessary, so the patch cannot be dropped or broken without a failure here.
//
// The deck is the SEPIC TIDA-00781 operating point of test_ptp (12 V -> 12 V, 1 A, 250 kHz) exactly as the assembler
// wrote it with `.options ... klu` (stimulus_migration s23/key/decks/test_ptp/deck_008.cir, byte for byte).
// Q1 is off at t = 0, so the common mode of the floating coupling capacitor Cs (nodeA, nodeB and the diode's internal
// node) is held only by Roff (1e-6 S) and the inductor branches, against Cs/dt and 1/RS (1e6 S): cond2(A) = 1.6e13 at
// t = 40 ps. Plain klu_solve returns that common mode with a sign-changing error of ~5e-4 V, the inductor LTE test
// rejects step after step, and the run ends at 0.6 ns as a singular matrix / "timestep too small". With the
// refinement step the error is ~5e-9 V and the run completes.
//
// Expected Vout 11.9086 V: the 47 Sparse result on the same deck (an independent solver, which completes without the
// patch), matched to 5 digits by 47 KLU + refinement and unchanged (0.0000 %) across 7 option/model perturbations of
// the deck. Tolerance 0.1 % (~12 mV) = the deck's reltol (1e-3): the refined solve is entitled to differ from Sparse
// by what the LTE control allows, no more.

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "NgspiceRunner.hpp"

#include <string>

namespace {

constexpr double kTstop = 0.01692;

const char* sepic_deck_008() {
    return R"(* kirchhoff in-process run
* Kirchhoff TAS-assembled deck (ideal, one subcircuit per stage)
.subckt sepicCell vin gnd vout gate
LL1_pri vin nodeA 6.692940607e-05
LL2_pri gnd nodeB 8.676079191e-05
SQ1 nodeA gnd gate gnd SW_Q1
.model SW_Q1 SW(Vt=2.5 Vh=0.5 Ron=0.01 Roff=1e6)
CCs nodeA nodeB 4.022367591e-06
DD1 nodeB vout D_D1
.model D_D1 D(IS=9.988408988e-15 N=1 RS=1e-6)
.ends sepicCell

.subckt filter in rtn
CCout in rtn 1.25e-06
.ends filter

XsepicCell Vin 0 Vout sepicCell__gate sepicCell
Xfilter Vout 0 filter
VVin Vin 0 DC 12
Rload Vout 0 12
Vstim_sepicCell_Q1 sepicCell__gate 0 PULSE(0 5 0 1n 1n 2.067119283e-06 4e-06)
.options reltol=1e-3 abstol=1e-9 vntol=1e-06 method=gear savecurrents klu
.tran 2e-08 0.01692 0 2e-08
.end
)";
}

} // namespace

TEST_CASE("KLU with one refinement step completes the ill-conditioned SEPIC deck", "[ngspice][klu-refinement]") {
    if (!Kirchhoff::ngspice_in_process_available())
        SKIP("Kirchhoff built without libngspice (ENABLE_NGSPICE off) — the bundled ngspice patch is not exercised");

    const Kirchhoff::NgspiceRunResult r = Kirchhoff::run_ngspice_in_process(sepic_deck_008(), 300.0);
    INFO("status " << Kirchhoff::to_string(r.status) << ": " << r.error);
    REQUIRE(r.status == Kirchhoff::NgspiceRunStatus::COMPLETED);
    REQUIRE_FALSE(r.time.empty());
    CHECK(r.time.back() == Catch::Approx(kTstop).epsilon(1e-9));

    const auto vout = r.average("v(Vout)", 0.9 * kTstop, kTstop);
    REQUIRE(vout.has_value());
    CHECK(*vout == Catch::Approx(11.9086).epsilon(1e-3));
}
