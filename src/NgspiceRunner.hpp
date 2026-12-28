#pragma once

// Kirchhoff::NgspiceRunner — run an ngspice deck IN-PROCESS via libngspice (the shared-library API),
// instead of shelling out to the `ngspice -b` CLI. This is the native half of MKF-migration item 4
// (docs/MKF_MIGRATION.md): the same libngspice path the in-browser WASM run (P5) will reuse.
//
// Build gating: the implementation is compiled only when ENABLE_NGSPICE is defined (the CMake option
// finds libngspice + <ngspice/sharedspice.h>). When OFF, available() returns false and run() throws —
// callers fall back to the CLI. No silent no-op (per the no-fallbacks rule).
//
// Scope: this runs a magnetics-free converter deck (the kind Kirchhoff::tas_to_ngspice emits) and
// returns the raw transient vectors. The real-magnetic co-simulation (MKF's simulate_magnetic_circuit /
// extract_operating_point(Magnetic)) deliberately stays in MKF and is NOT ported here.

#include <functional>
#include <string>
#include <vector>
#include <map>
#include <optional>
#include <stdexcept>

// KH_RUNNER_API marks the runner's public surface. The runner objects are compiled with hidden visibility;
// libKirchhoffApi exports exactly these names so the PyKirchhoff extension (and anything else in the process)
// uses ITS runner: one set of libngspice callbacks, one initialisation state and one run lock per process
// (ABT #3015). In a static link (tests, libkirchhoff.a) the attribute changes nothing.
#if defined(_WIN32)
  #define KH_RUNNER_API
#else
  #define KH_RUNNER_API __attribute__((visibility("default")))
#endif

namespace Kirchhoff {

// The matrix solver every Kirchhoff ngspice deck selects on its `.options` card (Alf 2026-12-05, "KLU"). ngspice's
// default, Sparse 1.3, picks its pivot order once at t = 0 (Markowitz on values, no row scaling) and only notices an
// exactly-zero pivot when it refactors after a switch changes state, so whether a stiff switching deck gets through a
// hard commutation or collapses to "Timestep too small" depended on the row/column numbering -- any unrelated card
// (a disconnected 0 V source, a dummy resistor, an extra driver element) flipped pass/fail. KLU (block-triangular
// pre-ordering, AMD on the structure, row-scaled partial pivoting) made pass/fail independent of such cards on every
// deck measured, natively (libngspice 42) and in the WASM build (45.2, KLU compiled in), with Vout within 0.1 % of
// Sparse. ngspice-only: LTspice rejects the option. A circuit-level option: it goes away with the circuit.
// KLU refuses an `.ic` on a node with no diagonal matrix entry; the assembler's .ic rule (TasAssembler) keeps to that.
inline constexpr const char* kNgspiceMatrixSolverOption = "klu";

// How a run ended, as a fixed code (ABT #2729). Callers decide on this, never on the message or the console
// text. The runner classifies ngspice's own output in ONE place (ngspice offers nothing but text for a mid-run
// abort); everything downstream switches on the code.
enum class NgspiceRunStatus : int {
    COMPLETED = 0,           // the analysis ran to its end
    TIMESTEP_TOO_SMALL = 1,  // the transient's time step collapsed ("Timestep too small"); the run stopped short
    SINGULAR_MATRIX = 2,     // the matrix could not be solved (floating node, loop of voltage sources, ...)
    ABORTED = 3,             // ngspice reported the simulation aborted, without one of the causes above
    FATAL_ERROR = 4,         // ngspice reported a fatal error
    EXITED_WITH_ERROR = 5,   // ngspice left its command loop with a non-zero status
    TIMED_OUT = 6,           // the run did not finish within the caller's time limit and was halted
    NO_DATA = 7,             // the run reported no error but produced no samples (in-process runs only)
    STATE_RESET_FAILED = 8,  // the interpreter's variables could not be put back to their start-up state before the
                             // run (ABT #3532); nothing was simulated, because a deck would have inherited an earlier one's
    DECK_LOAD_FAILED = 9,    // the deck did not load into a circuit (an unknown subcircuit or model, a missing include,
                             // a card ngspice rejects): nothing was simulated (Alf ruling 246). It used to wait out the
                             // whole time limit and report TIMED_OUT, or COMPLETED from a console run.
};

KH_RUNNER_API const char* to_string(NgspiceRunStatus status);

// A run that did not complete, thrown by run_ngspice_console. status() says why; console() is everything ngspice
// printed, so a caller can still show the .meas lines it reached. Never thrown with COMPLETED.
class KH_RUNNER_API NgspiceRunError : public std::runtime_error {
public:
    NgspiceRunError(NgspiceRunStatus status, const std::string& message, std::string console);
    NgspiceRunStatus status() const noexcept { return status_; }
    const std::string& console() const noexcept { return console_; }

private:
    NgspiceRunStatus status_;
    std::string console_;
};

struct KH_RUNNER_API NgspiceRunResult {
    bool success = false;                                     // status == COMPLETED
    NgspiceRunStatus status = NgspiceRunStatus::NO_DATA;
    std::string error;                                        // for people: what ngspice said (empty on success)
    std::vector<double> time;                                 // transient time vector
    std::map<std::string, std::vector<double>> vectors;       // RAW ngspice vector name -> samples
                                                              // (look up via average(), which canonicalizes)
    std::map<std::string, std::vector<double>> vectorsImag;   // imaginary parts for COMPLEX (.ac) vectors;
                                                              // absent for purely real (transient) runs

    // Time-average of a vector over [from, to] — the in-process equivalent of `meas tran <x> AVG ...`.
    // Trapezoidal integration over the captured samples in the window, divided by the window length.
    // `name` is matched case-insensitively, with or without a "v(...)"/"i(...)" wrapper and any plot
    // prefix (e.g. "tran1.vout"). Returns nullopt if the vector or window has no samples.
    std::optional<double> average(const std::string& name, double from, double to) const;

    // Drop every sample with t < tStart from `time` and all `vectors`. NEEDED because the
    // shared-library data callback streams EVERY computed timepoint — a `.tran step stop tstart`
    // directive does NOT trim what this runner captures (tstart only gates ngspice's own stored
    // plot), so any deck that relies on a settle window must call this after the run.
    void drop_samples_before(double tStart);
};

// True iff Kirchhoff was built with libngspice (ENABLE_NGSPICE). When false, run_in_process throws.
KH_RUNNER_API bool ngspice_in_process_available();

// Run an ngspice deck string in-process. Any trailing `.control … .endc` block is stripped (this runner
// issues `run` itself and reads the vectors back through the shared-library data callback), so the deck
// only needs the circuit + `.options`/`.ic`/`.tran` analysis + `.end`. The analysis runs on ngspice's
// background thread (`bg_run`), so `timeoutSeconds` STOPS it (Alf ruling 255): at the limit the run is
// halted and returned as TIMED_OUT, without samples, within about a second of the limit. (The WASM build
// has no threads: there `run` is synchronous and the limit is only checked once it returns.) Throws
// std::runtime_error if libngspice is unavailable.
KH_RUNNER_API NgspiceRunResult run_ngspice_in_process(const std::string& deck, double timeoutSeconds = 300.0);

// Run a transient deck in-process in chunks of `chunkSeconds` of simulated time (ABT #2731): ngspice's own
// breakpoints pause the ONE transient (`stop when time > t`, then `resume`), so the result is the same run, not a
// series of restarts. After each pause `keepRunning` sees every sample kept so far; it returns false to end the
// run there (status COMPLETED, the run simply ends early), and it may drop samples it no longer needs
// (drop_samples_before) to bound memory on a long run. The run also ends at the deck's own stop time.
// `timeoutSeconds` is checked between chunks (TIMED_OUT). Works without a background thread (the WASM build).
// The pauses sit at breakOffset + k * chunkSeconds (k = 1, 2, ...): pass the offset that keeps them clear of gate
// edges, as the assembler does for the stop time.
KH_RUNNER_API NgspiceRunResult run_ngspice_in_process_chunked(const std::string& deck, double chunkSeconds, double breakOffset,
                                                const std::function<bool(NgspiceRunResult&)>& keepRunning,
                                                double timeoutSeconds = 300.0);

// A console run: how it ended and everything ngspice printed.
struct NgspiceConsoleRun {
    NgspiceRunStatus status = NgspiceRunStatus::COMPLETED;
    std::string message;                                      // for people; empty when COMPLETED
    std::string console;
};

// In-process replacement for `ngspice -b <deck>`: run the deck INCLUDING its `.control … .endc` block
// (libngspice executes run/meas/wrdata on load) and return how it ended plus the captured console text. A run
// that stops short is reported through `status`, not thrown: a .meas over a window the run never reached still
// prints a number (ngspice prints "vout = 0" after "Timestep too small"), so read the console only when status is
// COMPLETED. A deck that does not load is reported as DECK_LOAD_FAILED. The deck is loaded and its block run on
// ngspice's background thread, so `timeoutSeconds` STOPS the run (Alf ruling 255): at the limit the analysis in
// progress is halted, the rest of the block runs on what was simulated, and the run is TIMED_OUT within about a
// second of the limit. Throws if libngspice is unavailable, and in the WASM build (no thread to bound the run with).
KH_RUNNER_API NgspiceConsoleRun run_ngspice_console_run(const std::string& deck, double timeoutSeconds = 600.0);

// The same run, returning only the console text — for callers that parse `.meas` results (e.g.
// Kirchhoff/scripts/regulate.py). Throws NgspiceRunError when the run did not complete, so an aborted run can
// never be read as a measurement.
KH_RUNNER_API std::string run_ngspice_console(const std::string& deck, double timeoutSeconds = 600.0);

} // namespace Kirchhoff
