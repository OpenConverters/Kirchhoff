#include "NgspiceRunner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <sstream>
#include <new>
#include <stdexcept>

namespace Kirchhoff {
namespace {

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return std::tolower(c); });
    return s;
}

// Canonicalize a vector name for matching: lower-case; strip a "v(...)" / "i(...)" wrapper; strip any
// "plot." prefix (ngspice may name a vector "tran1.vout"); and strip a trailing "#branch" (ngspice names
// a source's current "VVin#branch"). So average("v(Vout)")/"vout"/"tran1.vout" and
// average("i(VVin)")/"VVin#branch" all resolve to their captured vector.
std::string canonical_vec(std::string name) {
    name = to_lower(name);
    if (name.size() > 3 && (name.compare(0,2,"v(")==0 || name.compare(0,2,"i(")==0) && name.back()==')')
        name = name.substr(2, name.size() - 3);
    auto dot = name.rfind('.');
    if (dot != std::string::npos) name = name.substr(dot + 1);
    auto br = name.rfind("#branch");
    if (br != std::string::npos && br + 7 == name.size()) name = name.substr(0, br);
    return name;
}

} // namespace

std::optional<double> NgspiceRunResult::average(const std::string& name, double from, double to) const {
    const std::string want = canonical_vec(name);
    const std::vector<double>* v = nullptr;
    for (const auto& kv : vectors) {
        if (canonical_vec(kv.first) == want) { v = &kv.second; break; }
    }
    if (!v || v->size() != time.size() || time.empty()) return std::nullopt;
    // Trapezoidal mean over [from, to].
    double area = 0.0, span = 0.0;
    for (size_t i = 1; i < time.size(); ++i) {
        double t0 = time[i-1], t1 = time[i];
        if (t1 <= from || t0 >= to) continue;
        double a = std::max(t0, from), b = std::min(t1, to);
        if (b <= a) continue;
        // linear interpolation of the sample values at the clipped sub-interval ends
        auto interp = [&](double t){
            double f = (t1 > t0) ? (t - t0) / (t1 - t0) : 0.0;
            return (*v)[i-1] + f * ((*v)[i] - (*v)[i-1]);
        };
        area += 0.5 * (interp(a) + interp(b)) * (b - a);
        span += (b - a);
    }
    if (span <= 0.0) return std::nullopt;
    return area / span;
}

void NgspiceRunResult::drop_samples_before(double tStart) {
    size_t k = 0;
    while (k < time.size() && time[k] < tStart) ++k;
    if (k == 0) return;
    time.erase(time.begin(), time.begin() + static_cast<std::ptrdiff_t>(k));
    for (auto& kv : vectors) {
        auto& v = kv.second;
        const size_t n = std::min(k, v.size());
        v.erase(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(n));
    }
}

const char* to_string(NgspiceRunStatus status) {
    switch (status) {
        case NgspiceRunStatus::COMPLETED: return "COMPLETED";
        case NgspiceRunStatus::TIMESTEP_TOO_SMALL: return "TIMESTEP_TOO_SMALL";
        case NgspiceRunStatus::SINGULAR_MATRIX: return "SINGULAR_MATRIX";
        case NgspiceRunStatus::ABORTED: return "ABORTED";
        case NgspiceRunStatus::FATAL_ERROR: return "FATAL_ERROR";
        case NgspiceRunStatus::EXITED_WITH_ERROR: return "EXITED_WITH_ERROR";
        case NgspiceRunStatus::TIMED_OUT: return "TIMED_OUT";
        case NgspiceRunStatus::NO_DATA: return "NO_DATA";
        case NgspiceRunStatus::STATE_RESET_FAILED: return "STATE_RESET_FAILED";
        case NgspiceRunStatus::DECK_LOAD_FAILED: return "DECK_LOAD_FAILED";
    }
    throw std::logic_error("to_string(NgspiceRunStatus): unknown status " + std::to_string(static_cast<int>(status)));
}

NgspiceRunError::NgspiceRunError(NgspiceRunStatus status, const std::string& message, std::string console)
    : std::runtime_error(message), status_(status), console_(std::move(console)) {
    if (status == NgspiceRunStatus::COMPLETED)
        throw std::logic_error("NgspiceRunError: a completed run is not an error");
}

} // namespace Kirchhoff

#ifdef ENABLE_NGSPICE
#include <ngspice/sharedspice.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace Kirchhoff {
namespace {

// Per-run capture state, passed to libngspice via the userData pointer. The ngspice transient runs on a
// BACKGROUND thread that writes this state concurrently with the wait loop reading it, so the shared flags
// are atomic and the sample buffers are mutex-guarded. The state is heap-allocated and kept alive past the
// function return (see g_activeCapture) so a lingering background thread can never write freed memory.
struct Capture {
    std::mutex mtx;                                            // guards time / vectors / errorMessage / console
    std::vector<double> time;
    std::map<std::string, std::vector<double>> vectors;
    std::map<std::string, std::vector<double>> vectorsImag;
    std::string console;                                       // full SendChar text (for .meas parsing)
    std::deque<std::string> recentErr;                         // last few "stderr" lines (for error reports)
    std::atomic<bool> complete{false};
    std::atomic<bool> error{false};
    std::atomic<bool> bgStarted{false};                        // ngspice's background thread began
    std::atomic<bool> bgExited{false};                         // ... and reported its end (bgtr(true))
    bool bgGone = false;                                       // ... and has ended: no callback of it can follow
                                                               // (guarded by mtx, signalled through bgEnded)
    std::condition_variable bgEnded;
    std::atomic<bool> leftCommandLoop{false};                  // controlled_exit was called during this run
    std::string errorMessage;
    NgspiceRunStatus status = NgspiceRunStatus::COMPLETED;    // the FIRST failure seen (guarded by mtx)
};

// Definitive ngspice signatures that the transient did NOT complete correctly. ngspice does not always
// call controlled_exit on a mid-run abort (the bg thread just stops), so these are detected from the
// character output — otherwise a crashed run returns partial data that looks like success. This is the ONE
// place ngspice's text is read; it becomes a NgspiceRunStatus and nothing downstream looks at the text.
std::optional<NgspiceRunStatus> fatal_status(const char* out) {
    static const std::pair<const char*, NgspiceRunStatus> sigs[] = {
        {"Timestep too small", NgspiceRunStatus::TIMESTEP_TOO_SMALL},
        {"singular matrix", NgspiceRunStatus::SINGULAR_MATRIX},
        {"simulation(s) aborted", NgspiceRunStatus::ABORTED},
        {"Fatal error", NgspiceRunStatus::FATAL_ERROR},
    };
    for (const auto& [sig, status] : sigs)
        if (std::strstr(out, sig)) return status;
    return std::nullopt;
}

// Record a failure; the first one is the cause (ngspice prints "Timestep too small" before "simulation(s)
// aborted"). Caller holds c.mtx.
void record_failure(Capture& c, NgspiceRunStatus status, const std::string& message) {
    if (c.error) return;
    c.status = status;
    c.errorMessage = message;
    c.error = true;
}

// The capture of the run in progress. libngspice is initialised ONCE per process (see
// begin_run), so the callbacks cannot receive the per-run state through ngSpice_Init's
// userData; they read it here instead. Null between runs: output then has nowhere to go and is dropped.
std::atomic<Capture*> g_runCapture{nullptr};

// Set by controlled_exit: ngspice has left its command loop, so the next run initialises it again.
std::atomic<bool> g_needsInit{true};

// How many of ngspice's last stderr lines a failed run quotes in its error message.
constexpr size_t kRecentErrLines = 6;

std::string recent_err_text(const Capture& c) {
    std::string s;
    for (const auto& l : c.recentErr) { if (!s.empty()) s += " | "; s += l; }
    return s;
}

extern "C" int kh_send_char(char* out, int /*id*/, void* /*ud*/) {
    Capture* c = g_runCapture.load();
    if (!out || !c) return 0;
    std::lock_guard<std::mutex> lk(c->mtx);
    // Capture the full console stream so run_ngspice_console can return the `.meas`
    // results (libngspice strips a leading "stdout "/"stderr " tag from each line).
    const char* text = out;
    if (std::strncmp(out, "stdout ", 7) == 0) text = out + 7;
    else if (std::strncmp(out, "stderr ", 7) == 0) text = out + 7;
    c->console.append(text);
    c->console.push_back('\n');
    // Keep ngspice's own last error lines so a failed run reports WHY it failed (ABT #2524: the runner
    // returned only "ngspice exit status 1", hiding ngspice's message).
    if (std::strncmp(out, "stderr ", 7) == 0) {
        c->recentErr.emplace_back(text);
        if (c->recentErr.size() > kRecentErrLines) c->recentErr.pop_front();
    }
    if (auto status = fatal_status(out)) record_failure(*c, *status, out);
    return 0;
}

extern "C" int kh_send_stat(char* out, int /*id*/, void* /*ud*/) {
    Capture* c = g_runCapture.load();
    if (out && c && std::strstr(out, "--ready--")) c->complete = true;
    return 0;
}

extern "C" int kh_controlled_exit(int status, bool /*immediate*/, bool /*quit*/, int /*id*/, void* /*ud*/) {
    g_needsInit = true;
    if (Capture* c = g_runCapture.load()) {
        c->leftCommandLoop = true;
        if (status != 0) {
            std::lock_guard<std::mutex> lk(c->mtx);
            const std::string why = recent_err_text(*c);
            record_failure(*c, NgspiceRunStatus::EXITED_WITH_ERROR,
                           "ngspice exit status " + std::to_string(status) +
                               (why.empty() ? std::string(" (ngspice printed no error text)") : ": " + why));
        }
        c->complete = true;
    }
    return status;
}

extern "C" int kh_send_data(pvecvaluesall vecs, int /*count*/, int /*id*/, void* /*ud*/) {
    Capture* c = g_runCapture.load();
    if (!c || !vecs) return 0;
    std::lock_guard<std::mutex> lk(c->mtx);
    for (int i = 0; i < vecs->veccount; ++i) {
        const char* nm = vecs->vecsa[i]->name;
        if (!nm) continue;
        std::string lname = to_lower(nm);
        bool isTime = (lname == "time") ||
                      (lname.size() > 5 && lname.compare(lname.size()-5, 5, ".time") == 0);
        if (isTime) {
            c->time.push_back(vecs->vecsa[i]->creal);
        } else {
            c->vectors[nm].push_back(vecs->vecsa[i]->creal);
            // .ac vectors are complex; keep the imaginary part so callers can
            // form magnitudes. Transient vectors never set is_complex.
            if (vecs->vecsa[i]->is_complex) c->vectorsImag[nm].push_back(vecs->vecsa[i]->cimag);
        }
    }
    return 0;
}

extern "C" int kh_send_initdata(pvecinfoall /*info*/, int /*id*/, void* /*ud*/) { return 0; }

// The most recent run's capture state, held so it outlives run_ngspice_in_process even if a timed-out
// background thread is still (briefly) writing to it. libngspice serializes runs, so a single slot is
// enough; the next run replaces it only after that run has waited for its own thread to stop.
std::shared_ptr<Capture> g_activeCapture;

// Marks the run's background thread as ended when that thread ends (a thread_local's destructor runs at thread exit,
// a normal return and pthread_exit alike). bgtr(true) is not the end: when ngspice leaves its command loop on the
// thread (shared_exit: a fatal error or `quit`), it calls bgtr(true) FIRST and the controlled-exit callback after it,
// so a run that stopped waiting at bgtr(true) could read its status before the exit was recorded.
struct BackgroundThreadEnd {
    std::shared_ptr<Capture> cap;
    ~BackgroundThreadEnd() {
        if (!cap) return;
        {
            std::lock_guard<std::mutex> lk(cap->mtx);
            cap->bgGone = true;
        }
        cap->bgEnded.notify_all();
    }
};

// ngspice calls this from its background thread with fl_exited (sharedspice.c _thread_run: bgtr(fl_exited, ...)):
// false when the thread starts and true when it has finished, although sharedspice.h documents the flag as "true if
// thread is running". Only a `bg_` command starts that thread (Alf ruling 255: both runners' runs).
extern "C" int kh_bg_running(bool exited, int /*id*/, void* /*ud*/) {
    Capture* c = g_runCapture.load();
    if (!c) return 0;
    if (exited) {
        c->bgExited = true;
        c->complete = true;
    } else {
        // every `bg_` command starts a new thread, so this thread's guard is still unset
        thread_local BackgroundThreadEnd end;
        end.cap = g_activeCapture;
        c->bgStarted = true;
    }
    return 0;
}

// ONE run at a time per process (ABT #3015). libngspice has one interpreter and one circuit list, and the state
// above (g_runCapture, g_activeCapture, g_needsInit, the variable baseline) describes the single run in
// progress. Threads that reach this runner at the same time -- a PyKirchhoff thread and a PyOpenMagnetics thread,
// both through libKirchhoffApi's one copy of it -- queue here. A run started from inside a run on the same
// thread (e.g. from a chunked run's keepRunning) would deadlock, so it throws instead.
std::mutex g_runMutex;
thread_local bool t_inRun = false;

class RunLock {
public:
    RunLock() {
        if (t_inRun)
            throw std::logic_error("libngspice: a run was started from inside another run on the same thread");
        lock_ = std::unique_lock<std::mutex>(g_runMutex);
        t_inRun = true;
    }
    ~RunLock() { t_inRun = false; }
    RunLock(const RunLock&) = delete;
    RunLock& operator=(const RunLock&) = delete;

private:
    std::unique_lock<std::mutex> lock_;
};

// ---- Interpreter variables: one deck's settings must not reach the next run (ABT #2705) ----------------
// libngspice keeps ONE front-end interpreter for the whole process, and a deck can write its global
// variables: `.options cshunt=` sets `cshunt_value` (frontend/inp.c eval_opt), `.temp` sets `temp`,
// `.options seed=` sets `rndseed`, and a `.control` block may `set` anything. `remcirc` frees the circuit
// but none of these, so a later deck that never asked for them inherited them: a real deck's cshunt moved
// the next (ideal) TL431 deck from 2.496 V to 2.078 V. Circuit-level options (reltol, rshunt, itl4, gmin,
// method, ...) live in the circuit and DO go away with it.
// The fix is a snapshot, not a list of known names: the variable set right after the first ngSpice_Init is
// the baseline, and every run starts by putting the interpreter back to it (unset what a deck added,
// re-set what it changed or removed). ngspice offers no API to enumerate variables, so the snapshot reads
// the output of its own `set` command: one line per variable, "<name>\t<value>", internal read-only ones
// prefixed "* " (curplot, plots, ...), which are skipped — they are not settable and track the plots.
using VariableSet = std::map<std::string, std::string>;

// Run one interpreter command and return what it printed. A private capture receives the output, so no
// run's console is touched; runs are serialised, so nothing else is printing meanwhile.
std::string command_output(const char* command) {
    Capture probe;
    Capture* previous = g_runCapture.exchange(&probe);
    ngSpice_Command(const_cast<char*>(command));
    g_runCapture = previous;
    std::lock_guard<std::mutex> lk(probe.mtx);
    return probe.console;
}

VariableSet current_variables() {
    VariableSet vars;
    std::istringstream in(command_output("set"));
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line.compare(0, 2, "* ") == 0) continue;
        const size_t cut = line.find_first_of(" \t");
        const std::string name = line.substr(0, cut);
        std::string value;
        if (cut != std::string::npos) {
            const size_t from = line.find_first_not_of(" \t", cut);
            if (from != std::string::npos) value = line.substr(from);
        }
        vars[name] = value;
    }
    return vars;
}

// The `set` command that gives `name` the value `set` printed for it: a bare name is a boolean, a
// parenthesised value is a list (printed in set's own list syntax), a number stays a number, anything else
// is a string and is quoted.
std::string set_command(const std::string& name, const std::string& value) {
    if (value.empty()) return "set " + name;
    if (value.front() == '(') return "set " + name + " = " + value;
    char* end = nullptr;
    std::strtod(value.c_str(), &end);
    if (end && *end == '\0') return "set " + name + "=" + value;
    return "set " + name + "=\"" + value + "\"";
}

// The interpreter's variables as they stood right after initialisation (captured once per process: a
// later ngSpice_Init does not clear what earlier decks set, so it must not re-take the snapshot).
std::optional<VariableSet> g_baselineVariables;

// Put the interpreter's variables back to the baseline, then read them again and require that they ARE the
// baseline (ABT #3532): a `set`/`unset` that ngspice silently refused would otherwise let one deck's
// settings reach the next. The check costs one more `set` only on a run that had something to put back.
// Throws NgspiceRunError(STATE_RESET_FAILED) naming the variables that differ; nothing is simulated.
void restore_baseline_variables() {
    const VariableSet now = current_variables();
    bool changed = false;
    for (const auto& [name, value] : now)
        if (!g_baselineVariables->count(name)) {
            ngSpice_Command(const_cast<char*>(("unset " + name).c_str()));
            changed = true;
        }
    for (const auto& [name, value] : *g_baselineVariables) {
        auto it = now.find(name);
        if (it == now.end() || it->second != value) {
            ngSpice_Command(const_cast<char*>(set_command(name, value).c_str()));
            changed = true;
        }
    }
    if (!changed) return;
    const VariableSet after = current_variables();
    std::string differing;
    for (const auto& [name, value] : after) {
        auto it = g_baselineVariables->find(name);
        if (it == g_baselineVariables->end() || it->second != value) differing += (differing.empty() ? "" : ", ") + name;
    }
    for (const auto& [name, value] : *g_baselineVariables)
        if (!after.count(name)) differing += (differing.empty() ? "" : ", ") + name;
    if (!differing.empty())
        throw NgspiceRunError(NgspiceRunStatus::STATE_RESET_FAILED,
                              "libngspice: could not restore the interpreter variables to their start-up state: " + differing,
                              std::string());
}

// Make `cap` the run in progress, initialising libngspice first if it is not (yet, or any more), and put the
// interpreter's variables back to their post-initialisation state so nothing an earlier deck set applies.
// ngSpice_Init is NOT re-run per simulation: it re-creates the interpreter's start-up state (command
// table, spinit, device list) on top of the old one without freeing it, which leaked ~120 kB per run.
void begin_run(const std::shared_ptr<Capture>& cap) {
    g_activeCapture = cap;
    g_runCapture = cap.get();
    if (g_needsInit.exchange(false)) {
        // No start-up scripts, on every platform (ABT #3015). `spinit` lives in the data directory compiled into
        // the library (the BUILD tree's share/ngspice, absent from an installed or WASM runtime) and loads the
        // XSPICE code-model plug-ins from there; a `.spiceinit` in the working or home directory is a user's
        // script of interpreter commands that would apply to every deck. Without both, a deck runs the same
        // natively (build tree or relocated install, any user, any cwd) as in WASM, which never had either.
        // Both calls set interpreter variables that ngSpice_Init reads, so they must come first. ngspice 47
        // ignores `no_spiceinit` on hosts with <pwd.h>; patches/ngspice/0003 makes it honour it there.
        if (ngSpice_nospinit() != 0) {
            g_needsInit = true;
            throw std::runtime_error("libngspice: ngSpice_nospinit failed");
        }
        if (ngSpice_nospiceinit() != 0) {
            g_needsInit = true;
            throw std::runtime_error("libngspice: ngSpice_nospiceinit failed");
        }
        if (ngSpice_Init(kh_send_char, kh_send_stat, kh_controlled_exit,
                         kh_send_data, kh_send_initdata, kh_bg_running, nullptr) != 0) {
            g_needsInit = true;
            throw std::runtime_error("libngspice: ngSpice_Init failed");
        }
        // WASM workaround #1: under emscripten there is no /proc/meminfo, so ngspice's available-memory
        // probe returns 0 and aborts with a false "not enough memory". Disabling the check is harmless on
        // native (where memory is plentiful) and required for the in-browser run. (Workaround #2 —
        // treating a non-empty time vector as completion when the sync WASM build's `run` returns without
        // firing the bg-thread callback — is handled by the wait loop via ngSpice_running() + cap.time.)
        ngSpice_Command(const_cast<char*>("set no_mem_check"));
        if (!g_baselineVariables) g_baselineVariables = current_variables();
    }
    try {
        restore_baseline_variables();
    } catch (...) {
        g_runCapture = nullptr;     // no run is in progress: the deck was never loaded
        throw;
    }
}

// Release everything a run left inside libngspice. `remcirc` frees the circuit but NOT the plot the run
// created (every simulated vector, the whole transient): without `destroy all` each run kept its full
// waveform set alive — ~100 MB per push-pull run in the browser, until the WASM heap hit
// std::bad_alloc. Our own copy of the data lives in the Capture, so nothing ngspice holds is needed.
void end_run() {
    ngSpice_Command(const_cast<char*>("destroy all"));
    ngSpice_Command(const_cast<char*>("remcirc"));
    g_runCapture = nullptr;
}

// Whether the deck just handed to ngSpice_Circ became a circuit (Alf ruling 246). ngSpice_Circ returns 0 for a
// deck ngspice could not load (an unknown subcircuit or model: ngspice prints its error and keeps no circuit), and
// the `run` after it then does nothing and fires no completion callback, so the wait ran to the time limit and the
// run was reported as TIMED_OUT (a console run, whose .control block never ran, as COMPLETED). ngspice has no API
// call for "is a circuit loaded"; its `setcirc` command lists the loaded circuits under "List of circuits loaded:"
// and prints only an error when there is none. Like fatal_status this reads ngspice's own text inside the runner,
// and nothing downstream sees it: callers get DECK_LOAD_FAILED.
bool circuit_loaded() {
    return command_output("setcirc").find("List of circuits loaded") != std::string::npos;
}

// The message of a DECK_LOAD_FAILED run: ngspice's own last error lines (which name the card it rejected).
std::string deck_load_message(Capture& c) {
    std::lock_guard<std::mutex> lk(c.mtx);
    const std::string why = recent_err_text(c);
    return "ngspice did not load the deck" + (why.empty() ? std::string(" (ngspice printed no error text)") : ": " + why);
}

// Drop a trailing `.control … .endc` block (case-insensitive) — we run via the API, not the deck's
// interactive block — and keep everything else (circuit + .options/.ic/.tran + .end).
std::string strip_control_block(const std::string& deck) {
    std::istringstream in(deck);
    std::ostringstream out;
    std::string line;
    bool inControl = false;
    while (std::getline(in, line)) {
        std::string t = to_lower(line);
        // left-trim for the directive check
        size_t p = t.find_first_not_of(" \t");
        std::string head = (p == std::string::npos) ? "" : t.substr(p);
        if (!inControl && head.compare(0, 8, ".control") == 0) { inControl = true; continue; }
        if (inControl) { if (head.compare(0, 5, ".endc") == 0) inControl = false; continue; }
        out << line << "\n";
    }
    return out.str();
}

#ifndef __EMSCRIPTEN__
// Wait for the run's background thread (started by a `bg_` command just issued) to end, and stop it at `deadline`
// (Alf ruling 255). bg_halt interrupts the analysis in progress and waits up to ~1 s for the thread; whatever the
// thread still has to do (the rest of a .control block) it is halted again until it has ended, so the circuit and the
// capture are never released under a running simulation. Returns whether the limit was reached. Throws if the thread
// had not even started by the limit. Afterwards ngspice's "background run" flag is cleared, privately: a thread that
// ended on its own leaves it set, and the next command would print a stop notice into whatever capture is current.
bool wait_for_background_run(Capture& cap, std::chrono::steady_clock::time_point deadline) {
    bool timedOut = false;
    {
        std::unique_lock<std::mutex> lk(cap.mtx);
        if (!cap.bgEnded.wait_until(lk, deadline, [&] { return cap.bgGone; })) {
            if (!cap.bgStarted) {
                lk.unlock();
                g_runCapture = nullptr;
                throw std::runtime_error("libngspice: the background thread of a run did not start within the time "
                                         "limit");
            }
            timedOut = true;
            while (!cap.bgGone) {
                lk.unlock();   // ngspice's callbacks take this lock
                if (ngSpice_running()) ngSpice_Command(const_cast<char*>("bg_halt"));
                lk.lock();
                cap.bgEnded.wait_for(lk, std::chrono::milliseconds(2), [&] { return cap.bgGone; });
            }
        }
    }
    (void)command_output("bg_halt");
    return timedOut;
}
#endif

} // namespace

bool ngspice_in_process_available() { return true; }

NgspiceRunResult run_ngspice_in_process(const std::string& deck, double timeoutSeconds) {
    RunLock runLock;
    NgspiceRunResult result;
    // Heap-allocate the capture and publish it before wiring the callbacks. Replacing g_activeCapture here
    // drops the previous run's state (whose thread we already waited for) and keeps THIS run's state alive
    // for the whole function — and beyond, if we have to abandon a hung background thread.
    auto cap = std::make_shared<Capture>();
    begin_run(cap);

    // Build the circuit line array. ngspice treats line 1 as the title, so prepend one so the first
    // real card is not swallowed. Storage must outlive the char* array (no realloc after .data()).
    std::vector<std::string> lines;
    lines.emplace_back("* kirchhoff in-process run");
    std::istringstream in(strip_control_block(deck));
    std::string line;
    while (std::getline(in, line)) lines.push_back(line);

    std::vector<char*> cir;
    cir.reserve(lines.size() + 1);
    for (auto& l : lines) cir.push_back(const_cast<char*>(l.c_str()));
    cir.push_back(nullptr);

    if (ngSpice_Circ(cir.data()) != 0 || !circuit_loaded()) {
        result.error = deck_load_message(*cap);   // before end_run, whose remcirc adds a "no circuit" warning
        end_run();
        result.status = NgspiceRunStatus::DECK_LOAD_FAILED;
        return result;
    }

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<long>(timeoutSeconds * 1000.0));
#ifndef __EMSCRIPTEN__
    // Alf ruling 255: the time limit must stop the run. A plain `run` executes in the calling thread and cannot be
    // stopped from outside (bg_halt only stops ngspice's background thread), and the wait after it ended as soon as
    // samples existed, before it looked at the clock: a 1 ns-step RC deck given 2 s ran 63.6 s and came back
    // COMPLETED. `bg_run` runs the same analysis on ngspice's background thread, and bg_halt at the limit stops it.
    ngSpice_Command(const_cast<char*>("bg_run"));
    if (wait_for_background_run(*cap, deadline)) {
        end_run();
        result.status = NgspiceRunStatus::TIMED_OUT;
        result.error = "timeout after " + std::to_string(timeoutSeconds) + "s";
        return result;
    }
#else
    // The WASM build has no threads: ngspice runs `run` in the foreground and returns when it is done, so nothing can
    // stop it at the limit.
    try {
        ngSpice_Command(const_cast<char*>("run"));
    } catch (const std::bad_alloc&) {
        // The run exhausted memory (in the browser: the WASM heap) while ngspice was still accepting time
        // points — typically a transient whose time step collapsed. Report how far it got and what ngspice
        // said instead of a bare std::bad_alloc. ngspice was unwound mid-run: initialise it again next time.
        g_needsInit = true;
        g_runCapture = nullptr;
        std::string msg = "ngspice ran out of memory during the transient";
        {
            std::lock_guard<std::mutex> lk(cap->mtx);
            if (!cap->time.empty())
                msg += " at t = " + std::to_string(cap->time.back()) + " s after " +
                       std::to_string(cap->time.size()) + " accepted time points";
            const std::string why = recent_err_text(*cap);
            if (!why.empty()) msg += "; ngspice: " + why;
        }
        throw std::runtime_error(msg);
    }
    // The run has returned; wait for a completion callback, with a fallback (data captured + ngspice idle) and the
    // limit, as before (unchanged in this build).
    auto anySamples = [&] {                                    // read shared buffer under the lock
        std::lock_guard<std::mutex> lk(cap->mtx);
        return !cap->time.empty() || !cap->vectors.empty();    // .ac runs have no "time" vector
    };
    while (!cap->complete) {
        if (!ngSpice_running() && anySamples()) break;        // finished, callback may not have fired
        if (std::chrono::steady_clock::now() > deadline) {
            // bg_halt only REQUESTS a stop; wait for the background thread to actually stop before we let
            // the circuit and capture state go, so it can never write into freed memory.
            ngSpice_Command(const_cast<char*>("bg_halt"));
            for (int i = 0; i < 500 && ngSpice_running(); ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            end_run();
            result.status = NgspiceRunStatus::TIMED_OUT;
            result.error = "timeout after " + std::to_string(timeoutSeconds) + "s";
            return result;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
#endif

    // Free the circuit and its plot so the next run starts clean.
    end_run();

    // The run has ended (natively its thread has exited); copy the captured data out under the lock.
    {
        std::lock_guard<std::mutex> lk(cap->mtx);
        result.time = cap->time;
        result.vectors = cap->vectors;
        result.vectorsImag = cap->vectorsImag;
        result.error = cap->errorMessage;
        // an .ac run carries its sweep in `vectors` ("frequency"), never in `time`
        if (cap->error) result.status = cap->status;
        else if (result.time.empty() && result.vectors.empty()) {
            result.status = NgspiceRunStatus::NO_DATA;
            result.error = "ngspice reported no error but returned no samples";
        } else result.status = NgspiceRunStatus::COMPLETED;
    }
    result.success = result.status == NgspiceRunStatus::COMPLETED;
    return result;
}

NgspiceRunResult run_ngspice_in_process_chunked(const std::string& deck, double chunkSeconds, double breakOffset,
                                                const std::function<bool(NgspiceRunResult&)>& keepRunning,
                                                double timeoutSeconds) {
    if (!(chunkSeconds > 0.0))
        throw std::invalid_argument("run_ngspice_in_process_chunked: the chunk must be a positive time");
    RunLock runLock;
    NgspiceRunResult result;
    auto cap = std::make_shared<Capture>();
    begin_run(cap);

    std::vector<std::string> lines;
    lines.emplace_back("* kirchhoff in-process chunked run");
    std::istringstream in(strip_control_block(deck));
    std::string line;
    while (std::getline(in, line)) lines.push_back(line);
    std::vector<char*> cir;
    cir.reserve(lines.size() + 1);
    for (auto& l : lines) cir.push_back(const_cast<char*>(l.c_str()));
    cir.push_back(nullptr);
    if (ngSpice_Circ(cir.data()) != 0 || !circuit_loaded()) {
        result.error = deck_load_message(*cap);   // before end_run, whose remcirc adds a "no circuit" warning
        end_run();
        result.status = NgspiceRunStatus::DECK_LOAD_FAILED;
        return result;
    }

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<long>(timeoutSeconds * 1000.0));
    // One command of the run; ngspice runs `run`/`resume` in the foreground here, but wait out a background
    // thread too in case a build runs it there.
    auto command = [&](const std::string& c) {
        try {
            ngSpice_Command(const_cast<char*>(c.c_str()));
        } catch (const std::bad_alloc&) {
            g_needsInit = true;
            g_runCapture = nullptr;
            throw std::runtime_error("ngspice ran out of memory during the chunked transient");
        }
        while (ngSpice_running()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    // The pause is a `stop when time > t` debug. It must be deleted by its own number: `delete all` would also
    // delete the `save @dev[i]` entries the deck's .save lines (or .options savecurrents) create in the same debug list, and the run would
    // stream no device currents from then on. ngspice reports the number only in the `status` listing
    // ("11   stop when time > 0.001"), read here.
    int stopNumber = -1;
    auto breakpoint = [&](double t) {
        if (stopNumber >= 0) command("delete " + std::to_string(stopNumber));
        std::ostringstream c;
        c.precision(17);
        c << "stop when time > " << t;
        command(c.str());
        stopNumber = -1;
        std::istringstream listing(command_output("status"));
        for (std::string l; std::getline(listing, l);) {
            std::istringstream fields(l);
            int n = 0;
            std::string w1, w2, w3;
            if (fields >> n >> w1 >> w2 >> w3 && w1 == "stop" && w2 == "when" && w3 == "time") stopNumber = n;
        }
        if (stopNumber < 0)
            throw std::runtime_error("libngspice: the chunk breakpoint does not appear in ngspice's status listing");
    };

    double next = breakOffset + chunkSeconds;
    breakpoint(next);
    command("run");
    bool timedOut = false;
    for (;;) {
        double lastT = 0.0;
        bool failed = false;
        {
            std::lock_guard<std::mutex> lk(cap->mtx);
            failed = cap->error;
            if (!cap->time.empty()) lastT = cap->time.back();
        }
        if (failed) break;
        // ngspice paused at the first time point past the breakpoint; stopping short of it means the transient
        // reached the deck's stop time.
        const bool finished = lastT < next * (1.0 - 1e-12);
        bool more = false;
        std::exception_ptr callerError;
        {
            // paused: nothing writes the capture; hand its data to the caller without copying
            std::lock_guard<std::mutex> lk(cap->mtx);
            result.time = std::move(cap->time);
            result.vectors = std::move(cap->vectors);
            result.vectorsImag = std::move(cap->vectorsImag);
            try {
                more = keepRunning(result);
            } catch (...) {
                callerError = std::current_exception();
            }
            cap->time = std::move(result.time);
            cap->vectors = std::move(result.vectors);
            cap->vectorsImag = std::move(result.vectorsImag);
        }
        if (callerError) {
            // leave ngspice clean (no breakpoint, no circuit) before the caller's exception goes on; outside the
            // capture lock, which ngspice's output callback takes
            if (stopNumber >= 0) ngSpice_Command(const_cast<char*>(("delete " + std::to_string(stopNumber)).c_str()));
            end_run();
            std::rethrow_exception(callerError);
        }
        if (!more || finished) break;
        if (std::chrono::steady_clock::now() > deadline) { timedOut = true; break; }
        next += chunkSeconds;
        breakpoint(next);
        command("resume");
    }
    if (stopNumber >= 0) command("delete " + std::to_string(stopNumber));
    end_run();

    std::lock_guard<std::mutex> lk(cap->mtx);
    result.time = cap->time;
    result.vectors = cap->vectors;
    result.vectorsImag = cap->vectorsImag;
    result.error = cap->errorMessage;
    if (timedOut) {
        result.status = NgspiceRunStatus::TIMED_OUT;
        result.error = "timeout after " + std::to_string(timeoutSeconds) + "s";
    } else if (cap->error) result.status = cap->status;
    else if (result.time.empty()) {
        result.status = NgspiceRunStatus::NO_DATA;
        result.error = "ngspice reported no error but returned no samples";
    } else result.status = NgspiceRunStatus::COMPLETED;
    result.success = result.status == NgspiceRunStatus::COMPLETED;
    return result;
}

NgspiceConsoleRun run_ngspice_console_run(const std::string& deck, double timeoutSeconds) {
    // In-process replacement for `ngspice -b <deck>`: load the deck INCLUDING its `.control … .endc` block,
    // which libngspice executes on load (run/meas/wrdata), and return the captured console text so the caller
    // can parse `.meas` results.
#ifdef __EMSCRIPTEN__
    // The WASM build has no threads: ngspice would run the block in the foreground, where nothing can stop it at
    // the time limit (the runner's former watchdog was a std::thread, which this build cannot start either).
    (void)deck;
    (void)timeoutSeconds;
    throw std::runtime_error("run_ngspice_console_run: the WASM build has no background thread, so a console run's "
                             "time limit cannot be enforced");
#else
    RunLock runLock;
    auto cap = std::make_shared<Capture>();
    begin_run(cap);

    // Keep the .control block (do NOT strip it) — that is what runs the sim + meas.
    std::vector<std::string> lines;
    lines.emplace_back("* kirchhoff in-process console run");
    std::istringstream in(deck);
    std::string line;
    while (std::getline(in, line)) lines.push_back(line);

    // Alf ruling 255: the time limit must stop the run. ngSpice_Circ loads the deck AND runs its .control block in
    // the calling thread, and a foreground `run` cannot be stopped from outside: bg_halt only stops ngspice's
    // background thread, so the former watchdog's bg_halt did nothing, the run went on to its end (2,333 s against
    // an 1,800 s limit) and was only then labelled TIMED_OUT. So the deck is handed over WITHOUT its `.end` card
    // (ngSpice_Circ only stores the lines) and the `.end` follows as `bg_circbyline .end`: ngspice then loads the
    // deck and runs its .control block on its background thread, through the same create_circbyline ->
    // inp_spsource path ngSpice_Circ takes, and bg_halt interrupts the analysis the block is in.
    // The `.end` card is the first line ngSpice_Circ would end the deck at (".end" alone or followed by white
    // space); like ngSpice_Circ, nothing after it is read.
    auto is_end_card = [](const std::string& l) {
        const size_t p = l.find_first_not_of(" \t\r\n\f\v");
        if (p == std::string::npos || l.size() - p < 4 || to_lower(l.substr(p, 4)) != ".end") return false;
        return l.size() - p == 4 || std::isspace(static_cast<unsigned char>(l[p + 4]));
    };
    size_t endCard = 0;
    while (endCard < lines.size() && !is_end_card(lines[endCard])) ++endCard;

    std::vector<char*> cir;
    cir.reserve(lines.size() + 1);
    for (size_t i = 0; i < lines.size() && i < endCard; ++i) cir.push_back(const_cast<char*>(lines[i].c_str()));
    cir.push_back(nullptr);

    bool timedOut = false;
    bool circuitMade = false;
    if (endCard == lines.size()) {
        // No `.end`: ngspice keeps no circuit (it prints ".end statement is missing"), nothing runs.
        circuitMade = ngSpice_Circ(cir.data()) == 0;
    } else {
        // Without its `.end` the deck is only stored; the ".end statement is missing" notice ngspice prints for that
        // is about this split, not the deck, so it goes to a private capture (as command_output does).
        {
            Capture stored;
            Capture* previous = g_runCapture.exchange(&stored);
            circuitMade = ngSpice_Circ(cir.data()) == 0;
            g_runCapture = previous;
        }
        if (circuitMade) {
            const auto deadline = std::chrono::steady_clock::now() +
                                  std::chrono::milliseconds(static_cast<long>(timeoutSeconds * 1000.0));
            ngSpice_Command(const_cast<char*>("bg_circbyline .end"));
            timedOut = wait_for_background_run(*cap, deadline);
            // ngspice leaving its command loop inside the block (controlled_exit: a fatal error or `quit`) is what
            // made ngSpice_Circ return non-zero when the block ran in the foreground; keep that classification.
            circuitMade = !cap->leftCommandLoop;
        }
    }
    // ngspice may have left its command loop during the .control block (controlled_exit classified that exit): then
    // there is no interpreter to ask.
    const bool loaded = circuitMade && (g_needsInit || circuit_loaded());
    const std::string loadMessage = loaded ? std::string() : deck_load_message(*cap);

    end_run();

    NgspiceConsoleRun run;
    std::lock_guard<std::mutex> lk(cap->mtx);
    run.console = cap->console;
    if (!loaded) {
        run.status = NgspiceRunStatus::DECK_LOAD_FAILED;
        run.message = loadMessage;
    } else if (timedOut) {
        run.status = NgspiceRunStatus::TIMED_OUT;
        run.message = "timeout after " + std::to_string(timeoutSeconds) + "s";
    } else if (cap->error) {
        run.status = cap->status;
        run.message = cap->errorMessage;
    }
    return run;
#endif
}

std::string run_ngspice_console(const std::string& deck, double timeoutSeconds) {
    NgspiceConsoleRun run = run_ngspice_console_run(deck, timeoutSeconds);
    if (run.status != NgspiceRunStatus::COMPLETED)
        throw NgspiceRunError(run.status,
                              std::string("ngspice run did not complete (") + to_string(run.status) + "): " + run.message,
                              std::move(run.console));
    return std::move(run.console);
}

} // namespace Kirchhoff

#else  // ENABLE_NGSPICE not defined

namespace Kirchhoff {
bool ngspice_in_process_available() { return false; }
NgspiceRunResult run_ngspice_in_process(const std::string&, double) {
    throw std::runtime_error("Kirchhoff was built without libngspice (ENABLE_NGSPICE off); "
                             "use the ngspice CLI or rebuild with -DENABLE_NGSPICE=ON");
}
NgspiceRunResult run_ngspice_in_process_chunked(const std::string&, double, double,
                                                const std::function<bool(NgspiceRunResult&)>&, double) {
    throw std::runtime_error("Kirchhoff was built without libngspice (ENABLE_NGSPICE off); "
                             "rebuild with -DENABLE_NGSPICE=ON");
}
NgspiceConsoleRun run_ngspice_console_run(const std::string&, double) {
    throw std::runtime_error("Kirchhoff was built without libngspice (ENABLE_NGSPICE off); "
                             "rebuild with -DENABLE_NGSPICE=ON");
}
std::string run_ngspice_console(const std::string&, double) {
    throw std::runtime_error("Kirchhoff was built without libngspice (ENABLE_NGSPICE off); "
                             "rebuild with -DENABLE_NGSPICE=ON");
}
} // namespace Kirchhoff

#endif
