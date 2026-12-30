#pragma once

#include "Fidelity.hpp"

#include <nlohmann/json.hpp>
#include <optional>

namespace Kirchhoff {

// |Phi(x) - x| per declared state, relative to its group's scale: at or below it solve_periodic_state has converged.
constexpr double kPeriodicStateTolerance = 1e-5;

// Whether the deck declares a winding or inductor current among its initial conditions. solve_periodic_state needs it: a deck
// that declares only a rail precharge leaves its tank undeclared, and Newton cannot converge.
bool declares_current_state(const nlohmann::json& tas);

// PERIODIC STEADY STATE BY SHOOTING (Aprille & Trick). The declared initial conditions x are the deck's
// slow states (output rails, blocking caps, inductor and winding currents). Φ(x) is their value after
// kShootPeriods switching periods started from x; the steady state is the fixed point Φ(x) = x, found
// by Newton with a finite-difference Jacobian — a few dozen runs of a few periods each. This is what a
// lossless deck needs: its output filters (Q in the hundreds) ring for longer than any affordable run,
// and the isolated buck's secondary current is set by a millivolt difference between its two rails, so
// no average of a ringing run pins the state closely enough. States the TAS does not declare (snubbers,
// switch capacitances) are fast and restart from zero inside the first of the kShootPeriods periods.
//   The fixed point, not a long run, IS the periodic steady state (it is what a PSS analysis computes). A
// long run of a lossless deck does not stay on it: ngspice's per-step truncation error (reltol 1e-3)
// keeps re-exciting modes that decay over thousands of periods (the isolated buck's 4-period Floquet
// multiplier is 0.9991) or grow slowly (the AHB's is 1.0097 — no loss damps it), so a run's last period
// wanders around the orbit and a mid-run comparison passes or fails by where the wander happens to be.
// Returns the residual reached; the run that follows re-applies the steady-state comparison.
double solve_periodic_state(nlohmann::json& tas, const PEAS::Fidelity& fidelity, double period,
                            std::optional<double> junctionTemperature);

}  // namespace Kirchhoff
