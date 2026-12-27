#include "IsolatedBuck.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "DriveTiming.hpp"
#include "ConverterAnalytical.hpp"   // single FHA source: analytical_isolated_buck + excitations_processed/winding_current
#include "KirchhoffConfig.hpp"
#include "DutyPin.hpp"
#include "SasConverter.hpp"
#include <cmath>
#include <complex>
#include <numeric>
#include <algorithm>
#include <vector>
#include "IdealGateDrive.hpp"


namespace Kirchhoff {
namespace {
// The initial current of every winding of the coupled inductor T1 at t = 0 — the instant the switching
// cycle starts (QS1 turns on at phase 0) — read from the analytical steady-state operating point. With
// the rails precharged too, the deck starts on its steady state instead of a start-up transient: its
// output LC (Q ~ 300 at the web defaults) otherwise rings for ~0.3 s, far beyond any bounded run.
nlohmann::json winding_initial_currents(const MAS::OperatingPoint& op, const std::string& stage) {
    nlohmann::json out = nlohmann::json::array();
    const auto& excs = op.get_excitations_per_winding();
    for (size_t w = 0; w < excs.size(); ++w) {
        const auto& cur = excs[w].get_current();
        if (!cur || !cur->get_waveform() || cur->get_waveform()->get_data().empty())
            throw std::runtime_error("isolated_buck: analytical winding " + std::to_string(w)
                                     + " has no current waveform to start the deck from");
        nlohmann::json ic;
        ic["stage"] = stage; ic["component"] = "T1"; ic["winding"] = static_cast<int>(w);
        ic["current"] = cur->get_waveform()->get_data().front();
        out.push_back(ic);
    }
    return out;
}
}  // namespace
}  // namespace Kirchhoff

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kRippleRatio = 0.4;   // primary-inductor current ripple (MKF IsolatedBuck default)
// The windings' coupling (config.couplingCoefficient, as SEPIC and Cuk), as leakage per secondary. When the switch turns
// off the output capacitors even out through it; at the assembler's near-ideal 0.9999 that is an ampere-sized spike that
// no wound transformer shows.
double leakage_inductance(const IsolatedBuckDesign& d) {   // per secondary, seen from the primary
    const double k = cfg::get(d.config, "couplingCoefficient", 0.999);
    if (!(k > 0.0 && k < 1.0)) throw std::invalid_argument("isolated_buck: couplingCoefficient must be between 0 and 1");
    return (1.0 - k * k) * d.magnetizingInductance;
}
json leakage_requirement(const IsolatedBuckDesign& d, std::size_t secondaries) {
    return json(std::vector<json>(secondaries, json{{"nominal", leakage_inductance(d)}}));
}

// What the capacitors carry: [0] the primary one, then one per isolated rail. While the main switch is off a rail's
// capacitor and the primary one even out through the winding's leakage, so the rail's current swings about its load
// current Io: i(t) = Io + (A*sin(wt)/w - Io*cos(wt))*exp(-at), until its rectifier blocks. The rectifier damps
// it with its own slope, kT/q over the load current, the least any junction has. A follows from the charge balance: over the
// period the winding delivers the load's charge. The primary capacitor takes the magnetizing ripple less every rail's
// capacitor current through the ratio (its mean is zero too). Taken at both ends of the input range.
std::vector<CapacitorCurrent> capacitor_currents(const IsolatedBuckDesign& d) {
    static constexpr int kSamples = 400;   // per period; static: MSVC does not read a local constant in the capture-less lambda below
    const double period = 1.0 / d.switchingFrequency, leakage = leakage_inductance(d);
    std::vector<CapacitorCurrent> worst(1 + d.secondaries.size());
    for (double vin : {d.inputVoltageMin, d.inputVoltageMax}) {
        const double duty = d.dutyPinned ? d.dutyCycle : d.primaryVoltage / (vin * d.efficiency);
        const double offTime = (1.0 - duty) * period;
        const double ripple = d.primaryVoltage * offTime / d.magnetizingInductance;
        std::vector<std::vector<double>> current(worst.size(), std::vector<double>(kSamples));
        for (int s = 0; s < kSamples; ++s) {
            const double x = (s + 0.5) / kSamples;
            current[0][s] = x < duty ? ripple * (x / duty - 0.5) : ripple * (0.5 - (x - duty) / (1.0 - duty));
        }
        for (std::size_t k = 0; k < d.secondaries.size(); ++k) {
            const auto& leg = d.secondaries[k];
            const double n = leg.turnsRatio, load = leg.power / leg.voltage;
            const double damping = SAS::IDEAL_DIODE_VT / load * n * n / (2.0 * leakage);
            // Imaginary when overdamped: cos and sin become cosh and i*sinh, and sin(wt)/w stays real.
            const std::complex<double> w = std::sqrt(std::complex<double>(
                (1.0 / leg.capacitance + 1.0 / (n * n * d.outputCapacitance)) * n * n / leakage - damping * damping));
            // The current over the off-time is even + A*odd: both tabulated once, A then found on the tables.
            std::vector<double> even(kSamples, 0.0), odd(kSamples, 0.0);
            for (int s = 0; s < kSamples; ++s) {
                const double t = (s + 0.5) / kSamples * period - duty * period;
                if (t < 0.0) continue;
                const double decay = std::exp(-damping * t);
                even[s] = load * (1.0 - std::cos(w * t).real() * decay);
                odd[s] = (w == 0.0 ? t : (std::sin(w * t) / w).real()) / period * decay;
            }
            auto wave = [&](double amplitude) {   // the winding's current over the period, until its rectifier blocks
                std::vector<double> i(kSamples, 0.0);
                for (int s = 0; s < kSamples; ++s) {
                    i[s] = even[s] + amplitude * odd[s];
                    if (i[s] < 0.0) { i[s] = 0.0; break; }
                }
                return i;
            };
            auto mean = [](const std::vector<double>& i) { return std::accumulate(i.begin(), i.end(), 0.0) / kSamples; };
            double low = 0.0, high = load;
            if (mean(wave(low)) < load) {
                for (int it = 0; mean(wave(high)) < load; ++it, high *= 2.0)
                    if (it == 60) throw std::runtime_error("isolated_buck: isolated output " + std::to_string(k + 1) +
                                                           "'s capacitor current has no steady state in one off-time");
                for (int it = 0; it < 30; ++it) {
                    const double middle = 0.5 * (low + high);
                    (mean(wave(middle)) < load ? low : high) = middle;
                }
            } else high = 0.0;   // the swing alone carries the charge
            const auto winding = wave(high);
            for (int s = 0; s < kSamples; ++s) {
                current[k + 1][s] = winding[s] - load;
                current[0][s] -= current[k + 1][s] / n;
            }
        }
        for (std::size_t c = 0; c < current.size(); ++c) {
            double square = 0.0;
            for (double i : current[c]) square += i * i / kSamples;
            const auto [least, most] = std::minmax_element(current[c].begin(), current[c].end());
            worst[c] = worst_of(worst[c], {std::sqrt(square), *most - *least});
        }
    }
    return worst;
}
} // namespace

IsolatedBuckDesign design_isolated_buck(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    const size_t nOut = dr.at("outputs").size();
    if (nOut < 2)
        throw std::runtime_error("isolated_buck design: needs >=2 outputs (primary + >=1 isolated secondary)");
    const json& op = tasInputs.at("operatingPoints").at(0);
    IsolatedBuckDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.primaryVoltage   = nominal(dr.at("outputs").at(0).at("voltage"));
    d.secondaryVoltage = nominal(dr.at("outputs").at(1).at("voltage"));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = dr.value("efficiency", 1.0);
    d.inputVoltage   = op.at("inputVoltage").get<double>();
    d.primaryPower   = op.at("outputs").at(0).at("power").get<double>();
    d.secondaryPower = op.at("outputs").at(1).at("power").get<double>();
    const json& iv = dr.at("inputVoltage");
    const double vinMax = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    const double vinMin = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    d.inputVoltageMin = vinMin;
    d.inputVoltageMax = vinMax;

    const double Vin = d.inputVoltage, Vpri = d.primaryVoltage, Vsec = d.secondaryVoltage, Fs = d.switchingFrequency;
    const double Ipri = d.primaryPower / Vpri;

    // D = V_pri / (Vin·η).  N = V_pri / V_sec, ideal Vd=0.  (MKF IsolatedBuck.)
    d.dutyCycle  = Vpri / (Vin * d.efficiency);
    double N = Vpri / Vsec;  // measured output is the primary buck rail (no rectifier drop); secondary is internal
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(std::round(N * 100.0) / 100.0);

    // Per-secondary legs (multi-output: N isolated coupled secondaries, ABT #86). Each rail scales its own
    // turns ratio and reflects Iout_sec_k/N_k into the primary. With a SINGLE isolated secondary the rail is
    // internal (measured output is the primary buck rail) and keeps MKF's ideal-Vd ratio (== d.turnsRatio,
    // byte-identical deck). With >1 secondary every rail is EXPOSED on its own port through a real flyback
    // rectifier, so — like the forward family — the turns ratio compensates the diode drop:
    // N_k = V_pri/(V_sec_k + Vd_k); otherwise the low-voltage rails droop by ~Vd under load.
    const bool multiSecondary = (nOut > 2);
    for (size_t k = 0; k + 1 < nOut; ++k) {
        IsolatedBuckSecondaryLeg leg{};
        leg.voltage = nominal(dr.at("outputs").at(k + 1).at("voltage"));
        leg.power   = op.at("outputs").at(k + 1).at("power").get<double>();
        if (leg.voltage <= 0.0 || leg.power <= 0.0)
            throw std::invalid_argument("isolated_buck design: secondary output " + std::to_string(k + 1) +
                                        " needs a positive voltage and power");
        if (!multiSecondary && k == 0) {
            leg.turnsRatio = d.turnsRatio;   // single internal secondary: byte-identical scalar ratio
        } else {
            const double Vd = req::rectifier_drop(d.config, leg.power / leg.voltage);   // exposed rectifier drop
            double Nk = Vpri / (leg.voltage + Vd);
            leg.turnsRatio = req::provided_turns_ratio(dr, k).value_or(std::round(Nk * 100.0) / 100.0);
        }
        leg.loadResistance = leg.voltage * leg.voltage / leg.power;
        d.secondaries.push_back(leg);
    }

    // Lmag = (Vin_max − V_pri)·V_pri / (Vin_max·Fs·ΔI),  ΔI = ripple·(I_pri + Σ I_sec_k/N_k) (reflected).
    double sumReflected = 0.0;
    for (const auto& leg : d.secondaries) sumReflected += (leg.power / leg.voltage) / leg.turnsRatio;
    const double Imax = Ipri + sumReflected;
    const double dI = cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * Imax;
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        (vinMax - Vpri) * Vpri / (vinMax * Fs * dI));

    d.loadResistance          = Vpri * Vpri / d.primaryPower;     // primary (synthesized at output port)
    d.secondaryLoadResistance = d.secondaries[0].loadResistance;  // first secondary (== secondaries[0])
    // Output capacitors. The isolated rails' rectifiers conduct while QS1 is off: during its on-time, longest at Vin_min,
    // their capacitors feed the loads alone. The primary one takes the magnetizing current less its own load's, and
    // during the off-time less what the isolated rails draw through the winding: the triangular ripple on top of
    // +sumReflected for the on-time and of -sumReflected*D/(1-D) for the off-time (its mean is zero). It charges by
    // the positive part of that, taken at the end of the input range where it is larger. Pinned
    // (config.outputCapacitance, one value per output): as given.
    const auto pinnedCout = cfg::pinned_parts_per_output(d.config, "outputCapacitance", nOut, "Isolated buck");
    auto primaryCharge = [&](double vin) {
        const double D = Vpri / (vin * d.efficiency);
        const double halfRipple = 0.5 * (vin - Vpri) * Vpri / (vin * Fs * d.magnetizingInductance);
        auto positive = [&](double offset, double time) {   // the positive area of a ramp of +-halfRipple about offset
            if (offset >= halfRipple) return offset * time;
            if (offset <= -halfRipple) return 0.0;
            return time * (offset + halfRipple) * (offset + halfRipple) / (4.0 * halfRipple); };
        return positive(sumReflected, D / Fs) + positive(-sumReflected * D / (1.0 - D), (1.0 - D) / Fs);
    };
    d.outputCapacitance = pinnedCout ? (*pinnedCout)[0]
        : cfg::capacitance_for_unfed_time(d.config, 1.0, std::max(primaryCharge(vinMin), primaryCharge(vinMax)), Vpri);
    const double longestOnTime = Vpri / (vinMin * d.efficiency) / Fs;
    for (size_t k = 0; k < d.secondaries.size(); ++k) {
        auto& leg = d.secondaries[k];
        leg.capacitance = pinnedCout ? (*pinnedCout)[k + 1]
            : cfg::capacitance_for_unfed_time(d.config, leg.power / leg.voltage, longestOnTime, leg.voltage);
    }
    d.secondaryCapacitance = d.secondaries[0].capacitance;  // Cout_sec (== secondaries[0])

    // "I know the design I want": config.forcedDeadTime (s) sets the QS1/QS2 dead time (both edges). The deck runs
    // it and so does the model, whose body diodes freewheel at the spec's diode voltage drop: a dead time without
    // one is refused rather than modelled with a drop nobody stated. The duty moves with the dead times' volt-seconds
    // (analytical::isolated_buck_dead_times), so the deck is driven at the duty the model runs.
    if (const auto deadTime = cfg::forced_dead_time(d.config)) {
        if (cfg::has(d.config, "deadTimeFraction"))
            throw std::invalid_argument("Dead Time: the design states both a dead time and a dead-time fraction; "
                                        "give only one.");
        if (*deadTime > 0.0) {
            if (!req::fixed_diode_drop(d.config))
                throw std::invalid_argument("Dead Time: the isolated buck models its two body diodes during the dead "
                                            "time with the diode voltage drop of the design, and none is given "
                                            "(config.diodeVoltageDrop). Enter the Diode Voltage Drop.");
            d.forcedDeadTime = *deadTime;
            d.deadFraction = *deadTime * Fs;
        } else {
            d.deadFraction = 0.0;
        }
    }
    auto magnetizingCurrentAverage = [&](double vPri, double pPri) {
        double im = pPri / vPri;
        for (const auto& leg : d.secondaries) im += (leg.power / leg.voltage) / leg.turnsRatio;
        return im;
    };
    if (d.forcedDeadTime)
        d.dutyCycle += analytical::isolated_buck_dead_times(
                           d.dutyCycle, Vin, Vpri, magnetizingCurrentAverage(Vpri, d.primaryPower), Fs,
                           d.magnetizingInductance, *d.forcedDeadTime, *req::fixed_diode_drop(d.config))
                           .dutyShift;

    // "I know the design I want" (ABT #2134): config.forcedDutyCycle drives QS1 at exactly that duty, and the
    // rails it delivers into the requested loads (held) become the result. The primary rail follows the solver's
    // own duty law D = Vpri/Vin·η (isolated_buck_duty_cycle), i.e. Vpri = D·Vin/η; each isolated rail clamps to
    // its winding's flyback voltage Vpri/N_k − Vd, the voltage analytical_isolated_buck puts across it. The stage
    // above (turns ratios, Lmag, capacitors) stays sized from the requested rails.
    if (const auto forcedDuty = cfg::forced_duty_cycle(d.config)) {
        const double Dp = *forcedDuty, eta = d.efficiency;
        if (!(Dp > 0.0 && Dp < 1.0))
            throw std::invalid_argument("Duty Cycle: the isolated buck needs a Duty Cycle between 0 and 1; got " +
                                        duty_pin::num(Dp) + ".");
        if (!(Dp < eta))
            throw std::invalid_argument("Duty Cycle: with an efficiency of " + duty_pin::num(eta) + " the isolated "
                                        "buck model reaches a duty of " + duty_pin::num(Dp) + " only with the primary "
                                        "rail at or above the input voltage. Lower the Duty Cycle.");
        d.dutyPinned = true;
        d.requestedVoltages = {d.primaryVoltage};
        d.requestedPowers = {d.primaryPower};
        for (const auto& leg : d.secondaries) {
            d.requestedVoltages.push_back(leg.voltage);
            d.requestedPowers.push_back(leg.power);
        }
        const double vdRect = req::analytical_rectifier_drop(d.config);
        // The rails at the primary voltage vPri, the loads held.
        auto deliver = [&](double vPri) {
            d.primaryVoltage = vPri;
            d.primaryPower = vPri * vPri / d.loadResistance;
            for (size_t k = 0; k < d.secondaries.size(); ++k) {
                auto& leg = d.secondaries[k];
                const double vSec = vPri / leg.turnsRatio - vdRect;
                if (!(vSec > 0.0))
                    throw std::invalid_argument("Isolated buck: at a Duty Cycle of " + duty_pin::num(Dp) +
                                                " isolated output " + std::to_string(k + 1) + " (turns ratio " +
                                                duty_pin::num(leg.turnsRatio) + ") gets no voltage above its "
                                                "rectifier drop. Raise the Duty Cycle.");
                leg.voltage = vSec;
                leg.power = vSec * vSec / leg.loadResistance;
            }
        };
        deliver(Dp * Vin / eta);
        if (d.forcedDeadTime) {
            // With dead times the model's duty is Vpri·η/Vin + dutyShift(Vpri): the primary rail the pinned duty
            // delivers is its fixed point (the shift depends on the rail through the currents it sets).
            bool converged = false;
            for (int it = 0; it < 50 && !converged; ++it) {
                const double shift = analytical::isolated_buck_dead_times(
                    d.primaryVoltage * eta / Vin, Vin, d.primaryVoltage,
                    magnetizingCurrentAverage(d.primaryVoltage, d.primaryPower), Fs, d.magnetizingInductance,
                    *d.forcedDeadTime, *req::fixed_diode_drop(d.config)).dutyShift;
                const double vPri = (Dp - shift) * Vin / eta;
                if (!(vPri > 0.0))
                    throw std::invalid_argument("Isolated buck: a Duty Cycle of " + duty_pin::num(Dp) + " is spent "
                                                "on the dead times; no primary rail is left. Raise the Duty Cycle "
                                                "or lower the Dead Time.");
                converged = std::abs(vPri - d.primaryVoltage) <= 1e-12 * vPri;
                deliver(vPri);
            }
            if (!converged)
                throw std::runtime_error("Isolated buck: the primary rail at a Duty Cycle of " + duty_pin::num(Dp) +
                                         " with the dead time did not settle");
        }
        d.secondaryVoltage = d.secondaries.at(0).voltage;
        d.secondaryPower = d.secondaries.at(0).power;
        d.dutyCycle = Dp;
    }
    return d;
}

json build_isolated_buck_tas(const IsolatedBuckDesign& d) {
    auto port = [](const char* n) { json p; p["name"] = n; return p; };
    auto pin  = [](const char* c, const char* p) { json e; e["component"] = c; e["pin"] = p; return e; };
    auto prt  = [](const char* p) { json e; e["port"] = p; return e; };
    auto conn = [](const char* name, std::vector<json> eps) { json c; c["name"] = name; c["endpoints"] = eps; return c; };
    auto comp = [](const char* name, json data) { json c; c["name"] = name; c["data"] = data; return c; };
    auto bind = [](const char* p, const char* type) { json b; b["port"] = p; b["type"] = type; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const char* p, const char* r, const char* type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"] = name; s["role"] = role; s["circuit"] = brick;
        s["inputPort"] = inb; s["outputPort"] = outb; return s; };
    auto sp = [](const char* st, const char* po) { json e; e["stage"] = st; e["port"] = po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"] = name; c["kind"] = kind; if (dir[0]) c["direction"] = dir; c["endpoints"] = eps; return c; };
    auto mosfet = [](json reqs = json()) { json j; j["semiconductor"]["mosfet"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };
    auto diode  = [](json reqs = json()) { json j; j["semiconductor"]["diode"] = json::object();
        if (!reqs.is_null()) { j["inputs"]["designRequirements"] = reqs; } return j; };

    // ===== MULTI-OUTPUT PATH (N isolated secondaries, ABT #86) ==============================
    // With more than one isolated secondary each rail becomes its OWN coupled secondary winding +
    // flyback rectifier + output cap, exposed on an external vout<i> port (the assembler synthesizes
    // each rail's load). The single-secondary path below stays byte-identical (secondary INTERNAL).
    if (d.secondaries.size() > 1) {
        namespace AN = Kirchhoff::analytical;
        const double Lm = d.magnetizingInductance;
        const double fsw = d.switchingFrequency, T = 1.0 / fsw;
        const size_t nSec = d.secondaries.size();
        const double IpriLoad = d.primaryPower / d.primaryVoltage;

        std::vector<double> secV, secI, secN;
        for (const auto& leg : d.secondaries) {
            secV.push_back(leg.voltage);
            secI.push_back(leg.power / leg.voltage);
            secN.push_back(leg.turnsRatio);
        }
        // Coupled-inductor stresses from the SINGLE FHA source (SPICE-validated analytical solver).
        // Worst-case corner (Vin_min → higher duty → higher magnetizing current) drives ratings; the
        // declared nominal operating point is what the TAS embeds. (Design uses ideal Vd=0.)
        // Pinned duty (ABT #2134): the Vin_min corner still sees the REQUESTED rails (what the regulated
        // converter carries there); each rating takes the larger of the two corners.
        double worstVpri = d.primaryVoltage, worstIpri = IpriLoad;
        std::vector<double> worstSecV = secV, worstSecI = secI;
        if (d.dutyPinned) {
            worstVpri = d.requestedVoltages.at(0);
            worstIpri = d.requestedPowers.at(0) / worstVpri;
            for (size_t k = 0; k < nSec; ++k) {
                worstSecV[k] = d.requestedVoltages.at(1 + k);
                worstSecI[k] = d.requestedPowers.at(1 + k) / worstSecV[k];
            }
        }
        const MAS::OperatingPoint aopWorst = AN::analytical_isolated_buck(d.inputVoltageMin, worstVpri,
                                                worstIpri, worstSecV, worstSecI, secN, fsw, Lm, req::analytical_rectifier_drop(d.config), d.efficiency,
                                                d.forcedDeadTime.value_or(0.0), req::fixed_diode_drop(d.config));
        const MAS::OperatingPoint aopNom   = AN::analytical_isolated_buck(d.inputVoltage,    d.primaryVoltage,
                                                IpriLoad, secV, secI, secN, fsw, Lm, req::analytical_rectifier_drop(d.config), d.efficiency,
                                                d.forcedDeadTime.value_or(0.0), req::fixed_diode_drop(d.config));
        auto rating = [&](size_t winding, const char* what) {
            const double worst = AN::winding_current(aopWorst, winding, what);
            return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, winding, what)) : worst;
        };
        const double IpkPri  = rating(0, "peak");
        cfg::check_maximum_switch_current(d.config, IpkPri, "build_isolated_buck_tas");
        const double IrmsPri = rating(0, "rms");

        // Synchronous buck pair QS1/QS2 each block Vin_max and carry the primary-winding current.
        const double ratedVds = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
        const double maxRdsOn = cfg::rds_on_loss_fraction(d.config) * d.primaryPower / (IrmsPri * IrmsPri);

        // Coupled inductor: primary winding (= buck inductor) + one secondary winding per isolated rail.
        // turnsRatios = [N_0, N_1, …]; isolationSides = [primary, secondary, tertiary, …] (each rail on
        // its own ground). Sourced from analytical_isolated_buck at the nominal operating point.
        std::vector<double> xfmrRatios;  std::vector<std::string> isoSides{"primary"};
        for (size_t k = 0; k < nSec; ++k) { xfmrRatios.push_back(d.secondaries[k].turnsRatio);
                                            isoSides.push_back(req::isolation_side(k + 1)); }
        json xfmr; xfmr["magnetic"] = json::object();
        xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, xfmrRatios, isoSides, std::nullopt, 25.0,
            AN::excitations_processed(aopNom, "T1"));
        xfmr["inputs"]["designRequirements"]["leakageInductance"] = leakage_requirement(d, xfmrRatios.size());

        const auto capacitorCurrents = capacitor_currents(d);
        json cpri; cpri["capacitor"] = json::object();
        cpri["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
        cpri["inputs"]["designRequirements"]["ratedVoltage"] = d.primaryVoltage / cfg::v_derate_capacitor(d.config);
        req::state_capacitor_current(cpri["inputs"]["designRequirements"], capacitorCurrents[0], d.primaryVoltage,
                                     cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

        std::vector<json> comps{
            comp("QS1", mosfet(req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn))),
            comp("QS2", mosfet(req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn))),
            comp("DS1", diode(req::body_diode(ratedVds, IpkPri))), comp("DS2", diode(req::body_diode(ratedVds, IpkPri))),
            comp("T1", xfmr), comp("Cpri", cpri)};
        std::vector<json> cports{port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1"), port("g2")};
        std::vector<json> conns{
            conn("vin_net",  {pin("QS1", "drain"), pin("DS1", "cathode"), prt("vin")}),
            conn("sw_node",  {pin("QS1", "source"), pin("QS2", "drain"), pin("T1", "primary_start"),
                              pin("DS1", "anode"), pin("DS2", "cathode")}),
            conn("vpri_out", {pin("T1", "primary_end"), pin("Cpri", "1"), prt("vout")})};
        // gnd rail accumulates the low-side switch, DS2, Cpri return, and each secondary's dot + Csec return.
        std::vector<json> gndEps{pin("QS2", "source"), pin("DS2", "anode"), pin("Cpri", "2")};
        // The secondary return is its OWN node (ABT #778): joining it to gnd_net put both sides of
        // T1 on one net, so the drawing asserted an isolation the netlist did not have.
        std::vector<json> sgndEps;

        for (size_t k = 0; k < nSec; ++k) {
            const auto& leg = d.secondaries[k];
            // Rated on the larger of the delivered and the requested rail current (pinned duty, ABT #2134).
            const double iSec = d.dutyPinned ? std::max(leg.power / leg.voltage,
                                                        d.requestedPowers.at(k + 1) / d.requestedVoltages.at(k + 1))
                                             : leg.power / leg.voltage;
            const std::string kk = std::to_string(k);
            const std::string dName = "Dsec" + kk, cName = "Csec" + kk;
            const std::string wStart = "secondary" + std::to_string(k + 1) + "_start";
            const std::string wEnd   = "secondary" + std::to_string(k + 1) + "_end";
            const std::string voutP  = "vout" + std::to_string(k + 2);   // vout2, vout3, …

            // Secondary flyback rectifier: blocks Vsec + reflected (Vin−Vpri)/N_k; carries Isec_k.
            const double VrSec  = (leg.voltage + (d.inputVoltageMax - d.primaryVoltage) / leg.turnsRatio) / cfg::v_derate_diode(d.config);
            comps.push_back(comp(dName.c_str(), diode(req::diode(VrSec, iSec / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, leg.power / leg.voltage)))));
            json csec; csec["capacitor"] = json::object();
            csec["inputs"]["designRequirements"]["capacitance"]["nominal"] = leg.capacitance;
            csec["inputs"]["designRequirements"]["ratedVoltage"] = leg.voltage / cfg::v_derate_capacitor(d.config);
            req::state_capacitor_current(csec["inputs"]["designRequirements"], capacitorCurrents[k + 1], leg.voltage,
                                         cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
            comps.push_back(comp(cName.c_str(), csec));

            cports.push_back(port(voutP.c_str()));
            // Secondary winding (dot/start at gnd) -> flyback diode -> isolated rail -> external port.
            conns.push_back(conn(("sec_in" + kk).c_str(),  {pin("T1", wEnd.c_str()), pin(dName.c_str(), "anode")}));
            conns.push_back(conn((voutP + "_net").c_str(), {pin(dName.c_str(), "cathode"), pin(cName.c_str(), "1"), prt(voutP.c_str())}));
            sgndEps.push_back(pin("T1", wStart.c_str()));
            sgndEps.push_back(pin(cName.c_str(), "2"));
        }
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        sgndEps.push_back(prt("sgnd"));
        conns.push_back(conn("sgnd_net", sgndEps));
        conns.push_back(conn("g1_net", {pin("QS1", "gate"), prt("g1")}));
        conns.push_back(conn("g2_net", {pin("QS2", "gate"), prt("g2")}));

        json cell; cell["name"] = "flybuck-cell";
        cell["ports"] = cports;  cell["components"] = comps;  cell["connections"] = conns;

        json tas;
        json& dreq = tas["inputs"]["designRequirements"];
        dreq["efficiency"] = d.efficiency;
        dreq["inputType"] = "dc";
        dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
        dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
        dreq["outputs"] = json::array();
        json opDoc; opDoc["name"] = "full_load"; opDoc["inputVoltage"] = d.inputVoltage; opDoc["ambientTemperature"] = 25.0;
        opDoc["outputs"] = json::array();
        { json o; o["name"] = "vpri"; o["voltage"]["nominal"] = d.primaryVoltage; o["regulation"] = "voltage";
          dreq["outputs"].push_back(o);
          json oo; oo["name"] = "vpri"; oo["power"] = d.primaryPower; opDoc["outputs"].push_back(oo); }
        for (size_t k = 0; k < nSec; ++k) {
            const std::string on = "vsec" + std::to_string(k + 1);
            json o; o["name"] = on; o["voltage"]["nominal"] = d.secondaries[k].voltage; o["regulation"] = "voltage";
            dreq["outputs"].push_back(o);
            json oo; oo["name"] = on; oo["power"] = d.secondaries[k].power; opDoc["outputs"].push_back(oo);
        }
        tas["inputs"]["operatingPoints"] = json::array({opDoc});

        tas["topology"]["stages"] = json::array({
            req::control_stage("pwmController"),
            pstage("flybuckCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "gnd", "dcOutput"))});
        std::vector<json> iscs{
            isc("Vin", "externalPort", "input", {sp("flybuckCell", "vin")}),
            isc("GND", "externalPort", "input", {sp("flybuckCell", "gnd")}),
            isc("SGND", "externalPort", "input", {sp("flybuckCell", "sgnd")}),
            isc("Vout", "externalPort", "output", {sp("flybuckCell", "vout")})};
        for (size_t k = 0; k < nSec; ++k) {
            const std::string g = "Vout" + std::to_string(k + 2), pt = "vout" + std::to_string(k + 2);
            iscs.push_back(isc(g.c_str(), "externalPort", "output", {sp("flybuckCell", pt.c_str())}));
        }
        tas["topology"]["interStageConnections"] = iscs;

        json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
        tas["simulation"]["analyses"] = json::array({an});
        const double deadFrac = d.deadFraction;   // config.forcedDeadTime·fs, else 0.02
        auto stim = [&](const char* sw, double duty, double phaseDeg) {
            json st; st["stage"] = "flybuckCell"; st["component"] = sw; st["signal"] = "gate";
            st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
            // duty / phaseDeg: what the switch conducts; the dead band before its turn-on is stated (DriveTiming.hpp).
            drive_timing::set_pwm_timing(st["waveform"], duty, phaseDeg, deadFrac, d.switchingFrequency);
            return st; };
        tas["simulation"]["stimulus"] = json::array({
            stim("QS1", d.dutyCycle, 0.0),
            stim("QS2", (1.0 - d.dutyCycle) - 2.0 * deadFrac, (d.dutyCycle + deadFrac) * 360.0)});
        // Precharge every rail to its design voltage. From 0 V the start-up inrush overcharged them to
        // about twice their value and the light loads take tens of ms to drain them — long after any
        // simulated window; the secondaries then never conducted.
        { json ics = json::array();
          json ic; ic["node"] = "Vout"; ic["voltage"] = d.primaryVoltage; ics.push_back(ic);
          for (size_t k = 0; k < nSec; ++k) {
              json ick; ick["node"] = "Vout" + std::to_string(k + 2); ick["voltage"] = d.secondaries[k].voltage;
              ics.push_back(ick); }
          for (const auto& ic : winding_initial_currents(aopNom, "flybuckCell")) ics.push_back(ic);
          tas["simulation"]["initialConditions"] = ics; }
        req::finalize_control_seeds(tas, Topology::ISOLATED_BUCK_CONVERTER);
        reference_ideal_gate_drives(tas);
        wire_controller_seeds(tas);
        return tas;
    }
    // ===== single-secondary path (secondary INTERNAL — byte-identical to the legacy deck) ==========
    const double N = d.turnsRatio, Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency, T = 1.0 / fsw;

    // --- coupled-inductor (2-winding) stresses from the SINGLE FHA source (the SPICE-validated analytical
    // solver). analytical_isolated_buck returns the transformer's Primary + Secondary 0 excitations. The
    // WORST-CASE corner (Vin_min → higher duty D=Vpri/(Vin·η) → higher magnetizing current) drives the
    // component RATINGS; the DECLARED nominal operating point is what the TAS embeds. (Design uses ideal Vd=0.)
    namespace AN = Kirchhoff::analytical;
    const double IpriLoad = d.primaryPower / d.primaryVoltage;
    const double IsecLoad = d.secondaryPower / d.secondaryVoltage;
    // Pinned duty (ABT #2134): Vin_min corner on the REQUESTED rails, ratings the larger of the two corners.
    const double worstVpri = d.dutyPinned ? d.requestedVoltages.at(0) : d.primaryVoltage;
    const double worstIpri = d.dutyPinned ? d.requestedPowers.at(0) / d.requestedVoltages.at(0) : IpriLoad;
    const double worstVsec = d.dutyPinned ? d.requestedVoltages.at(1) : d.secondaryVoltage;
    const double worstIsec = d.dutyPinned ? d.requestedPowers.at(1) / d.requestedVoltages.at(1) : IsecLoad;
    const MAS::OperatingPoint aopWorst = AN::analytical_isolated_buck(d.inputVoltageMin, worstVpri,
                                            worstIpri, worstVsec, worstIsec, fsw, Lm, N, req::analytical_rectifier_drop(d.config), d.efficiency,
                                            d.forcedDeadTime.value_or(0.0), req::fixed_diode_drop(d.config));
    const MAS::OperatingPoint aopNom   = AN::analytical_isolated_buck(d.inputVoltage,    d.primaryVoltage,
                                            IpriLoad, d.secondaryVoltage, IsecLoad, fsw, Lm, N, req::analytical_rectifier_drop(d.config), d.efficiency,
                                            d.forcedDeadTime.value_or(0.0), req::fixed_diode_drop(d.config));
    auto rating = [&](size_t winding, const char* what) {
        const double worst = AN::winding_current(aopWorst, winding, what);
        return d.dutyPinned ? std::max(worst, AN::winding_current(aopNom, winding, what)) : worst;
    };
    // Primary winding (= buck inductor) stresses from the worst-case corner (winding 0).
    const double IpkPri  = rating(0, "peak");
    cfg::check_maximum_switch_current(d.config, IpkPri, "build_isolated_buck_tas");
    const double IrmsPri = rating(0, "rms");

    // --- semiconductor stresses (max-stress corner Vin_max) ---
    // Synchronous buck pair QS1 (high-side) / QS2 (low-side): the switch node swings 0..Vin, so each
    // blocks Vin_max. Both carry the primary-winding (buck-inductor) current.
    const double ratedVds = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn = cfg::rds_on_loss_fraction(d.config) * d.primaryPower / (IrmsPri * IrmsPri);
    // Dsec (isolated secondary flyback rectifier): blocks Vsec + reflected (Vin−Vpri)/N; carries Isec.
    const double VrSec    = (d.secondaryVoltage + (d.inputVoltageMax - d.primaryVoltage) / N) / cfg::v_derate_diode(d.config);

    // Coupled inductor (2-winding magnetic): primary winding = the buck inductor (Lmag), secondary
    // winding gives the isolated flyback rail. turnsRatios = [N]. (Non-galvanic isolationVoltage not
    // carried on the spec -> std::nullopt.)
    std::vector<std::string> isoSides{"primary", "secondary"};
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, {N}, isoSides, std::nullopt, 25.0,
        AN::excitations_processed(aopNom, "T1"));
    xfmr["inputs"]["designRequirements"]["leakageInductance"] = leakage_requirement(d, 1);

    const auto capacitorCurrents = capacitor_currents(d);
    json cpri; cpri["capacitor"] = json::object();
    cpri["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    cpri["inputs"]["designRequirements"]["ratedVoltage"] = d.primaryVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cpri["inputs"]["designRequirements"], capacitorCurrents[0], d.primaryVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    json csec; csec["capacitor"] = json::object();
    csec["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.secondaryCapacitance;
    csec["inputs"]["designRequirements"]["ratedVoltage"] = d.secondaryVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(csec["inputs"]["designRequirements"], capacitorCurrents[1], d.secondaryVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Explicit internal secondary load (the harness only synthesizes ONE load, at the primary output
    // port). RAS resistor brick: deviceType "resistor" + designRequirements.resistance.
    json rsec; rsec["resistor"] = json::object();
    rsec["inputs"]["designRequirements"]["deviceType"] = "resistor";
    rsec["inputs"]["designRequirements"]["resistance"]["nominal"] = d.secondaryLoadResistance;
    rsec["inputs"]["designRequirements"]["powerRating"] =
        d.secondaryVoltage * d.secondaryVoltage / d.secondaryLoadResistance;  // load: P = V^2/R
    rsec["inputs"]["designRequirements"]["role"] = "bleed";

    json cell; cell["name"] = "flybuck-cell";
    cell["ports"] = json::array({port("vin"), port("gnd"), port("sgnd"), port("vout"), port("g1"), port("g2")});
    cell["components"] = json::array({
        comp("QS1", mosfet(req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn))),
        comp("QS2", mosfet(req::mosfet("mainSwitch", ratedVds, IpkPri, maxRdsOn))),
        // DS1/DS2 are anti-parallel BODY diodes across QS1/QS2 — tagged role:bodyDiode (folded into the
        // FET in the BOM), ratings mirror the switch they shadow (block Vin, carry the inductor peak).
        comp("DS1", diode(req::body_diode(ratedVds, IpkPri))),  comp("DS2", diode(req::body_diode(ratedVds, IpkPri))),
        comp("T1", xfmr), comp("Cpri", cpri),
        comp("Dsec", diode(req::diode(VrSec, std::max(IsecLoad, worstIsec) / cfg::i_derate_diode(d.config),
                                                    req::rectifier_drop(d.config, IsecLoad)))), comp("Csec", csec), comp("Rsec", rsec)});
    cell["connections"] = json::array({
        // High-side buck switch QS1 (vin->sw) + synchronous low-side QS2 (sw->gnd) driven complementary
        // with a small dead time. Anti-parallel body diodes DS1 (sw->vin) / DS2 (gnd->sw) freewheel the
        // buck-inductor current during the dead time so sw_node never floats AND there is no
        // QS1/QS2 shoot-through (a hard vin->gnd short every crossover, which MKF's deck hides via its
        // S1-channel current sense + spike clamp but Kirchhoff would otherwise charge to the source).
        conn("vin_net",  {pin("QS1", "drain"), pin("DS1", "cathode"), prt("vin")}),
        conn("sw_node",  {pin("QS1", "source"), pin("QS2", "drain"), pin("T1", "primary_start"),
                          pin("DS1", "anode"), pin("DS2", "cathode")}),
        // Primary buck rail = the coupled inductor's primary winding output, with Cpri across it. This
        // is the COMPARED output (the harness synthesizes the primary load here).
        conn("vpri_out", {pin("T1", "primary_end"), pin("Cpri", "1"), prt("vout")}),
        // Secondary winding -> flyback rectifier diode -> isolated rail (internal). Winding dot at gnd
        // (T1.secondary1_start) matches MKF's "Lsec 0 sec_in" so the diode conducts during QS1 OFF.
        conn("sec_in",   {pin("T1", "secondary1_end"), pin("Dsec", "anode")}),
        conn("vout_sec", {pin("Dsec", "cathode"), pin("Csec", "1"), pin("Rsec", "1")}),
        // Primary return and the isolated secondary return are DIFFERENT nodes (ABT #778). One gnd_net
        // here put T1's secondary dot on the primary rail, so the flybuck's barrier existed only in the
        // drawing.
        conn("gnd_net",  {pin("QS2", "source"), pin("DS2", "anode"), pin("Cpri", "2"), prt("gnd")}),
        conn("sgnd_net", {pin("T1", "secondary1_start"), pin("Csec", "2"), pin("Rsec", "2"), prt("sgnd")}),
        conn("g1_net", {pin("QS1", "gate"), prt("g1")}),
        conn("g2_net", {pin("QS2", "gate"), prt("g2")})});

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "vpri"; o["voltage"]["nominal"] = d.primaryVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltage; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "vpri"; o["power"] = d.primaryPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("flybuckCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bindr("vout", "gnd", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("flybuckCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("flybuckCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("flybuckCell", "sgnd")}),
        isc("Vout", "externalPort", "output", {sp("flybuckCell", "vout")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // QS1 buck switch at duty D (phase 0) — D alone sets V_pri = D·Vin, so it keeps the full duty. QS2
    // synchronous rectifier conducts the rest of the period MINUS a small dead time on each edge
    // (deadFrac), so QS1/QS2 never overlap. The two dead-time gaps are bridged by the body diodes.
    const double deadFrac = d.deadFraction;   // config.forcedDeadTime·fs, else 0.02 (200 ns at 100 kHz)
    auto stim = [&](const char* sw, double duty, double phaseDeg) {
        json st; st["stage"] = "flybuckCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        // duty / phaseDeg: what the switch conducts; the dead band before its turn-on is stated (DriveTiming.hpp).
        drive_timing::set_pwm_timing(st["waveform"], duty, phaseDeg, deadFrac, d.switchingFrequency);
        return st; };
    tas["simulation"]["stimulus"] = json::array({
        stim("QS1", d.dutyCycle, 0.0),
        stim("QS2", (1.0 - d.dutyCycle) - 2.0 * deadFrac, (d.dutyCycle + deadFrac) * 360.0)});
    // Precharge both rails to their design voltage (the isolated one is internal to the cell). From 0 V
    // the start-up inrush overcharged them to about twice their value; the light loads then take tens of
    // ms to drain them, and meanwhile the secondary diode never conducts.
    { json icPri; icPri["node"] = "Vout"; icPri["voltage"] = d.primaryVoltage;
      json icSec; icSec["node"] = "flybuckCell.vout_sec"; icSec["voltage"] = d.secondaryVoltage;
      json ics = json::array({icPri, icSec});
      for (const auto& ic : winding_initial_currents(aopNom, "flybuckCell")) ics.push_back(ic);
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::ISOLATED_BUCK_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
