#pragma once

// Kirchhoff::analytical — per-topology analytical operating-point solvers (Phase 2+ of the MKF
// analytical-converter-solver port). Each function is the ideal-coupling (magnetics-free) `process_
// operating_points` for one topology: given the operating point (Vin/Vout/Iout/fsw) and the magnetic
// scalars (inductance / turns ratio), it computes the per-winding current + voltage WAVEFORMS in closed
// form and runs them through the DSP foundation (AnalyticalDsp.hpp) to produce a MAS::OperatingPoint
// with full waveforms, harmonics, and processed stresses — a genuine simulator-free prediction (not the
// target-echo of Analytical.hpp). Ported faithfully from MKF's converter_models.

#include "MAS.hpp"

#include <nlohmann/json.hpp>
#include <functional>
#include <limits>
#include <memory>
#include <complex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace Kirchhoff {

// The efficiency a converter is RUN at. Its duty, frequency or phase shift is solved for the losses the model has, so the
// simulated output is the one asked for; the efficiency a spec states is margin, in the turns ratio, the input current and
// the parts (ABT #2762).
inline constexpr double kRunningEfficiency = 1.0;

namespace analytical {

// --- build_<topo>_tas bridge: embed an analytical operating point's excitations, and read its stresses ---
// These let build_<topo>_tas source its per-winding magnetic excitations AND its component-rating stresses
// from the SPICE-validated analytical solvers instead of a second, inline FHA — so the FHA physics lives
// in exactly ONE place (ConverterAnalytical). See docs/MKF_INTEGRATION.md ("FHA unification").

// Serialize an operating point's per-winding excitations to the vector<json> that req::magnetic_inputs
// consumes — the MINIMAL, schema-valid processed form (label + peak/rms/offset/peakToPeak/dutyCycle for
// current & voltage), sourcing the FHA scalars from the ONE solver. Deliberately NOT the full waveform +
// harmonics: those (a) bloat the TAS and (b) carry WaveformProcessor fields (deadTime=null, negativePeak
// as the raw min) the operatingPoint schema rejects. The adviser re-derives waveforms via inputs.process()
// anyway; the browser gets waveforms from extract_operating_point instead.
std::vector<nlohmann::json> excitations_processed(const MAS::OperatingPoint& op);

// Named variant: identical strip for the TAS, but ALSO records the FULL operating point (waveforms +
// harmonics + processed, MAS-typed serialization) under the TAS component name `component` (e.g. "T1")
// in a per-build registry. Kirchhoff::api reads the registry after a build to hand time-domain waveforms
// to callers OUT-OF-BAND — the TAS document itself stays minimal and schema-valid. Builders should use
// THIS variant for every magnetic they bake, so custom-label (resonant/phase-shift) waveforms reach the
// frontend without an ngspice run.
//
// `ambientTemperature` [°C] is stamped onto the captured operating point's conditions before it is
// serialized into the registry — the analytical solvers build only excitations, so without this the
// conditions block would carry an uninitialized (denormal-garbage) ambient temperature that any registry
// consumer (PyOM, HS agents) would step on. It defaults to 25.0, the documented emitted default (SPEC §2);
// pass the operating point's real ambient where a builder has it.
std::vector<nlohmann::json> excitations_processed(const MAS::OperatingPoint& op, const std::string& component,
                                                  double ambientTemperature = 25.0);

// The per-build full-waveform registry (thread_local; api clears it before each build). Pairs of
// (TAS component name, MAS::OperatingPoint as json).
void clear_captured_operating_points();
// Overwrite conditions.ambientTemperature on every captured operating point with `ambientTemperature`. The
// api layer calls this after a build, once it has resolved the spec's real ambient — so the registry ambient
// matches the TAS instead of the capture-time 25 C default.
void restamp_captured_ambient(double ambientTemperature);
const std::vector<std::pair<std::string, nlohmann::json>>& captured_operating_points();
// A builder that replaces a component by copies of it (interleave_stage: L1 -> L1_1 … L1_N) moves its captures, and
// their duties, to the copies' names. Each copy's waveforms start at its own phase's turn-on, as `component`'s did.
void replace_captured_component(const std::string& component, const std::vector<std::string>& copies);

// The model's exact switch duty (ABT #2134). A solver hands back its operating point through
// with_model_duty(op, D), D being the duty its own timing law ran the switch at — the value the waveforms were
// built from, before they are resampled. The capturing excitations_processed(op, component) then records, for
// every capture and in the same order as captured_operating_points(), the duty registered for that operating
// point (nullopt when its solver registered none). Cleared with clear_captured_operating_points. The api
// reports this duty instead of re-measuring the sampled waveform. model_duty_of(op) is the duty a solver
// registered for this operating point, or nullopt. A converter with two independently switched legs (the
// four-switch buck-boost in its buck-boost modes) registers the boost leg's duty beside the buck leg's
// (boostLegDutyCycle); every other solver leaves it unset.
struct ModelDuty {
    double dutyCycle;
    std::optional<double> boostLegDutyCycle;
    bool operator==(const ModelDuty& o) const {
        return dutyCycle == o.dutyCycle && boostLegDutyCycle == o.boostLegDutyCycle;
    }
};
MAS::OperatingPoint with_model_duty(MAS::OperatingPoint op, double dutyCycle,
                                    std::optional<double> boostLegDutyCycle = std::nullopt);
MAS::OperatingPoint with_model_duty(MAS::OperatingPoint op, const ModelDuty& duty);
std::optional<ModelDuty> model_duty_of(const MAS::OperatingPoint& op);
const std::vector<std::pair<std::string, std::optional<ModelDuty>>>& captured_model_duties();
// A builder whose main magnetic's excitation is written inline (no analytical operating point is captured for
// it, e.g. the phase-shifted full bridge with a current doubler) declares the duty that excitation was built
// at here. Cleared with clear_captured_operating_points. declared_model_duty returns it, or nullopt.
void declare_model_duty(const std::string& component, const ModelDuty& duty);
std::optional<ModelDuty> declared_model_duty(const std::string& component);

// The same excitation with its current negated (waveform, harmonics and processed data recomputed). Used where
// a solver's winding roles are swapped onto the physical windings (reverse power flow) and the MAS current
// convention — primary-side windings PASSIVE, all others SOURCE — therefore flips. Throws when the excitation
// has no current or voltage waveform.
MAS::OperatingPointExcitation with_negated_current(const MAS::OperatingPointExcitation& excitation);

// Read a processed current/voltage stress of winding `w` from an operating point (for component ratings).
// `field` ∈ {peak,rms,offset,peakToPeak,dutyCycle}. Throws if the field is absent (no silent 0).
double winding_current(const MAS::OperatingPoint& op, std::size_t w, const std::string& field);
double winding_voltage(const MAS::OperatingPoint& op, std::size_t w, const std::string& field);

// Buck (synchronous/diode, CCM + DCM). Returns an OperatingPoint with one winding excitation (the output
// inductor): TRIANGULAR current (average = outputCurrent, ripple from the inductance) and RECTANGULAR
// voltage in CCM; the DCM branch recomputes tOn and emits the discontinuous waveforms. Ported from MKF
// Buck::process_operating_points_for_input_voltage. Throws if the required duty cycle >= 1, or if it
// exceeds `maximumDutyCycle` (config-gated; defaults to 1.0 so the historical singularity-only guard is
// preserved byte-for-byte — a caller passes a tighter cfg::get(config,"maximumDutyCycle",…) to enforce it).
MAS::OperatingPoint analytical_buck(double inputVoltage, double outputVoltage, double outputCurrent,
                                    double switchingFrequency, double inductance,
                                    double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                    double maximumDutyCycle = 1.0);

// Boost (CCM + DCM). One winding excitation (the input inductor): TRIANGULAR current whose AVERAGE is the
// input current Iout·(Vout+Vd)/(Vin·η) (not the load current), ripple from the inductance; RECTANGULAR
// voltage (Vin during on, Vin-Vout-Vd during off). Ported from MKF Boost::process_operating_points_for_
// input_voltage. Throws if the duty (1 - Vin/(Vout+Vd)) is <= 0 (Vin above Vout) or >= 1, or if it
// exceeds `maximumDutyCycle` (config-gated; defaults to 1.0 to preserve the historical singularity-only
// guard byte-for-byte — a caller passes a tighter cfg::get(config,"maximumDutyCycle",…) to enforce it).
MAS::OperatingPoint analytical_boost(double inputVoltage, double outputVoltage, double outputCurrent,
                                     double switchingFrequency, double inductance,
                                     double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                     double maximumDutyCycle = 1.0);

// ── Phase 3: the PWM converter family ───────────────────────────────────────
// Each function below is the ideal-coupling `process_operating_points_for_input_voltage`
// for one topology, parameterized by plain scalars/vectors (no MKF Topology / Magnetic
// objects): the magnetizing/output inductance and turns ratio(s) that MKF reads from a
// Magnetic are passed as scalar params, and `switchingFrequency` is always a param (the
// mode-derived `resolve_switching_frequency` is NOT ported). Multi-winding topologies push
// one excitation per winding. All DSP comes from WaveformProcessor.

// Flyback (CCM + DCM via critical inductance, multi-secondary). Pushes Primary
// (FLYBACK_PRIMARY current) + one Secondary i (FLYBACK_SECONDARY current) per output. The
// per-winding mode (CCM RECTANGULAR vs DCM *_WITH_DEADTIME) follows the sign of the primary
// current offset; the secondary rectangular-voltage duty switches to the volt-second value in
// DCM. `currentRippleRatio` defaults to NaN → derived from L. Ported from MKF Flyback.cpp:123
// (process_operating_points_for_input_voltage). Throws if the duty cycle > 1.
// `resonantCapacitance` > 0 enables quasi-resonant (valley-switching) rendering: when the operating
// point has an idle tail after the rectifier cuts off (DCM/QR), the primary voltage rings on Lm·Cr —
// a half-cosine arc from −Vor up to +Vor (the first drain valley, Vds = Vin − Vor) — and the primary
// current carries the magnetizing ring dip −(Vor/Zr)·sin, Zr = √(Lm/Cr). 0 keeps the flat idle.
MAS::OperatingPoint analytical_flyback(double inputVoltage,
                                       const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios,
                                       double switchingFrequency, double inductance,
                                       double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                       double currentRippleRatio = std::numeric_limits<double>::quiet_NaN(),
                                       double resonantCapacitance = 0.0);

// Output-inductor ripple ratio ΔI_L/I_out of a buck-derived (forward-family) output at one operating input:
// the switch duty there is D = n·(Vo+Vd)/Vin and the inductor discharges at -(Vo+Vd) for (1-D)·T, so
// ΔI_L = (Vo+Vd)·(1-D)/(fsw·Lout). This is the ratio the forward solvers' currentRippleRatio means; the
// builders pass it instead of the design-time sizing ratio (Lout is sized at Vin_max, so at any lower input the
// ripple is smaller than that ratio). Throws on a non-physical input instead of returning a ratio.
inline double forward_output_ripple_ratio(double inputVoltage, double turnsRatio, double outputVoltage,
                                          double diodeVoltageDrop, double switchingFrequency,
                                          double outputInductance, double outputCurrent) {
    if (!(inputVoltage > 0) || !(turnsRatio > 0) || !(switchingFrequency > 0) || !(outputInductance > 0) ||
        !(outputCurrent > 0))
        throw std::invalid_argument("forward_output_ripple_ratio: Vin, n, fsw, Lout and Iout must be > 0 (Vin = " +
                                    std::to_string(inputVoltage) + ", n = " + std::to_string(turnsRatio) +
                                    ", fsw = " + std::to_string(switchingFrequency) + ", Lout = " +
                                    std::to_string(outputInductance) + ", Iout = " + std::to_string(outputCurrent) + ")");
    const double duty = turnsRatio * (outputVoltage + diodeVoltageDrop) / inputVoltage;
    if (!(duty < 1.0))
        throw std::invalid_argument("forward_output_ripple_ratio: duty n(Vo+Vd)/Vin = " + std::to_string(duty) +
                                    " is not below 1");
    return (outputVoltage + diodeVoltageDrop) * (1.0 - duty) / (switchingFrequency * outputInductance * outputCurrent);
}

// Forward family, push-pull and hard-switched bridges: `leakageInductance` is the transformer's, at the primary (ABT #4227;
// 0 = perfect coupling). The switch then stays on longer by what it costs: a ramp at turn-on that takes the current up
// while the output gets nothing, and the coupled secondary voltage; after turn-off the current falls against the clamp.

// Single-switch forward (CCM + DCM). `turnsRatios` is [demag(=1), sec0, sec1, …]; the
// magnetizing inductance and the output-filter inductance (for the DCM boundary) are scalar
// params. Pushes Primary, Demagnetization winding, and one Secondary i per output. Ported from
// MKF SingleSwitchForward.cpp:43. Throws if t_on > T/2 (wrong topology configuration).
MAS::OperatingPoint analytical_forward(double inputVoltage,
                                       const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios,
                                       double switchingFrequency, double inductance,
                                       double mainOutputInductance, double currentRippleRatio,
                                       double diodeVoltageDrop = 0.0,
                                       double leakageInductance = 0.0);

// Two-switch forward (CCM + DCM). `turnsRatios` is [sec0, sec1, …] (no demag winding). Pushes
// "Primary" + one Secondary i per output. Ported from MKF TwoSwitchForward.cpp:41. Throws
// if t_on > T/2.
MAS::OperatingPoint analytical_two_switch_forward(double inputVoltage,
                                                  const std::vector<double>& outputVoltages,
                                                  const std::vector<double>& outputCurrents,
                                                  const std::vector<double>& turnsRatios,
                                                  double switchingFrequency, double inductance,
                                                  double mainOutputInductance, double currentRippleRatio,
                                                  double diodeVoltageDrop = 0.0,
                                       double leakageInductance = 0.0);

// Push-pull, single main output (CCM + DCM). `turnsRatio` is the main-secondary ratio
// (turnsRatios[1] in MKF); `inductance` is magnetizing, `outputInductance` the output filter L
// (DCM boundary). Pushes Primary Half 1, Primary Half 2, Secondary 0 Half 1, Secondary 0 Half 2
// (four center-tapped windings). Ported from MKF PushPull.cpp:71. Throws if t_on > T/2.
//
// Multi-output (ABT #86): each declared output gets its OWN center-tapped secondary pair —
// `turnsRatios` is one N_i per output (the primary-half : secondary-half ratio of that rail),
// `mainOutputInductance` sizes the DCM boundary for the main rail. The primary Half windings carry
// the SUM of every rail's reflected current; each output emits "Secondary i Half 1/2". CCM is fully
// per-output; DCM (minimumPrimaryCurrent < 0) is modeled for a single output only (throws for >1).
MAS::OperatingPoint analytical_push_pull(double inputVoltage,
                                         const std::vector<double>& outputVoltages,
                                         const std::vector<double>& outputCurrents,
                                         const std::vector<double>& turnsRatios,
                                         double switchingFrequency, double inductance,
                                         double mainOutputInductance, double currentRippleRatio,
                                         double diodeVoltageDrop = 0.0,
                                       double leakageInductance = 0.0);

// Scalar convenience (single output) — forwards to the N-output form. Keeps the historical
// call sites / tests byte-identical (one output => one center-tapped secondary pair).
inline MAS::OperatingPoint analytical_push_pull(double inputVoltage, double outputVoltage,
                                         double outputCurrent, double switchingFrequency,
                                         double turnsRatio, double inductance,
                                         double outputInductance, double currentRippleRatio,
                                         double diodeVoltageDrop = 0.0) {
    return analytical_push_pull(inputVoltage, std::vector<double>{outputVoltage},
                                std::vector<double>{outputCurrent}, std::vector<double>{turnsRatio},
                                switchingFrequency, inductance, outputInductance, currentRippleRatio,
                                diodeVoltageDrop);
}

// Weinberg (CT-forward + input coupled-inductor). `inductance` is the L1 coupled-inductor
// (magnetizing) value; `turnsRatio` the combined Pri:Sec ratio. Pushes Primary + Secondary
// (bipolar-rectangular voltages; the primary current is a regime-dependent CUSTOM ramp:
// buck/boundary pulse for D ≤ 0.5, 4-segment overlap shape for the boost regime D > 0.5).
// Ported from MKF Weinberg.cpp:182. Throws on singular gain / D over the maximum.
//
// `bridgeVariant` selects the primary drive (ABT #88): the CLASSIC 2-switch center-tapped
// push-pull (false) vs the 4-switch H-bridge (true). The variant only changes the primary
// SWITCH stress (each bridge device blocks n·Vout, half the push-pull's 2·n·Vout) and the drive
// — the transformer/secondary winding waveforms are shared (each primary half still reflects the
// diode-clamped ±Vout secondary to ±n·Vout, each L1 half still carries the current-fed pulse), so
// the six emitted excitations are identical; only their descriptions record the drive.
MAS::OperatingPoint analytical_weinberg(double inputVoltage, double outputVoltage,
                                        double outputCurrent, double switchingFrequency,
                                        double inductance, double turnsRatio,
                                        double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                        bool bridgeVariant = false, double maximumDutyCycle = 0.95);

// SEPIC (single L1 winding). One "Primary" excitation: TRIANGULAR L1 current around
// IL1avg = Iout·D/((1−D)·η), RECTANGULAR voltage (±Vin/−Vo, pp = Vin+Vo). Ported from MKF
// Sepic.cpp:97. Throws if the duty cycle exceeds the maximum.
MAS::OperatingPoint analytical_sepic(double inputVoltage, double outputVoltage,
                                     double outputCurrent, double switchingFrequency,
                                     double inductanceL1, double diodeVoltageDrop = 0.0,
                                     double efficiency = 1.0, double maximumDutyCycle = 0.95);

// Cuk (non-isolated, single L1 winding). Like SEPIC but the L1 voltage swing is VC1 = Vin/(1−D).
// Ported from MKF Cuk.cpp:174 (the V1/V2 non-isolated path). Throws if the duty exceeds the max.
MAS::OperatingPoint analytical_cuk(double inputVoltage, double outputVoltage,
                                   double outputCurrent, double switchingFrequency,
                                   double inductanceL1, double diodeVoltageDrop = 0.0,
                                   double efficiency = 1.0, double maximumDutyCycle = 0.95);

// Cuk, the inductor on the delivered side: the same voltage as the source's inductor (both see VC1 swing between on
// and off) around the delivered current. Reversed power flow makes L1 this one (ABT #4240).
MAS::OperatingPoint analytical_cuk_delivered_inductor(double sourceVoltage, double deliveredVoltage,
                                                      double deliveredCurrent, double switchingFrequency,
                                                      double inductance, double diodeVoltageDrop = 0.0,
                                                      double efficiency = 1.0, double maximumDutyCycle = 0.95);

// Zeta (single L1 winding). Same primary excitation form as SEPIC. Ported from MKF Zeta.cpp:100.
// Throws if the duty exceeds the maximum.
MAS::OperatingPoint analytical_zeta(double inputVoltage, double outputVoltage,
                                    double outputCurrent, double switchingFrequency,
                                    double inductanceL1, double diodeVoltageDrop = 0.0,
                                    double efficiency = 1.0, double maximumDutyCycle = 0.95);

// One winding's current over one period as (time, value) samples, COPIED out of the operating point (the
// MAS accessors return optionals by value, so a reference into them dangles). A waveform stored without a
// time vector is taken as uniformly spaced over [0, period]. Throws when the winding has no current waveform.
std::pair<std::vector<double>, std::vector<double>> winding_current_samples(const MAS::OperatingPoint& op,
                                                                            std::size_t winding, double period);

// Inverting buck-boost (ABT #1433): single switch, single inductor L1 (sw -> gnd), output rail −|Vo|.
// Not an MKF port (MKF never had this topology): its own closed form, validated against ngspice.
// The operating mode follows from the inductance — CCM when the CCM valley current stays >= 0, DCM otherwise.
// The operating point runs at kRunningEfficiency; its efficiency is margin in the CCM input current.
//   CCM: D = (|Vo|+Vd)/(Vin·η + |Vo|+Vd),  iL_avg = Iout/(1−D),  ΔiL = Vin·D/(L·fsw)
//   DCM: ½·L·Ipk²·fsw = Iout·(|Vo|+Vd)/η  ->  tOn = √(2·L·Iout·(|Vo|+Vd)/(η·fsw·Vin²)),  tOff = L·Ipk/(|Vo|+Vd)
// The winding voltage is taken sw -> gnd: +Vin while Q1 conducts, −(|Vo|+Vd) while D1 does, 0 when dry.
struct InvertingBuckBoostTiming { double dutyCycle; double tOn, tOff, period; bool dcm; };
InvertingBuckBoostTiming inverting_buck_boost_timing(double inputVoltage, double outputVoltage,
                                                     double outputCurrent, double switchingFrequency,
                                                     double inductance, double diodeVoltageDrop,
                                                     double efficiency);
MAS::OperatingPoint analytical_inverting_buck_boost(double inputVoltage, double outputVoltage,
                                                    double outputCurrent, double switchingFrequency,
                                                    double inductance, double diodeVoltageDrop = 0.0,
                                                    double efficiency = 1.0, double maximumDutyCycle = 0.95);

// Four-switch buck-boost mode selector. BUCK_BOOST_AUTO reproduces MKF's separate BUCK/BOOST
// region models (throws in the Vo==Vin transition). SIMULTANEOUS is the 4-switch simultaneous
// (buck-boost) mode: all four switches commute each cycle, D = Vo/(Vin+Vo), so it is regular at
// Vo==Vin (no transition singularity). SPLIT_PWM is MKF's DEFAULT transition-band scheme
// (LM5176/LT8390): the buck leg and boost leg run at DIFFERENT duties, phase-shifting the two legs
// so the inductor sees a mild intermediate (Vin−Vo) freewheel interval instead of the full ±Vin/∓Vo
// swing → lower inductor-current ripple. Regular at Vo==Vin.
enum class FsbbMode { BUCK_BOOST_AUTO, SIMULTANEOUS, SPLIT_PWM, BUCK_OR_BOOST };

// Four-switch buck-boost (single-phase, non-bidirectional). One "Inductor" excitation.
// BUCK_BOOST_AUTO (default): BUCK region (Vo < Vin) D = Vo/Vin, iL_avg = Iout, pp_voltage = Vin;
// BOOST region (Vo > Vin) D = 1 − Vin/Vo, iL_avg = Iout/((1−D)·η), pp_voltage = Vo (ported from MKF
// FourSwitchBuckBoost.cpp BUCK/BOOST branches); throws at Vo == Vin.
// BUCK_OR_BOOST: as BUCK_BOOST_AUTO, but the caller has already decided that only one leg switches (the design's own
// limit, FsbbDesign::boostBelow / buckAbove), so nothing is moved to SIMULTANEOUS (ABT #4406).
// SIMULTANEOUS: charge phase applies +Vin across L for D·T, discharge phase −Vo for (1−D)·T,
// D = Vo/(Vin+Vo), iL_avg = Iout/(1−D), ΔiL = Vin·D·T/L, pp_voltage = Vin+Vo (volt-second balanced).
// SPLIT_PWM: the phase-shifted transition-band scheme (MKF default). The boost leg's low-side charges
// for t1 = splitRatio·D of the period (state +Vin), then the buck HS + boost HS overlap applies the
// mild (Vin−Vo) freewheel for (t2−t1), then the buck LS + boost HS discharge −Vo for (1−t2), with
// t2 = Vo·(1−t1)/Vin (volt-second balanced so Vout lands exactly on Vo). Because the strong +Vin
// charge interval is shortened (t1 < D) and the output is fed over the longer (1−t1) window, the
// inductor-current ripple is STRICTLY LOWER than SIMULTANEOUS at the same L. splitRatio κ ∈ (0,1]
// selects the split (κ→1 collapses to SIMULTANEOUS). Emits a piecewise (CUSTOM) inductor current +
// 3-level voltage. Both SIMULTANEOUS and SPLIT_PWM are valid for all Vin/Vo including Vo == Vin.
MAS::OperatingPoint analytical_fsbb(double inputVoltage, double outputVoltage,
                                    double outputCurrent, double switchingFrequency,
                                    double inductance, double efficiency = 1.0,
                                    FsbbMode mode = FsbbMode::BUCK_BOOST_AUTO,
                                    double splitRatio = 0.5, double maximumDutyCycle = 0.95);

// What makes an isolated buck's rail current swing: the winding's leakage (seen from the primary) between the primary
// output capacitor and the rail's. `deadTime` is the one after the main switch turns off, `bodyDiodeVoltageDrop` what the
// low-side body diode adds to the winding's voltage during it.
struct IsolatedBuckRailSwing {
    double leakageInductance;                    // per secondary [H]
    double primaryCapacitance;                   // [F]
    std::vector<double> secondaryCapacitances;   // [F], one per isolated rail
    double deadTime;                             // [s]
    double bodyDiodeVoltageDrop;                 // [V]
};
// One rail's current from the moment the main switch turns off. The two capacitors even out through the leakage, so it
// swings about the load current Io: i(t) = Io + (A*S(t) - Io*cos(wt))*exp(-at) with S = sin(wt)/w, from zero until its
// rectifier blocks or `conductionTime` ends. The rectifier damps it with its own slope, kT/q over the load current, the
// least any junction has. The body diode's drop pushes it up through the leakage during the dead time. A follows from
// the charge balance: over the period the winding delivers the load's charge.
class IsolatedBuckRailCurrent {
  public:
    // THROWS std::runtime_error when no swing carries the load's charge in the time given.
    IsolatedBuckRailCurrent(const IsolatedBuckRailSwing& swing, size_t rail, double turnsRatio, double loadCurrent,
                            double period, double conductionTime);
    double at(double sinceTurnOff) const;   // [A]; 0 outside the conduction
  private:
    double free_swing(double t) const;      // S(t)*exp(-at)
    double unblocked(double t) const;
    double load_, damping_, deadTime_, kick_, amplitude_, blocksAt_;
    std::complex<double> frequency_;        // imaginary when overdamped
};

// Isolated buck (fly-buck). Two outputs: the primary buck rail (Vpri, Ipri) and one isolated
// secondary (Vsec, Isec). `inductance` is the primary/magnetizing inductance, `turnsRatio` the
// Np/Ns ratio. Pushes Primary (piecewise CUSTOM current) + Secondary. Note: as in MKF the
// secondary *winding voltage* is set by the primary rail Vpri/n, so `secondaryOutputVoltage`
// only defines the second output's presence. Ported from MKF IsolatedBuck.cpp:41. Throws if the
// duty ≥ 1. `deadTime` > 0 models the two dead times of the complementary pair (isolated_buck_dead_times) with
// the body diodes at `bodyDiodeVoltageDrop`, which must then be given (THROWS without it); 0 is the model without
// dead times, unchanged. With `swing` the isolated rails' currents swing through the leakage (IsolatedBuckRailCurrent);
// without it they rise linearly from the load current, the shape of a transformer without leakage.
MAS::OperatingPoint analytical_isolated_buck(double inputVoltage, double primaryOutputVoltage,
                                             double primaryOutputCurrent, double secondaryOutputVoltage,
                                             double secondaryOutputCurrent, double switchingFrequency,
                                             double inductance, double turnsRatio,
                                             double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                             double deadTime = 0.0,
                                             std::optional<double> bodyDiodeVoltageDrop = std::nullopt,
                                             const std::optional<IsolatedBuckRailSwing>& swing = std::nullopt);

// Multi-output isolated buck (N isolated secondaries, ABT #86). Same fly-buck model as the scalar overload
// but every declared isolated secondary is coupled into the primary/magnetizing winding: the primary
// current carries the SUMMED reflected-secondary offset Σ Iout_sec_k/N_k, and one "Secondary k" excitation
// is pushed per rail (winding voltage set by Vpri/N_k, current the flyback freewheel pulse). `turnsRatios`
// is [N_0, N_1, …] (one Np/Ns per secondary); the three secondary vectors must be equal length and
// non-empty. The scalar overload forwards a 1-element vector, so single-secondary output is byte-identical.
// Ported from MKF IsolatedBuck.cpp (multi-secondary loop). Throws if the duty ≥ 1 or the vectors mismatch.
MAS::OperatingPoint analytical_isolated_buck(double inputVoltage, double primaryOutputVoltage,
                                             double primaryOutputCurrent,
                                             const std::vector<double>& secondaryOutputVoltages,
                                             const std::vector<double>& secondaryOutputCurrents,
                                             const std::vector<double>& turnsRatios,
                                             double switchingFrequency, double inductance,
                                             double diodeVoltageDrop = 0.0, double efficiency = 1.0,
                                             double deadTime = 0.0,
                                             std::optional<double> bodyDiodeVoltageDrop = std::nullopt,
                                             const std::optional<IsolatedBuckRailSwing>& swing = std::nullopt);

// Isolated buck-boost (fly-buck-boost). Non-isolated inverting primary rail + N isolated secondaries.
// `inductance` is primary/magnetizing, `turnsRatios[i]` = Np/Ns_i. Pushes Primary (TRIANGULAR current
// around (Ipri + Σ Isec_i/n_i)/(1−D)) + one Secondary i (FLYBACK_PRIMARY current) per isolated rail.
// Ported from MKF IsolatedBuckBoost.cpp (N-secondary loop, ABT #86). Throws if the duty ≥ 1 or the
// secondary vectors mismatch.
MAS::OperatingPoint analytical_isolated_buck_boost(double inputVoltage, double primaryOutputVoltage,
                                                   double primaryOutputCurrent,
                                                   const std::vector<double>& secondaryOutputVoltages,
                                                   const std::vector<double>& secondaryOutputCurrents,
                                                   double switchingFrequency, double inductance,
                                                   const std::vector<double>& turnsRatios,
                                                   double diodeVoltageDrop = 0.0, double efficiency = 1.0);
// Scalar (single isolated secondary) convenience overload — forwards a 1-element vector so the
// single-output deck path is byte-identical.
MAS::OperatingPoint analytical_isolated_buck_boost(double inputVoltage, double primaryOutputVoltage,
                                                   double primaryOutputCurrent, double secondaryOutputVoltage,
                                                   double secondaryOutputCurrent, double switchingFrequency,
                                                   double inductance, double turnsRatio,
                                                   double diodeVoltageDrop = 0.0, double efficiency = 1.0);

// Active-clamp forward (CCM + DCM). `turnsRatios` is [sec0, sec1, …] (no separate demag winding — the
// active clamp resets the core during 1−D, so the primary sees +Vin during t1 and −Vclamp during t2,
// Vclamp = D/(1−D)·Vin → volt-second balanced). `inductance` is the magnetizing inductance,
// `mainOutputInductance` the main output-filter L (DCM boundary). The duty is the one the operating point
// itself sets, D = t1/T (t1 from the main output's volt-seconds): the secondary conducts over exactly the
// primary's t1 (a separately supplied duty used to shape the secondaries, which disagreed with t1 away from
// the nominal input and broke the ampere-turn balance, was removed 2026-09-24).
// Pushes "Primary" + one Secondary i per output. Ported from MKF ActiveClampForward.cpp:41. Throws
// if t1 > T/2 or the clamp voltage is undefined (duty == 1).
MAS::OperatingPoint analytical_active_clamp_forward(double inputVoltage,
                                                    const std::vector<double>& outputVoltages,
                                                    const std::vector<double>& outputCurrents,
                                                    const std::vector<double>& turnsRatios,
                                                    double switchingFrequency, double inductance,
                                                    double mainOutputInductance, double currentRippleRatio,
                                                    double diodeVoltageDrop = 0.0);

// ── Active clamp forward: the two switching transitions and the reset voltage they leave ─────────────────────
// The switching node (Q1's source, the primary's top) and, through the clamp capacitor, the clamp node carry the
// node capacitance C. Each dead time is the time the node needs to swing (TI SLUA303 eq. 17 takes the delay and
// transition times out of the available duty; eq. 77 sizes a delay as a quarter resonant period of Lm and C):
//  - Q1 off -> Sc on: the reflected load current plus Im/2 carries the node from +Vin to 0 (the load current stays
//    stiff through the output inductor), tFall = C·Vin/(Irefl + Im/2); from 0 on only Im/2 drives it to -Vr
//    (SLUA535A §4.4.1: the load current leaves the primary once the forward rectifier stops), a resonant arc of
//    Lm and C: v = -Z·(Im/2)·sin(w·s), Z = sqrt(Lm/C), w = 1/sqrt(Lm·C), until Sc's body diode clamps it at -Vr.
//  - Sc off -> Q1 on: the magnetizing current carries the node back from -Vr to 0, the same kind of arc, and on
//    towards +Vin (Q1's body diode clamps it there) if the edge lasts longer.
// Each arc takes the primary volt-seconds Lm·ΔI of the magnetizing current it spends; the fall adds Vin·tFall/2.
// The clamp holds -Vr over W, from the moment the node reaches -Vr (or Sc turns on hard) until Sc turns off, and
// the magnetizing volt-seconds balance over the period counting the edges' own (SLUA303 eq. 47-48 / SLUA535A
// eq. 43 over the ACTUAL intervals): Vr·W = Vin·D·T + Vin·tFall/2 - 2·Lm·(Im/2 - Is) for derived edges; Vc = Vin + Vr.
// Derived: tOff = tFall + the arc to -Vr, tOn = the arc back to 0. A STATED dead time sets both edges; the swing
// inside each is computed the same way, and where the edge ends before the swing does, the switch turns on hard:
// the node steps there (to -Vr at Sc turn-on, to +Vin at Q1 turn-on). Vr and the edges depend on each other:
// solved together by fixed-point iteration. Throws when the edges do not fit the off-time, when the magnetizing
// current cannot swing a derived edge to -Vr, or when a stated edge lets the node ring past its swing (not modelled).
struct AcfSwitchNode {
    double nodeCapacitance;                 // C on the switching node (Csn + Csn2 through Cc), F
    std::optional<double> statedDeadTime;   // the design's dead time, s, on both edges; nullopt = derive both
    // With no stated dead time: the dead time both edges take when the derived ones do not fit the off-time (the
    // swing is too slow for the switching period). nullopt = such a design is refused.
    std::optional<double> designDeadTime;
    // The on-time's volt-seconds beyond the ones that magnetize the core: what the transformer's leakage takes (the reset
    // returns it) less what the node's fall adds.
    double leakageVoltSeconds = 0.0;
    double leakageInductance = 0.0;   // H, at the primary
};
// Where an ACF's dead times came from: stated by the design, derived from the node swing, or the design dead time
// because the derived edges did not fit the off-time.
enum class AcfDeadTimeSource { STATED, DERIVED, DESIGN };
struct AcfTransitions {
    double mainOffToClampOn;    // Q1 off -> Sc on (the Sc gate's delay after Q1's), s
    double clampOffToMainOn;    // Sc off -> Q1 on, s
    double resetVoltage;        // Vr, V
    double clampVoltage;        // Vc = Vin + Vr, V: the voltage Q1 and Sc block
    double clampInterval;       // W, s: the time Sc (or its body diode) holds the primary at -Vr
    double clampGateInterval;   // (1-D)·T - tOff - tOn, s: Sc's gate on-time
    double clampStart;          // s after Q1 turns off: the primary reaches -Vr (or Sc turns on hard)
    double fallTime;            // the linear +Vin -> 0 swing of the Q1-off edge, s
    double arcTime;             // the arc of the Sc-off edge from -Vr back to 0, s
    double offEdgePositiveVs;   // Q1-off edge: the primary volt-seconds above 0 (the fall), V·s
    double offEdgeNegativeVs;   // Q1-off edge: the volt-seconds below 0 before the clamp holds -Vr, V·s (>= 0)
    double onEdgeNegativeVs;    // Sc-off edge: the volt-seconds below 0 after Sc turns off, V·s (>= 0)
    double onEdgePositiveVs;    // Sc-off edge: the volt-seconds above 0 before Q1 turns on, V·s
    double leakageCurrentAtClamp;   // A at the primary, above the magnetizing current, when the clamp takes over
    double magnetizingShift;        // A the magnetizing current sits lower for the leakage charge Cc takes
    double offEdgeHardStep;     // Q1-off edge: the voltage Sc switches hard when it turns on, V (0 = full ZVS)
    AcfDeadTimeSource deadTimeSource;
};
AcfTransitions acf_switching_transitions(double inputVoltage, double dutyCycle, double switchingFrequency,
                                         double magnetizingInductance, double reflectedLoadPeak,
                                         const AcfSwitchNode& node);

// The active clamp forward solved with its switching transitions: the operating point (the primary sits at 0 V in
// each transition, holds +Vin for D·T and -Vr for the clamp interval, so its volt-seconds balance exactly), the
// transitions the solver derived from its own currents (Irefl = the primary peak less Im/2) and the duty it ran.
// analytical_active_clamp_forward above is the ideal-switch model (no transitions: Vr = D·Vin/(1-D)).
// The clamp switch and capacitor's current over the clamp interval. The charges are the capacitor's: its highest and its
// lowest voltage, times its capacitance, around the mean; Q1 turns on at the lowest.
struct AcfClampCurrent {
    double rms, peak, peakToPeak, chargeAboveMean, chargeBelowMean;
    double magnetizingValley;   // the primary current when Q1 turns on, A
};
struct AcfSolution {
    MAS::OperatingPoint operatingPoint;
    AcfTransitions transitions;
    double dutyCycle;           // Q1's
    AcfClampCurrent clamp;
};
AcfSolution solve_active_clamp_forward(double inputVoltage, const std::vector<double>& outputVoltages,
                                       const std::vector<double>& outputCurrents,
                                       const std::vector<double>& turnsRatios, double switchingFrequency,
                                       double inductance, double mainOutputInductance, double currentRippleRatio,
                                       double diodeVoltageDrop, const AcfSwitchNode& node,
                                       double leakageInductance = 0.0);

// ── Switch timing of the duty-pinnable PWM converters (ABT #2134) ───────────────────────────────────────
// Each solver above derives its switch on-time from the operating point; these functions ARE that derivation,
// called by the solvers themselves, so a design that pins the duty ("I know the design I want") can find the
// operating point at which the same model runs at the pinned duty (solve_output_voltage_for_duty) instead of
// re-deriving the physics elsewhere.

// Forward family (single-switch forward, two-switch forward, active-clamp forward). `secondaryTurnsRatios` is
// one ratio per output (no demagnetization entry). t1Ccm = T·(Vo0+Vd)·n0/Vin; when the reflected load falls
// below the magnetizing peak (the solvers' shared CCM/DCM discriminant) the output-inductor DCM on-time
// replaces it. No limit is checked here: each solver applies its own (t1 <= T/2, D < 1, …).
struct ForwardTiming {
    double t1Ccm;              // the CCM on-time, s
    double t1;                 // the on-time the solver runs at (t1Ccm, or the DCM on-time), s
    bool dcm;                  // the discriminant chose the DCM branch
    bool dcmRadicandNegative;  // DCM branch with a negative radicand: no DCM on-time exists (t1 is NaN)
};
ForwardTiming forward_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                             const std::vector<double>& outputCurrents,
                             const std::vector<double>& secondaryTurnsRatios, double switchingFrequency,
                             double inductance, double mainOutputInductance, double currentRippleRatio,
                             double diodeVoltageDrop);

// Push-pull: per-switch on-time t1 (D = t1/T <= 0.5). CCM t1 = T/2·(Vo0+Vd)·N0/Vin; when the reflected load
// does not exceed the magnetizing peak the single-output DCM on-time replaces it. No limit is checked here.
struct PushPullTiming {
    double t1Ccm;
    double t1;
    bool dcm;
};
PushPullTiming push_pull_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                                const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                                double switchingFrequency, double inductance, double mainOutputInductance,
                                double currentRippleRatio, double diodeVoltageDrop);

// Flyback duty: the CCM steady-state duty, or the DCM energy-balance duty below the critical inductance.
struct FlybackTiming {
    double dutyCycle;
    bool dcm;
};
FlybackTiming flyback_timing(double inputVoltage, const std::vector<double>& outputVoltages,
                             const std::vector<double>& outputCurrents, const std::vector<double>& turnsRatios,
                             double switchingFrequency, double inductance, double diodeVoltageDrop,
                             double efficiency);

// Isolated buck-boost (fly-buck-boost) duty D = (Vpri+Vd)/(Vin·η+Vpri+Vd). A converter runs it at kRunningEfficiency.
double isolated_buck_boost_duty_cycle(double inputVoltage, double primaryOutputVoltage, double diodeVoltageDrop,
                                      double efficiency);

// Isolated buck (fly-buck) duty D = Vpri/Vin·η, run at kRunningEfficiency.
double isolated_buck_duty_cycle(double inputVoltage, double primaryOutputVoltage, double efficiency);

// The two dead times of the fly-buck's complementary pair (QS1 high side on for D·T from t = 0, then a dead time,
// QS2 low side, a dead time to T). In a dead time the primary current freewheels through a body diode with the
// spec's diode voltage drop Vf: while the magnetizing current is positive the low-side diode conducts and the
// primary sees -(Vpri + Vf) instead of -Vpri; while it is negative the high-side diode conducts and the primary sees
// Vin + Vf - Vpri, the on-time voltage, so the on-time effectively starts td early. When the magnetizing current
// reaches zero inside the dead time before the on-time, both diodes block for the rest of it: the current idles at
// zero with no voltage across the winding (the period then starts from zero current). `conduction[j]` is how long
// the diode conducts in dead time j (td, or less for that idle), `negative[j]` which diode it is (j = 0 after the
// on-time, 1 before it). The volt-second balance moves the duty by `dutyShift` from `baseDuty`, the duty of the law
// without dead times. The freewheel depends on the duty it moves, so it is solved to a fixed point; THROWS when it
// has none, when no on-time / low-side time is left, or when the current reaches zero in the dead time after the
// on-time (not modelled).
struct IsolatedBuckDeadTimes {
    double dutyShift;
    bool negative[2];
    double conduction[2];
};
IsolatedBuckDeadTimes isolated_buck_dead_times(double baseDuty, double inputVoltage, double primaryOutputVoltage,
                                               double magnetizingCurrentAverage, double switchingFrequency,
                                               double inductance, double deadTime, double bodyDiodeVoltageDrop);

// The main-rail output voltage at which a converter whose duty follows `dutyAt(Vo)` (one of the timing
// functions above, evaluated with the load held: Io = Vo/R) runs at exactly `dutyCycle`. dutyAt must be
// non-decreasing in Vo on (0, maximumOutputVoltage). Returns the root; THROWS (`context` + plain words) when
// the duty lies above what the model reaches below maximumOutputVoltage, or inside a jump of the model's duty
// (the CCM/DCM boundary), where the model has no steady state at that duty.
double solve_output_voltage_for_duty(const std::function<double(double)>& dutyAt, double dutyCycle,
                                     double maximumOutputVoltage, const std::string& context);

// Secondary rectifier topology shared by the phase-shifted bridge family and the
// resonant converters: FULL_BRIDGE emits ONE secondary winding per output (bipolar,
// full-wave); CENTER_TAPPED emits two polarity-split half-windings per output;
// CURRENT_DOUBLER emits ONE bipolar secondary (like FULL_BRIDGE) but the load current
// splits between TWO output inductors — so the reflected/secondary current is centered
// at Io/2, not Io (MKF Io_in_inductor = Io/2). The two output inductors themselves are
// separate magnetics, sized by the caller (build_*_tas), not returned as excitations here.
enum class SrcRectifier { FULL_BRIDGE, CENTER_TAPPED, CURRENT_DOUBLER };

// What a phase-shifted bridge's current has to charge when a switch turns off, all as the primary sees it. While the bridge
// node falls, the capacitances at the winding feed part of the load current, so the primary current drops before it starts to
// freewheel. All 0 (the default): ideal switches, whose voltage falls at once and leaves the current as it was.
struct BridgeCapacitances {
    double switchNode = 0.0;          // [F] the moving bridge node
    double winding = 0.0;             // [F] the rectifier nodes, across the primary winding
    double snubber = 0.0;             // [F] of the series R-C across the primary winding (0: none)
    double snubberResistance = 0.0;   // [ohm]
};

// ── Phase 4: the phase-shifted bridge family ────────────────────────────────
// Each function reuses the shared header-only kernel OpenMagnetics::PwmBridgeSolver
// (duty-cycle loss + three-segment sub-interval breakdown) exactly as the MKF bridge
// solvers do. The rectifier is fixed to CENTER_TAPPED (the MKF default). The ZVS /
// ngspice *diagnostic* outputs MKF also produces do not change any winding waveform
// and are omitted; the duty-cycle-loss kernel result (which DOES shape the waveforms)
// is kept. The effective duty cycle is derived from `phaseShiftDegrees` (D_cmd =
// |phi|/180); a non-positive phase shift throws (no default duty is substituted).

// Phase-shifted full bridge (CCM). The primary swings ±Vin. `rectifier` selects the
// secondary winding set: CENTER_TAPPED (default) pushes Primary + a pair "Secondary i a"/
// "Secondary i b" per output (each half-winding carries the reflected output-inductor
// current on alternate half-cycles and reverse-blocks on the other); FULL_BRIDGE pushes
// Primary + ONE "Secondary i" per output (a single bipolar winding carrying ±ILo at
// ±Vsec, full-wave). `seriesInductance` is the resonant/leakage Lr (must be > 0 — feeds
// the Sabate duty-cycle loss and the freewheel decay); `outputInductance` Lo sets the
// output-inductor ripple ΔILo = Vo·(1−Deff)/(Fs·Lo) (Lo ≤ 0 ⇒ zero ripple). Ported from
// MKF PhaseShiftedFullBridge.cpp:359. Throws on non-positive Vin / turns ratio / Fs / Lm / Lr / phase shift.
MAS::OperatingPoint analytical_psfb(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double seriesInductance, double outputInductance,
                                    double phaseShiftDegrees, double diodeVoltageDrop = 0.0,
                                    SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED,
                                    const BridgeCapacitances& capacitances = {},
                                    double switchOnResistance = 0.01);

// The series inductor of a bridge whose transformer model is `transformer` (first winding = primary): it carries the
// primary current, and its voltage is L·di/dt of that current over each sample step.
MAS::OperatingPoint analytical_series_inductor(const MAS::OperatingPoint& transformer, double inductance);

// Phase-shifted half bridge (3-level NPC, CCM). Identical sub-interval model to the PSFB
// but the primary swings ±Vin/2 (BRIDGE_VOLTAGE_FACTOR = 0.5) and the freewheel decay is
// MOSFET-RON-limited rather than diode-limited. `rectifier` selects the secondary winding
// set: CENTER_TAPPED (default) emits Primary + two half-windings; FULL_BRIDGE emits
// Primary + ONE bipolar secondary carrying ±ILo (centered at Io); CURRENT_DOUBLER emits
// Primary + ONE bipolar secondary but centered at ±Io/2 (the load splits between the two
// output inductors). Same parameters as `analytical_psfb`. Ported from MKF
// PhaseShiftedHalfBridge.cpp:318. Throws on the same non-positive conditions.
MAS::OperatingPoint analytical_pshb(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency, double magnetizingInductance,
                                    double seriesInductance, double outputInductance,
                                    double phaseShiftDegrees, double diodeVoltageDrop = 0.0,
                                    SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED,
                                    const BridgeCapacitances& capacitances = {},
                                    double switchOnResistance = 0.01);

// Hard-switched (symmetric PWM) half or full bridge, CCM, single output (ABT #1434/#1435). The bridge
// applies +Vb for D·T, nothing for (½−D)·T, −Vb for D·T and nothing again, with Vb = bridgeVoltageFactor·Vin
// (½ for the split-cap half bridge, 1 for the full bridge). During the dead intervals both switches of the
// conducting pair are off, every rectifier diode conducts, the transformer voltage is clamped to zero and the
// primary current is zero: the secondaries carry the held magnetizing current. The duty follows from the
// output: D = n(Vo + Vd_path)/(2·Vb) for FULL_BRIDGE (two diodes in the path) and CENTER_TAPPED (one);
// D = n(Vo + Vd)/Vb for CURRENT_DOUBLER, whose two inductors (Lo each, Io/2 each) ripple at fs. Exact,
// lossless and piecewise linear. Emits "Primary" + "Secondary 0" (FB/CD) or "Secondary 0a"/"0b" (CT), in
// the same ampere-turn convention as analytical_pshb. Throws when D > ½, when an output inductor runs
// discontinuous, or when the magnetizing current exceeds the freewheeling inductor current (a diode would
// stop conducting and the transformer voltage would no longer be clamped — the model would not hold).
MAS::OperatingPoint analytical_hard_switched_bridge(double inputVoltage, double bridgeVoltageFactor,
                                                    double outputVoltage, double outputCurrent,
                                                    double turnsRatio, double switchingFrequency,
                                                    double magnetizingInductance, double outputInductance,
                                                    double diodeVoltageDrop, SrcRectifier rectifier,
                                                    double leakageInductance = 0.0);

// Asymmetric half bridge (CCM, center-tapped). Complementary-duty half bridge with a
// series DC-blocking cap Cb. Pushes Primary + center-tapped "Secondary 0a"/"Secondary 0b"
// (single output), or per-output load-share "Secondary k" (multi-output). Key AHB physics:
// the Cb forces mean(i_pri)=0, so the magnetizing current carries a DC bias
// mean(i_Lm)=(Io/n)(1−2D); the primary voltage is +(1−D)Vin during D·Tsw and −D·Vin during
// (1−D)·Tsw (volt-second balanced). `dutyCycle` D ∈ (0,1) is explicit; `currentRippleRatio`
// sizes the output inductor via compute_lo_min (the actual ΔILo is smaller, set by the
// AHB secondary-voltage geometry). Ported from MKF AsymmetricHalfBridge.cpp:460 (the
// CENTER_TAPPED standard path; AHB-Flyback/V5 and FB/CD rectifiers are NOT ported).
// Throws if D ∉ (0,1), any turns ratio ≤ 0, Vin/Vo/Fs/Lm ≤ 0, or vector sizes mismatch.
MAS::OperatingPoint analytical_asymmetric_half_bridge(double inputVoltage,
                                                      const std::vector<double>& outputVoltages,
                                                      const std::vector<double>& outputCurrents,
                                                      const std::vector<double>& turnsRatios,
                                                      double switchingFrequency, double magnetizingInductance,
                                                      double dutyCycle, double currentRippleRatio,
                                                      double diodeVoltageDrop = 0.0,
                                                      SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED);

// Dual Active Bridge (DAB) — triple-phase-shift (SPS/EPS/DPS/TPS). Both sides are full bridges
// driving a series-inductor (Lr) tank through the transformer; bidirectional isolated power flow.
// Phase shifts in DEGREES: D1/D2 are the intra-bridge (primary/secondary leg) shifts, D3 the
// inter-bridge shift that sets the transferred power and its DIRECTION (sign of D3). `seriesInductance`
// is the tank Lr, `magnetizingInductance` Lm. Both bridge voltages are piecewise-constant, so the tank
// current iL(θ) and magnetizing current Im(θ) are exactly piecewise-linear, with iL(0)/Im(0) fixed by
// half-wave antisymmetry x(π)=−x(0). Pushes Primary (BIPOLAR_RECTANGULAR Vab + tank current iL+Im) +
// one Secondary i per output (load-share projection of the tank current — exact for a matched single
// output, approximate for multi-output, as in MKF). Ported from MKF Dab.cpp:701 with its closed-form
// 8-segment sub-interval propagator (Dab.cpp:156-349). Throws on non-positive Fs / Lm / series inductance.
MAS::OperatingPoint analytical_dab(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency, double magnetizingInductance,
                                   double seriesInductance,
                                   double innerPhaseShiftD1Degrees = 0.0,
                                   double innerPhaseShiftD2Degrees = 0.0,
                                   double outerPhaseShiftD3Degrees = 0.0);

// What the output capacitor of a DAB carries per ampere of load current: the time in which the load current would move
// the capacitor's charge as far as the bridge's ripple does [s], and that ripple's rms and peak-to-peak [A/A].
struct DabOutputCurrent { double chargeTime = 0.0, rms = 0.0, peakToPeak = 0.0; };
// General DAB average power transfer for any modulation (D1/D2/D3 in RADIANS), and the inverse: the series
// inductance L that delivers `P` at a given modulation. Both use the same subinterval kernel as
// analytical_dab, so the sized L and the emitted waveforms are self-consistent. dab_series_inductance_for_
// power THROWS if the requested power is unreachable at that modulation (no silent saturation).
double dab_power_transfer(double V1, double V2, double N, double D3rad, double D1rad, double D2rad,
                          double Fs, double L);
// What the DAB's output capacitor charges by within a cycle, in seconds: ampere-seconds (peak to peak) per ampere of
// load. The secondary bridge rectifies the tank current less the magnetizing current. Same kernel, D1/D2/D3 in RADIANS.
DabOutputCurrent dab_output_current(double V1, double V2, double N, double D3rad, double D1rad, double D2rad,
                              double Fs, double L, double Lm);
double dab_series_inductance_for_power(double V1, double V2, double N, double D3rad, double D1rad,
                                       double D2rad, double Fs, double P);

// ── Phase 5: resonant converter family (FHA) ────────────────────────────────

// ── Series Resonant Converter: the EXACT steady state (state plane), ABOVE resonance ──
// The ONE SRC tank model: design_src solves its operating frequency with it and analytical_src emits its
// waveforms from it (ABT #2173; it replaced the First-Harmonic Approximation, which overstates the gain above
// resonance — at Q 0.8 the deck delivered 14 % less than FHA predicted).
// The bridge applies ±Vg (Vg = k_bridge·Vin) to the series Lr-Cr tank, and the rectifier presents ±V (the output
// reflected to the primary) in phase with the tank current. Normalised with Vg, R0 = √(Lr/Cr), ω0 = 1/√(LrCr):
// gain M = V/Vg, frequency ratio F = fs/f0, half switching period γ = π/F (radians of the resonance), load
// current J = <|i|>·R0/Vg (the rectified tank current, i.e. the reflected output current). Above resonance
// (F > 1) the SRC runs in continuous conduction, each half period in two arcs of the state plane: after the
// bridge transition the current is still negative (the antiparallel diode conducts, the tank sees 1 + M), it
// crosses zero at θ1 and the tank sees 1 − M until the next transition. Half-wave antisymmetry gives, with
// Vc = |vCr| at the zero crossing (the capacitor's peak), Vc = J·γ/2 and
//   θ1 = acos((1 + M + M·Vc)/(1 + M + Vc)),  θ2 = acos((1 − M − M·Vc)/(1 − M + Vc)),  θ1 + θ2 = γ,
//   i(0) = −√(Vc·(1 − M²)·(2 + Vc)),  vCr(0) = −M·Vc  (Erickson & Maksimović ch. 19, Witulski & Erickson 1985).
// At resonance (F = 1) M = 1 for every load and the current is a sine. Below resonance the SRC runs
// discontinuous / capacitive (no ZVS) modes this model does not cover: it throws. The load is the reflected
// RESISTANCE Re (the rectifier's DC resistance referred to the primary, Re = π²/8·Rac), so J = M·R0/Re and the
// tank point is solved self-consistently, as the FHA divider was.
// The circuit around the series tank (ABT #2179). The tank above drives an ideal diode clamp; the real converter (and
// the ngspice deck build_src_tas emits) also has the transformer's magnetizing inductance Lm across the primary, its
// secondary leakage behind Lm, the half bridge's split bus capacitors in series with Cr and the rectifier diodes'
// forward drop. At resonance the bare tank's gain is 1 for every load; above it Lm lifts the gain (LLC-like) by up to
// a few percent. SrcTankNetwork carries those parts normalised like the tank (Lr, Cr, R0 = √(Lr/Cr), ω0 = 1/√(LrCr),
// Vg). The deck's numerical convergence aids are not part of the converter and not modelled (the deck carries no
// rectifier snubbers; Alf 2026-10-31: "Real circuit; fix the deck"). Default-constructed it is the bare tank into an
// ideal clamp, whose exact solution is the closed form above.
struct SrcTankNetwork {
    // Cs/Cr: the series tank capacitance, Cr in series with the bridge's own series capacitance (the half bridge's
    // split bus capacitors Chi ∥ Clo carry the tank current).
    double capacitanceRatio = 1.0;
    // The separate resonant inductor over Lr, where the transformer's leakage is part of Lr (1: it is all of it).
    double seriesRatio = 1.0;
    // Lm/Lr: the magnetizing inductance across the transformer primary. Absent: an ideal transformer.
    std::optional<double> magnetizingRatio;
    // The secondary leakage referred to the primary, /Lr, between Lm and the rectifier (needs Lm).
    double leakageRatio = 0.0;
    // CENTER_TAPPED / CURRENT_DOUBLER: one diode per polarity; FULL_BRIDGE: two diodes in each path.
    // CENTER_TAPPED / FULL_BRIDGE clamp the winding at ±M while a diode conducts. CURRENT_DOUBLER is solved as the
    // circuit it is: the winding feeds one output inductor at a time (D1 off: Lo1 carries the winding current; D2
    // off: Lo2), both diodes short it while the winding current lies between the inductor currents, and the two
    // inductors' currents (states of the solution) deliver the output; M is then n·(Vo + Vd)/Vg, the output plus
    // the conducting catch diode's drop.
    SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED;
    // One rectifier diode's forward drop referred to the primary, n·Vd/Vg (0: ideal diodes).
    double diodeDrop = 0.0;
    // CURRENT_DOUBLER: each of its two (equal) output inductors referred to the primary, n²·Lo/Lr. 0 otherwise.
    double outputInductanceRatio = 0.0;
    // The CLLC/CLLLC (ABT #4084): a second resonant capacitor in series with the secondary winding, Cr2 referred to the
    // primary over Cr (its resonant inductor Lr2 adds to leakageRatio), and the resistance of that branch over R0.
    std::optional<double> secondaryCapacitanceRatio;
    double secondaryResistance = 0.0;
    // A synchronous rectifier (full bridge): its switches conduct while the winding current is above synchronousOn /
    // Off (turn-on / turn-off level, normalised), without a drop; below it their body diodes do, with diodeDrop each. M is
    // then the output alone, n·Vo/Vg.
    struct Synchronous {
        double on, off;
        bool operator==(const Synchronous& o) const { return on == o.on && off == o.off; }
    };
    std::optional<Synchronous> synchronous;
    bool bare() const {
        return capacitanceRatio == 1.0 && seriesRatio == 1.0 && !magnetizingRatio && leakageRatio == 0.0 && diodeDrop == 0.0 &&
               !secondaryCapacitanceRatio && secondaryResistance == 0.0 && !synchronous &&
               rectifier != SrcRectifier::CURRENT_DOUBLER;
    }
    bool operator==(const SrcTankNetwork& o) const {
        return capacitanceRatio == o.capacitanceRatio && seriesRatio == o.seriesRatio && magnetizingRatio == o.magnetizingRatio &&
               leakageRatio == o.leakageRatio && rectifier == o.rectifier && diodeDrop == o.diodeDrop &&
               outputInductanceRatio == o.outputInductanceRatio &&
               secondaryCapacitanceRatio == o.secondaryCapacitanceRatio &&
               secondaryResistance == o.secondaryResistance && synchronous == o.synchronous;
    }
};
// The same circuit in physical units, as the converter states it (the deck's values).
struct SrcCircuit {
    std::optional<double> magnetizingInductance;    // Lm, H
    double transformerCoupling = 1.0;               // k primary-to-secondary; each secondary's leakage is Lm·(1/k² − 1)
    bool leakageWithinSeriesInductance = false;     // the tank's Lr includes the leakage, Lm·(1 − k²) at the primary
    std::optional<double> bridgeSeriesCapacitance;  // F, in series with Cr (half bridge: Chi + Clo)
    SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED;
    double diodeDrop = 0.0;                         // V, one rectifier diode (main rail)
    std::optional<double> outputInductance;         // H, CURRENT_DOUBLER only: each of Lo1 = Lo2 (required there)
};
// Normalises `circuit` for a tank Lr, Cr driven at ±Vg into rails of turns ratios n_i (the clamp and the diode drop
// are the main rail's). Throws on a non-physical value (k outside (0, 1],
// leakage without Lm, non-positive parts).
SrcTankNetwork src_tank_network(const SrcCircuit& circuit, double resonantInductance, double resonantCapacitance,
                                double bridgeVoltage, const std::vector<double>& turnsRatios);
struct SrcTankSolution;   // the piecewise-linear periodic steady state of a tank with a SrcTankNetwork (internal)
struct SrcExactTank {
    double frequencyRatio;    // F = fs/f0 (>= 1)
    double gain;              // M = V/Vg: the rectifier clamp (n·(Vo + k·Vd)) over Vg
    double capacitorPeak;     // Vc, normalised (|vCr| at the current zero crossing)
    double initialCurrent;    // i at the bridge transition, normalised (<= 0: the tank current lags, ZVS)
    double firstArc;          // θ1: radians of the resonance from the bridge transition to the current zero
    double halfPeriod;        // γ = π/F
    // Set for a tank with a SrcTankNetwork that is not bare: the exact piecewise-linear steady state.
    std::shared_ptr<const SrcTankSolution> network;
    // Tank current at τ = ω0·t radians after the positive bridge transition, normalised (×Vg/R0 for amperes).
    // With Lm this is the primary winding current (the tank current, magnetizing current included).
    double current(double tau) const;
    double currentRms() const;    // normalised
    double currentPeak() const;   // normalised
    // The full state at τ: tank current i, Cr voltage v (/Vg), magnetizing current im, the rectifier-side winding
    // voltage w (/Vg, referred to the primary; ±M while a diode conducts), the primary terminal voltage vp (/Vg: Lm's,
    // which differs from w by the secondary leakage's drop) and whether a diode clamps w (+1 / −1) or none conducts
    // (0). The bare tank: im = 0, vp = w = ±M.
    // v2: the second resonant capacitor's voltage (referred, /Vg; 0 without one).
    struct State { double i, v, im, w, vp; int clamp; double v2; };
    State state(double tau) const;
};
// The tank point at frequency ratio F into the normalised reflected load conductance r = R0/(n²·Rload) (> 0)
// through `network`: the gain M at which the rectified output current the periodic steady state delivers equals
// (M − k·diodeDrop)·r (the output voltage over the load; k = 2 for FULL_BRIDGE, 1 otherwise). Throws below resonance
// (F < 1 − 1e-6; F within 1e-6 below 1 is the resonance itself, as fsw = fr recomputed from Lr·Cr rounding is) and
// in a commutation mode the model does not cover (it names it).
SrcExactTank src_exact_tank(double frequencyRatio, double loadConductance, const SrcTankNetwork& network = {});
// The frequency ratio F >= 1 at which the tank through `network` delivers gain M into r. The bare tank: 0 < M <= 1,
// M = 1 is the resonance. With a network the gain at F = 1 is that network's (src_exact_tank(1, r, network).gain);
// a larger M is not reached above the resonance: it throws.
double src_exact_frequency_ratio(double gain, double loadConductance, const SrcTankNetwork& network = {});
// The LLC is the same tank with a magnetizing inductance small enough to carry energy, so that it also runs below its
// resonance: there the rectifier stops conducting before the half period ends and Lm rings with the tank (the FREE mode).
// Solved at the resonance and followed from there to `frequencyRatio` (ABT #4084).
SrcExactTank llc_exact_tank(double frequencyRatio, double loadConductance, const SrcTankNetwork& network);
struct FhaGainRange { double minimum, maximum; };
// The LLC's regulation branch inside a band of frequency ratios: from the band's top down while the gain rises and the
// tank current lags the bridge (ZVS).
class LlcRegulationBranch {
public:
    LlcRegulationBranch(double minimumRatio, double maximumRatio, double loadConductance, const SrcTankNetwork& network);
    std::optional<FhaGainRange> gains() const;                // empty: the band's top is not on the branch
    std::optional<SrcExactTank> at_gain(double gain) const;   // the point that delivers `gain`; empty: not reached in the band
    std::optional<SrcExactTank> lowest() const { return points.empty() ? std::nullopt : std::optional<SrcExactTank>(points.back()); }
private:
    double r;
    SrcTankNetwork net;
    std::vector<SrcExactTank> points;   // falling frequency, rising gain
};

// Series Resonant Converter (SRC) operating point from the exact tank solution above (ABOVE resonance only;
// below resonance throws). The tank current is the state-plane solution at fsw into the reflected load
// 1/Re = Σ_i 1/(n_i²·Rload_i) (Rload_i = outputVoltages[i]/outputCurrents[i]); the transformer winding voltage
// is ±n·Vout in phase with the tank current (the rectifier clamp). `bridgeVoltageFactor` k_bridge = 1.0 (full
// bridge) or 0.5 (half bridge). Pushes Primary (tank current + ±n·Vout) + per output either one full-bridge
// Secondary i or two center-tapped "Secondary i Half {1,2}" half-windings. Throws on fsw below the tank
// resonance, non-positive fsw / Lr / Cr / turns ratio / load. With `circuit` (ABT #2179) the tank is solved through
// that circuit (src_tank_network at Vg = k_bridge·Vin): the primary carries the tank current (magnetizing current
// included), the winding voltages follow the clamp (±n·(Vout + its diodes' drop) while a diode conducts, the magnetizing
// branch's voltage while none does). With or without it each secondary carries exactly its stated output current. A
// stated `efficiency` is margin in the primary's current only, here and in the LLC, CLLC and CLLLC below.
MAS::OperatingPoint analytical_src(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency,
                                   double resonantInductance, double resonantCapacitance,
                                   double bridgeVoltageFactor = 1.0,
                                   SrcRectifier rectifier = SrcRectifier::FULL_BRIDGE,
                                   const std::optional<SrcCircuit>& circuit = std::nullopt,
                                   double efficiency = kRunningEfficiency);

// The LLC tank under the First-Harmonic Approximation — the ONE model both the operating-frequency solve
// (design_llc) and the waveform solver (analytical_llc) use. A series Ls-Cr branch feeds Lm in parallel with
// the reflected AC load Rac = (8/pi^2)*n^2*Rload:
//   Zp = (j*w*Lm) || Rac,   Zin = j*(w*Ls - 1/(w*Cr)) + Zp,   gain M = |Zp| / |Zin|
// M is the ratio of the fundamental across the transformer (Lm || Rac) to the fundamental of the bridge
// square. At the series resonance w = 1/sqrt(Ls*Cr) the series branch cancels and M = 1 for every load.
struct LlcFhaTank {
    double zpRe, zpIm;     // Zp = Lm || Rac
    double zinRe, zinIm;   // Zin = j(XLs - XCr) + Zp
    double gain() const;   // |Zp| / |Zin|
};
LlcFhaTank llc_fha_tank(double frequency, double magnetizingInductance, double seriesResonantInductance,
                        double resonantCapacitance, double reflectedLoadResistance);

// LLC resonant converter operating point from the exact tank solution (llc_exact_tank), on both sides of the resonance:
// Primary (the tank current, magnetizing current included, and Lm's voltage) and per output either one full-bridge
// "Secondary i" or two centre-tapped "Secondary i Half {1,2}". The reflected load is every rail's, in parallel. The caller
// chooses a switchingFrequency at which the tank delivers the output (design_llc solves it); this function does not check
// it. `bridgeVoltageFactor` = 0.5 (half bridge) or 1.0 (full bridge). `circuit`: the converter's own (coupling, split
// capacitors, diode drop); without one, the ideal circuit. Throws on non-positive fsw / Lm / Ls / Cr / ratio / load.
MAS::OperatingPoint analytical_llc(double inputVoltage,
                                   const std::vector<double>& outputVoltages,
                                   const std::vector<double>& outputCurrents,
                                   const std::vector<double>& turnsRatios,
                                   double switchingFrequency,
                                   double magnetizingInductance,
                                   double seriesResonantInductance,
                                   double resonantCapacitance,
                                   double bridgeVoltageFactor = 0.5,
                                   SrcRectifier rectifier = SrcRectifier::CENTER_TAPPED,
                                   const std::optional<SrcCircuit>& circuit = std::nullopt,
                                   double efficiency = kRunningEfficiency);

// CLLC / CLLLC bidirectional resonant converters: one circuit, a series tank (Cr1 + Lr1) and a second one (Lr2 + Cr2) on
// the other side of the magnetizing inductance. The exact piecewise-linear steady state of that tank at
// `switchingFrequency` (llc_exact_tank with the secondary capacitor, ABT #4084), into the load outputVoltages[0] /
// outputCurrents[0]. Primary: the tank current and Lm's voltage; secondary: n·(i_Lr1 − i_Lm), the output current's
// rectified source, and Lm's voltage over n (the resonant inductors are outside the transformer). CENTER_TAPPED splits
// it into two half windings. `bridgeVoltageFactor`: 1.0 full bridge, 0.5 half bridge. `network`: the converter's circuit
// (two_sided_circuit); without it the ideal one, no drops. Reverse power flow: call it with the two sides exchanged.
// Throws on a non-positive input, and where the tank input is capacitive.
MAS::OperatingPoint analytical_cllc(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency,
                                    double magnetizingInductance,
                                    double primaryResonantInductance,
                                    double primaryResonantCapacitance,
                                    double secondaryResonantInductance,
                                    double secondaryResonantCapacitance,
                                    double bridgeVoltageFactor = 1.0,
                                    SrcRectifier rectifier = SrcRectifier::FULL_BRIDGE,
                                    const std::optional<SrcTankNetwork>& network = std::nullopt,
                                    double efficiency = kRunningEfficiency);
MAS::OperatingPoint analytical_clllc(double inputVoltage,
                                    const std::vector<double>& outputVoltages,
                                    const std::vector<double>& outputCurrents,
                                    const std::vector<double>& turnsRatios,
                                    double switchingFrequency,
                                    double magnetizingInductance,
                                    double primaryResonantInductance,
                                    double primaryResonantCapacitance,
                                    double secondaryResonantInductance,
                                    double secondaryResonantCapacitance,
                                    double bridgeVoltageFactor = 1.0,
                                    SrcRectifier rectifier = SrcRectifier::FULL_BRIDGE,
                                    const std::optional<SrcTankNetwork>& network = std::nullopt,
                                    double efficiency = kRunningEfficiency);

// ── Phase 6: three-phase AC-input PFC (Vienna rectifier) ─────────────────────
// Vienna rectifier — a 3-phase, 3-level unidirectional boost PFC. The magnetic is the PER-PHASE boost
// inductor; each of the three legs boosts its phase (line-to-neutral) voltage onto the split ±Vdc/2 DC
// bus. This solver ports MKF Vienna::process_operating_point_for_input_voltage (converter_models/
// Vienna.cpp:556) plus the helpers it calls: compute_phase_peak_voltage (:105), compute_modulation_index
// (:111), compute_line_peak_current (:117), and build_line_cycle_waveform (:282). MKF's diagnostic-only
// members (last*/computed* switch/diode RMS/avg stresses via compute_switch_rms etc.) are OMITTED — they
// shape no winding excitation.
//
// INTERLEAVING (`numberOfChannels`, MKF's phaseCount): each phase leg may split its boost current across
// `numberOfChannels` parallel, interleaved channel inductors. The per-phase current envelope is divided
// across the channels — the per-channel DC/envelope peak scales by 1/numberOfChannels, while each channel
// keeps its own switching ripple (ΔI_pp = V_L·D·Tsw/L is set by the per-channel inductance L, independent
// of the current it carries). numberOfChannels = 1 (DEFAULT) → exactly THREE windings ("Phase A/B/C");
// numberOfChannels = N → 3·N windings ("Phase A ch0", "Phase A ch1", …). THROWS on numberOfChannels < 1.
//
// Parameterization mirrors KH's ViennaDesign (src/Vienna.hpp): `linePhaseVoltageRms` is the per-phase
// line-to-NEUTRAL RMS (KH `inputVoltageRms`), so V_phase_peak = √2·linePhaseVoltageRms — identical to
// MKF's compute_phase_peak_voltage(V_LL) = √2·V_LL/√3 once V_LL = √3·linePhaseVoltageRms. `outputDcVoltage`
// is the FULL bus Vdc (split ±Vdc/2); `outputPower` is the total 3-phase output power (MKF's P = Vout·Iout).
//
// Three shaping/sampling modes, all faithful to MKF's branches (selected by `fullLineCycle` +
// `peakOfLinePlusSectors`):
//   fullLineCycle = true  (DEFAULT): each winding carries the full 50/60 Hz line cycle (MKF
//     build_line_cycle_waveform) — a bipolar full-sine current envelope of amplitude I_pk, shifted ±120°
//     per phase, with the per-angle switching ripple superimposed. complete_excitation runs at the LINE
//     frequency. Every switching cycle is built from exact edge times (ON for D = 1 − |V_phase|/(Vdc/2) at
//     V_phase, OFF at V_phase ∓ Vdc/2), so the voltage is volt-second balanced cycle by cycle and the ripple
//     is the integral of that voltage; >= 8 samples per switching period, rounded up to a power of two
//     (MKF's version held V_on for half of each period and point-sampled 4096 points, aliasing the edges).
//   fullLineCycle = false, peakOfLinePlusSectors = false (MKF peakOfLineOnly default): the switching-period
//     snapshot at peak-of-line — TRIANGULAR current about I_pk (ΔI_pp = V_phase_peak·(1−M)·Tsw/L) +
//     RECTANGULAR ±(V_phase_peak / V_phase_peak−Vdc/2) voltage, at the SWITCHING frequency.
//   fullLineCycle = false, peakOfLinePlusSectors = true (MKF peakOfLinePlusSectors): the peak-of-line
//     snapshot PLUS one switching-period snapshot at each of the SIX DPWM sector-centre line angles
//     (30°+k·60°, k=0..5). Per phase (per channel) this yields 1 + 6 = 7 windings — the ripple/duty at
//     each sector is evaluated from that angle's phase voltage, so the set characterises the inductor
//     across the whole line cycle, not just its peak. Only valid with fullLineCycle = false.
//
// THROWS (mirroring MKF's guards; no fabricated defaults) on: non-positive linePhaseVoltageRms /
// outputDcVoltage / outputPower / switchingFrequency / boostInductance / lineFrequency; efficiency ∉ (0,1];
// powerFactor ∉ (0,1]; over-modulation M = V_phase_peak/(Vdc/2) > 1; numberOfChannels < 1; and
// (fullLineCycle only) Fsw ≤ F_line.
MAS::OperatingPoint analytical_vienna(double linePhaseVoltageRms,
                                      double outputDcVoltage,
                                      double outputPower,
                                      double lineFrequency,
                                      double switchingFrequency,
                                      double boostInductance,
                                      double efficiency = 1.0,
                                      double powerFactor = 1.0,
                                      bool fullLineCycle = true,
                                      int numberOfChannels = 1,
                                      bool peakOfLinePlusSectors = false);

// ── Phase 7: single-phase AC-input PFC (boost front end) ─────────────────────
// Single-phase hysteretic/CCM boost Power-Factor-Correction stage. The magnetic is the boost
// inductor; because the current-loop reference is proportional to the rectified line voltage, the
// inductor current follows a RECTIFIED-SINE (|sin|) line-current envelope with the per-angle boost
// switching ripple superimposed. This solver ports MKF PowerFactorCorrection::process_operating_points
// (converter_models/PowerFactorCorrection.cpp:425), the BOOST topologyVariant branch (bipolar=false,
// buckBoostClass=false), plus the boost-path helpers it delegates to: per_phase_power (:238, = outputPower
// for the single-phase case), calculate_duty_cycle (:218 → the boost ratio D = 1 − Vin/(Vout+Vd), :229),
// and effective_diode_voltage_drop (→ the diodeVoltageDrop param).
//
// PUSHES exactly ONE winding excitation — the boost inductor ("Boost inductor"): a CUSTOM current
// (rectified-sine envelope of amplitude iLinePeak = √2·Pin/Vrms, Pin = outputPower/efficiency, plus the
// triangular switching ripple) and a CUSTOM voltage (ON: +Vin; OFF: Vin−Vout−Vd; volt-second balanced,
// zero mean), completed at the LINE frequency (mirroring MKF's excitation.set_frequency(lineFrequency) +
// calculate_processed_data(..., lineFrequency)) over exactly ONE line period. Unlike MKF's Tsw/4 grid (which
// rounds the duty up to the next quarter of a switching period and leaves the voltage tens of volts off zero
// mean), every switching cycle is built from its exact on/off edge times: the voltage samples are exact
// cell averages (volt-second balanced cycle by cycle), the current is the line envelope plus the ripple
// integrated from that voltage. N = the smallest power of two giving >= 8 samples per switching period
// (16384 for 60 Hz / 65 kHz).
//
// OMITTED (mirroring the KH-family policy): MKF's diagnostic-only per-OP members (lastDutyCyclePeak /
// lastPeakInductorCurrent / lastInductorRipple / lastLineRmsCurrent / lastInputPower / perOp* :474-498)
// shape no winding waveform; the magnetizing-inductance auto-sizing branch (L<=0 → calculate_inductance_*
// :440-452) is omitted since KH always supplies boostInductance (PfcDesign); and the TOTEM_POLE (bipolar),
// SEPIC/Ćuk (buckBoostClass) and INTERLEAVED_BOOST (per-phase split) variants are not ported (KH PfcDesign
// is single-phase boost). There is NO NRMSE cross-check gate — PFC is AC-input + closed-loop and does not
// map to a single settled ngspice vector (as with Vienna) — so validation is STRUCTURAL only.
//
// THROWS (mirroring MKF's own guards — run_checks :175-216, calculate_inductance_ccm :263; no fabricated
// defaults) on: non-positive inputVoltageRms / outputVoltage / outputPower / lineFrequency /
// switchingFrequency / boostInductance; efficiency ∉ (0,1]; and outputVoltage+Vd ≤ √2·inputVoltageRms
// (a boost PFC can only step UP — the boost-family analogue of Vienna's over-modulation guard).
// `bipolar` selects the bridgeless TOTEM_POLE branch (MKF :393-432): the inductor sees a TRUE bipolar
// sine (signed current envelope, signed off-time bus polarity) instead of the bridged |sin| envelope, so
// its excitation carries no rectified DC offset. INTERLEAVED_BOOST reuses this solver per phase with the
// per-phase power (outputPower/N); SEPIC/Ćuk (buck-boost class) remain unported.
//
// CONDUCTION MODE (ABT #2143) — the boost diode blocks reverse current, so the inductor current is never
// negative (the bridged/unipolar cell; the totem-pole's synchronous switches are noted per mode):
//   * CONTINUOUS — average-current control at the fixed switching frequency: each switching cycle's average
//     is the line envelope. A cycle whose CCM ripple fits under the envelope over the whole cycle (ΔI/2 ≤ its
//     lowest envelope value) is the continuous triangle above, unchanged. A cycle whose ripple fits under its
//     average but not under the envelope everywhere (the cycle at a line zero crossing) keeps the continuous
//     triangle around that constant average instead of the moving envelope, so its valley stays ≥ 0. Where
//     the inductance is too small even for that (ΔI/2 > the cycle average: near the line zero crossings, or
//     over the whole line cycle for a small pinned L) the cycle is DISCONTINUOUS: from zero, ON for t_on = √(2·L·Tsw·I_avg·(Vout+Vd−Vin)/(Vin·(Vout+Vd))), the diode
//     conducts for t_on·Vin/(Vout+Vd−Vin) back to zero, then idle — the same cycle average I_avg. The
//     bipolar totem-pole keeps the continuous triangle everywhere (its synchronous switch carries reverse
//     current).
//   * DISCONTINUOUS — the classic DCM boost PFC: fixed switching frequency and ONE on-time over the whole
//     line cycle, so each cycle averages Vin·t_on²·(Vout+Vd)/(2·L·Tsw·(Vout+Vd−Vin)) (not a pure sine). The
//     on-time is the one whose line-cycle average power is Pin. THROWS if some cycle does not return to zero
//     within its switching period (the inductance is too large for discontinuous conduction there).
//   * CRITICAL — boundary (transition-mode) control: ONE on-time t_on = 2·L·I_linePeak/Vpk over the line
//     cycle and the next cycle starts the instant the current reaches zero, so the peak current is twice
//     the line current and the switching frequency varies over the line cycle (1/(t_on·(Vout+Vd)/
//     (Vout+Vd−Vin))); switchingFrequency then only sets the sample density.
enum class PfcConductionMode { CONTINUOUS, DISCONTINUOUS, CRITICAL };

// The PfcConductionMode of a design_pfc mode string ("ccm" | "dcm" | "crm" | "transition"); throws on any
// other.
PfcConductionMode pfc_conduction_mode(const std::string& mode);

// The single on-time of a DISCONTINUOUS (DCM) PFC: the one whose line-cycle average input power is
// outputPower/efficiency at fixed switching frequency (see analytical_pfc). THROWS invalid_argument when that
// on-time does not let the current return to zero within a switching period at the line peak (the inductance
// is too large for DCM), and on non-physical inputs.
double pfc_discontinuous_on_time(double inputVoltageRms,
                                 double outputVoltage,
                                 double outputPower,
                                 double lineFrequency,
                                 double switchingFrequency,
                                 double boostInductance,
                                 double efficiency,
                                 double diodeVoltageDrop,
                                 bool bipolar);

// The largest boost inductance with which that single on-time still lets the current return to zero within a
// switching period at the line peak: pfc_discontinuous_on_time accepts it and refuses anything larger. Falls towards
// both ends of a wide line range (low line: little voltage; high line: little left to reset the inductor with).
double pfc_discontinuous_inductance_limit(double inputVoltageRms,
                                          double outputVoltage,
                                          double outputPower,
                                          double lineFrequency,
                                          double switchingFrequency,
                                          double efficiency,
                                          double diodeVoltageDrop,
                                          bool bipolar);

// The power stage behind the PFC input inductor.
//   * BOOST — boost, bridgeless, semi-bridgeless, totem-pole and every interleaved boost leg: the inductor
//     discharges into the bus at Vin − (Vout + Vd), so Vout must exceed the line peak and D = 1 − |Vin|/(Vout + Vd).
//   * BUCK_BOOST — the SEPIC / Ćuk input inductor L1: the energy-transfer capacitor holds the line voltage, so L1
//     discharges at −(Vout + Vd) whatever the line voltage, Vout may sit below the line peak and
//     D = (Vout + Vd)/(Vout + Vd + |Vin|). Unipolar CONTINUOUS only (design_pfc sizes these variants in CCM
//     only); THROWS otherwise. A cycle at a line zero crossing too short for the ripple is modelled as the
//     from-zero cycle of L1 alone (the SEPIC/Ćuk discontinuous mode, in which L1 + L2 reach zero together, is
//     not modelled).
enum class PfcPowerStage { BOOST, BUCK_BOOST };

MAS::OperatingPoint analytical_pfc(double inputVoltageRms,
                                   double outputVoltage,
                                   double outputPower,
                                   double lineFrequency,
                                   double switchingFrequency,
                                   double boostInductance,
                                   PfcConductionMode mode,
                                   double efficiency = 1.0,
                                   double diodeVoltageDrop = 0.0,
                                   bool bipolar = false,
                                   PfcPowerStage stage = PfcPowerStage::BOOST);

// ── Phase 8: magnetic-COMPONENT operating-point models ───────────────────────
// The final three MKF converter_models that have no KH analytical counterpart. Unlike the switching
// converters above, these three are magnetic COMPONENTS — a current-sense transformer, a differential-
// mode filter choke, and a common-mode filter choke. Their `process_operating_points` compute the per-
// winding excitation(s) of the component from its ELECTRICAL inputs (applied current(s)/voltage(s),
// frequency, turns ratio, DC resistance, inductance, winding/phase count). Every value MKF reads from a
// `Magnetic` or member is here an explicit scalar param; the only Magnetic-derived value any of them uses
// for the excitation — the CMC magnetizing inductance — is passed as `magnetizingInductance`. Nothing
// core-geometry-only (core-loss, B-field, leakage) is ported: those shape no winding excitation. All DSP
// (sampling / harmonics / processed stresses) comes from WaveformProcessor, exactly as the rest of the file.

// Current-sense transformer. Pushes TWO winding excitations: Primary + Secondary. The primary current is
// the sensed line current (shape `primaryCurrentWaveformLabel` ∈ {SINUSOIDAL, UNIPOLAR_RECTANGULAR,
// UNIPOLAR_TRIANGULAR}, peak `maximumPrimaryCurrentPeak`). Ampere-turn balance Ip·Np = Is·Ns with
// `turnsRatio` = Np/Ns gives the secondary current = primary × turnsRatio (for a step-up-turns CT, Np<Ns
// ⇒ turnsRatio<1 ⇒ the secondary is a scaled-DOWN replica of the line current). The secondary develops
// V_sec = Is·(burdenResistor + secondaryDcResistance) + diodeVoltageDrop — the burden and the winding DC
// resistance are both ohms in series with Is (i·R terms), only the rectifier drop is a DC volt offset;
// the primary winding voltage is that reflected back V_pri = V_sec × turnsRatio.
// Ported from MKF converter_models/CurrentTransformer.cpp:42 (process_operating_points(turnsRatio,
// secondaryDcResistance)); MKF's multiply_waveform/sum_waveform/reflect_waveform data ops are inlined and
// the two SignalDescriptors are completed via WP::complete_excitation (same DSP MKF runs inline). Throws
// on an unsupported waveform label (MKF's own guard) and on non-positive peak / frequency / turnsRatio.
MAS::OperatingPoint analytical_current_transformer(MAS::WaveformLabel primaryCurrentWaveformLabel,
                                                   double maximumPrimaryCurrentPeak,
                                                   double frequency,
                                                   double turnsRatio,
                                                   double burdenResistor,
                                                   double secondaryDcResistance = 0.0,
                                                   double dutyCycle = 0.5,
                                                   double diodeVoltageDrop = 0.0);

// DMC/CMC winding configuration → winding (phase) count. Mirrors MKF DifferentialModeChoke's
// get_number_of_windings() (DifferentialModeChoke.h:96) and the phase-angle table.
enum class DmcConfiguration { SINGLE_PHASE, SINGLE_PHASE_BALANCED, THREE_PHASE, THREE_PHASE_WITH_NEUTRAL };

// Differential-mode filter choke. Pushes ONE excitation per winding/line (SINGLE_PHASE ⇒ 1, SINGLE_PHASE_
// BALANCED ⇒ 2, THREE_PHASE ⇒ 3, THREE_PHASE_WITH_NEUTRAL ⇒ 4 — the neutral winding carries `neutralCurrent`
// (rms), as much as a phase when not stated).
// Each winding current is the line-frequency sinusoid of amplitude √2·operatingCurrent (RMS→peak), phase-
// shifted per phase (0 / ±120° for 3-phase), with a triangular switching-frequency ripple of amplitude
// `peakCurrent − √2·operatingCurrent`, or `rippleRatio`·operatingCurrent without a stated peak, superimposed (CUSTOM waveform, one line period). The
// winding voltage is v = L·d(Σ i)/dt (MAS convention: all windings primary-side, i_m = Σ i_k, L =
// `magnetizingInductance`), identical on every winding. The first winding's excitation
// additionally carries the magnetizing current = point-by-point sum of all winding currents (in a DMC every
// winding drives the flux the same way, so MMF ∝ Σ I_k). A `peakCurrent` below the line's own peak
// throws. Ported from MKF converter_models/
// DifferentialModeChoke.cpp:145 (process_operating_points). MKF's ngspice/
// attenuation/propose_design paths and the DesignRequirements are NOT part of the excitation and are omitted.
// Throws on non-positive switchingFrequency / lineFrequency, and (per MKF) when neither peakCurrent nor a
// positive operatingCurrent is available to size the choke.
inline constexpr double kDmcRippleRatio = 0.20;   // ripple amplitude over the line current, when no peak is stated
MAS::OperatingPoint analytical_differential_mode_choke(double magnetizingInductance,
                                                       double operatingCurrent,
                                                       double lineFrequency,
                                                       double switchingFrequency,
                                                       DmcConfiguration configuration = DmcConfiguration::SINGLE_PHASE,
                                                       double peakCurrent = std::numeric_limits<double>::quiet_NaN(),
                                                       double ambientTemperature = 25.0,
                                                       double rippleRatio = kDmcRippleRatio,
                                                       double neutralCurrent = std::numeric_limits<double>::quiet_NaN());

// The TOTAL common-mode current (peak, A) a switch node injects through its parasitic capacitance at
// `frequency`: the frequency-domain CM current at the frequency the choke is excited at, NOT the
// instantaneous edge current C·dV/dt. The switch node is a trapezoid swinging the rectified bus
// V_bus = √2·operatingVoltage (operatingVoltage = mains rms) with edges of rise time t_r = V_bus/(dV/dt);
// its component at `frequency` (taken as the switching fundamental, the worst case: for a switching
// frequency f_sw ≤ f the harmonic envelope gives 4·C·V_bus·f_sw ≤ 4·C·V_bus·f) is
//   V_1 = (2/π)·V_bus·|sinc(π·f·t_r)|,
// and the displacement current it drives through C_par (whose reactance ≫ the choke + LISN path) is
//   I_cm = 2π·f·C_par·V_1.
// C·dV/dt (= 0.5 A for 10 pF × 50 V/ns) lasts only the few-ns edge; driving the choke with it as a
// continuous sinusoid overstated the CM current ~250× (1.95 mA at 230 V / 150 kHz / 10 pF) and put
// ~500 V across each winding of a 500 Ω choke. Throws on non-positive inputs (no fabricated defaults).
double cmc_common_mode_current_peak(double parasiticCapacitancePf, double dvdtVPerNs,
                                    double operatingVoltage, double frequency);

// Common-mode filter choke. Pushes ONE excitation per winding (numberOfWindings ∈ [2,4]; names
// Line/Neutral, Phase A/B/C, +Neutral). The core sees only the COMMON-MODE excitation: every winding gets
// the SAME sinusoidal CM ripple current at `excitationFrequency` (the dominant impedance-spec frequency)
// riding on a DC bias equal to the line `operatingCurrent`, and a CM voltage V = L·ω·I_cm leading the
// current by 90° (ideal inductor). The TOTAL CM current is cmc_common_mode_current_peak(...) of the noise source
// (parasiticCapacitancePf, dvdtVPerNs: without them it throws) and divides equally among the windings. `magnetizingInductance` is the CM inductance (the one Magnetic-
// derived value, taken as a scalar). Ported from MKF converter_models/CommonModeChoke.cpp:327 (the scalar-
// arg process_operating_points(turnsRatios, magnetizingInductance)) + windingNames (:35). The `Magnetic` overload (:428), ngspice paths and DesignRequirements are omitted (not excitation).
// Throws on numberOfWindings ∉ [2,4], and non-positive magnetizingInductance / operatingCurrent /
// operatingVoltage / excitationFrequency (mirroring MKF run_checks — no fabricated defaults).
MAS::OperatingPoint analytical_common_mode_choke(double magnetizingInductance,
                                                 double operatingCurrent,
                                                 double operatingVoltage,
                                                 double excitationFrequency,
                                                 int numberOfWindings = 2,
                                                 double parasiticCapacitancePf = 0.0,
                                                 double dvdtVPerNs = 0.0,
                                                 double ambientTemperature = 25.0);

// The line-frequency (differential-mode) operating point of a common-mode choke (see the .cpp).
MAS::OperatingPoint analytical_common_mode_choke_line(double operatingCurrent, double lineFrequency,
                                                      int numberOfWindings, double ambientTemperature);

} // namespace analytical
} // namespace Kirchhoff
