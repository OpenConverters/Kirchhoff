#include "Psfb.hpp"
#include "NodeCapacitance.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include <cmath>
#include <limits>
#include <algorithm>
#include <vector>
#include <stdexcept>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }

// PSFB control: leg-to-leg phase shift sets the effective duty Deff = phi/180. Commanded D_cmd=0.7
// (phi=126 deg) — same operating point as the MKF reference (gen_psfb sets phase_shift=126).
constexpr double kCommandedDuty = 0.7;
constexpr double kRippleRatio   = 0.3;    // output-inductor current ripple (MKF PSFB default)

// Rectifier diode drop: the full-bridge rectifier conducts through TWO diodes in series, so the design compensates
// the turns ratio for 2*Vd at the rated output current, n = Vin*Deff/(Vo + 2*Vd) (MKF Psfb::compute_turns_ratio,
// FULL_BRIDGE). Vd is the drop of the diode BOUND to the rectifier (req::rectifier_drop, ABT #3480): the bound part's
// fitted SPICE card, or with none bound the ideal seed's DIDEAL card, the same card the deck simulates.

// Per-switch on-fraction. The bridge runs at ~50% duty; a dead time (here via duty < 0.5) keeps the
// ideal switches from shoot-through at the leg crossover (duty=0.5 exactly = a vin->gnd short for the
// 1ns gate-overlap every half-period -> huge current spikes that wreck the input-current average).
// 200ns dead time matches MKF's computedDeadTime. The gates' phase is compensated for the dead time below
// (gatePhaseDeg) so the commanded effective duty is unchanged.
constexpr double kSwitchDuty  = 0.48;   // 200ns dead time at Fs=100kHz (T=10us)
} // namespace

PsfbDesign design_psfb(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "phase-shifted full bridge");
    PsfbDesign d{};
    d.config = cfg::object_of(tasInputs);
    d.isolationVoltage = req::isolation_voltage(tasInputs.at("designRequirements"));
    d.outputVoltage = nominal(dr.at("outputs").at(0).at("voltage"));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency = req::conversion_efficiency(dr);
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty()) {
        const json& op = tasInputs.at("operatingPoints").at(0);
        d.inputVoltage = op.at("inputVoltage").get<double>();
        d.outputPower = op.at("outputs").at(0).at("power").get<double>();
    } else {
        d.inputVoltage = nominal(dr.at("inputVoltage"));
        d.outputPower = nominal(dr.at("outputs").at(0).at("power"));
    }
    const json& iv = dr.at("inputVoltage");
    const double vinMax = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MAXIMUM);
    const double vinMin = PEAS::resolve_dimensional_values(iv, PEAS::DimensionalValues::MINIMUM);
    d.inputVoltageMin = vinMin;
    // Stated efficiency: margin in the turns ratio only. The running duty is solved without it, for the losses that
    // are modelled, so the simulated output is the one asked for (ABT #2762).
    const double etaConv = req::conversion_efficiency(dr);

    d.inputVoltageMax = vinMax;

    const double Vin = d.inputVoltage, Vo = d.outputVoltage, Fs = d.switchingFrequency;
    const double Io = d.outputPower / Vo;
    // One transformer for the whole input range: the stated duty is the one at the LOWEST input voltage, where the
    // converter needs the most; every other voltage runs at the smaller phase shift that gives the same output (below).
    d.switchDuty = cfg::get(d.config, "switchDutyFraction", kSwitchDuty);
    const double deadDuty = 1.0 - 2.0 * d.switchDuty;                          // the dead time, ratio of the half period
    const double largestDuty = cfg::get(d.config, "maximumPhaseShift", 1.0);   // ratio of the half period
    const double Dcmd = std::min(cfg::get(d.config, "commandedDuty", kCommandedDuty), largestDuty - deadDuty);
    if (!(deadDuty >= 0.0 && Dcmd > 0.0))
        throw std::invalid_argument("design_psfb: a switch on-fraction of " + std::to_string(d.switchDuty) + " leaves no phase "
                                    "shift to command below the maximum of " + std::to_string(largestDuty) + " of the half period");
    const double vSizing = vinMin;
    // MAS maximumPhaseShift (ratio of the half period): the commanded phase shift must not exceed it.
    if (cfg::has(d.config, "maximumPhaseShift") && cfg::get(d.config, "commandedDuty", kCommandedDuty) > largestDuty)
        throw std::invalid_argument("design_psfb: the commanded phase shift (duty " +
                                    std::to_string(cfg::get(d.config, "commandedDuty", kCommandedDuty)) +
                                    ") exceeds maximumPhaseShift " +
                                    std::to_string(cfg::get(d.config, "maximumPhaseShift", 1.0)));
    // Rectifier variant (FB default — MKF's CT deck is a fake CT; Kirchhoff's CT uses two REAL secondary
    // half-windings so it delivers full Vout). Selected from the config override; no schema change.
    d.rectifierType = parse_rectifier_type(cfg::get_str(d.config, "rectifierType", "fullBridge"),
                                           RectifierType::FullBridge);
    if (d.rectifierType == RectifierType::VoltageDoubler)
        throw std::runtime_error("Kirchhoff PSFB: voltageDoubler rectifier not supported "
                                 "(PSFB variants: fullBridge, centerTapped, currentDoubler)");
    // Diodes in the conduction path set the turns-ratio drop compensation: FB stacks two (Vo+2Vd); the
    // center-tapped and current-doubler secondaries conduct through one at a time (Vo+Vd).
    const double Vdtot = rectifier_path_diodes(d.rectifierType) * req::rectifier_drop(d.config, Io);

    // Series (resonant + leakage) inductor Lr: the largest the allowed duty loss leaves room for at rated load, so the
    // legs keep as much energy for zero-voltage switching as it can buy (ABT #4227).
    double nSeed = etaConv * vSizing * Dcmd / (Vo + Vdtot);
    double Lr = cfg::commutation_duty_loss(d.config) * nSeed * vSizing / (4.0 * Io * Fs);
    // della-Pollock / MKF AdvancedPsfb: a pinned Lr (desiredSeriesInductance in designRequirements,
    // or config["seriesInductance"]) fixes the commutation inductor and the duty-loss iteration
    // below sizes the turns ratio around THAT value (ABT #100 P3).
    std::optional<double> pinnedLr = req::provided_series_inductance(dr);
    if (!pinnedLr && cfg::has(d.config, "seriesInductance"))
        pinnedLr = cfg::get(d.config, "seriesInductance", 0.0);
    if (pinnedLr) {
        if (!(*pinnedLr > 0.0))
            throw std::invalid_argument("design_psfb: pinned seriesInductance must be > 0, got " +
                                        std::to_string(*pinnedLr));
        Lr = *pinnedLr;
    }
    d.seriesInductance = Lr;

    // Turns ratio with the duty Lr takes to reverse the current: Dcmd = Deff + 4*Lr*Io*Fs/(n*V) (Sabate 1990) and
    // n = eta*V*Deff/(Vo + Vd), solved for n (the larger root, the one that tends to nSeed without Lr).
    const double lostDuty = 4.0 * Lr * Io * Fs / (nSeed * vSizing);
    if (lostDuty > 0.25 * Dcmd && !req::provided_turns_ratio(dr, 0))
        throw std::invalid_argument("design_psfb: a series inductance of " + std::to_string(Lr * 1e6) + " uH takes too much of "
                                    "the phase shift to reverse the current: the output cannot be reached at the lowest input "
                                    "voltage with any turns ratio");
    double n = 0.5 * nSeed * (1.0 + std::sqrt(std::max(0.0, 1.0 - 4.0 * lostDuty / Dcmd)));
    // CURRENT_DOUBLER delivers ~half the winding-reflected voltage (the two inductors each conduct half
    // the period), so the turns ratio must be halved to hit the same Vo. cdOutputFactor (~0.5) is
    // documented + config-overridable (rectifier conduction nudges the realized factor slightly).
    if (d.rectifierType == RectifierType::CurrentDoubler)
        n *= cfg::get(d.config, "cdOutputFactor", 0.5);
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    // Two decimals; downwards where rounding up would ask for more than the largest phase shift.
    double rounded = std::round(n * 100.0) / 100.0;
    if (rounded * Dcmd > n * (largestDuty - deadDuty)) rounded = std::floor(n * 100.0) / 100.0;
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(rounded);
    // The phase shift that delivers Vo through that transformer at an input voltage: the effective duty the ratio needs,
    // plus the share of the period Lr takes to reverse the current.
    const double nWinding = d.rectifierType == RectifierType::CurrentDoubler
        ? d.turnsRatio / cfg::get(d.config, "cdOutputFactor", 0.5) : d.turnsRatio;
    auto effectiveDutyAt = [&](double v) { return nWinding * (Vo + Vdtot) / v; };
    auto commandedDutyAt = [&](double v) { return effectiveDutyAt(v) + 4.0 * Lr * Io * Fs / (nWinding * v); };
    // The pulse ends when the lagging leg's switch turns off, a dead time before the opposite one turns on. It starts as early
    // while the current still runs through the leading leg's body diodes; once that has fallen to zero (half the reversal),
    // the pulse waits for the switch. The gates' phase shift makes up for the rest of the dead time.
    auto lateStartAt = [&](double v) { return deadDuty - std::min(deadDuty, 2.0 * Lr * Io * Fs / (nWinding * v)); };
    if (commandedDutyAt(vSizing) + lateStartAt(vSizing) > largestDuty * (1.0 + 1e-9))   // 1e-9: floating-point rounding only
        throw std::invalid_argument("design_psfb: with a turns ratio of " + std::to_string(d.turnsRatio) + " the output of " +
                                    std::to_string(Vo) + " V needs a phase shift of " + std::to_string(commandedDutyAt(vSizing) + lateStartAt(vSizing)) +
                                    " of the half period at the lowest input voltage, above the maximum of " +
                                    std::to_string(largestDuty) + ". Lower the turns ratio or raise the minimum input voltage.");
    const double Deff = effectiveDutyAt(Vin);
    d.effectiveDuty = Deff;
    d.commandedDuty = commandedDutyAt(Vin);
    const double lowestDeff = effectiveDutyAt(vinMax);   // the output ripple is largest there
    // Output inductor: Lo = Vo*(1 - Deff)/(2*Fs * ripple * Io). The full-bridge secondary delivers TWO
    // power pulses per switching period, so the output filter sees ripple at 2*Fs — sizing at Fs oversized
    // Lo by 2x for the target ripple ratio.
    // A CURRENT_DOUBLER has two inductors, each with Io/2 and fed ONCE per period: it falls for (1 - Deff/2)/Fs, and the
    // ripple ratio is of its own current (as HardSwitchedBridge).
    const bool currentDoubler = d.rectifierType == RectifierType::CurrentDoubler;
    const double inductorCurrent = currentDoubler ? 0.5 * Io : Io;
    const double inductorFallTime = currentDoubler ? (1.0 - 0.5 * lowestDeff) / Fs : (1.0 - lowestDeff) / (2.0 * Fs);
    d.outputInductance = Vo * inductorFallTime / (cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * inductorCurrent);
    // MAS outputInductance (0 = let the design size it): an explicit output filter inductance is used as given.
    if (cfg::has(d.config, "outputInductance") && cfg::get(d.config, "outputInductance", 0.0) != 0.0) {
        d.outputInductance = cfg::get(d.config, "outputInductance", 0.0);
        if (!(d.outputInductance > 0)) throw std::invalid_argument("design_psfb: outputInductance must be > 0 H");
    }

    // Magnetizing inductance: Im_peak target = 10% of reflected load current; Lm = Vin*Deff/(4*Fs*Im).
    double ImTarget = 0.1 * inductorCurrent / d.turnsRatio;   // the winding carries one inductor's current
    double Lm = (ImTarget > 0) ? Vin * Deff / (4.0 * Fs * ImTarget) : 20.0 * Lr;
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        std::max(Lm, 20.0 * Lr));

    // Lagging-leg phase shift = 180*Deff_cmd (textbook PSFB phase-shift modulation: Deff = phi/180).
    d.phaseDeg = 180.0 * d.commandedDuty;
    d.gatePhaseDeg = d.phaseDeg + 180.0 * lateStartAt(Vin);
    d.loadResistance = Vo * Vo / d.outputPower;
    // Output capacitor: the inductor ripple at Vin_max, two pulses per period (a current doubler's two inductors overlap
    // into the same two pulses, twice as large). Pinned (config.outputCapacitance): as given.
    const double dIo = (d.rectifierType == RectifierType::CurrentDoubler ? 2.0 : 1.0) * (Vo + Vdtot) * (1.0 - lowestDeff) /
                       (2.0 * Fs * d.outputInductance);
    d.outputCapacitorCurrent = inductor_fed(dIo);
    d.outputCapacitance = cfg::pinned_part(d.config, "outputCapacitance", "Phase-shifted full bridge")
        .value_or(cfg::capacitance_for_ripple_current(d.config, dIo, 2.0 * Fs, Vo));
    return d;
}

json build_psfb_tas(const PsfbDesign& d) {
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
    auto diode  = [&]() { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = req::body_diode(d.inputVoltage, d.outputPower / d.inputVoltage); return j; };

    const double N = d.turnsRatio, Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency, Tsw = 1.0 / fsw;
    const double Vo = d.outputVoltage, Io = d.outputPower / Vo;
    const double Vin = d.inputVoltage, Deff = d.effectiveDuty;

    // --- stresses ---
    // Output inductor (CCM): avg=Io, ripple from the Lo sizing volt-seconds at the 2*fsw output rate.
    // Each inductor of a CURRENT_DOUBLER: avg = Io/2, fed once per period.
    const bool currentDoubler = d.rectifierType == RectifierType::CurrentDoubler;
    const double IloAvg = currentDoubler ? 0.5 * Io : Io;
    const double dILo = currentDoubler ? Vo * (1.0 - 0.5 * Deff) / (d.outputInductance * fsw)
                                       : Vo * (1.0 - Deff) / (d.outputInductance * 2.0 * fsw);   // pk-pk (= ripple sizing)
    const double inductorFrequency = currentDoubler ? fsw : 2.0 * fsw;   // how often its ripple repeats
    const double IloPk  = IloAvg + dILo / 2.0;
    const double IloRms = std::sqrt(IloAvg * IloAvg + dILo * dILo / 12.0);
    const double vLoPk = std::max(std::abs(Vin / N - Vo), Vo), vLoPkPk = Vin / N;
    // CURRENT_DOUBLER: Vs - Vo while the inductor is fed (Deff/2 of the period), -Vo for the rest.
    const double vLoRms = currentDoubler
        ? std::sqrt(0.5 * Deff * std::pow(Vin / N - Vo, 2) + (1.0 - 0.5 * Deff) * Vo * Vo) : Vo;

    // Transformer: PRIMARY carries the reflected output current (Io/N) during the power-transfer phase
    // plus the magnetizing current; SECONDARY carries Io. Magnetizing ramp Im_pp from Vin*Deff over the
    // active half (the same volt-seconds that sized Lm). Primary sees +-Vin (full bridge); secondary
    // +-Vin/N. Two-level rectangular -> vRms = sqrt(Deff)*Von (effective on-fraction per polarity).
    const double dILm = Vin * Deff * Tsw / (2.0 * Lm);   // magnetizing pk-pk
    const double IpriCtr = IloAvg / N;   // the winding carries one inductor's current at a time
    const double IpriPk  = IpriCtr + dILm / 2.0;
    const double IpriRms = std::sqrt(Deff) * std::sqrt(IpriCtr * IpriCtr + dILm * dILm / 12.0);
    const double Vs = Vin / N;
    const double vSecPk = Vs;

    // --- semiconductor ratings (sourceable requirements) ---
    // Primary full-bridge switches QA..QD: each blocks the full bus (Vin_max) when off; they carry the
    // primary current (reflected load + magnetizing), peak = IpriPk, rms = IpriRms. Anti-parallel DA..DD
    // are the FETs' body diodes (left requirement-less).
    const double ratedVds = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IpriRms * IpriRms);
    json mosfetReq; mosfetReq["semiconductor"]["mosfet"] = json::object();
    mosfetReq["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpriPk, maxRdsOn);
    // Secondary rectifier diodes: FULL_BRIDGE / CURRENT_DOUBLER off diodes block ONE winding voltage
    // (peak Vs); CENTER_TAPPED blocks 2·Vs (both half-windings in series) and VOLTAGE_DOUBLER blocks
    // 2·Vs (winding + the stacked reservoir cap). Each carries the output current while conducting.
    // REAL rectifiers -> req::diode.
    const double vrStress = (d.rectifierType == RectifierType::CenterTapped ||
                             d.rectifierType == RectifierType::VoltageDoubler) ? 2.0 * vSecPk : vSecPk;
    const double ratedVr  = vrStress / cfg::v_derate_diode(d.config);
    json diodeReq; diodeReq["semiconductor"]["diode"] = json::object();
    diodeReq["inputs"]["designRequirements"] = req::diode(ratedVr, Io / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, Io));

    // Transformer windings: FULL_BRIDGE has ONE full secondary (turnsRatios=[N]); CENTER_TAPPED and
    // CURRENT_DOUBLER have TWO secondary half-windings (turnsRatios=[N,N]). primary + wpo secondaries.
    const int wpo = rectifier_windings_per_output(d.rectifierType);
    std::vector<std::string> isoSides{"primary"};
    std::vector<double> turnsRatios;
    for (int w = 0; w < wpo; ++w) { isoSides.push_back("secondary"); turnsRatios.push_back(N); }

    // Transformer excitations from the SINGLE FHA source — the SPICE-validated analytical PSFB solver.
    // FULL_BRIDGE (default) emits Primary + ONE bipolar secondary (2 windings); CENTER_TAPPED emits
    // Primary + two half-windings (3 windings); both line up with the wpo-built winding structure.
    // CURRENT_DOUBLER: Primary + ONE bipolar secondary, centred at Io/2 (the winding feeds one of the two output
    // inductors at a time). The switch/diode ratings stay inline.
    namespace AN = Kirchhoff::analytical;
    const AN::SrcRectifier rect = currentDoubler ? AN::SrcRectifier::CURRENT_DOUBLER
        : d.rectifierType == RectifierType::CenterTapped ? AN::SrcRectifier::CENTER_TAPPED : AN::SrcRectifier::FULL_BRIDGE;
    // REAL series-RC EMI/ring snubber across the transformer primary (a genuine board part, sourced +
    // rendered — distinct from the numerical Csn* node caps). The primary square-wave node rings at each
    // leg commutation against the leakage/Lr and switch Coss; a damper across the winding tames that ring.
    // Sized from the ENERGY BUDGET (cfg::snubber_cap = eps·P/(Vin²·fsw)) + critical damping of Lr (cfg::critical_snubber_res), so it stores «
    // throughput and does not detune the phase-shift power transfer. REAL refdes (Crc_pri/Rrc_pri, role
    // "snubber") -> NOT matched by the numerical-aid strip (Csn*/Rsn*/Csw*).
    // At the input range's highest bus voltage: the smallest cap, so the budget holds at every input voltage
    // (ABT #2160); a spec without a range (Vin_max = the operating Vin) is unchanged.
    const double rcSnubC = cfg::snubber_cap(d.config, d.outputPower, d.inputVoltageMax, fsw);
    const double rcSnubR = cfg::critical_snubber_res(d.config, d.seriesInductance, rcSnubC);
    const double rcSnubPeak = d.inputVoltageMax * (1.0 + cfg::snubber_overshoot(rcSnubR, d.seriesInductance, rcSnubC));
    const auto rcSnub = req::snubber(rcSnubC, rcSnubR, rcSnubPeak, fsw, cfg::v_derate_capacitor(d.config));

    // A bridge midpoint has both switches of its leg on it; a rectifier node one diode, or a full bridge's (and a voltage
    // doubler's) two.
    const bool twoDiodes = d.rectifierType == RectifierType::FullBridge || d.rectifierType == RectifierType::VoltageDoubler;
    const double midpointCap = node::capacitance(d.config, 2.0 * node::switch_charge(ratedVds, maxRdsOn), d.inputVoltageMax);
    const double rectifierCap = node::capacitance(d.config, (twoDiodes ? 2.0 : 1.0) *
        node::rectifier_charge(ratedVr, Io / cfg::i_derate_diode(d.config), vrStress), vrStress);
    // As the winding sees them while its voltage falls: one end of a winding moves, both ends of a centre-tapped one.
    const AN::BridgeCapacitances capacitances{midpointCap,
        (d.rectifierType == RectifierType::CenterTapped ? 2.0 : 1.0) * rectifierCap / (N * N), cfg::get_bool(d.config, "useLeakageInductance", false) ? 0.0 : rcSnubC, rcSnubR};
    const MAS::OperatingPoint aopT1 = AN::analytical_psfb(Vin, {Vo}, {Io}, {N}, fsw, Lm, d.seriesInductance,
                                                          d.outputInductance, d.phaseDeg,
                                                          req::analytical_rectifier_drop(d.config), rect, capacitances,
                                                          req::simulated_on_resistance(maxRdsOn));
    const std::vector<json> xwindings = AN::excitations_processed(aopT1, "T1");
    // Series resonant/leakage inductor Lr: in series with the primary, so it carries that same current.
    json lr; lr["magnetic"] = json::object();
    lr["inputs"] = req::magnetic_inputs(d.seriesInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0,
        AN::excitations_processed(AN::analytical_series_inductor(aopT1, d.seriesInductance), "Lr"));
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, turnsRatios, isoSides, std::nullopt, 25.0, xwindings,
        /*turnsRatioIsCeiling=*/{}, /*lmIsMinimum (PSFB transformer: maximise Lm ungapped -> K~0.999,
          low leakage; PSFB has a SEPARATE series Lr for ZVS so it does NOT tie Lm to Lr like DAB. abt #56)=*/true);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    // MAS useLeakageInductance: the series (ZVS) inductance is realised as T1's leakage — each secondary pair
    // then carries Lr (primary-referred) and the discrete Lr is folded out of the stage below.
    const bool leakageIsSeriesInductor = cfg::get_bool(d.config, "useLeakageInductance", false);
    if (leakageIsSeriesInductor)
        req::set_leakage_requirement(xfmr["inputs"], std::vector<double>(turnsRatios.size(), d.seriesInductance), "nominal");

    // Output inductor Lo (single-winding magnetic, DC-biased at Io).
    json lout; lout["magnetic"] = json::object();
    lout["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("triangular", inductorFrequency, IloPk, IloRms, IloAvg, dILo, std::nullopt,
                                    vLoPk, vLoRms, 0.0, vLoPkPk)});

    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.outputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Snubber caps at the bridge midpoints (midA/midC) AND the secondary rectifier nodes (sec_a/sec_b).
    // During the leg dead time both switches of a leg are off and the midpoint floats; during the
    // rectifier off-state the secondary winding ends float (all four ideal diodes reverse-biased). Both
    // are nodes with no DC path, so ngspice fails (timestep too small) without a finite-dV/dt path. The
    // anti-parallel body diodes clamp the midpoints to [0, Vin]; the small node-to-gnd snubber caps tame
    // the dV/dt at every switching/commutation instant. They stand for the switches' and diodes' own capacitance.
    auto snub = [&](double capacitance, double peakVoltage) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = capacitance;
        c["inputs"]["designRequirements"]["ratedVoltage"] = peakVoltage / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c);   // dV/dt convergence aid — tagged for the real-fidelity strip (ABT #96)
        return c; };

    // CURRENT_DOUBLER second output inductor + loop-breaker (CD uses Lout as Lo1 plus a second Lo2).
    auto outInductor2 = [&]() { json m; m["magnetic"] = json::object();
        m["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, IloPk, IloRms, IloAvg, dILo, std::nullopt,
                                    vLoPk, vLoRms, 0.0, vLoPkPk)});
        return m; };
    auto loopBreakR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::loop_breaker_res(d.config, d.loadResistance);
        dr["powerRating"] = 0.25; return c; };   // no RAS role fits a loop breaker; role is optional (ABT #1674)
    // FUNCTIONAL bleed resistor for the full-bridge secondary. When all four ideal rectifier diodes are
    // reverse-biased, sec_a/sec_b hang on their snubber caps alone — a node with no DC path, so the IDEAL
    // ngspice deck goes singular ("timestep too small; trouble with sec_b"). A high-value bleed to gnd gives
    // each end a DC reference. Deck-local (a resistor in the brick), NOT a global `.options rshunt`: the
    // latter persists across in-process runs and would corrupt the next deck's sim. Sized by the bias-loss
    // rule (<= biasLossFrac of rated P at V_block=Vout) so the bleed is negligible; role="bleed" keeps the
    // snubber-strip from removing it. (center-tapped / current-doubler secondaries already have a DC path
    // through the winding / output inductors, so they don't need it.)
    const double secBleedRes = cfg::bias_res(d.config, d.outputVoltage, d.outputPower);
    auto secBleedR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = secBleedRes;
        dr["powerRating"] = d.outputVoltage * d.outputVoltage / secBleedRes;  // bleed: P = V^2/R
        dr["role"] = "bleed"; return c; };

    json cell; cell["name"] = "psfb-cell";
    cell["ports"] = json::array({port("vin"), port("gnd"), port("sgnd"), port("vout"),
                                 port("gateA"), port("gateB"), port("gateC"), port("gateD")});

    // Primary full bridge + Lr + transformer primary — identical for every rectifier variant.
    std::vector<json> comps{
        comp("QA", mosfetReq), comp("QB", mosfetReq), comp("QC", mosfetReq), comp("QD", mosfetReq),
        comp("DA", diode()),  comp("DB", diode()),  comp("DC", diode()),  comp("DD", diode()),
        comp("Lr", lr), comp("T1", xfmr)};
    std::vector<json> conns{
        conn("vin_net",  {pin("QA", "drain"), pin("QC", "drain"),
                          pin("DA", "cathode"), pin("DC", "cathode"), prt("vin")}),
        conn("midA_net", {pin("QA", "source"), pin("QB", "drain"),
                          pin("DA", "anode"), pin("DB", "cathode"),
                          pin("Lr", "primary_start"), pin("CsnA", "1")}),
        conn("midC_net", {pin("QC", "source"), pin("QD", "drain"),
                          pin("DC", "anode"), pin("DD", "cathode"),
                          pin("T1", "primary_end"), pin("CsnC", "1")}),
        conn("pri_x",    {pin("Lr", "primary_end"), pin("T1", "primary_start")})};
    if (leakageIsSeriesInductor) req::fold_series_inductor(comps, conns, "Lr");
    else req::add_primary_snubber(comps, conns, rcSnub, "pri_x", "midC_net");
    // gnd_net base: low-side switch sources + body-diode anodes + bridge-midpoint snubber returns. Each
    // rectifier variant appends its own secondary returns before the net is emitted.
    std::vector<json> gndEps{pin("QB", "source"), pin("QD", "source"),
                             pin("DB", "anode"), pin("DD", "anode"),
                             pin("CsnA", "2"), pin("CsnC", "2")};
    // Primary return and secondary return are DIFFERENT nodes (ABT #778). Every rectifier branch
    // below used to append its secondary endpoints to gnd_net, which put both sides of T1 on one
    // net — so the isolation the drawing shows (and rule D enforces) was absent from the netlist.
    std::vector<json> sgndEps;

    switch (d.rectifierType) {
    case RectifierType::FullBridge: {
        // One secondary -> 4-diode bridge -> output inductor. (Original validated topology.)
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq), comp("Dr3", diodeReq),
            comp("Dr4", diodeReq), comp("Lout", lout), comp("CsnA", snub(midpointCap, d.inputVoltageMax)), comp("CsnC", snub(midpointCap, d.inputVoltageMax)),
            comp("CsnSA", snub(rectifierCap, vrStress)), comp("CsnSB", snub(rectifierCap, vrStress)), comp("Rbsa", secBleedR()), comp("Rbsb", secBleedR())});
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_start"), pin("Dr1", "anode"),
                                       pin("Dr3", "cathode"), pin("CsnSA", "1"), pin("Rbsa", "1")}));
        conns.push_back(conn("sec_b", {pin("T1", "secondary1_end"), pin("Dr2", "anode"),
                                       pin("Dr4", "cathode"), pin("CsnSB", "1"), pin("Rbsb", "1")}));
        conns.push_back(conn("out_rect", {pin("Dr1", "cathode"), pin("Dr2", "cathode"),
                                          pin("Lout", "primary_start")}));
        conns.push_back(conn("vout_net", {pin("Lout", "primary_end"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("Dr3", "anode"), pin("Dr4", "anode"),
                                     pin("CsnSA", "2"), pin("CsnSB", "2"),
                                     pin("Rbsa", "2"), pin("Rbsb", "2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::CenterTapped: {
        // Two REAL secondary half-windings -> 2 diodes -> output inductor; secondary CT = gnd. (A proper
        // center tap — not MKF's fake one — so it delivers full Vout.)
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq),
            comp("Lout", lout), comp("CsnA", snub(midpointCap, d.inputVoltageMax)), comp("CsnC", snub(midpointCap, d.inputVoltageMax)),
            comp("CsnSA", snub(rectifierCap, vrStress)), comp("CsnSB", snub(rectifierCap, vrStress))});
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_start"), pin("Dr1", "anode"), pin("CsnSA", "1")}));
        conns.push_back(conn("sec_b", {pin("T1", "secondary2_end"),   pin("Dr2", "anode"), pin("CsnSB", "1")}));
        conns.push_back(conn("out_rect", {pin("Dr1", "cathode"), pin("Dr2", "cathode"),
                                          pin("Lout", "primary_start")}));
        conns.push_back(conn("vout_net", {pin("Lout", "primary_end"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("T1", "secondary1_end"), pin("T1", "secondary2_start"),
                                     pin("CsnSA", "2"), pin("CsnSB", "2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::CurrentDoubler: {
        // ONE secondary winding (its two ends = node_a/node_b) -> 2 catch diodes (cathode at each end,
        // anode at gnd) + 2 output inductors Lout(=Lo1) and Lo2. Each carries Io/2; a tiny loop-breaker R
        // between Lo2 and vout breaks the winding+Lo1+Lo2 all-inductor loop. (wpo=1, like the LLC CD.)
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq),
            comp("Lout", lout), comp("Lo2", outInductor2()), comp("Rlb", loopBreakR()),
            comp("CsnA", snub(midpointCap, d.inputVoltageMax)), comp("CsnC", snub(midpointCap, d.inputVoltageMax)), comp("CsnSA", snub(rectifierCap, vrStress)), comp("CsnSB", snub(rectifierCap, vrStress))});
        conns.push_back(conn("node_a", {pin("T1", "secondary1_start"), pin("Dr1", "cathode"),
                                        pin("Lout", "primary_start"), pin("CsnSA", "1")}));
        conns.push_back(conn("node_b", {pin("T1", "secondary1_end"), pin("Dr2", "cathode"),
                                        pin("Lo2", "primary_start"), pin("CsnSB", "1")}));
        conns.push_back(conn("lo2_out", {pin("Lo2", "primary_end"), pin("Rlb", "1")}));
        conns.push_back(conn("vout_net", {pin("Lout", "primary_end"), pin("Rlb", "2"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("Dr1", "anode"), pin("Dr2", "anode"),
                                     pin("CsnSA", "2"), pin("CsnSB", "2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::VoltageDoubler:
        throw std::runtime_error("Kirchhoff PSFB: voltageDoubler rectifier not supported");
    }
    conns.push_back(conn("gateA_net", {pin("QA", "gate"), prt("gateA")}));
    conns.push_back(conn("gateB_net", {pin("QB", "gate"), prt("gateB")}));
    conns.push_back(conn("gateC_net", {pin("QC", "gate"), prt("gateC")}));
    conns.push_back(conn("gateD_net", {pin("QD", "gate"), prt("gateD")}));
    cell["components"] = comps;
    cell["connections"] = conns;

    json filt; filt["name"] = "output-filter";
    filt["ports"] = json::array({port("in"), port("rtn")});
    filt["components"] = json::array({comp("Cout", capd)});
    filt["connections"] = json::array({
        conn("out", {pin("Cout", "1"), prt("in")}),
        conn("ret", {pin("Cout", "2"), prt("rtn")})});

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "dc";
    dreq["inputVoltage"] = {{"minimum", d.inputVoltageMin}, {"nominal", d.inputVoltage}, {"maximum", d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"] = "out"; o["voltage"]["nominal"] = d.outputVoltage; o["regulation"] = "voltage";
      dreq["outputs"] = json::array({o}); }
    { json op; op["name"] = "full_load"; op["inputVoltage"] = d.inputVoltage; op["ambientTemperature"] = 25.0;
      json o; o["name"] = "out"; o["power"] = d.outputPower; op["outputs"] = json::array({o});
      tas["inputs"]["operatingPoints"] = json::array({op}); }

    tas["topology"]["stages"] = json::array({
        req::control_stage("pwmController"),
        pstage("psfbCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("psfbCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("psfbCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("psfbCell", "sgnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("psfbCell", "vout"), sp("filter", "in")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Four PWM drives: leading leg QA(0 deg)/QB(180 deg), lagging leg QC(phi)/QD(180+phi). The
    // leg-to-leg phase phi sets the effective duty (power transfer); both legs run at ~50% duty.
    auto stim = [&](const char* sw, double phaseDeg) {
        json st; st["stage"] = "psfbCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        // conducts switchDuty from phaseDeg; the rest of its half period is the leg's dead time (DriveTiming.hpp)
        drive_timing::set_pwm_timing(st["waveform"], d.switchDuty, phaseDeg, 0.5 - d.switchDuty, d.switchingFrequency);
        return st; };
    tas["simulation"]["stimulus"] = json::array({
        stim("QA", 0.0), stim("QB", 180.0),
        stim("QC", d.gatePhaseDeg), stim("QD", 180.0 + d.gatePhaseDeg)});
    // Start AT the operating point: the rail at its voltage and every winding at the current it carries when QA turns on.
    // From 0 V the deck spent its whole simulated window in start-up, and from 0 A the first half period leaves the
    // transformer a direct current. Nothing in the ideal loop removes it, so a current doubler's two inductors then
    // shared the load unequally for the whole run (47.3 A and 39.6 A of 87 A; 43.5 A and 43.1 A from these currents).
    { json ics = json::array();
      json rail; rail["node"] = "Vout"; rail["voltage"] = d.outputVoltage; ics.push_back(rail);
      auto start = [&](const char* component, int winding, double current) {
          json ic; ic["stage"] = "psfbCell"; ic["component"] = component; ic["winding"] = winding; ic["current"] = current;
          ics.push_back(ic); };
      // The record counts a secondary's current out of its dot, the deck into it.
      for (size_t w = 0; w < xwindings.size(); ++w) {
          const double atStart = xwindings[w].at("current").at("waveform").at("data").at(0).get<double>();
          start("T1", static_cast<int>(w), w == 0 ? atStart : -atStart);
          if (w == 0 && !leakageIsSeriesInductor) start("Lr", 0, atStart);
      }
      // An output inductor rises while its half bridge voltage reaches it (Deff of a half period) and falls for the rest.
      // At t = 0 the current still commutates: the first one is about to reach its lowest value, a doubler's second one
      // has been falling since its own pulse ended.
      const bool doubler = d.rectifierType == RectifierType::CurrentDoubler;
      const double half = 0.5 / d.switchingFrequency, slope = d.outputVoltage / d.outputInductance;
      const double ripple = slope * ((doubler ? 2.0 : 1.0) - Deff) * half, mean = Io / (doubler ? 2.0 : 1.0);
      start("Lout", 0, mean - 0.5 * ripple + slope * (d.commandedDuty - Deff) * half);
      if (doubler) start("Lo2", 0, mean + 0.5 * ripple - slope * (1.0 - d.commandedDuty) * half);
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::PHASE_SHIFTED_FULL_BRIDGE_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
