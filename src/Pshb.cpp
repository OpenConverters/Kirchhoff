#include "Pshb.hpp"
#include "NodeCapacitance.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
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
constexpr double kCommandedDuty = 0.7;   // sizes n at MKF's operating point (phi=126)
constexpr double kRippleRatio   = 0.3;
constexpr double kDeadFrac      = 0.01;
} // namespace

PshbDesign design_pshb(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "phase-shifted half bridge");
    PshbDesign d{};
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

    const double Vo = d.outputVoltage, Fs = d.switchingFrequency, Io = d.outputPower / Vo;
    const double Vhb = 0.5 * d.inputVoltage;     // split-cap half bus
    // One transformer for the whole input range: the stated duty is the one at the LOWEST input voltage, where the
    // converter needs the most; every other voltage runs at the smaller phase shift that gives the same output (below).
    const double Dcmd = cfg::get(d.config, "commandedDuty", kCommandedDuty);
    const double largestDuty = cfg::get(d.config, "maximumPhaseShift", 1.0);   // ratio of the half period
    const double vSizing = 0.5 * vinMin;
    // MAS maximumPhaseShift (ratio of the half period): the commanded phase shift must not exceed it.
    if (cfg::has(d.config, "maximumPhaseShift") && Dcmd > cfg::get(d.config, "maximumPhaseShift", 1.0))
        throw std::invalid_argument("design_pshb: the commanded phase shift (duty " + std::to_string(Dcmd) +
                                    ") exceeds maximumPhaseShift " +
                                    std::to_string(cfg::get(d.config, "maximumPhaseShift", 1.0)));
    // Rectifier variant (FB default). Selected from the config override; no schema change.
    d.rectifierType = parse_rectifier_type(cfg::get_str(d.config, "rectifierType", "fullBridge"),
                                           RectifierType::FullBridge);
    if (d.rectifierType == RectifierType::VoltageDoubler)
        throw std::runtime_error("Kirchhoff PSHB: voltageDoubler rectifier not supported "
                                 "(PSHB variants: fullBridge, centerTapped, currentDoubler)");
    const double Vdtot = rectifier_path_diodes(d.rectifierType) * req::rectifier_drop(d.config, Io);

    double nSeed = etaConv * vSizing * Dcmd / (Vo + Vdtot);
    // The largest series inductance the allowed duty loss leaves room for (as the PSFB, ABT #4227).
    double Lr = cfg::commutation_duty_loss(d.config) * nSeed * vSizing / (4.0 * Io * Fs);
    // Pinned Lr (desiredSeriesInductance / config["seriesInductance"]) overrides the duty-loss-capped
    // default; the turns-ratio iteration sizes around the pinned value (ABT #100 P3, mirrors PSFB/DAB).
    std::optional<double> pinnedLr = req::provided_series_inductance(dr);
    if (!pinnedLr && cfg::has(d.config, "seriesInductance"))
        pinnedLr = cfg::get(d.config, "seriesInductance", 0.0);
    if (pinnedLr) {
        if (!(*pinnedLr > 0.0))
            throw std::invalid_argument("design_pshb: pinned seriesInductance must be > 0, got " +
                                        std::to_string(*pinnedLr));
        Lr = *pinnedLr;
    }
    d.seriesInductance = Lr;

    // Turns ratio with the duty Lr takes to reverse the current, 4*Lr*Io*Fs/(n*V) (Sabate 1990). The reversal starts
    // when the inner switch turns off, a dead time before the opposite pair turns on: the current runs down through that
    // pair's body diodes, so the dead time saves its own length, at most the half of the reversal down to zero. So
    // Dcmd = Deff + lost - min(2*dt, lost/2) and n = eta*V*Deff/(Vo + Vd), solved for n (the larger root of each case,
    // the one that tends to nSeed without Lr).
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", kDeadFrac);
    const double saved = 2.0 * d.deadFraction;                       // of the half period
    const double lostDuty = 4.0 * Lr * Io * Fs / (nSeed * vSizing);
    if (lostDuty > 0.25 * Dcmd && !req::provided_turns_ratio(dr, 0))
        throw std::invalid_argument("design_pshb: a series inductance of " + std::to_string(Lr * 1e6) + " uH takes too much of "
                                    "the phase shift to reverse the current: the output cannot be reached at the lowest input "
                                    "voltage with any turns ratio");
    const double b = 1.0 + saved / Dcmd;
    double n = 0.5 * nSeed * (b + std::sqrt(std::max(0.0, b * b - 4.0 * lostDuty / Dcmd)));   // the whole dead time counts
    if (0.5 * lostDuty * nSeed / n < saved)                                                   // half the reversal does
        n = 0.5 * nSeed * (1.0 + std::sqrt(std::max(0.0, 1.0 - 2.0 * lostDuty / Dcmd)));
    // CURRENT_DOUBLER delivers ~half the winding-reflected voltage, so halve n to hit the same Vo.
    if (d.rectifierType == RectifierType::CurrentDoubler)
        n *= cfg::get(d.config, "cdOutputFactor", 0.5);
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    // Two decimals; downwards where rounding up would ask for more than the largest phase shift.
    double rounded = std::round(n * 100.0) / 100.0;
    if (rounded * Dcmd > n * largestDuty) rounded = std::floor(n * 100.0) / 100.0;
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(rounded);
    // The phase shift that delivers Vo through that transformer at an input voltage: the effective duty the ratio needs,
    // plus the share of the period Lr takes to reverse the current.
    const double nWinding = d.rectifierType == RectifierType::CurrentDoubler
        ? d.turnsRatio / cfg::get(d.config, "cdOutputFactor", 0.5) : d.turnsRatio;
    auto effectiveDutyAt = [&](double v) { return nWinding * (Vo + Vdtot) / v; };
    auto commandedDutyAt = [&](double v) {
        const double lost = 4.0 * Lr * Io * Fs / (nWinding * v);
        return effectiveDutyAt(v) + lost - std::min(saved, 0.5 * lost);
    };
    if (commandedDutyAt(vSizing) > largestDuty * (1.0 + 1e-9))   // 1e-9: floating-point rounding only
        throw std::invalid_argument("design_pshb: with a turns ratio of " + std::to_string(d.turnsRatio) + " the output of " +
                                    std::to_string(Vo) + " V needs a phase shift of " + std::to_string(commandedDutyAt(vSizing)) +
                                    " of the half period at the lowest input voltage, above the maximum of " +
                                    std::to_string(largestDuty) + ". Lower the turns ratio or raise the minimum input voltage.");
    const double Deff = effectiveDutyAt(Vhb);
    d.effectiveDuty = Deff;
    d.commandedDuty = commandedDutyAt(Vhb);
    const double lowestDeff = effectiveDutyAt(0.5 * vinMax);   // the output ripple is largest there
    // 2*Fs: the NPC bridge secondary delivers two power pulses per switching period, so the output filter
    // ripples at 2*Fs — sizing at Fs oversized Lo by 2x for the target ripple ratio.
    // A CURRENT_DOUBLER has two inductors, each with Io/2 and fed ONCE per period: it falls for (1 - Deff/2)/Fs, and the
    // ripple ratio is of its own current (as HardSwitchedBridge).
    const bool currentDoubler = d.rectifierType == RectifierType::CurrentDoubler;
    const double inductorCurrent = currentDoubler ? 0.5 * Io : Io;
    const double inductorFallTime = currentDoubler ? (1.0 - 0.5 * lowestDeff) / Fs : (1.0 - lowestDeff) / (2.0 * Fs);
    d.outputInductance = Vo * inductorFallTime / (cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * inductorCurrent);
    // MAS outputInductance (0 = let the design size it): an explicit output filter inductance is used as given.
    if (cfg::has(d.config, "outputInductance") && cfg::get(d.config, "outputInductance", 0.0) != 0.0) {
        d.outputInductance = cfg::get(d.config, "outputInductance", 0.0);
        if (!(d.outputInductance > 0)) throw std::invalid_argument("design_pshb: outputInductance must be > 0 H");
    }
    // Magnetizing inductance from a target magnetizing-current FRACTION of the reflected load current.
    // A small fraction maximises Lm — but Lm = N^2*AL ungapped, so a large Lm forces MANY primary turns,
    // and the absolute leakage scales ~N^2: a 10% target gave Lm~940uH / ~110 turns / ~80uH leakage, whose
    // series reactance exceeds the reflected load and STRANGLES power transfer (abt #65/#66 — and unlike
    // the buck/forward family, MKF's candidate pool offers no low-turns escape at a high-voltage bus). A
    // larger fraction gives a SMALLER Lm -> fewer turns -> low absolute leakage, at a modest circulating-
    // current cost (the magnetizing current also helps the NPC legs ZVS). 0.3 keeps the leakage well below
    // the reflected load while bounding the magnetizing current.
    const double imFrac = cfg::get(d.config, "magnetizingCurrentFraction", 0.3);
    double ImTarget = imFrac * inductorCurrent / d.turnsRatio;   // the winding carries one inductor's current
    d.magnetizingInductance = req::provided_inductance(dr).value_or(
        std::max((ImTarget > 0) ? Vhb * Deff / (4.0 * Fs * ImTarget) : 20.0 * Lr, 20.0 * Lr));
    // Split capacitors: in each power interval the reflected load current flows through the midpoint, which both
    // capacitors share; freewheeling, it circulates through the clamp diodes. The interval is longest at Vin_min.
    d.splitCapacitance = cfg::pinned_part(d.config, "splitCapacitance", "design_pshb").value_or(cfg::capacitance_for_charge(
        d.config, "splitCapacitorRipple", cfg::kSplitCapacitorRipple,
        0.5 * (Io / d.turnsRatio) * commandedDutyAt(vSizing) / (2.0 * Fs), vSizing, "design_pshb"));
    d.splitCapacitorPeakVoltage = 0.5 * d.inputVoltageMax +
        0.5 * 0.5 * (Io / d.turnsRatio) * commandedDutyAt(d.inputVoltageMax) / (2.0 * Fs) / d.splitCapacitance;
    d.phaseDeg = 180.0 * d.commandedDuty;
    d.switchDuty = 0.5;
    d.loadResistance = Vo * Vo / d.outputPower;
    // Output capacitor: the inductor ripple at Vin_max, two pulses per period (a current doubler's two inductors overlap
    // into the same two pulses, twice as large). Pinned (config.outputCapacitance): as given.
    const double dIo = (d.rectifierType == RectifierType::CurrentDoubler ? 2.0 : 1.0) * (Vo + Vdtot) * (1.0 - lowestDeff) /
                       (2.0 * Fs * d.outputInductance);
    d.outputCapacitorCurrent = inductor_fed(dIo);
    d.outputCapacitance = cfg::pinned_part(d.config, "outputCapacitance", "Phase-shifted half bridge")
        .value_or(cfg::capacitance_for_ripple_current(d.config, dIo, 2.0 * Fs, Vo));
    return d;
}

json build_pshb_tas(const PshbDesign& d) {
    auto port = [](const char* n){ json p; p["name"]=n; return p; };
    auto pin  = [](const char* c, const char* p){ json e; e["component"]=c; e["pin"]=p; return e; };
    auto prt  = [](const char* p){ json e; e["port"]=p; return e; };
    auto conn = [](const char* name, std::vector<json> eps){ json c; c["name"]=name; c["endpoints"]=eps; return c; };
    auto comp = [](const char* name, json data){ json c; c["name"]=name; c["data"]=data; return c; };
    auto bind = [](const char* p, const char* t){ json b; b["port"]=p; b["type"]=t; return b; };
    // A binding that also names its return terminal (portBinding.returnPort): the pair is typed.
    auto bindr = [](const char* p, const char* r, const char* type) {
        json b; b["port"] = p; b["returnPort"] = r; b["type"] = type; return b; };
    auto pstage = [](const char* name, const char* role, json brick, json inb, json outb){
        json s; s["name"]=name; s["role"]=role; s["circuit"]=brick; s["inputPort"]=inb; s["outputPort"]=outb; return s; };
    auto sp = [](const char* st, const char* po){ json e; e["stage"]=st; e["port"]=po; return e; };
    auto isc = [](const char* name, const char* kind, const char* dir, std::vector<json> eps){
        json c; c["name"]=name; c["kind"]=kind; if(dir[0]) c["direction"]=dir; c["endpoints"]=eps; return c; };
    auto diode  = [&](){ json j; j["semiconductor"]["diode"]=json::object();
        j["inputs"]["designRequirements"] = req::body_diode(d.inputVoltage, d.outputPower / d.inputVoltage); return j; };

    const double N = d.turnsRatio, Lm = d.magnetizingInductance;
    const double fsw = d.switchingFrequency, Tsw = 1.0 / fsw;
    const double Vo = d.outputVoltage, Io = d.outputPower / Vo;
    const double Vhb = 0.5 * d.inputVoltage, Deff = d.effectiveDuty;   // split-cap half bus (sizing basis)
    const double VhbMax = 0.5 * d.inputVoltageMax;   // worst-case half bus for device VOLTAGE ratings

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
    const double vLoPk = std::max(std::abs(Vhb / N - Vo), Vo), vLoPkPk = Vhb / N;
    // CURRENT_DOUBLER: Vs - Vo while the inductor is fed (Deff/2 of the period), -Vo for the rest.
    const double vLoRms = currentDoubler
        ? std::sqrt(0.5 * Deff * std::pow(Vhb / N - Vo, 2) + (1.0 - 0.5 * Deff) * Vo * Vo) : Vo;

    // Transformer: the primary swings +-Vhb (= +-Vin/2, the split-cap half bus). PRIMARY carries the
    // reflected output current (Io/N) plus magnetizing; SECONDARY carries Io. Magnetizing ramp from
    // Vhb*Deff over the active half (same volt-seconds that sized Lm). The transformer WINDING
    // excitations themselves now come from the analytical solver below (single FHA source for every
    // rectifier variant); these primary-current stresses still feed the switch/diode ratings + Lr.
    const double dILm = Vhb * Deff * Tsw / (2.0 * Lm);   // magnetizing pk-pk
    const double IpriCtr = IloAvg / N;   // the winding carries one inductor's current at a time
    const double IpriPk  = IpriCtr + dILm / 2.0;
    const double IpriRms = std::sqrt(Deff) * std::sqrt(IpriCtr * IpriCtr + dILm * dILm / 12.0);
    const double vSecPk = Vhb / N;                       // one-winding secondary peak (rectifier Vr stress)

    // --- semiconductor ratings (sourceable requirements) ---
    // 3-level NPC stack switches S1..S4: each device blocks the split-cap half bus (Vin_max/2) when
    // off; they carry the primary current (reflected load + magnetizing), peak = IpriPk, rms = IpriRms.
    // Anti-parallel Db1..Db4 are the FETs' body diodes (left requirement-less). Rated at the MAX-Vin corner.
    const double ratedVds = VhbMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IpriRms * IpriRms);
    json mosfetReq; mosfetReq["semiconductor"]["mosfet"] = json::object();
    mosfetReq["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpriPk, maxRdsOn);
    // NPC neutral-point clamp diodes DC1/DC2: REAL diodes (not anti-parallel to any single FET) that
    // clamp the inner nodes to the cap midpoint and freewheel the primary current; each blocks the half bus
    // (rated at the MAX-Vin corner).
    const double ratedVrClamp = VhbMax / cfg::v_derate_diode(d.config);
    json clampDiodeReq; clampDiodeReq["semiconductor"]["diode"] = json::object();
    clampDiodeReq["inputs"]["designRequirements"] = req::diode(ratedVrClamp, IpriPk / cfg::i_derate_diode(d.config), SAS::ideal_diode_drop(IpriPk));
    // Secondary rectifier diodes: FULL_BRIDGE / CURRENT_DOUBLER off diodes block ONE winding voltage
    // (peak Vs); CENTER_TAPPED blocks 2·Vs (both half-windings in series) and VOLTAGE_DOUBLER blocks 2·Vs.
    // Each carries the output current while conducting. REAL rectifiers -> req::diode.
    const double vrStress = (d.rectifierType == RectifierType::CenterTapped ||
                             d.rectifierType == RectifierType::VoltageDoubler) ? 2.0 * vSecPk : vSecPk;
    const double ratedVr  = vrStress / cfg::v_derate_diode(d.config);
    json diodeReq; diodeReq["semiconductor"]["diode"] = json::object();
    diodeReq["inputs"]["designRequirements"] = req::diode(ratedVr, Io / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, Io));

    // Transformer windings: FB has ONE full secondary (turnsRatios=[N]); CT has TWO half-windings
    // (turnsRatios=[N,N]); CD uses ONE (wpo=1).
    const int wpo = rectifier_windings_per_output(d.rectifierType);
    std::vector<std::string> isoSides{"primary"};
    std::vector<double> turnsRatios;
    for (int w = 0; w < wpo; ++w) { isoSides.push_back("secondary"); turnsRatios.push_back(N); }

    // Transformer excitations from the SINGLE FHA source — the SPICE-validated analytical PSHB solver
    // (it takes the FULL Vin and halves it internally to the split-cap bus). FULL_BRIDGE (default) emits
    // Primary + ONE bipolar secondary (centered at Io); CENTER_TAPPED emits Primary + two half-windings;
    // CURRENT_DOUBLER emits Primary + ONE bipolar secondary centered at Io/2 (the load splits across the
    // two output inductors) — all line up with the wpo winding structure. Lr + the switch/diode ratings
    // stay inline (Lr is not a transformer winding). VoltageDoubler was rejected in design_pshb.
    namespace AN = Kirchhoff::analytical;
    std::vector<json> xwindings;
    AN::SrcRectifier rect;
    switch (d.rectifierType) {
    case RectifierType::CenterTapped:   rect = AN::SrcRectifier::CENTER_TAPPED;   break;
    case RectifierType::CurrentDoubler: rect = AN::SrcRectifier::CURRENT_DOUBLER; break;
    case RectifierType::FullBridge:     rect = AN::SrcRectifier::FULL_BRIDGE;      break;
    default:
        throw std::invalid_argument("Kirchhoff PSHB: rectifier variant not supported by the analytical "
                                    "solver (only fullBridge, centerTapped, currentDoubler)");
    }
    // REAL series-RC EMI/ring snubber across the transformer primary (sourced + rendered, distinct from the
    // numerical Csn* node caps). The primary swings ±Vhb and rings at each NPC commutation; a damper across
    // the winding tames it. Sized from the ENERGY BUDGET (cfg::snubber_cap = eps·P/(Vhb²·fsw)) +
    // critical damping of Lr (cfg::critical_snubber_res) so it stores « throughput. REAL refdes (Crc_pri/Rrc_pri) -> not matched by the strip.
    // At the input range's highest half-bus voltage: the smallest cap, so the budget holds at every input voltage
    // (ABT #2160); a spec without a range (Vin_max = the operating Vin) is unchanged.
    const double rcSnubC = cfg::snubber_cap(d.config, d.outputPower, 0.5 * d.inputVoltageMax, fsw);
    // When the primary's voltage returns after the freewheel, Lr rings with this series R-C: the overshoot of its step.
    const double rcSnubR = cfg::critical_snubber_res(d.config, d.seriesInductance, rcSnubC);
    const double snubPeak = d.splitCapacitorPeakVoltage * (1.0 + cfg::snubber_overshoot(rcSnubR, d.seriesInductance, rcSnubC));
    const auto rcSnub = req::snubber(rcSnubC, rcSnubR, snubPeak, fsw, cfg::v_derate_capacitor(d.config));
    // The bridge node moves half the bus against the two inner switches; a rectifier node has one diode, or a full bridge's
    // two.
    const bool twoDiodes = d.rectifierType == RectifierType::FullBridge;
    const double midpointCap = node::capacitance(d.config, 2.0 * node::switch_charge(ratedVds, maxRdsOn), VhbMax);
    const double rectifierCap = node::capacitance(d.config, (twoDiodes ? 2.0 : 1.0) *
        node::rectifier_charge(ratedVr, Io / cfg::i_derate_diode(d.config), vrStress), vrStress);
    // As the winding sees them while its voltage falls: one end of a winding moves, both ends of a centre-tapped one.
    const AN::BridgeCapacitances capacitances{midpointCap,
        (d.rectifierType == RectifierType::CenterTapped ? 2.0 : 1.0) * rectifierCap / (N * N), cfg::get_bool(d.config, "useLeakageInductance", false) ? 0.0 : rcSnubC, rcSnubR};
    const MAS::OperatingPoint aopT1 = AN::analytical_pshb(d.inputVoltage, {Vo}, {Io}, {N}, fsw, Lm,
                                                          d.seriesInductance, d.outputInductance,
                                                          d.phaseDeg, req::rectifier_drop(d.config, Io / N), rect, capacitances,
                                                          req::simulated_on_resistance(maxRdsOn));
    xwindings = AN::excitations_processed(aopT1, "T1");
    // Series resonant/leakage inductor Lr: in series with the primary, so it carries that same current.
    json lr; lr["magnetic"] = json::object();
    lr["inputs"] = req::magnetic_inputs(d.seriesInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0,
        AN::excitations_processed(AN::analytical_series_inductor(aopT1, d.seriesInductance), "Lr"));
    json xfmr; xfmr["magnetic"]=json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, turnsRatios, isoSides, std::nullopt, 25.0, xwindings,
        /*turnsRatioIsCeiling=*/{},
        // lmIsMinimum: an energy-TRANSFER transformer (separate output inductor), so Lm only sets the
        // magnetizing current -- higher is always better and nothing bounds it from above. A nominal+/-10%
        // window makes the magnetic adviser GAP the core down onto it; minimum-only leaves it ungapped,
        // as PSFB/AHB-forward (abt #56/#58). The derived Lm stays the floor and drives the excitations. (ABT #1484)
        /*lmIsMinimum=*/true);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    // MAS useLeakageInductance: the series (ZVS) inductance is realised as T1's leakage — each secondary pair
    // then carries Lr (primary-referred) and the discrete Lr is folded out of the stage below.
    const bool leakageIsSeriesInductor = cfg::get_bool(d.config, "useLeakageInductance", false);
    if (leakageIsSeriesInductor)
        req::set_leakage_requirement(xfmr["inputs"], std::vector<double>(turnsRatios.size(), d.seriesInductance), "nominal");

    // Output inductor Lo (single-winding magnetic). FULL_BRIDGE / CENTER_TAPPED carry the whole Io;
    // CURRENT_DOUBLER splits the load across TWO inductors, so each is DC-biased at Io/2 (below).
    json lout; lout["magnetic"]=json::object();
    lout["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("triangular", inductorFrequency, IloPk, IloRms, IloAvg, dILo, std::nullopt,
                                    vLoPk, vLoRms, 0.0, vLoPkPk)});
    auto cap = [](double c, double v){ json j; j["capacitor"]=json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"]=c;
        j["inputs"]["designRequirements"]["ratedVoltage"]=v; return j; };
    json csplit = cap(d.splitCapacitance, d.splitCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config));
    // each takes half of the primary current, one way and the other
    req::state_capacitor_current(csplit["inputs"]["designRequirements"], {0.5 * IpriRms, IpriPk}, Vhb,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    json capd   = cap(d.outputCapacitance, d.outputVoltage / cfg::v_derate_capacitor(d.config));
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.outputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));
    auto nodeAid = [&](double capacitance, double peakVoltage) {
        json j = cap(capacitance, peakVoltage / cfg::v_derate_capacitor(d.config));
        cfg::mark_numerical_aid(j); return j; };
    const json snub = nodeAid(midpointCap, d.inputVoltageMax), secSnub = nodeAid(rectifierCap, vrStress);   // dV/dt convergence aid (Csn*) — tagged for the real-fidelity strip (ABT #96)
    // CURRENT_DOUBLER: the load current splits between the two output inductors, so EACH carries a
    // DC bias of Io/2 (IloAvg). Used for both Lout and Lo2 in the CD branch.
    auto outInductorCd = [&]() { json m; m["magnetic"] = json::object();
        m["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, IloPk, IloRms, IloAvg, dILo, std::nullopt,
                                    vLoPk, vLoRms, 0.0, vLoPkPk)});
        return m; };
    auto loopBreakR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::loop_breaker_res(d.config, d.loadResistance);
        dr["powerRating"] = 0.25; return c; };   // no RAS role fits a loop breaker; role is optional (ABT #1674)

    json cell; cell["name"]="pshb-cell";
    cell["ports"]=json::array({port("vin"),port("gnd"),port("sgnd"),port("vout"),port("g1"),port("g2"),port("g3"),port("g4")});

    // NPC stack + clamp diodes + Lr + transformer primary — identical for every rectifier variant.
    std::vector<json> comps{
        comp("CsHi",csplit), comp("CsLo",csplit),
        comp("S1",mosfetReq), comp("S2",mosfetReq), comp("S3",mosfetReq), comp("S4",mosfetReq),
        comp("Db1",diode()), comp("Db2",diode()), comp("Db3",diode()), comp("Db4",diode()),
        comp("DC1",clampDiodeReq), comp("DC2",clampDiodeReq),
        comp("Lr",lr), comp("T1",xfmr), comp("CsnB",snub)};
    std::vector<json> conns{
        conn("vin_net",  {pin("CsHi","1"), pin("S1","drain"), pin("Db1","cathode"), prt("vin")}),
        conn("mid_cap",  {pin("CsHi","2"), pin("CsLo","1"), pin("DC1","anode"), pin("DC2","cathode"),
                          pin("T1","primary_end")}),
        conn("nH",       {pin("S1","source"), pin("S2","drain"), pin("Db1","anode"), pin("Db2","cathode"),
                          pin("DC1","cathode")}),
        conn("bridge_a", {pin("S2","source"), pin("S3","drain"), pin("Db2","anode"), pin("Db3","cathode"),
                          pin("Lr","primary_start"), pin("CsnB","1")}),
        conn("nL",       {pin("S3","source"), pin("S4","drain"), pin("Db3","anode"), pin("Db4","cathode"),
                          pin("DC2","anode")}),
        conn("pri_x",    {pin("Lr","primary_end"), pin("T1","primary_start")})};
    if (leakageIsSeriesInductor) req::fold_series_inductor(comps, conns, "Lr");
    else req::add_primary_snubber(comps, conns, rcSnub, "pri_x", "mid_cap");
    std::vector<json> gndEps{pin("CsLo","2"), pin("S4","source"), pin("Db4","anode"), pin("CsnB","2")};
    // Primary return and secondary return are DIFFERENT nodes (ABT #778). Every rectifier branch
    // below used to append its secondary endpoints to gnd_net, which put both sides of T1 on one
    // net — so the isolation the drawing shows (and rule D enforces) was absent from the netlist.
    std::vector<json> sgndEps;

    switch (d.rectifierType) {
    case RectifierType::FullBridge: {
        comps.insert(comps.end(), {comp("Dr1",diodeReq), comp("Dr2",diodeReq), comp("Dr3",diodeReq),
            comp("Dr4",diodeReq), comp("Lout",lout), comp("CsnSA",secSnub), comp("CsnSB",secSnub)});
        conns.push_back(conn("sec_a", {pin("T1","secondary1_start"), pin("Dr1","anode"), pin("Dr3","cathode"), pin("CsnSA","1")}));
        conns.push_back(conn("sec_b", {pin("T1","secondary1_end"),   pin("Dr2","anode"), pin("Dr4","cathode"), pin("CsnSB","1")}));
        conns.push_back(conn("out_rect", {pin("Dr1","cathode"), pin("Dr2","cathode"), pin("Lout","primary_start")}));
        conns.push_back(conn("vout_net", {pin("Lout","primary_end"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("Dr3","anode"), pin("Dr4","anode"),
                                     pin("CsnSA","2"), pin("CsnSB","2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::CenterTapped: {
        comps.insert(comps.end(), {comp("Dr1",diodeReq), comp("Dr2",diodeReq), comp("Lout",lout),
            comp("CsnSA",secSnub), comp("CsnSB",secSnub)});
        conns.push_back(conn("sec_a", {pin("T1","secondary1_start"), pin("Dr1","anode"), pin("CsnSA","1")}));
        conns.push_back(conn("sec_b", {pin("T1","secondary2_end"),   pin("Dr2","anode"), pin("CsnSB","1")}));
        conns.push_back(conn("out_rect", {pin("Dr1","cathode"), pin("Dr2","cathode"), pin("Lout","primary_start")}));
        conns.push_back(conn("vout_net", {pin("Lout","primary_end"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("T1","secondary1_end"), pin("T1","secondary2_start"),
                                     pin("CsnSA","2"), pin("CsnSB","2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::CurrentDoubler: {
        comps.insert(comps.end(), {comp("Dr1",diodeReq), comp("Dr2",diodeReq),
            comp("Lout",outInductorCd()), comp("Lo2",outInductorCd()), comp("Rlb",loopBreakR()),
            comp("CsnSA",secSnub), comp("CsnSB",secSnub)});
        conns.push_back(conn("node_a", {pin("T1","secondary1_start"), pin("Dr1","cathode"),
                                        pin("Lout","primary_start"), pin("CsnSA","1")}));
        conns.push_back(conn("node_b", {pin("T1","secondary1_end"), pin("Dr2","cathode"),
                                        pin("Lo2","primary_start"), pin("CsnSB","1")}));
        conns.push_back(conn("lo2_out", {pin("Lo2","primary_end"), pin("Rlb","1")}));
        conns.push_back(conn("vout_net", {pin("Lout","primary_end"), pin("Rlb","2"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("Dr1","anode"), pin("Dr2","anode"),
                                     pin("CsnSA","2"), pin("CsnSB","2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::VoltageDoubler:
        throw std::runtime_error("Kirchhoff PSHB: voltageDoubler rectifier not supported");
    }
    conns.push_back(conn("g1_net",{pin("S1","gate"),prt("g1")}));
    conns.push_back(conn("g2_net",{pin("S2","gate"),prt("g2")}));
    conns.push_back(conn("g3_net",{pin("S3","gate"),prt("g3")}));
    conns.push_back(conn("g4_net",{pin("S4","gate"),prt("g4")}));
    cell["components"]=comps;
    cell["connections"]=conns;

    json filt; filt["name"]="output-filter";
    filt["ports"]=json::array({port("in"),port("rtn")});
    filt["components"]=json::array({comp("Cout",capd)});
    filt["connections"]=json::array({conn("out",{pin("Cout","1"),prt("in")}), conn("ret",{pin("Cout","2"),prt("rtn")})});

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"]=d.efficiency; dreq["inputType"]="dc";
    dreq["inputVoltage"]={{"minimum",d.inputVoltageMin},{"nominal",d.inputVoltage},{"maximum",d.inputVoltageMax}};
    dreq["switchingFrequency"]["nominal"]=d.switchingFrequency;
    { json o; o["name"]="out"; o["voltage"]["nominal"]=d.outputVoltage; o["regulation"]="voltage"; dreq["outputs"]=json::array({o}); }
    { json op; op["name"]="full_load"; op["inputVoltage"]=d.inputVoltage; op["ambientTemperature"]=25.0;
      json o; o["name"]="out"; o["power"]=d.outputPower; op["outputs"]=json::array({o});
      tas["inputs"]["operatingPoints"]=json::array({op}); }
    // PSHB's larger real-deck node-shunt cap (abt #66) is chosen by the assembler from the deck's declared topology.
    tas["topology"]["stages"]=json::array({
        req::control_stage("pwmController"),
        pstage("pshbCell","switchingCell",cell,bindr("vin","gnd","dcBus"),bind("vout","pulsatingDc")),
        pstage("filter","outputFilter",filt,bind("in","pulsatingDc"),bindr("in","rtn","dcOutput"))});
    tas["topology"]["interStageConnections"]=json::array({
        isc("Vin","externalPort","input",{sp("pshbCell","vin")}),
        isc("GND","externalPort","input",{sp("pshbCell","gnd")}),
        isc("SGND","externalPort","input",{sp("pshbCell","sgnd"),sp("filter","rtn")}),
        isc("Vout","externalPort","output",{sp("pshbCell","vout"),sp("filter","in")})});
    json an; an["type"]="transient"; an["stopTime"]=cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"]=cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"]=json::array({an});
    // 3-level NPC drive: inner pair S2/S3 ~50% complementary (S3 phase 180); outer pair S1/S4 narrower
    // (D_cmd/2 of the period) and in phase with S2/S4-leg, setting the +/-Vin/2 power-transfer width
    // (the phase-shift modulation). Dead time trims the inner pair at its END: S2 on [0, T/2 - dt],
    // S3 on [T/2, T - dt], so each inner switch is off for dt before the other turns on, at BOTH edges.
    // (S3 used to sit at phase (0.5 + dt)*360, i.e. on [T/2 + dt, T]: zero dead time at the period
    // boundary, and with the PULSE's 1 ns edges S2 turned on while S3 was still on; with S1 on that is
    // a shoot-through Vin -> S1 -> S2 -> S3 -> clamp diode -> mid_cap every period, and the real deck
    // (C3M0021120K) aborted at that edge with "timestep too small".)
    const double D = d.commandedDuty, dt = d.deadFraction, outer = D / 2.0 + cfg::get(d.config, "outerTrim", 0.0);
    auto stim = [&](const char* sw, double duty, double phaseDeg){
        json st; st["stage"]="pshbCell"; st["component"]=sw; st["signal"]="gate";
        st["waveform"]["type"]="pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"]=d.switchingFrequency;
        st["waveform"]["dutyCycle"]=duty; st["waveform"]["phase"]=phaseDeg; return st; };
    // An inner switch conducts 0.5 - dt from its phase after the dt before its turn-on, stated as the drive's deadTime
    // (DriveTiming.hpp). The outer pair's narrower pulses are the modulation, not a dead time: they state none.
    auto istim = [&](const char* sw, double phaseDeg){
        const drive_timing::PwmTiming t = drive_timing::pwm_timing(0.5 - dt, phaseDeg, dt, d.switchingFrequency);
        json st = stim(sw, t.dutyCycle, t.phase);
        st["waveform"]["deadTime"] = t.deadTime;
        return st; };
    tas["simulation"]["stimulus"]=json::array({
        stim("S1", outer, 0.0),
        istim("S2", 0.0),
        istim("S3", 180.0),
        stim("S4", outer, 180.0)});
    req::finalize_control_seeds(tas, Topology::PHASE_SHIFTED_HALF_BRIDGE_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
