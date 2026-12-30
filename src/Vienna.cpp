#include "Vienna.hpp"
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include "CurrentSenseFilter.hpp"
#include "IdealGateDrive.hpp"
#include <cmath>
#include <vector>
#include <string>
#include <stdexcept>

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }
constexpr double kSenseResistance = 0.1;
constexpr double kPi              = 3.14159265358979323846;
} // namespace

ViennaDesign design_vienna(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "Vienna rectifier");
    ViennaDesign d{};
    d.config = cfg::object_of(tasInputs);
    // DESIGNED at the spec's nominal per-phase voltage (inductor, current band, compensator) and RUN at the operating
    // point's (operatingPoints[0].inputVoltage, same per-phase RMS convention): one design evaluated at every line
    // voltage of the range (ABT #2160). Without an operating point, it runs at the nominal.
    d.designInputVoltageRms = nominal(dr.at("inputVoltage"));
    d.inputVoltageRms = d.designInputVoltageRms;
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty()) {
        const json& op = tasInputs.at("operatingPoints").at(0);
        if (!op.contains("inputVoltage") || !op.at("inputVoltage").is_number())
            throw std::invalid_argument("design_vienna: operatingPoints[0].inputVoltage (the per-phase RMS voltage) is missing");
        d.inputVoltageRms = op.at("inputVoltage").get<double>();
        if (!(d.inputVoltageRms > 0.0))
            throw std::invalid_argument("design_vienna: operatingPoints[0].inputVoltage must be > 0 V RMS, got " +
                                        std::to_string(d.inputVoltageRms));
    }
    d.lineFrequency      = nominal(dr.at("lineFrequency"));
    d.outputVoltage      = nominal(dr.at("outputs").at(0).at("voltage"));
    d.switchingFrequency = nominal(dr.at("switchingFrequency"));
    d.efficiency         = req::conversion_efficiency(dr);
    if (tasInputs.contains("operatingPoints") && !tasInputs.at("operatingPoints").empty())
        d.outputPower = tasInputs.at("operatingPoints").at(0).at("outputs").at(0).at("power").get<double>();
    else
        d.outputPower = nominal(dr.at("outputs").at(0).at("power"));

    const double pin   = d.outputPower / std::max(d.efficiency, 1e-6);
    const double vpeak = d.designInputVoltageRms * std::sqrt(2.0);
    // MAS vienna.powerFactor (target input PF, default unity here) and currentRippleRatio (boost-inductor
    // ripple as a fraction of the per-phase peak, default 0.3).
    const double powerFactor = cfg::get(d.config, "powerFactor", 1.0);
    if (!(powerFactor > 0.0 && powerFactor <= 1.0))
        throw std::invalid_argument("design_vienna: powerFactor must be in (0, 1]");
    const double iPeak = pin * std::sqrt(2.0) / (3.0 * d.designInputVoltageRms * powerFactor);  // per-phase peak (3φ)
    const double dIL   = cfg::get(d.config, "inductorRippleRatio", 0.3) * std::max(iPeak, 1e-3);
    // MAS vienna.viennaVariant / switchType / synchronousRectifier: realisations of the per-leg bidirectional
    // switch and the rectifier. The boost-inductor excitation does not depend on them, but the deck models the
    // classic Vienna I with T-type switches and diode rectifiers only — other realisations are refused.
    if (cfg::get_str(d.config, "viennaVariant", "viennaI") != "viennaI")
        throw std::invalid_argument("design_vienna: viennaVariant '" + cfg::get_str(d.config, "viennaVariant", "") +
                                    "' is not modelled (Vienna I only)");
    if (cfg::get_str(d.config, "switchType", "tType") != "tType")
        throw std::invalid_argument("design_vienna: switchType '" + cfg::get_str(d.config, "switchType", "") +
                                    "' is not modelled (T-type only)");
    if (cfg::get_bool(d.config, "synchronousRectifier", false))
        throw std::invalid_argument("design_vienna: synchronousRectifier=true is not modelled (diode rectifier only)");
    d.senseResistance = cfg::get(d.config, "senseResistance", kSenseResistance);
    // i_ref voltage = kref·V(phase) must equal iL·Rsense for iL = V(phase)/rEmul; per phase Pin/3 into
    // rEmul = (Vrms²)/(Pin/3): kref = Rsense·Pin/(3·Vrms²).
    d.referenceGain = d.senseResistance * pin / (3.0 * d.inputVoltageRms * d.inputVoltageRms);
    d.boostInductance = req::provided_inductance(dr).value_or(
        (d.outputVoltage * 0.5) / (4.0 * d.switchingFrequency * dIL));   // pinned L (design around the magnetic) wins
    // Hysteresis on m = sign(V(phase))·(iref − iL·Rsense): a ±dIL/2 band over the whole line cycle.
    d.currentHysteresis = 0.5 * dIL * d.senseResistance;
    // Rail capacitors. The midpoint takes the current of each phase while its switch is on, sum(-m|sin|*I*sin) over the
    // three phases (m = Vpeak/(Vbus/2)): a pulse of alternating sign every sixth of the line period, each of charge
    // (sqrt(3)/2 - pi/6)*m*I/w. Both rail capacitors share it, so each rail moves q/(2C) peak to peak.
    const double railCharge = (std::sqrt(3.0) / 2.0 - kPi / 6.0) * (vpeak / (0.5 * d.outputVoltage)) * iPeak /
                              (2.0 * kPi * d.lineFrequency);
    // For the bus the two are in series: C/2 holds it up.
    const double seriesForRipple = 0.5 * railCharge / (2.0 * cfg::bus_ripple_fraction(d.config, "design_vienna") *
                                                       0.5 * d.outputVoltage);
    d.busCapacitance = cfg::pinned_part(d.config, "busCapacitance", "design_vienna").value_or(
        2.0 * cfg::bus_capacitance(d.config, seriesForRipple, d.outputPower, d.outputVoltage, "design_vienna"));
    d.loadResistance = d.outputVoltage * d.outputVoltage / d.outputPower;

    // ── Active rail-balancing loop. bal = −kp·x − ki·∫x dt, x = busP + busN, is added to every phase current reference:
    // a common current bal/Rsense per phase. A phase feeds the + rail while its voltage is positive and the − rail while
    // it is negative, for the share |v|/(Vbus/2) of the time, so the three common currents move x by
    //     C·dx/dt = 3·<|v|>/(Vbus/2)·bal/Rsense = α·bal/Rsense,   α = 6·M/π,   M = Vpeak/(Vbus/2),
    // against a load pole 2/(Rload·C): each rail is fed at constant power, so the higher one takes less current. The gains place both poles at w0, the bandwidth of the bus loop below, or at half
    // the load pole where that is faster: critically damped with any capacitor.
    // The common term is bounded to ±50% of the per-phase current-reference peak (anti-windup rail).
    const double modulation = cfg::get(d.config, "balanceModulation", 6.0 * (vpeak / (0.5 * d.outputVoltage)) / kPi);
    const double wLoad = 2.0 / (d.loadResistance * d.busCapacitance);
    const double wBal = std::max(2.0 * kPi * d.lineFrequency / 3.0, 0.5 * wLoad);
    const double perVoltSecond = d.busCapacitance * d.senseResistance / modulation;
    d.balanceGain = wBal * wBal * perVoltSecond;
    d.balanceProportionalGain = (2.0 * wBal - wLoad) * perVoltSecond;
    d.balanceClamp = 0.5 * d.referenceGain * (d.inputVoltageRms * std::sqrt(2.0));   // the operating reference peak

    // ── Outer voltage loop: a DESIGNED PI compensator (mirrors design_pfc; derived from the plant). The
    // per-phase hysteretic current loop makes each leg emulate a conductance Ge = g/Rsense (g the dynamic
    // analog of the fixed kref), so the small-signal plant from the control g to the FULL bus (busP−busN)
    // is a single pole — the split bus (two rail caps C in series across the full bus → C/2) loaded by
    // Rload, fed by all THREE phases:  P(s) = K0/(s+ωp),  K0 = 3·Vrms²/(Rsense·(C/2)·Vbus) = 6·Vrms²/
    // (Rsense·C·Vbus),  ωp = 2/(Rload·(C/2)) = 4/(Rload·C) (load pole). A PI g = g0 − kp·busScaled − ki·∫
    // (busScaled − vref)dt places its zero ωz = ki/kp at the load pole ωp (pole/zero cancellation → clean
    // single-integrator loop, ~90° phase margin). Crossover ωc is a DECADE BELOW the line frequency so the
    // slow bus loop does not fight the per-phase current shaping. Unity loop gain at ωc fixes kp; ki = kp·ωp.
    // (Sign: bus high → g down → less current, i.e. NEGATIVE feedback — opposite sense to PFC's complement
    // gv, so the proportional/integral terms SUBTRACT here.)  kp = ωc/(kv·K0),  ki = kp·ωp.
    d.outputDividerGain = cfg::get(d.config, "outputDividerGain", 0.005);   // kv: ~4 V at 800 V
    const double kv  = d.outputDividerGain;
    const double Ceff = 0.5 * d.busCapacitance;                            // two rail caps in series
    const double K0v = 3.0 * d.designInputVoltageRms * d.designInputVoltageRms
                       / (d.senseResistance * Ceff * d.outputVoltage);
    const double wpv = 2.0 / (d.loadResistance * Ceff);                    // load pole
    // Crossover: a 3-phase bus has only a tiny 6·fline ripple (no 2·fline term to fight, unlike single-phase
    // PFC), so the bus loop crossover (wcv = 2π·fline/3, i.e. a crossover of fline/3 Hz) can sit near the line
    // rate without distorting the per-phase shaping — fast enough to settle the precharged bus within the
    // few-line-cycle sim window.
    const double wcv = 2.0 * kPi * d.lineFrequency / 3.0;
    d.proportionalGain = wcv / (kv * K0v);
    d.integralGain     = d.proportionalGain * wpv;
    return d;
}

json build_vienna_tas(const ViennaDesign& d) {
    auto port = [](const std::string& n) { json p; p["name"] = n; return p; };
    auto pin  = [](const std::string& c, const std::string& p) { json e; e["component"]=c; e["pin"]=p; return e; };
    auto prt  = [](const std::string& p) { json e; e["port"]=p; return e; };
    auto conn = [](const std::string& name, std::vector<json> eps) { json c; c["name"]=name; c["endpoints"]=eps; return c; };
    auto comp = [](const std::string& name, json data) { json c; c["name"]=name; c["data"]=data; return c; };
    auto bind = [](const std::string& p, const std::string& t) { json b; b["port"]=p; b["type"]=t; return b; };
    auto sp = [](const std::string& st, const std::string& po) { json e; e["stage"]=st; e["port"]=po; return e; };
    auto isc = [](const std::string& name, const char* kind, const char* dir, std::vector<json> eps) {
        json c; c["name"]=name; c["kind"]=kind; if (dir[0]) c["direction"]=dir; c["endpoints"]=eps; return c; };
    auto mosfet = [](const json& reqs) { json j; j["semiconductor"]["mosfet"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto diode  = [](const json& reqs) { json j; j["semiconductor"]["diode"] = json::object();
        j["inputs"]["designRequirements"] = reqs; return j; };
    auto capBrick = [&](double c, double vr) { json j; j["capacitor"] = json::object();
        j["inputs"]["designRequirements"]["capacitance"]["nominal"] = c;
        j["inputs"]["designRequirements"]["ratedVoltage"] = vr; return j; };
    auto indBrick = [&](double L, const json& excitation) { json j; j["magnetic"] = json::object();
        j["inputs"] = req::magnetic_inputs(L, 0.2, /*single winding*/ {}, {"primary"},
            std::nullopt, 25.0, {excitation}); return j; };

    // Per-phase boost-inductor excitation. Each Vienna leg boosts its phase to the HALF-bus (Vout/2, the
    // 3-level step). Current is a rectified-sine envelope (per-phase peak) with HF ripple; voltages are the
    // half-bus boost levels. (Mirrors the single-phase PFC inductor; per-phase current = total/3.)
    const double Vhalf  = 0.5 * d.outputVoltage;
    // Per-phase boost-inductor excitation from the SINGLE FHA source (the SPICE-validated 3-phase Vienna
    // line-cycle solver): the per-phase rectified-sine current envelope + HF ripple, as processed
    // peak/rms/offset. One AC operating point, so the same op feeds both the embedded excitation and ratings.
    namespace AN = Kirchhoff::analytical;
    // Interleaving + sampling knobs (analytical breadth; the emitted deck is unchanged). numberOfChannels
    // (MKF's phaseCount) splits each phase's boost current across N_ch parallel channel inductors; the
    // samplingStrategy selects the line-cycle vs peak-of-line vs peak-of-line-plus-DPWM-sectors envelope.
    const int viennaChannels = static_cast<int>(
        cfg::get(d.config, "numberOfChannels", cfg::get(d.config, "phaseCount", 1.0)));
    const std::string viennaSampling = cfg::get_str(d.config, "samplingStrategy", "fullLineCycle");
    if (viennaSampling != "fullLineCycle" && viennaSampling != "peakOfLineOnly" && viennaSampling != "peakOfLinePlusSectors")
        throw std::invalid_argument("build_vienna_tas: unknown samplingStrategy '" + viennaSampling + "'");
    const bool viennaFullLine    = (viennaSampling == "fullLineCycle");
    const bool viennaPlusSectors = (viennaSampling == "peakOfLinePlusSectors");
    const MAS::OperatingPoint aopVienna = AN::analytical_vienna(d.inputVoltageRms, d.outputVoltage,
                                                               d.outputPower, d.lineFrequency,
                                                               d.switchingFrequency, d.boostInductance,
                                                               d.efficiency, cfg::get(d.config, "powerFactor", 1.0),
                                                               viennaFullLine,
                                                               viennaChannels, viennaPlusSectors);
    const double IpkLV  = AN::winding_current(aopVienna, 0, "peak");
    const double IrmsLV = AN::winding_current(aopVienna, 0, "rms");
    // Capture the full waveforms under phase A's inductor ("La"): the excitation is shared by all
    // three phase inductors by 120-degree symmetry, and phase A is the canonical representative the
    // UI presents ("Phase A shown -- identical by symmetry"). The earlier unnamed (non-capturing)
    // call left analyticalWaveforms empty, so the wizard's waveform pane had nothing to plot
    // (ABT #150) -- the frontend does NOT re-synthesize traces from processed data.
    // Phase A alone: the model has one excitation per phase, but La has one winding. With all three recorded, MKF took
    // them for three windings on one core and its core loss came out four times too high.
    MAS::OperatingPoint phaseA = aopVienna;
    phaseA.set_excitations_per_winding({aopVienna.get_excitations_per_winding().at(0)});
    const json indExcV = AN::excitations_processed(phaseA, "La").at(0);
    auto resBrick = [&](double r, double powerW = -1.0) { json j; j["resistor"] = json::object();
        auto& dr = j["inputs"]["designRequirements"];
        dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = r;
        // Power rating = the resistor's ACTUAL dissipation, passed by the caller (series I^2R, divider
        // share, or reference floor). A bare call defaults to a shunt across the full bus (V^2/R) — the
        // load resistor only. (V^2/R with the FULL bus for a divider/reference over-rates by orders of
        // magnitude — a 1k divider leg is not a 160 W part.)
        dr["powerRating"] = (powerW >= 0.0 ? powerW : d.outputVoltage * d.outputVoltage / r);
        return j; };

    // ── per-phase semiconductor requirements (worst-case corner) ──
    // Each Vienna leg's bidirectional switch SW* steers its phase to the midpoint; when off it blocks
    // the HALF bus (Vout/2, the 3-level step). The per-phase rectifier diodes Dp*/Dn* (Dp: X->busP,
    // Dn: busN->X — neither anti-parallel to SW*, which shunts X->gnd) block the FULL bus, NOT the half
    // bus: while one is conducting, node X sits at its rail, so the OTHER diode sees busP−busN = Vout
    // reverse (the canonical Vienna diode rating = the full DC link; only the switches see Vout/2). Rating
    // them for the half bus picks a part that AVALANCHES at ~0.6·Vout and clamps the bus there (it can
    // never boost to target). All carry the per-phase line-current envelope already computed.
    const double ratedVdsV = Vhalf / cfg::v_derate_mosfet(d.config);          // switch blocks the half-bus
    const double ratedVrV  = d.outputVoltage / cfg::v_derate_diode(d.config); // each diode blocks the FULL bus
    const double maxRdsOnV = cfg::rds_on_loss_fraction(d.config) * (d.outputPower / 3.0) / (IrmsLV * IrmsLV);
    const double IfV       = IrmsLV / cfg::i_derate_diode(d.config);   // rectifier carries the phase (inductor) current, NOT the
                                             // inductor DC offset (≈0 for a line inductor → absurd µA rating)
    const json reqSWV = req::mosfet("mainSwitch", ratedVdsV, IpkLV, maxRdsOnV);
    const json reqDV  = req::diode(ratedVrV, IfV, req::rectifier_drop(d.config, IrmsLV));   // phase rectifier

    json pcell; pcell["name"] = "vienna-power";
    json ports = json::array({port("a"), port("b"), port("c"), port("gnd"), port("busP"), port("busN")});
    json comps = json::array({
        comp("Cp", capBrick(d.busCapacitance, d.outputVoltage)),   // +bus -> midpoint(gnd)
        comp("Cn", capBrick(d.busCapacitance, d.outputVoltage)),   // midpoint(gnd) -> -bus
        comp("Rload", resBrick(d.loadResistance))});               // across the full bus
    json conns = json::array({
        conn("busP_net", {pin("Cp","1"), prt("busP")}),
        conn("busN_net", {pin("Cn","2"), prt("busN")}),
        conn("mid",      {pin("Cp","2"), pin("Cn","1"), prt("gnd")})});
    // Rload across busP..busN
    conns.push_back(conn("rload_p", {pin("Rload","1"), prt("busP")}));
    conns.push_back(conn("rload_n", {pin("Rload","2"), prt("busN")}));

    // Per-phase Vienna leg: phase -> Rsense -> nL -> L -> X ; D+ (X->busP), D- (busN->X) ; bidirectional
    // switch X<->gnd. V(phase)-V(nL) = iL·Rsense is the inductor-current sense.
    const char* ph[3] = {"a", "b", "c"};
    for (int i = 0; i < 3; ++i) {
        const std::string p = ph[i];
        const std::string RS="Rs"+p, L="L"+p, SW="SW"+p, SW2="SQ"+p, DP="Dp"+p, DN="Dn"+p,
                          X="x"+p, G="g"+p, NL="nl"+p, CS="cs"+p;
        comps.push_back(comp(RS, resBrick(d.senseResistance, IrmsLV * IrmsLV * d.senseResistance)));  // series sense: I^2R
        comps.push_back(comp(L, indBrick(d.boostInductance, indExcV)));
        // Bidirectional midpoint switch = TWO MOSFETs in common-source back-to-back (drains at node X and at
        // the midpoint, sources tied together, BOTH gates = G). A SINGLE MOSFET cannot realise the Vienna
        // bidirectional steering switch: its intrinsic body diode (source→drain) clamps node X to the
        // midpoint on the half-cycle X swings negative, shunting the boost inductor straight to the midpoint
        // with no controllable off-state — the inductor sees the full phase voltage continuously and the
        // current (and so the input power) runs away while the rails collapse. Sharing a source puts the two
        // body diodes back-to-back so the pair BLOCKS both polarities when off and conducts both when on —
        // the true 3-level steering switch. (Ideal/REQUIREMENTS parts carry no body diode, so this reduces
        // to two series switches with unchanged closed-loop behaviour; the fix matters only for real
        // DATASHEET MOSFETs, which DO carry a body diode.)
        comps.push_back(comp(SW,  mosfet(reqSWV)));   // drain=X,        source=CS
        comps.push_back(comp(SW2, mosfet(reqSWV)));   // drain=midpoint, source=CS
        comps.push_back(comp(DP, diode(reqDV)));
        comps.push_back(comp(DN, diode(reqDV)));
        conns.push_back(conn("phin_"+p, {pin(RS,"1"), prt(p)}));                   // phase source -> Rsense
        conns.push_back(conn(NL, {pin(RS,"2"), pin(L,"primary_start"), prt(NL)})); // sense node -> L
        conns.push_back(conn(X, {pin(L,"primary_end"), pin(SW,"drain"),
                                 pin(DP,"anode"), pin(DN,"cathode")}));            // node X
        conns.push_back(conn(CS, {pin(SW,"source"), pin(SW2,"source")}));          // common source (floating)
        conns.push_back(conn("swret_"+p, {pin(SW2,"drain"), prt("gnd")}));         // switch pair -> midpoint
        conns.push_back(conn("dp_"+p, {pin(DP,"cathode"), prt("busP")}));          // X -> +bus
        conns.push_back(conn("dn_"+p, {pin(DN,"anode"), prt("busN")}));            // -bus -> X
        conns.push_back(conn(G+"_net", {pin(SW,"gate"), pin(SW2,"gate"), prt(G)}));
    }
    ports.push_back(port("nla")); ports.push_back(port("nlb")); ports.push_back(port("nlc"));
    ports.push_back(port("ga")); ports.push_back(port("gb")); ports.push_back(port("gc"));
    pcell["ports"] = ports; pcell["components"] = comps; pcell["connections"] = conns;
    // The control stage's gate signals g<p> are measured from ground (the midpoint, net mid); both switches of each
    // common-source pair have the floating source cs<p>, so each takes its signal through an ideal isolated gate
    // driver (Alf 2026-12-03).
    for (const char* p : ph) {
        insert_ideal_isolated_gate_driver(pcell, std::string("SW") + p, "mid");
        insert_ideal_isolated_gate_driver(pcell, std::string("SQ") + p, "mid");
    }

    // ──────────── CONTROL stage (swappable): per-phase current shaping + outer VOLTAGE loop ────────────
    // INNER per-phase current loop: gate the switch on sign(V(phase))·(g·V(phase) − iL·Rsense) > 0, the sign handling
    // the Vienna polarity flip: two comparators tell the polarity of the phase voltage. (The error used to be multiplied
    // by V(phase) itself: with a fixed hysteresis the current band grew as 1/|v| towards every zero crossing, 15-30 %
    // current distortion at 400 Hz and a power factor that jumped between runs, ABT #1414.) The error is
    //   err = V(nL) − (1−g)·V(phase) = g·V(phase) − iL·Rsense          (V(nL) = V(phase) − iL·Rsense),
    // so the leg emulates a conductance g/Rsense and holds iL ≈ g·V(phase)/Rsense → unity PF. It is formed
    // from g·V(phase) (a multiplier) summed with (V(nL) − V(phase)) (a difference); multiply the result by the
    // polarity (a multiplier) and a hysteretic comparator gates the switch.
    // OUTER voltage loop: a DESIGNED PI (see design_vienna) drives the DYNAMIC conductance g from the
    // full-bus error so the bus REGULATES to target. A FIXED g cannot — with real-part losses the bus sags
    // below the boost-feasible region (half-bus < phase peak) and collapses to passive rectification
    // (~600 V, huge circulating current). g = vInt − kp·busScaled, vInt = clamp(gInit − ki·∫(busScaled −
    // vref)dt); bus low → g rises → more current → bus boosts back up. One loop, shared by the three phases.
    auto comparator = [&](double hyst, double high = 5.0) { json j; json& e = j["analog"]["comparator"]["behavioral"];
        e["outputHigh"] = high; e["outputLow"] = 0.0; e["threshold"] = 0.0; e["hysteresis"] = hyst; return j; };
    auto multiplier = [&]() { json j; j["analog"]["multiplier"]["behavioral"]["gain"] = 1.0; return j; };
    auto summer = [&](double gA, double gB) { json j; json& e = j["analog"]["summer"]["behavioral"];
        e["gainA"] = gA; e["gainB"] = gB; return j; };
    auto integrator = [&](double gain, double init, double ref, double lo, double hi) {
        json j; json& e = j["analog"]["integrator"]["behavioral"];
        e["gain"]=gain; e["initial"]=init; e["reference"]=ref; e["outputLow"]=lo; e["outputHigh"]=hi; return j; };
    json ccell; ccell["name"] = "vienna-control";
    json cports = json::array({port("gnd"), port("busP"), port("busN")});
    json ccomps = json::array();
    json cconns = json::array();
    json gndEps = json::array({prt("gnd")});

    // Outer bus-voltage PI → dynamic emulated conductance g (shared by all three phases). The integrator's
    // initial holds g(0)=g0 (the nominal conductance, = the old fixed kref) at the precharge (bus=target);
    // its clamp is the anti-windup rail (g held to 0.25×–4× the design conductance).
    const double kv     = d.outputDividerGain;
    const double vref   = kv * d.outputVoltage;                  // scaled full-bus setpoint
    const double g0     = d.referenceGain;                       // nominal conductance (old fixed kref)
    const double kp     = d.proportionalGain;
    const double gInit  = g0 + kp * vref;                        // so g(0)=g0 at the precharge point
    const double gLo = 0.25 * g0, gHi = 4.0 * g0;               // conductance draw range
    const double vIntLo = gLo + kp * vref, vIntHi = gHi + kp * vref;   // integrator clamp = g rail + offset
    ccomps.push_back(comp("Svs",   summer(kv, -kv)));            // busScaled = kv·(busP − busN)
    ccomps.push_back(comp("Ivolt", integrator(-d.integralGain, gInit, vref, vIntLo, vIntHi)));
    ccomps.push_back(comp("Sg",    summer(1.0, -kp)));           // g = vInt − kp·busScaled (PI: I + P paths)

    // ACTIVE midpoint/rail balancing: bal = ∫(−kbal·(busP+busN)) is added to EVERY phase current reference
    // (a common, zero-sequence term). When the top rail sags (busP+busN<0), bal rises → the positive half
    // of each phase draws more (charging C+) and the negative half less (sparing C−), restoring busP ≈ −busN
    // under an unbalanced half-load. (The grounded neutral fixes the midpoint; this balances the two RAILS.)
    ccomps.push_back(comp("Simb", summer(1.0, 1.0)));           // imb = busP + busN
    ccomps.push_back(comp("Ibal", integrator(-d.balanceGain, 0.0, 0.0, -d.balanceClamp, d.balanceClamp)));

    cconns.push_back(conn("busP_net",  {pin("Svs","inA"), pin("Simb","inA"), prt("busP")}));
    cconns.push_back(conn("busN_net",  {pin("Svs","inB"), pin("Simb","inB"), prt("busN")}));
    cconns.push_back(conn("busScaled", {pin("Svs","out"), pin("Ivolt","in"), pin("Sg","inB")}));
    cconns.push_back(conn("vInt",      {pin("Ivolt","out"), pin("Sg","inA")}));
    ccomps.push_back(comp("Sbal", summer(1.0, -d.balanceProportionalGain)));   // bal = integral part − kp·imb
    cconns.push_back(conn("imb",       {pin("Simb","out"), pin("Ibal","in"), pin("Sbal","inB")}));
    cconns.push_back(conn("balInt",    {pin("Ibal","out"), pin("Sbal","inA")}));
    json gEps   = json::array({pin("Sg","out")});               // the dynamic conductance g, fanned to phases
    json balEps = json::array({pin("Sbal","out")});
    for (int i = 0; i < 3; ++i) {
        const std::string p = ph[i];
        const std::string GVM="Gvm"+p, SUB="Sub"+p, SUM="Sum"+p, ADD="Add"+p, MUL="Mul"+p, CMP="Cmp"+p,
                          NL="nl"+p, GVP="gvp"+p, NMP="nmp"+p, ERR="err"+p, ERP="errp"+p, M="m"+p, G="g"+p,
                          POS="Pos"+p, NEG="Neg"+p, SGN="Sgn"+p,
                          PER="PolErr"+p, PIN="PolInt"+p;
        ccomps.push_back(comp(GVM, multiplier()));                 // gvp = V(phase)·g   (dynamic iref·Rsense)
        ccomps.push_back(comp(SUB, summer(1.0, -1.0)));            // nmp = V(nL) − V(phase) = −iL·Rsense
        ccomps.push_back(comp(SUM, summer(1.0, 1.0)));             // err = nmp + gvp = g·V(phase) − iL·Rsense
        ccomps.push_back(comp(ADD, summer(1.0, 1.0)));             // err' = err + bal  (balancing)
        ccomps.push_back(comp(POS, comparator(0.0, 1.0)));         // 1 while V(phase) > 0
        ccomps.push_back(comp(NEG, comparator(0.0, 1.0)));         // 1 while V(phase) < 0
        ccomps.push_back(comp(SGN, summer(1.0, -1.0)));            // the polarity, +1 or -1
        // The polarity passes through the same first-order low-pass as the sensed current: an instantaneous flip of
        // m would switch a whole chain of ideal devices inside one time point, which ngspice cannot solve at any step
        // ("timestep too small" at a line zero crossing).
        { const double tau = req::current_sense_filter_time_constant(d.switchingFrequency);
          json lpf; json& b = lpf["analog"]["integrator"]["behavioral"];
          b["gain"] = 1.0 / tau; b["initial"] = 0.0; b["reference"] = 0.0;
          ccomps.push_back(comp(PER, summer(1.0, -1.0)));
          ccomps.push_back(comp(PIN, lpf)); }
        ccomps.push_back(comp(MUL, multiplier()));                 // m = filtered polarity·err'
        ccomps.push_back(comp(CMP, comparator(d.currentHysteresis)));
        cports.push_back(port(p)); cports.push_back(port(NL)); cports.push_back(port(G));
        cconns.push_back(conn(p,   {pin(GVM,"inA"), pin(SUB,"inB"), pin(POS,"inPlus"), pin(NEG,"inMinus"), prt(p)})); // V(phase)
        cconns.push_back(conn("pos"+p, {pin(POS,"out"), pin(SGN,"inA")}));
        cconns.push_back(conn("neg"+p, {pin(NEG,"out"), pin(SGN,"inB")}));
        cconns.push_back(conn("sgn"+p, {pin(SGN,"out"), pin(PER,"inA")}));
        cconns.push_back(conn("polErr"+p, {pin(PER,"out"), pin(PIN,"in")}));
        cconns.push_back(conn("pol"+p, {pin(PIN,"out"), pin(PER,"inB"), pin(MUL,"inA")}));
        cconns.push_back(conn(NL,  {pin(SUB,"inA"), prt(NL)}));                                // V(nL)
        cconns.push_back(conn(GVP, {pin(GVM,"out"), pin(SUM,"inB")}));
        cconns.push_back(conn(NMP, {pin(SUB,"out"), pin(SUM,"inA")}));
        cconns.push_back(conn(ERR, {pin(SUM,"out"), pin(ADD,"inA")}));
        cconns.push_back(conn(ERP, {pin(ADD,"out"), pin(MUL,"inB")}));
        cconns.push_back(conn(M,   {pin(MUL,"out"), pin(CMP,"inPlus")}));
        cconns.push_back(conn(G,   {pin(CMP,"out"), prt(G)}));
        gndEps.push_back(pin(CMP,"inMinus")); gndEps.push_back(pin(POS,"inMinus")); gndEps.push_back(pin(NEG,"inPlus"));
        balEps.push_back(pin(ADD,"inB"));
        gEps.push_back(pin(GVM,"inB"));
    }
    cconns.push_back(json{{"name","gcond"},{"endpoints",gEps}});
    cconns.push_back(json{{"name","bal"},{"endpoints",balEps}});
    cconns.push_back(json{{"name","gnd"},{"endpoints",gndEps}});
    ccell["ports"] = cports; ccell["components"] = ccomps; ccell["connections"] = cconns;
    // The per-phase current loops read the inductor current through the current-sense filter (ABT #2524, see
    // CurrentSenseFilter.hpp): V(phase) − LPF[iL·Rsense] stands in for V(nL) in the error above.
    for (int i = 0; i < 3; ++i)
        req::insert_current_sense_filter(ccell, ph[i], "nl" + std::string(ph[i]),
                                         req::current_sense_filter_time_constant(d.switchingFrequency));

    json tas;
    json& dreq = tas["inputs"]["designRequirements"];
    dreq["efficiency"] = d.efficiency;
    dreq["inputType"] = "acThreePhase";
    dreq["inputVoltage"]["nominal"] = d.designInputVoltageRms;
    dreq["lineFrequency"]["nominal"] = d.lineFrequency;
    dreq["switchingFrequency"]["nominal"] = d.switchingFrequency;
    { json o; o["name"]="out"; o["voltage"]["nominal"]=d.outputVoltage; o["regulation"]="voltage";
      dreq["outputs"]=json::array({o}); }
    { json op; op["name"]="full_load"; op["inputVoltage"]=d.inputVoltageRms; op["ambientTemperature"]=25.0;
      json o; o["name"]="out"; o["power"]=d.outputPower; op["outputs"]=json::array({o});
      tas["inputs"]["operatingPoints"]=json::array({op}); }

    auto pstage = [&](const char* name, const char* role, json brick, json inb, json outb) {
        json s; s["name"]=name; s["role"]=role; s["circuit"]=brick; s["inputPort"]=inb; s["outputPort"]=outb; return s; };
    std::vector<json> vienna_control_ports = {bind("busP","dcOutput"), bind("busN","dcOutput")};
    for (int i = 0; i < 3; ++i) {
        const std::string p = ph[i];
        vienna_control_ports.push_back(bind(p,"acLine"));
        vienna_control_ports.push_back(bind("nl"+p,"control"));
        vienna_control_ports.push_back(bind("g"+p,"control"));
    }
    tas["topology"]["stages"] = json::array({
        req::control_stage("pfcController"),
        pstage("viennaPower", "switchingCell", pcell, bind("a","acLine"), bind("busP","dcOutput")),
        req::law_control_stage("viennaControl", ccell, vienna_control_ports)});
    // a/b/c are the three input phases (also tapped by the control); gnd = source neutral = midpoint.
    json interStage = json::array({
        isc("PhaseA","externalPort","input",{sp("viennaPower","a"), sp("viennaControl","a")}),
        isc("PhaseB","externalPort","input",{sp("viennaPower","b"), sp("viennaControl","b")}),
        isc("PhaseC","externalPort","input",{sp("viennaPower","c"), sp("viennaControl","c")}),
        isc("GND","externalPort","input",{sp("viennaPower","gnd"), sp("viennaControl","gnd")}),
        isc("busP","wire","",{sp("viennaPower","busP"), sp("viennaControl","busP")}),
        isc("busN","wire","",{sp("viennaPower","busN"), sp("viennaControl","busN")})});
    for (int i = 0; i < 3; ++i) {
        const std::string p = ph[i];
        interStage.push_back(isc("nl"+p,"wire","",{sp("viennaPower","nl"+p), sp("viennaControl","nl"+p)}));
        interStage.push_back(isc("drive"+p,"wire","",{sp("viennaControl","g"+p), sp("viennaPower","g"+p)}));
    }
    tas["topology"]["interStageConnections"] = interStage;

    // Stop time. extract_operating_point(NGSPICE) reads the LAST period of the magnetic's excitation
    // frequency. fullLineCycle stamps that frequency at f_line, so the last period is the whole last line
    // cycle — any stop after the settle works. The peak-of-line modes stamp it at f_sw and model the
    // inductor AT THE LINE PEAK, so the last switching period must sit on phase A's peak: phase A is
    // SIN(0 Vpk f_line) with peaks at (k + 1/4)/f_line. The old fixed 40 ms (two 50 Hz cycles) ended on
    // phase A's ZERO crossing, so the "simulated" peak-of-line inductor current came back in microamps
    // against ~23 A analytical. Two line cycles of settling, then half a switching period past the peak
    // so the window [tEnd − 1/f_sw, tEnd] is centred on it.
    const double viennaStopDefault = viennaFullLine
        ? 2.0 / d.lineFrequency
        : (2.0 + 0.25) / d.lineFrequency + 0.5 / d.switchingFrequency;
    json an; an["type"]="transient"; an["stopTime"]=cfg::tran_stop_time(d.config, viennaStopDefault); an["maximumTimeStep"]=cfg::tran_max_timestep(d.config, 5e-7);
    tas["simulation"]["analyses"] = json::array({an});
    // Closed loop — the control stage drives the switches (no open-loop stimulus). Precharge each
    // half-bus to ±Vdc/2 about the grounded midpoint.
    json ics = json::array();
    { json ic; ic["node"]="busP"; ic["voltage"]= 0.5*d.outputVoltage; ics.push_back(ic); }
    { json ic; ic["node"]="busN"; ic["voltage"]=-0.5*d.outputVoltage; ics.push_back(ic); }
    tas["simulation"]["initialConditions"] = ics;
    req::finalize_control_seeds(tas, Topology::VIENNA_RECTIFIER_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    wire_controller_seeds(tas, {{"viennaPower", "ga", "SWa_SQa"}, {"viennaPower", "gb", "SWb_SQb"},
                                {"viennaPower", "gc", "SWc_SQc"}});
    return tas;
}

} // namespace Kirchhoff
