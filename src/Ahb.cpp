#include "Ahb.hpp"
#include "NodeCapacitance.hpp"
#include "DriveTiming.hpp"
#include "DimensionJson.hpp"
#include "KirchhoffConfig.hpp"
#include "JsonUtil.hpp"
#include "ComponentRequirements.hpp"
#include "ConverterAnalytical.hpp"
#include <cmath>
#include <algorithm>
#include <vector>
#include <stdexcept>
#include "IdealGateDrive.hpp"

namespace Kirchhoff {
using nlohmann::json;

namespace {
double nominal(const json& j) { return PEAS::resolve_dimensional_values(j); }

// Operating duty D the turns ratio is sized at. The AHB gain Vo=2*Vin*D*(1-D)/n is NON-MONOTONIC,
// peaking at D=0.5. n is sized so the secondary delivers (Vo+Vd) at THIS duty, so the open-loop deck
// hits Vo at D regardless of D's value (mkf-equivalence). But the closed-loop regulator (real DATASHEET
// deck) must climb the gain curve toward the D=0.5 peak to cover the REAL rectifier drop (~2-3 V, far
// more than the ideal-diode Vd the turns ratio compensates) + transformer leakage. Sizing at D=0.45 put
// the design point right next to the peak -> the peak/design gain ratio is ~1.01 (zero headroom) and the
// real deck tops out ~11 V, never reaching 12 V. Sizing LOWER (0.30) moves the design point away from the
// peak: peak/design = 0.5/(2*D*(1-D)) ~= 1.19 -> ~19 % headroom, so the lossy real deck reaches Vo at a
// stable duty (~0.40) BELOW the high-duty circulating-current cliff (pin runs away as D->0.5). (abt #58)
constexpr double kDuty       = 0.30;
constexpr double kDeadFrac   = 0.01;   // 100ns dead time at 100kHz between the complementary switches
constexpr double kRippleRatio = 0.30;  // output-inductor current ripple

// Kirchhoff's ideal rectifier diode drop (CIAS ideal-diode .model D(IS=1e-14); Vd=Vt*ln(I/IS)). The
// full-bridge rectifier conducts through TWO diodes in series, so the design compensates the turns
// ratio for 2*Vd at rated output current — mirrors MKF's compute_turns_ratio (FULL_BRIDGE uses 2*Vd).
} // namespace

AhbDesign design_ahb(const json& tasInputs) {
    const json& dr = tasInputs.at("designRequirements");
    require_one_output(tasInputs, "asymmetric half bridge");
    AhbDesign d{};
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
    d.inputVoltageMax = vinMax;
    // Stated efficiency: margin in the turns ratio only. The running duty is solved without it, for the losses that
    // are modelled, so the simulated output is the one asked for (ABT #2762).
    const double etaConv = req::conversion_efficiency(dr);


    const double Vo = d.outputVoltage, Fs = d.switchingFrequency, Tsw = 1.0 / Fs;
    const double Io = d.outputPower / Vo;
    // One transformer for the whole input range: the stated duty is the one at the LOWEST input voltage, where the
    // converter needs the most; every other voltage runs at the smaller duty that gives the same output (below).
    const double dutyAtMinimumInput = cfg::get(d.config, "operatingDutyCycle", kDuty);
    if (!(dutyAtMinimumInput > 0.0 && dutyAtMinimumInput < 1.0))
        throw std::invalid_argument("design_ahb: operatingDutyCycle must be between 0 and 1; got " + std::to_string(dutyAtMinimumInput));
    // MAS asymmetricHalfBridge.maximumDutyCycle: the Q1 duty must not exceed it at any input voltage.
    const double largestDuty = cfg::get(d.config, "maximumDutyCycle", 1.0);
    if (dutyAtMinimumInput > largestDuty)
        throw std::invalid_argument("design_ahb: operating duty " + std::to_string(dutyAtMinimumInput) + " exceeds maximumDutyCycle " +
                                    std::to_string(largestDuty));
    d.deadFraction = cfg::get(d.config, "deadTimeFraction", kDeadFrac);
    // Rectifier variant (FB default). AHB's 4th MAS variant, AHB_FLYBACK, is an ACTIVE-CLAMP FLYBACK — not
    // one of the shared forward-rectifier enum values (ABT #87), so it is detected here as an AHB-local flag
    // (config.rectifierType=="ahbFlyback") and the shared enum is left as a FB placeholder for it.
    const std::string rectStr = cfg::get_str(d.config, "rectifierType", "fullBridge");
    { std::string t; for (char c : rectStr) if (!std::isspace(static_cast<unsigned char>(c)) && c != '_' && c != '-')
          t += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      d.ahbFlyback = (t == "ahbflyback"); }
    if (d.ahbFlyback) {
        d.rectifierType = RectifierType::FullBridge;   // placeholder; the flyback path is separate
    } else {
        d.rectifierType = parse_rectifier_type(rectStr, RectifierType::FullBridge);
        if (d.rectifierType == RectifierType::VoltageDoubler)
            throw std::runtime_error("Kirchhoff AHB: voltageDoubler rectifier not supported "
                                     "(AHB variants: fullBridge, centerTapped, currentDoubler, ahbFlyback)");
    }

    // The output (and rectifier drop) the winding must supply per volt of input, Vwinding = gain(D)*eta*Vin/n.
    const double ahbFactor = (!d.ahbFlyback && d.rectifierType == RectifierType::CurrentDoubler)
        ? cfg::get(d.config, "cdOutputFactor", 0.5) : 1.0;   // CD delivers ~half the reflected voltage
    const double vWinding = Vo + (d.ahbFlyback ? req::rectifier_drop(d.config, Io)
                                               : rectifier_path_diodes(d.rectifierType) * req::rectifier_drop(d.config, Io));
    double n;
    if (d.ahbFlyback) {
        // AHB_FLYBACK transfer. The active-clamp AHB primary sees a bipolar, magnitude-reduced voltage
        // (±(1-D)Vin / D·Vin about the Cb clamp), so the single-diode energy-transfer output follows
        // Vo·n = Vin·D (verified against ngspice across turns ratios — NOT the textbook flyback D/(1-D)).
        // KH turnsRatio is Np/Ns, so n = Vin·D/(Vo+Vd), one rectifier diode in the path.
        n = etaConv * vinMin * dutyAtMinimumInput / vWinding;
    } else {
        // Path diodes set the drop compensation: FB stacks two (Vo+2Vd); CT/CD conduct through one (Vo+Vd).
        // Turns ratio at the lowest Vin: Vo + Vdtot = 2*D*(1-D)*Vin_min/n.
        n = etaConv * 2.0 * dutyAtMinimumInput * (1.0 - dutyAtMinimumInput) * vinMin / vWinding * ahbFactor;
    }
    // della-Pollock Pass 2: a pinned turns ratio (the realized ratio of the chosen magnetic) overrides
    // the duty-derived value so the rest of the stage is sized around the fixed transformer.
    // Two decimals; downwards where rounding up would ask for more than the largest duty.
    auto gainAt = [&](double duty) { return d.ahbFlyback ? duty : 2.0 * duty * (1.0 - duty); };
    const double gainLimit = d.ahbFlyback ? largestDuty : gainAt(std::min(largestDuty, 0.5));
    double rounded = std::round(n * 100.0) / 100.0;
    if (rounded * gainAt(dutyAtMinimumInput) > n * gainLimit) rounded = std::floor(n * 100.0) / 100.0;
    d.turnsRatio = req::provided_turns_ratio(dr, 0).value_or(rounded);
    n = d.turnsRatio;
    // The duty that delivers Vo through that transformer at an input voltage: gain(D) = n*Vwinding/(eta*Vin), with
    // gain = D (flyback variant) or 2*D*(1-D), which peaks at 1/2 (D = 0.5): the root on the stated duty's side.
    auto dutyAt = [&](double vin) {
        const double gain = n * vWinding / (vin * ahbFactor);
        const double reachable = d.ahbFlyback ? 1.0 : 0.5;
        if (!(gain <= reachable * (1.0 + 1e-9)))   // 1e-9: floating-point rounding only
            throw std::invalid_argument("design_ahb: with a turns ratio of " + std::to_string(n) + " the output of " +
                                        std::to_string(Vo) + " V cannot be reached at an input of " + std::to_string(vin) +
                                        " V (the converter gives at most " +
                                        std::to_string(reachable * vin * ahbFactor / n - (vWinding - Vo)) +
                                        " V). Lower the turns ratio or raise the minimum input voltage.");
        if (d.ahbFlyback) return gain;
        const double half = 0.5 * std::sqrt(std::max(0.0, 1.0 - 2.0 * gain));
        return dutyAtMinimumInput > 0.5 ? 0.5 + half : 0.5 - half;
    };
    const double D = dutyAt(d.inputVoltage);
    d.dutyCycle = D;
    const double highestDuty = std::max(dutyAt(vinMin), dutyAt(vinMax));
    if (highestDuty > largestDuty * (1.0 + 1e-9))
        throw std::invalid_argument("design_ahb: with a turns ratio of " + std::to_string(n) + " the output needs a duty of " +
                                    std::to_string(highestDuty) + ", above the maximumDutyCycle of " + std::to_string(largestDuty));

    if (d.ahbFlyback) {
        // Energy-storage magnetizing inductance: the flyback stores E in Lm each cycle. Size Lm so the
        // magnetizing ripple is a fraction of the primary average current (Ipri_avg = Pin/(Vin·D)). No
        // output inductor — the flyback rectifier feeds Cout directly.
        const double Pin = d.outputPower / d.efficiency;
        const double onVolts = n * vWinding;            // Vin*D, the same at every input voltage
        const double IpriAvg = Pin / std::max(onVolts, 1e-6);
        const double ripple = cfg::get(d.config, "magnetizingRippleRatio", 0.4);
        d.magnetizingInductance = req::provided_inductance(dr).value_or(
            onVolts * Tsw / std::max(ripple * IpriAvg, 1e-3));
        d.outputInductance = 0.0;   // flyback: no output inductor
    } else {
        // Magnetizing inductance for ZVS assist: target Im_pk = 10% of reflected load current, at Vin_max.
        const double ImTarget = std::max(0.10 * Io / n, 1e-3);
        d.magnetizingInductance = req::provided_inductance(dr).value_or(
            (1.0 - dutyAt(vinMax)) * vinMax * dutyAt(vinMax) * Tsw / (2.0 * ImTarget));
        // Output inductor (CCM): Lo = Vo*(1 - 2*D*(1-D))/(ripple*Io*Fs).
        // The ripple is largest where the gain is smallest, at Vin_max.
        // A current doubler's inductors carry (1-D)*Io and D*Io, with ripples Vo*(1-D)/(Lo*Fs) and Vo*D/(Lo*Fs): the same
        // ratio of its own current in both, at every duty.
        const double Dhigh = dutyAt(vinMax);
        const double swing = d.rectifierType == RectifierType::CurrentDoubler ? 1.0 : 1.0 - 2.0 * Dhigh * (1.0 - Dhigh);
        d.outputInductance = Vo * swing / (cfg::get(d.config, "inductorRippleRatio", kRippleRatio) * Io * Fs);
        // MAS asymmetricHalfBridge.outputInductance: an explicit output filter inductance is used as given.
        if (cfg::has(d.config, "outputInductance")) {
            d.outputInductance = cfg::get(d.config, "outputInductance", 0.0);
            if (!(d.outputInductance > 0)) throw std::invalid_argument("design_ahb: outputInductance must be > 0 H");
        }
    }
    if (d.ahbFlyback && cfg::has(d.config, "outputInductance"))
        throw std::invalid_argument("design_ahb: the ahbFlyback rectifier feeds Cout directly — it has no output "
                                    "inductor, so outputInductance cannot be honoured");

    // DC-blocking cap sized for <=5% ripple of V_Cb=(1-D)*Vin (Cb = Ipri_pk*D/(Fs*dVCb)), worst at Vin_min (largest D).
    const double Dlow = dutyAt(vinMin);
    const double dILm = (1.0 - Dlow) * vinMin * Dlow * Tsw / d.magnetizingInductance;
    const double IpriPk = Io / n + dILm / 2.0;
    const double VCb = (1.0 - Dlow) * vinMin;
    const double dVCb = std::max(0.05 * VCb, 1e-3);
    d.dcBlockingCapacitance = IpriPk * Dlow / (Fs * dVCb);
    // MAS asymmetricHalfBridge.dcBlockingCapacitance: an explicit Cb is used as given.
    if (cfg::has(d.config, "dcBlockingCapacitance")) {
        d.dcBlockingCapacitance = cfg::get(d.config, "dcBlockingCapacitance", 0.0);
        if (!(d.dcBlockingCapacitance > 0)) throw std::invalid_argument("design_ahb: dcBlockingCapacitance must be > 0 F");
    }

    // Cb carries the whole primary current. Its charge balance sets the magnetizing current's mean, so the forward
    // variant carries 2(1-D)Io/n while Q1 is on and 2D*Io/n back while it is off, and the flyback variant Io/n and
    // D/(1-D)*Io/n; the magnetizing ripple rides on both.
    for (double vin : {vinMin, d.inputVoltage, vinMax}) {
        const double duty = dutyAt(vin), ripple = (1.0 - duty) * vin * duty * Tsw / d.magnetizingInductance;
        // (a current doubler's winding carries half of that: Lout's (1-D)Io, then Lo2's D*Io)
        const double share = d.rectifierType == RectifierType::CurrentDoubler ? 1.0 : 2.0;
        const double on = (d.ahbFlyback ? 1.0 : share * (1.0 - duty)) * Io / n;
        d.dcBlockingCapacitorPeakVoltage = std::max(d.dcBlockingCapacitorPeakVoltage,
                                                    (1.0 - duty) * vin + 0.5 * on * duty * Tsw / d.dcBlockingCapacitance);
        d.dcBlockingCapacitorCurrent = worst_of(d.dcBlockingCapacitorCurrent,
                                                between_inductors(duty, on, ripple, on * duty / (1.0 - duty), ripple));
        if (d.ahbFlyback) {
            const double pulse = Io / (1.0 - duty);   // the rectifier's, over the off-time
            d.outputCapacitorCurrent = worst_of(d.outputCapacitorCurrent, pulse_fed(
                std::sqrt((1.0 - duty) * (pulse * pulse + n * n * ripple * ripple / 12.0)), pulse + 0.5 * n * ripple, Io));
            // With the leakage resonating with Cb over the off-time, as the soft-switched one runs, the pulse is a half
            // sine of the same charge.
            const double peak = 0.5 * M_PI * pulse, extra = (M_PI * M_PI / 8.0 - 1.0) * pulse * pulse;
            d.outputCapacitorCurrent = worst_of(d.outputCapacitorCurrent, pulse_fed(
                peak * std::sqrt(0.5 * (1.0 - duty)), peak, Io));
            const auto flat = between_inductors(duty, on, ripple, on * duty / (1.0 - duty), ripple);
            d.dcBlockingCapacitorCurrent = worst_of(d.dcBlockingCapacitorCurrent,
                {std::sqrt(flat.rms * flat.rms + (1.0 - duty) * extra / (n * n)),
                 2.0 * on + ripple + (peak - pulse) / n});
        }
    }
    d.loadResistance = Vo * Vo / d.outputPower;
    // Output capacitor. Pinned (config.outputCapacitance): as given.
    const auto pinnedCout = cfg::pinned_part(d.config, "outputCapacitance", "Asymmetric half bridge");
    if (d.ahbFlyback) {
        // The rectifier conducts while Q1 is off: during the on-time the capacitor feeds the load alone.
        d.outputCapacitance = pinnedCout.value_or(cfg::capacitance_for_unfed_time(d.config, Io, highestDuty * Tsw, Vo));
    } else {
        // The inductor sees Vo/(2*D) for D*T (Vo/D for a current doubler's, twice): its ripple goes with |1/2 - D|,
        // largest at Vin_max.
        const double dIo = (d.rectifierType == RectifierType::CurrentDoubler ? 2.0 : 1.0) * vWinding *
                           std::fabs(0.5 - dutyAt(vinMax)) / (Fs * d.outputInductance);
        // In the two dead times the inductor (a current doubler's two) sees Vo alone.
        const double onTime = dutyAt(vinMax), offTime = 1.0 - onTime - 2.0 * d.deadFraction;
        const double deadDrop = (d.rectifierType == RectifierType::CurrentDoubler ? 2.0 : 1.0) * Vo * d.deadFraction /
                                (Fs * d.outputInductance);
        d.outputCapacitorCurrent = inductor_fed(dIo, std::min(onTime, offTime), std::max(onTime, offTime), d.deadFraction, deadDrop);
        d.outputCapacitance = pinnedCout.value_or(cfg::capacitance_for_ripple_current(d.config, dIo, Fs, Vo));
    }
    return d;
}

json build_ahb_tas(const AhbDesign& d) {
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
    const double Vo = d.outputVoltage, Io = d.outputPower / Vo, Dn = d.dutyCycle;

    // --- transformer winding stresses (worst-case current corner = Vin_max, max magnetizing ramp) ---
    // Magnetizing ripple dILm reuses line ~69's volt-second balance at Vin_max. Primary winding carries
    // the reflected load current (Io/N) plus the magnetizing current; secondary carries Io while
    // conducting. Voltages: primary sees +Vin_max during the power-transfer interval; secondary the
    // reflected (Vin_max/N) — both gated by the duty. Evaluated at the nominal operating point for V.
    const double dILm = (1.0 - Dn) * d.inputVoltageMax * Dn * Tsw / Lm; // magnetizing pk-pk ripple (line ~69)
    const double IpriCtr = Io / N;                                      // reflected load current center
    const double IpriPk  = IpriCtr + dILm / 2.0;                        // + magnetizing ripple (line ~70)
    const double IpriRms = std::sqrt(Dn) * std::sqrt(IpriCtr * IpriCtr + dILm * dILm / 12.0);
    const double Vp = d.inputVoltage, Vs = Vp / N;   // the input voltage, and as the secondary sees it
    const double vSecPk = Vs;

    // --- output inductor stresses: avg=Io, ripple dILo from Lo volt-seconds (CCM) ---
    const double dILo = Vo * (1.0 - 2.0 * Dn * (1.0 - Dn)) / (d.outputInductance * fsw);  // pk-pk (= ripple sizing)
    const double IloPk  = Io + dILo / 2.0;
    const double IloRms = std::sqrt(Io * Io + dILo * dILo / 12.0);
    // Output-inductor voltage: Vin/N - Vo during conduction (~2*D), -Vo during freewheel; |swing| ~ Vo.
    const double vLoPk = std::max(std::abs(Vs - Vo), Vo), vLoPkPk = Vs, vLoRms = Vo;

    // --- semiconductor ratings (sourceable requirements) ---
    // Primary half-bridge switches Q1/Q2: each blocks the full bus (Vin_max) when off; they carry the
    // primary current (reflected load + magnetizing), peak = IpriPk, rms = IpriRms. Anti-parallel D1/D2
    // are the FETs' body diodes (left requirement-less).
    const double ratedVds = d.inputVoltageMax / cfg::v_derate_mosfet(d.config);
    const double maxRdsOn  = cfg::rds_on_loss_fraction(d.config) * d.outputPower / (IpriRms * IpriRms);
    json mosfetReq; mosfetReq["semiconductor"]["mosfet"] = json::object();
    mosfetReq["inputs"]["designRequirements"] = req::mosfet("mainSwitch", ratedVds, IpriPk, maxRdsOn);
    // Secondary rectifier diodes: FULL_BRIDGE / CURRENT_DOUBLER off diodes block ONE winding voltage
    // (peak Vs); CENTER_TAPPED blocks 2·Vs (both half-windings in series) and VOLTAGE_DOUBLER blocks 2·Vs.
    // Each carries the output current while conducting. REAL rectifiers -> req::diode.
    const double vrStress = (d.rectifierType == RectifierType::CenterTapped ||
                             d.rectifierType == RectifierType::VoltageDoubler) ? 2.0 * vSecPk : vSecPk;
    const double ratedVr  = vrStress / cfg::v_derate_diode(d.config);
    json diodeReq; diodeReq["semiconductor"]["diode"] = json::object();
    diodeReq["inputs"]["designRequirements"] = req::diode(ratedVr, Io / cfg::i_derate_diode(d.config), req::rectifier_drop(d.config, Io));

    // DC-blocking capacitor Cb.
    json cb; cb["capacitor"] = json::object();
    cb["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.dcBlockingCapacitance;
    cb["inputs"]["designRequirements"]["ratedVoltage"] = d.dcBlockingCapacitorPeakVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(cb["inputs"]["designRequirements"], d.dcBlockingCapacitorCurrent, (1.0 - d.dutyCycle) * d.inputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Transformer windings: FULL_BRIDGE has ONE full secondary (turnsRatios=[N]); CENTER_TAPPED has TWO
    // half-windings (turnsRatios=[N,N]); CURRENT_DOUBLER uses ONE (wpo=1, both ends drive the inductors).
    const int wpo = rectifier_windings_per_output(d.rectifierType);
    std::vector<std::string> isoSides{"primary"};
    std::vector<double> turnsRatios;
    for (int w = 0; w < wpo; ++w) { isoSides.push_back("secondary"); turnsRatios.push_back(N); }

    // Transformer excitations from the SINGLE FHA source — the SPICE-validated analytical AHB solver.
    // FULL_BRIDGE (default) emits Primary + ONE secondary; CENTER_TAPPED emits Primary + two half-windings;
    // CURRENT_DOUBLER emits Primary + ONE bipolar secondary. currentRippleRatio is chosen so the solver's internal Lo matches the deck's
    // actual output inductor (ripple = dILo/Io). This CORRECTS the inline secondary model, which used a
    // zero DC offset (real deck: Io*(2D-1) bias, carried by the gapped energy-transfer transformer) and a
    // sqrt(Dn) RMS factor (AHB conducts BOTH intervals — no freewheel — so RMS ~ Io); verified vs ngspice.
    namespace AN = Kirchhoff::analytical;
    std::vector<json> xwindings;
    if (d.ahbFlyback) {
        // Active-clamp FLYBACK: the transformer is the energy store. Primary conducts during Q1-on (D) with
        // a rising magnetizing ramp; the secondary delivers during Q1-off (1-D) through a single rectifier.
        const double Pin = d.outputPower / d.efficiency;
        const double IpriAvgF = Pin / std::max(d.inputVoltage * Dn, 1e-6);
        const double dILmF = d.inputVoltage * Dn / (Lm * fsw);
        const double IpriPkF = IpriAvgF + dILmF / 2.0;
        const double IpriRmsF = IpriAvgF * std::sqrt(std::max(Dn, 1e-3));
        const double IsecPkF = IpriPkF * N;
        const double IsecRmsF = Io / std::sqrt(std::max(1.0 - Dn, 1e-3));
        const double vPriClamp = d.inputVoltage + Vo * N;   // primary swing (Vin on / reflected Vo off)
        xwindings.push_back(req::winding_excitation("flybackPrimary", fsw, IpriPkF, IpriRmsF, IpriAvgF,
                                dILmF, Dn, d.inputVoltage, d.inputVoltage * std::sqrt(std::max(Dn, 1e-3)), 0.0, vPriClamp));
        xwindings.push_back(req::winding_excitation("flybackSecondary", fsw, IsecPkF, IsecRmsF, Io,
                                std::max(IsecPkF - Io, 0.0) * 2.0, 1.0 - Dn, Vo, Vo * std::sqrt(std::max(1.0 - Dn, 1e-3)),
                                0.0, Vo + d.inputVoltage / std::max(N, 1e-6)));
    } else {
        const AN::SrcRectifier rect = d.rectifierType == RectifierType::CenterTapped ? AN::SrcRectifier::CENTER_TAPPED
            : d.rectifierType == RectifierType::CurrentDoubler ? AN::SrcRectifier::CURRENT_DOUBLER : AN::SrcRectifier::FULL_BRIDGE;
        const double rippleRatio = dILo / Io;   // makes the solver's compute_lo_min Lo == d.outputInductance
        const MAS::OperatingPoint aopT1 = AN::analytical_asymmetric_half_bridge(
            d.inputVoltage, {Vo}, {Io}, {N}, fsw, Lm, Dn, rippleRatio, req::analytical_rectifier_drop(d.config), rect);
        xwindings = AN::excitations_processed(aopT1, "T1");
    }
    json xfmr; xfmr["magnetic"] = json::object();
    xfmr["inputs"] = req::magnetic_inputs(Lm, 0.1, turnsRatios, isoSides, std::nullopt, 25.0, xwindings,
        /*turnsRatioIsCeiling=*/{},
        // lmIsMinimum: for the FORWARD variants the transformer is an energy-TRANSFER device (separate Lo),
        // so Lm is only ZVS assist and is maximised ungapped (K 0.94->0.999, PSFB fix abt #56/#58). For the
        // FLYBACK variant the transformer IS the energy store — Lm is a designed, gapped value (the flyback
        // storage inductance), NOT to be maximised — so pass false there. (ABT #87.)
        /*lmIsMinimum=*/!d.ahbFlyback);
    req::set_insulation_requirement(xfmr["inputs"], d.isolationVoltage, d.config);
    // MAS asymmetricHalfBridge.leakageInductance / useLeakageInductance: with the leakage used (for ZVS, the
    // default) the transformer must REALISE the stated primary leakage; without it the leakage is a parasitic
    // bounded by the stated value.
    if (cfg::has(d.config, "leakageInductance")) {
        const bool useLeakage = cfg::get_bool(d.config, "useLeakageInductance", true);
        req::set_leakage_requirement(xfmr["inputs"], {cfg::get(d.config, "leakageInductance", 0.0)},
                                     useLeakage ? "nominal" : "maximum");
    }
    // MAS asymmetricHalfBridge.inputVoltageStepRange: a line step ΔVin adds D·ΔVin·Tsw of volt-seconds before
    // the loop and Cb re-settle (MKF AHB plan §5.5, (T2)): the worst-case magnetizing peak rises by
    // D·ΔVin·Tsw/(2·Lm). Emitted as a second T1 operating point so the core is sized for the transient peak.
    if (cfg::has(d.config, "inputVoltageStepRange")) {
        const double dVin = cfg::get(d.config, "inputVoltageStepRange", 0.0);
        if (!(dVin >= 0)) throw std::invalid_argument("design_ahb: inputVoltageStepRange must be >= 0 V");
        req::append_primary_shifted_operating_point(xfmr["inputs"], Dn * dVin * Tsw / (2.0 * Lm),
                                                    "input voltage step transient");
    }

    // Output inductor Lo (single-winding magnetic, DC-biased at Io).
    json lout; lout["magnetic"] = json::object();
    lout["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"},
        std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, IloPk, IloRms, Io, dILo, std::nullopt,
                                    vLoPk, vLoRms, 0.0, vLoPkPk)});
    // A current doubler's inductor: fed by the winding for `fed` of the period, it carries (1-fed)*Io (ABT #4287).
    auto doublerInductor = [&](double fed) {
        const double winding = (1.0 - fed) * d.inputVoltage / N, out = fed * winding;   // out: the volt-second balance
        const double mean = (1.0 - fed) * Io, ripple = out * (1.0 - fed) / (d.outputInductance * fsw);
        json m; m["magnetic"] = json::object();
        m["inputs"] = req::magnetic_inputs(d.outputInductance, 0.2, {}, {"primary"}, std::nullopt, 25.0, {
            req::winding_excitation("triangular", fsw, mean + ripple / 2.0, std::sqrt(mean * mean + ripple * ripple / 12.0),
                                    mean, ripple, fed, std::max(winding - out, out),
                                    std::sqrt(fed * (winding - out) * (winding - out) + (1.0 - fed) * out * out), 0.0, winding)});
        return m; };
    if (d.rectifierType == RectifierType::CurrentDoubler) lout = doublerInductor(Dn);

    json capd; capd["capacitor"] = json::object();
    capd["inputs"]["designRequirements"]["capacitance"]["nominal"] = d.outputCapacitance;
    capd["inputs"]["designRequirements"]["ratedVoltage"] = d.outputVoltage / cfg::v_derate_capacitor(d.config);
    req::state_capacitor_current(capd["inputs"]["designRequirements"], d.outputCapacitorCurrent, d.outputVoltage,
                                 cfg::get(d.config, "esrRippleFraction", req::ESR_RIPPLE_FRACTION));

    // Snubber caps at the switch midpoint (floats during dead time) and the secondary rectifier nodes
    // (float when all four rectifier diodes are off). Body diodes clamp the midpoint; the small
    // node-to-gnd caps tame dV/dt — physically real device/winding capacitance. (PSFB template.)
    // The midpoint has both switches on it; a rectifier node one diode, or a full bridge's two.
    const double midpointCap = node::capacitance(d.config, 2.0 * node::switch_charge(ratedVds, maxRdsOn), d.inputVoltageMax);
    const double rectifierCap = node::capacitance(d.config, (d.rectifierType == RectifierType::FullBridge ? 2.0 : 1.0) *
        node::rectifier_charge(ratedVr, Io / cfg::i_derate_diode(d.config), vrStress), vrStress);
    auto snub = [&](double capacitance, double peakVoltage) { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = capacitance;
        c["inputs"]["designRequirements"]["ratedVoltage"] = peakVoltage / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c);   // dV/dt convergence aid — tagged for the real-fidelity strip (ABT #96)
        return c; };
    // Series-RC damper across the transformer primary. The AHB transformer is tightly coupled (K=0.9999),
    // so its leakage (~Lm(1-K^2)) is tiny and rings (a few MHz) against the switch Coss at every dead-time
    // commutation; with ideal zero-DCR windings nothing damps it and the transient timestep collapses
    // (ngspice "Timestep too small"). This RC damps that ring — R ~ tank Z0 = sqrt(Lleak/Coss) — while the
    // series C is high-impedance at fsw so it barely loads the switching fundamental (loss ~ mW, unlike a
    // series winding DCR whose copper loss would drop the efficiency). This
    // stage's "dmp" parts are a simulation aid (ABT #3975): the 10 ohm and 1 nF are not derived from the leakage, which
    // the design does not know, so they are not bought and leave the deck with real parts, like Csn*/Csw*.
    auto dampR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::get(d.config, "leakDampR", 10.0);
        dr["powerRating"] = 1.0; dr["role"] = "damping"; cfg::mark_numerical_aid(c); return c; };
    auto dampC = [&]() { json c; c["capacitor"] = json::object();
        c["inputs"]["designRequirements"]["capacitance"]["nominal"] = cfg::get(d.config, "leakDampC", 1.0e-9);
        c["inputs"]["designRequirements"]["ratedVoltage"] =
            std::max(d.dcBlockingCapacitorPeakVoltage, d.inputVoltageMax - (1.0 - d.dutyCycle) * d.inputVoltage) / cfg::v_derate_capacitor(d.config);
        cfg::mark_numerical_aid(c);
        return c; };   // across the primary: the blocking capacitor's voltage one way, the rest of the input the other

    // CURRENT_DOUBLER second output inductor + loop-breaker.
    auto outInductor2 = [&]() { return doublerInductor(1.0 - Dn); };
    auto loopBreakR = [&]() { json c; c["resistor"] = json::object();
        auto& dr = c["inputs"]["designRequirements"]; dr["deviceType"] = "resistor";
        dr["resistance"]["nominal"] = cfg::loop_breaker_res(d.config, d.loadResistance);
        dr["powerRating"] = 0.25; return c; };   // no RAS role fits a loop breaker; role is optional (ABT #1674)

    json cell; cell["name"] = "ahb-cell";
    cell["ports"] = json::array({port("vin"), port("gnd"), port("sgnd"), port("vout"), port("gate1"), port("gate2")});

    // Half bridge + DC-blocking cap + transformer primary — identical for every rectifier variant.
    // T1's dotted primary terminal sits on the switch node, so the winding sees +(Vin − Vcb) while Q1
    // conducts and −Vcb while Q2 does: the orientation analytical_ahb's waveforms assume. Wired the
    // other way round, every simulated winding came out sign-inverted and the centre-tapped halves swapped.
    std::vector<json> comps{
        comp("Q1", mosfetReq), comp("Q2", mosfetReq), comp("D1", diode()), comp("D2", diode()),
        comp("Cb", cb), comp("T1", xfmr), comp("Csw", snub(midpointCap, d.inputVoltageMax)), comp("Rdmp", dampR()), comp("Cdmp", dampC())};
    std::vector<json> conns{
        conn("vin_net",  {pin("Q1", "drain"), pin("D1", "cathode"), pin("Cb", "1"), prt("vin")}),
        conn("sw_net",   {pin("Q1", "source"), pin("Q2", "drain"),
                          pin("D1", "anode"), pin("D2", "cathode"),
                          pin("T1", "primary_start"), pin("Csw", "1"), pin("Cdmp", "2")}),
        conn("cb_mid",   {pin("Cb", "2"), pin("T1", "primary_end"), pin("Rdmp", "1")}),
        conn("dmp_mid",  {pin("Rdmp", "2"), pin("Cdmp", "1")})};
    std::vector<json> gndEps{pin("Q2", "source"), pin("D2", "anode"), pin("Csw", "2")};
    // Primary return and secondary return are DIFFERENT nodes (ABT #778). Every rectifier branch
    // below used to append its secondary endpoints to gnd_net, which put both sides of T1 on one
    // net — so the isolation the drawing shows (and rule D enforces) was absent from the netlist.
    std::vector<json> sgndEps;

    if (d.ahbFlyback) {
        // Active-clamp FLYBACK secondary: a SINGLE rectifier diode Dr1 feeding Cout directly — NO output
        // inductor. During Q1-off the transformer delivers its stored energy through Dr1 to the output. A
        // small dV/dt snubber tames the diode-node ring. (ABT #87.)
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("CsnSA", snub(rectifierCap, vrStress))});
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_end"), pin("Dr1", "anode"), pin("CsnSA", "1")}));
        conns.push_back(conn("vout_net", {pin("Dr1", "cathode"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("T1", "secondary1_start"), pin("CsnSA", "2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
    } else
    switch (d.rectifierType) {
    case RectifierType::FullBridge: {
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq), comp("Dr3", diodeReq),
            comp("Dr4", diodeReq), comp("Lout", lout), comp("CsnSA", snub(rectifierCap, vrStress)), comp("CsnSB", snub(rectifierCap, vrStress))});
        conns.push_back(conn("sec_a", {pin("T1", "secondary1_start"), pin("Dr1", "anode"),
                                       pin("Dr3", "cathode"), pin("CsnSA", "1")}));
        conns.push_back(conn("sec_b", {pin("T1", "secondary1_end"), pin("Dr2", "anode"),
                                       pin("Dr4", "cathode"), pin("CsnSB", "1")}));
        conns.push_back(conn("out_rect", {pin("Dr1", "cathode"), pin("Dr2", "cathode"),
                                          pin("Lout", "primary_start")}));
        conns.push_back(conn("vout_net", {pin("Lout", "primary_end"), prt("vout")}));
        sgndEps.insert(sgndEps.end(), {pin("Dr3", "anode"), pin("Dr4", "anode"),
                                     pin("CsnSA", "2"), pin("CsnSB", "2"), prt("sgnd")});
        gndEps.push_back(prt("gnd"));
        conns.push_back(conn("gnd_net", gndEps));
        conns.push_back(conn("sgnd_net", sgndEps));
        break; }
    case RectifierType::CenterTapped: {
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq), comp("Lout", lout),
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
        comps.insert(comps.end(), {comp("Dr1", diodeReq), comp("Dr2", diodeReq),
            comp("Lout", lout), comp("Lo2", outInductor2()), comp("Rlb", loopBreakR()),
            comp("CsnSA", snub(rectifierCap, vrStress)), comp("CsnSB", snub(rectifierCap, vrStress))});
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
        throw std::runtime_error("Kirchhoff AHB: voltageDoubler rectifier not supported");
    }
    conns.push_back(conn("gate1_net", {pin("Q1", "gate"), prt("gate1")}));
    conns.push_back(conn("gate2_net", {pin("Q2", "gate"), prt("gate2")}));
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
        pstage("ahbCell", "switchingCell", cell, bindr("vin", "gnd", "dcBus"), bind("vout", "pulsatingDc")),
        pstage("filter", "outputFilter", filt, bind("in", "pulsatingDc"), bindr("in", "rtn", "dcOutput"))});
    tas["topology"]["interStageConnections"] = json::array({
        isc("Vin", "externalPort", "input", {sp("ahbCell", "vin")}),
        isc("GND", "externalPort", "input", {sp("ahbCell", "gnd")}),
        isc("SGND", "externalPort", "input", {sp("ahbCell", "sgnd"), sp("filter", "rtn")}),
        isc("Vout", "externalPort", "output", {sp("ahbCell", "vout"), sp("filter", "in")})});

    json an; an["type"] = "transient"; an["stopTime"] = cfg::tran_stop_time(d.config, 0.004); an["maximumTimeStep"] = cfg::tran_max_timestep(d.config, 5e-8);
    tas["simulation"]["analyses"] = json::array({an});
    // Complementary drive: Q1 on for D, Q2 on for (1-D), with a dead time between them. Q1 leads at
    // phase 0; Q2 starts a dead-band after Q1 turns off (phase = (D + deadFrac)*360) and is trimmed to
    // end a dead-band before the period wraps.
    const double D = d.dutyCycle, dt = d.deadFraction;
    auto stim = [&](const char* sw, double duty, double phaseDeg) {
        json st; st["stage"] = "ahbCell"; st["component"] = sw; st["signal"] = "gate";
        st["waveform"]["type"] = "pwm"; set_ideal_gate_drive(st["waveform"]); st["waveform"]["frequency"] = d.switchingFrequency;
        drive_timing::set_pwm_timing(st["waveform"], duty, phaseDeg, dt, d.switchingFrequency);  // DriveTiming.hpp
        return st; };
    tas["simulation"]["stimulus"] = json::array({
        stim("Q1", D, 0.0),
        stim("Q2", (1.0 - D) - 2.0 * dt, (D + dt) * 360.0)});
    // Start near the operating point: the output rail at its design voltage and the blocking cap at its
    // average V_Cb = (1-D)·Vin (Cb sits between Vin and cb_mid, so cb_mid = D·Vin). From 0 V the Cb–Lm
    // loop and the output filter ring for thousands of periods; the extractor refines these values from
    // the deck's own settle (the design duty is loss-compensated, the deck is not, so they are a guess).
    { json ics = json::array();
      double voutStart = d.outputVoltage, t1Start[3] = {0.0, 0.0, 0.0};
      if (d.rectifierType == RectifierType::CurrentDoubler) {
          // How two inductors share the load is set by resistances: the winding's drives them to (1-D)*Io and D*Io, where it
          // carries no DC current (the model's split); their own towards equal halves. This deck has next to none of either
          // and keeps the split it starts with, so it starts on its own steady state at the model's split, as Q1 turns on:
          // Lout at its lowest, Lo2 at its highest and flowing in the winding, T1's magnetizing current at its lowest. An
          // inconsistent start (T1 at 0 A, the rail at the loss-compensated target) moved the split by 2 A of 8 (ABT #4287).
          const double T = 1.0 / d.switchingFrequency;
          const double balance = D * (1.0 - D) * d.inputVoltage / d.turnsRatio;
          voutStart = balance - req::rectifier_drop(d.config, d.outputPower / d.outputVoltage);
          const double Io = voutStart / d.loadResistance, swing = balance * T / d.outputInductance / 2.0;
          const double lo2 = D * (Io + swing), dILm = (1.0 - D) * d.inputVoltage * D * T / d.magnetizingInductance;
          auto start = [&](const char* inductor, double current) {
              json l; l["stage"] = "ahbCell"; l["component"] = inductor; l["winding"] = 0; l["current"] = current;
              ics.push_back(l); };
          start("Lout", (1.0 - D) * (Io - swing));
          start("Lo2", lo2);
          t1Start[0] = -dILm / 2.0 - lo2 / d.turnsRatio;
          t1Start[1] = lo2;
      }
      json vo; vo["node"] = "Vout"; vo["voltage"] = voutStart; ics.push_back(vo);
      json cb; cb["node"] = "ahbCell.cb_mid"; cb["voltage"] = D * d.inputVoltage; ics.push_back(cb);
      if (!d.ahbFlyback && (d.rectifierType == RectifierType::CenterTapped || d.rectifierType == RectifierType::FullBridge)) {
          json lo; lo["stage"] = "ahbCell"; lo["component"] = "Lout"; lo["winding"] = 0;
          lo["current"] = d.outputPower / d.outputVoltage; ics.push_back(lo);
      }
      // T1's winding currents too (0 A, a current doubler apart, is what the run starts from anyway): declared, they are states the
      // extractor re-estimates between runs. Left out, every restart re-excited the Cb–Lm–Lout mode, which
      // is undamped in this lossless deck and never decays on its own.
      const int nT1 = (!d.ahbFlyback && d.rectifierType == RectifierType::CenterTapped) ? 3 : 2;
      for (int w = 0; w < nT1; ++w) {
          json it; it["stage"] = "ahbCell"; it["component"] = "T1"; it["winding"] = w; it["current"] = t1Start[w];
          ics.push_back(it);
      }
      tas["simulation"]["initialConditions"] = ics; }
    req::finalize_control_seeds(tas, Topology::ASYMMETRIC_HALF_BRIDGE_CONVERTER);  // CTAS seed: topology+fsw for switching controllers
    reference_ideal_gate_drives(tas);
    wire_controller_seeds(tas);
    return tas;
}

} // namespace Kirchhoff
