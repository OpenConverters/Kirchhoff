#include "Dmc.hpp"
#include "ChokeDesign.hpp"            // shared reactance math + filter_choke_requirements + make_inputs
#include "DimensionJson.hpp"          // PEAS::resolve_dimensional_values
#include "ConverterAnalytical.hpp"    // analytical_differential_mode_choke — the excitation half

#include <cmath>
#include <limits>
#include <stdexcept>

namespace Kirchhoff {
using nlohmann::json;

namespace {

// configuration string → winding count (MKF DifferentialModeChoke::get_number_of_windings). Doubles as
// the validator for the raw schema string: an unknown value throws (no silent fallback), so every other
// helper below can assume the string is one of the four canonical values.
int windings_for(const std::string& cfg) {
    if (cfg == "singlePhase")            return 1;
    if (cfg == "singlePhaseBalanced")   return 2;
    if (cfg == "threePhase")            return 3;
    if (cfg == "threePhaseWithNeutral") return 4;
    throw std::invalid_argument(
        "DMC configuration '" + cfg + "' is not one of "
        "singlePhase|singlePhaseBalanced|threePhase|threePhaseWithNeutral");
}

// configuration string → the analytical excitation enum (Kirchhoff-owned; same order/meaning).
analytical::DmcConfiguration analytical_config(const std::string& cfg) {
    if (cfg == "singlePhase")            return analytical::DmcConfiguration::SINGLE_PHASE;
    if (cfg == "singlePhaseBalanced")   return analytical::DmcConfiguration::SINGLE_PHASE_BALANCED;
    if (cfg == "threePhase")            return analytical::DmcConfiguration::THREE_PHASE;
    if (cfg == "threePhaseWithNeutral") return analytical::DmcConfiguration::THREE_PHASE_WITH_NEUTRAL;
    throw std::invalid_argument(
        "DMC configuration '" + cfg + "' is not one of "
        "singlePhase|singlePhaseBalanced|threePhase|threePhaseWithNeutral");
}

// Parse the optional `configuration` field. Absent → the schema's documented default "singlePhase";
// present → validated via windings_for (throws on an unknown string).
std::string parse_configuration(const json& spec) {
    std::string cfg = spec.contains("configuration")
        ? spec.at("configuration").get<std::string>() : std::string("singlePhase");
    windings_for(cfg);  // validate (throws on unknown)
    return cfg;
}

// The attenuation the filter must reach, as stated: every targetAttenuation entry, and every impedance point's
// 20·log10(Z/Rload) (0 dB when Z is below the load). Empty when the spec states neither.
std::vector<DmcAttenuationTarget> stated_targets(const json& spec, double loadImpedance,
                                                 const std::vector<MAS::ImpedanceAtFrequency>& impedancePoints) {
    std::vector<DmcAttenuationTarget> targets;
    for (const auto& pt : impedancePoints)
        targets.push_back({pt.get_frequency(),
                           std::max(0.0, 20.0 * std::log10(pt.get_impedance().get_magnitude() / loadImpedance))});
    if (spec.contains("targetAttenuation")) {
        if (spec.at("targetAttenuation").empty()) throw std::invalid_argument("DMC: targetAttenuation is empty");
        for (const auto& item : spec.at("targetAttenuation")) {
            const DmcAttenuationTarget t{item.at("frequency").get<double>(), item.at("attenuation").get<double>()};
            if (!(t.frequency > 0) || !(t.attenuationDb >= 0))
                throw std::invalid_argument("DMC: a targetAttenuation entry needs frequency > 0 and attenuation >= 0 dB");
            targets.push_back(t);
        }
    }
    return targets;
}

// The target that asks for the largest L·C. The filter that meets it meets every other one.
// SHARED by propose_dmc_design and design_dmc so the proposed filter and the designed inductance
// requirement can never drift apart.
DmcAttenuationTarget most_demanding(const std::vector<DmcAttenuationTarget>& targets) {
    return *std::max_element(targets.begin(), targets.end(), [](const auto& a, const auto& b) {
        return dmc_required_inductance(a.attenuationDb, a.frequency, 1.0) <
               dmc_required_inductance(b.attenuationDb, b.frequency, 1.0);
    });
}

// The smallest inductance whose own reactance meets the impedance requirement the DMC hands the
// MagneticAdviser: L_Z = Z/(2πf) at the LOWEST spec frequency (MKF :78-95, the same choke-only rule as
// before). Every advised choke must have |Z(f)| ≥ Z there (minimumImpedance is a designRequirement),
// so no compliant part has less inductance than L_Z. 0 when there are no impedance points.
double dmc_impedance_inductance(const std::vector<MAS::ImpedanceAtFrequency>& impedancePoints) {
    double lowestFreq = std::numeric_limits<double>::max();
    double zAtLowest = 0.0;
    for (const auto& pt : impedancePoints) {
        if (pt.get_frequency() < lowestFreq) {
            lowestFreq = pt.get_frequency();
            zAtLowest = impedance_magnitude(pt);
        }
    }
    return impedancePoints.empty() ? 0.0 : impedance_to_inductance(zAtLowest, lowestFreq);
}

}  // namespace

// ═══ dmc_required_inductance — the inductance that reaches the attenuation with this capacitance ═════════

double dmc_required_inductance(double targetAttenuationDb, double frequencyHz, double capacitanceF) {
    // The LC low-pass attenuates by |1 − ω²LC| (the load only adds to it), so above its resonance
    // ω²LC = 1 + 10^(A/20). The 40·log10(f/fc) slope drops the 1 and lands short of A (19.1 dB for 20).
    const double omega = 2.0 * M_PI * frequencyHz;
    return (1.0 + std::pow(10.0, targetAttenuationDb / 20.0)) / (omega * omega * capacitanceF);
}

// ═══ design_dmc — ported from MKF DifferentialModeChoke(json) ctor (:14) + process_design_requirements
// (:37). The inductance requirement comes from minimumImpedance (L at the LOWEST spec frequency) or a
// direct minimumInductance; diagnostics mirror the calculate_dmc_inputs dmcDiagnostics block. ═════════

namespace {
void read_winding_currents(const json& spec, DmcDesign& d) {
    if (spec.contains("peakCurrent")) d.peakCurrent = spec.at("peakCurrent").get<double>();
    if (spec.contains("currentRippleRatio")) d.currentRippleRatio = spec.at("currentRippleRatio").get<double>();
    if (d.peakCurrent && spec.contains("currentRippleRatio"))
        throw std::invalid_argument("DMC: state peakCurrent or currentRippleRatio, not both (each sets the ripple)");
    if (spec.contains("neutralCurrent")) {
        if (d.configuration != "threePhaseWithNeutral")
            throw std::invalid_argument("DMC: neutralCurrent needs the threePhaseWithNeutral configuration, not " + d.configuration);
        d.neutralCurrent = spec.at("neutralCurrent").get<double>();
    }
}
}  // namespace

DmcDesign design_dmc(const json& spec) {
    // MKF ctor's explicit required-field guards (clearer than a bare j.at()).
    for (const char* k : {"lineFrequency", "inputVoltage", "operatingCurrent", "ambientTemperature"})
        if (!spec.contains(k))
            throw std::invalid_argument(std::string("design_dmc: '") + k + "' is required");

    DmcDesign d{};
    d.inputVoltage = PEAS::resolve_dimensional_values(spec.at("inputVoltage"));
    d.operatingCurrent = spec.at("operatingCurrent").get<double>();
    d.lineFrequency = spec.at("lineFrequency").get<double>();
    d.ambientTemperature = spec.at("ambientTemperature").get<double>();
    if (spec.contains("switchingFrequency"))
        d.switchingFrequency = spec.at("switchingFrequency").get<double>();
    d.configuration = parse_configuration(spec);           // raw schema string, validated
    d.numberOfWindings = windings_for(d.configuration);
    read_winding_currents(spec, d);

    for (const char* gap : {"maximumDcResistance", "maximumCoreTemperatureRise"})
        if (spec.contains(gap))
            throw std::invalid_argument(std::string("design_dmc: ") + gap +
                                        " cannot be honoured: MAS designRequirements has no field for it (a MAS schema gap — the limit belongs to the "
                                    "magnetic design, and the MAS Inputs this call returns cannot carry it)");
    if (d.operatingCurrent <= 0)
        throw std::invalid_argument("design_dmc: operatingCurrent must be > 0");
    if (d.lineFrequency <= 0)
        throw std::invalid_argument("design_dmc: lineFrequency must be > 0");
    if (spec.contains("switchingFrequency") && d.switchingFrequency <= 0)
        throw std::invalid_argument("design_dmc: switchingFrequency must be > 0 when supplied");
    if (spec.contains("filterCapacitance")) {
        d.filterCapacitance = spec.at("filterCapacitance").get<double>();
        if (*d.filterCapacitance <= 0)
            throw std::invalid_argument("design_dmc: filterCapacitance must be > 0 when supplied");
    }

    // Impedance spec → points + diagnostics + the choke-ONLY L_min (Z/(2πf) at the lowest spec
    // frequency, MKF :78-95). The points are ALWAYS kept: they feed the CoreAdviser's complex-
    // permeability scoring in build_dmc_inputs regardless of which formula ends up sizing the choke.
    // NOT an else-if against minimumInductance: an EMPTY minimumImpedance array (a UI serializing its
    // blank impedance table) must never shadow a supplied minimumInductance.
    double chokeOnlyInductance = 0.0;   // Z/(2πf) at the lowest point; 0 when no impedance points
    if (spec.contains("minimumImpedance")) {
        double lowestFreq = std::numeric_limits<double>::max();
        double highestFreq = 0.0;
        double zAtLowest = 0.0;
        for (const auto& item : spec.at("minimumImpedance")) {
            d.impedancePoints.push_back(impedance_point_from_spec(item, "design_dmc"));
            const double f = d.impedancePoints.back().get_frequency();
            const double z = impedance_magnitude(d.impedancePoints.back());
            if (f < lowestFreq) { lowestFreq = f; zAtLowest = z; }
            if (f > highestFreq) highestFreq = f;
        }
        if (!d.impedancePoints.empty()) {
            chokeOnlyInductance = dmc_impedance_inductance(d.impedancePoints);
            d.computedMinFrequency = lowestFreq;
            d.computedMaxFrequency = highestFreq;
            d.computedImpedanceAtMinFreq = zAtLowest;
        }
    }

    // Inductance requirement. With a filterCapacitance the LC cutoff gives one bound (ABT #78 b: the
    // SAME inductance propose_dmc_design synthesises); the impedance points give another, because
    // build_dmc_inputs hands them to the MagneticAdviser as minimumImpedance, which it enforces on
    // the choke ALONE: |Z_choke(f)| ≥ Z. The requirement is the stricter of the two. Taking only the
    // LC value (as before) emitted a self-contradictory MAS designRequirements — e.g. the wizard
    // default (230 V, 3 A, 1 µF, 450 Ω @ 150 kHz) asked for L ≥ 6.6 µH AND |Z| ≥ 450 Ω (≥ 477 µH) —
    // and the excitation simulated at 6.6 µH (8.9 A pk-pk ripple) belonged to no compliant choke.
    // With no cap the choke IS the whole filter, so the impedance bound alone stands.
    d.computedInductance = chokeOnlyInductance;
    // An attenuation is required only where the spec states one (impedance points, targetAttenuation).
    d.attenuationTargets = stated_targets(spec, d.inputVoltage / d.operatingCurrent, d.impedancePoints);
    if (spec.contains("targetAttenuation") && !d.filterCapacitance)
        throw std::invalid_argument("design_dmc: targetAttenuation needs filterCapacitance — the LC filter's "
                                    "cutoff (L with that C) is what delivers the attenuation");
    if (d.filterCapacitance && !d.attenuationTargets.empty()) {
        const DmcAttenuationTarget target = most_demanding(d.attenuationTargets);
        d.computedInductance = std::max(
            d.computedInductance,
            dmc_required_inductance(target.attenuationDb, target.frequency, *d.filterCapacitance));
    }

    if (spec.contains("minimumInductance")) {
        d.minimumInductance = spec.at("minimumInductance").get<double>();
        if (*d.minimumInductance <= 0)
            throw std::invalid_argument("design_dmc: minimumInductance must be > 0");
        // An explicit L floor still raises the requirement if it is stricter (larger).
        d.computedInductance = std::max(d.computedInductance, *d.minimumInductance);
    }

    if (d.impedancePoints.empty() && !d.minimumInductance && !spec.contains("targetAttenuation"))
        throw std::invalid_argument(
            "design_dmc: needs an inductance target — supply minimumImpedance[] or minimumInductance "
            "(help-mode wizards call propose_dmc_design first, then re-call with the proposed L)");

    return d;
}

// ═══ build_dmc_inputs — shared filter-choke requirements (subApplication=differentialModeNoiseFiltering,
// topology=DIFFERENTIAL_MODE_CHOKE — MKF DMC DID set the topology, unlike CMC) + the analytical DMC
// operating point. ════════════════════════════════════════════════════════════════════════════════════

namespace {
MAS::OperatingPoint dmc_excitation(const DmcDesign& d, double inductance) {
    const double notStated = std::numeric_limits<double>::quiet_NaN();
    return analytical::analytical_differential_mode_choke(
        inductance, d.operatingCurrent, d.lineFrequency, d.switchingFrequency, analytical_config(d.configuration),
        d.peakCurrent.value_or(notStated), d.ambientTemperature, d.currentRippleRatio, d.neutralCurrent.value_or(notStated));
}
}  // namespace

MAS::Inputs build_dmc_inputs(const DmcDesign& d) {
    if (d.computedInductance <= 0)
        throw std::invalid_argument("build_dmc_inputs: resolved DM inductance must be > 0");

    MAS::DimensionWithTolerance lmSpec;
    lmSpec.set_minimum(d.computedInductance);   // MKF emitted L_min un-rounded

    MAS::DesignRequirements dr = filter_choke_requirements(
        "differentialModeNoiseFiltering", MAS::Topology::DIFFERENTIAL_MODE_CHOKE,
        d.numberOfWindings, lmSpec, d.impedancePoints);

    // MKF require_input parity: the ripple spectrum is meaningless without the real switching
    // frequency — modelling it at 50/60 Hz would silently hand the adviser a wrong excitation.
    if (d.switchingFrequency <= 0)
        throw std::invalid_argument(
            "build_dmc_inputs: switchingFrequency is required (it sets the ripple spectrum the "
            "MagneticAdviser sizes core loss on)");

    return make_inputs(std::move(dr), dmc_excitation(d, d.computedInductance));
}

// ═══ propose_dmc_design — analytical LC sizing, ported from MKF propose_design (:675) MINUS the ngspice
// verification block (that lives with the other ngspice sims). ═══════════════════════════════════════

json propose_dmc_design(const json& spec) {
    DmcDesign d = ([&] {
        // propose runs BEFORE an inductance target exists (help mode), so bypass design_dmc's
        // "need a target" guard by parsing the common fields directly here.
        for (const char* k : {"lineFrequency", "inputVoltage", "operatingCurrent", "ambientTemperature"})
            if (!spec.contains(k))
                throw std::invalid_argument(std::string("propose_dmc_design: '") + k + "' is required");
        DmcDesign r{};
        r.inputVoltage = PEAS::resolve_dimensional_values(spec.at("inputVoltage"));
        r.operatingCurrent = spec.at("operatingCurrent").get<double>();
        r.lineFrequency = spec.at("lineFrequency").get<double>();
        r.ambientTemperature = spec.at("ambientTemperature").get<double>();
        if (spec.contains("switchingFrequency")) r.switchingFrequency = spec.at("switchingFrequency").get<double>();
        r.configuration = parse_configuration(spec);       // raw schema string, validated
        r.numberOfWindings = windings_for(r.configuration);
        read_winding_currents(spec, r);
        if (spec.contains("minimumImpedance"))
            for (const auto& item : spec.at("minimumImpedance"))
                r.impedancePoints.push_back(impedance_point(
                    item.at("frequency").get<double>(), item.at("impedance").get<double>()));
        return r;
    })();
    if (d.operatingCurrent <= 0)
        throw std::invalid_argument("propose_dmc_design: operatingCurrent must be > 0");

    const double loadImpedance = d.inputVoltage / d.operatingCurrent;

    // The most demanding stated requirement; satisfying it satisfies every other one. (Deviates from MKF, which
    // took minImpedance->front() — an order-dependent pick.) Without a requirement there is nothing to size for.
    d.attenuationTargets = stated_targets(spec, loadImpedance, d.impedancePoints);
    if (d.attenuationTargets.empty())
        throw std::invalid_argument(
            "propose_dmc_design: no attenuation is required — supply targetAttenuation[] {frequency, attenuation} "
            "or minimumImpedance[] {frequency, impedance}");
    const DmcAttenuationTarget target = most_demanding(d.attenuationTargets);
    const double targetAttenuation = target.attenuationDb;
    // The L·C the requirement needs.
    const double inductanceTimesCapacitance = dmc_required_inductance(targetAttenuation, target.frequency, 1.0);

    // Choose a practical capacitance (MKF :700-714): default via a 470 µH target inductance, clamped
    // to [100 nF, 10 µF], overridden by an explicit filterCapacitance.
    double capacitance = spec.value("filterCapacitance", 0.0);
    if (capacitance <= 0) {
        const double targetInductance = 470e-6;
        capacitance = inductanceTimesCapacitance / targetInductance;
        capacitance = std::min(std::max(capacitance, 100e-9), 10e-6);
    }

    double inductance = inductanceTimesCapacitance / capacitance;

    // The proposed choke must also meet the impedance requirement design_dmc puts in the MAS
    // designRequirements (minimumImpedance, enforced by the MagneticAdviser on the choke alone):
    // L ≥ L_Z = Z/(2πf). This L is what the help-mode wizard simulates to build the winding
    // excitation, so it sets the ripple. In the LC deck (noise source V_n at f into L, then C ∥ R_load)
    // the choke carries i_ripple = V_n/|jωL + (R_load ∥ 1/jωC)| ≈ V_n/(2πf·L) once 2πfL ≫ 1/(2πfC):
    // a choke sized only by the LC cutoff (6.6 µH for the wizard default: 23 V at 150 kHz through
    // 6.2 Ω → 8.9 A pk-pk) is rejected by the impedance requirement (450 Ω ⇒ L ≥ 477 µH), whose
    // ripple is V_n/Z ≈ 23 V/450 Ω ≈ 0.1 A pk-pk. Proposing max(L_LC, L_Z) keeps the simulated
    // excitation the one a compliant choke actually carries. The capacitance is kept: a larger L
    // only lowers the cutoff, so the attenuation target is still met (cutoffFrequency below reports
    // the realised pair).
    if (const double impedanceInductance = dmc_impedance_inductance(d.impedancePoints);
        impedanceInductance > inductance)
        inductance = impedanceInductance;

    if (spec.contains("minimumInductance")) {
        const double minL = spec.at("minimumInductance").get<double>();
        if (minL > inductance) {
            capacitance *= inductance / minL;   // the same L·C
            inductance = minL;
        }
    }
    const double cutoffFrequency = 1.0 / (2.0 * M_PI * std::sqrt(inductance * capacitance));

    // The peak the sizing stores energy at is the excitation's own (ABT #3976): the line winding's.
    if (!(d.switchingFrequency > 0))
        throw std::invalid_argument("propose_dmc_design: switchingFrequency is required (the ripple is part of the peak current)");
    const double peakCurrent = dmc_excitation(d, inductance).get_excitations_per_winding().at(0)
                                   .get_current().value().get_processed().value().get_peak().value();
    const double energyStorage = 0.5 * inductance * peakCurrent * peakCurrent;

    return json{
        {"inductance", inductance},
        {"inductance_uH", inductance * 1e6},
        {"capacitance", capacitance},
        {"capacitance_nF", capacitance * 1e9},
        {"cutoffFrequency", cutoffFrequency},
        {"cutoffFrequency_kHz", cutoffFrequency / 1e3},
        {"targetAttenuation_dB", targetAttenuation},
        {"peakCurrent", peakCurrent},
        {"energyStorage_mJ", energyStorage * 1e3},
        {"configuration", d.configuration},
        {"numberOfWindings", d.numberOfWindings},
    };
}

} // namespace Kirchhoff
