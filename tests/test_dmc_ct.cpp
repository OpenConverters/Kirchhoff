// Differential-mode choke + current-transformer designers — the requirement-synthesis halves ported
// from MKF converter_models/{DifferentialModeChoke,CurrentTransformer}.{h,cpp} (deleted in 3e0261fd),
// built on the SHARED ChokeDesign core (impedance_to_inductance / filter_choke_requirements / make_inputs)
// alongside CMC. Covers the Kirchhoff::api facade (design_dmc / propose_dmc_design /
// design_current_transformer / design_magnetic_inputs) and MKF design-requirements parity.

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "Dmc.hpp"
#include "CurrentTransformer.hpp"
#include "ChokeDesign.hpp"
#include "KirchhoffApi.hpp"
#include "NgspiceRunner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <regex>
#include <string>

using json = nlohmann::json;
using Catch::Approx;

namespace {

// DmcWizard flat aux payload, impedance (help) mode.
json dmc_spec() {
    return json{
        {"configuration", "singlePhase"}, {"inputVoltage", 230.0}, {"operatingCurrent", 8.0},
        {"lineFrequency", 50.0},          {"switchingFrequency", 100000.0},
        {"ambientTemperature", 40.0},
        {"minimumImpedance", json::array({{{"frequency", 150000.0}, {"impedance", 800.0}},
                                          {{"frequency", 500000.0}, {"impedance", 1500.0}}})},
    };
}

// process_current_transformer flat payload. turnsRatio is MKF's Np/Ns factor mapping primary→secondary
// current (I_sec = I_pri·turnsRatio); a 1:100 step-down CT is turnsRatio = 0.01.
json ct_spec() {
    return json{
        {"waveformLabel", "sinusoidal"}, {"maximumPrimaryCurrentPeak", 20.0},
        {"frequency", 100000.0},         {"turnsRatio", 0.01},
        {"burdenResistor", 10.0},        {"ambientTemperature", 25.0},
    };
}

} // namespace

TEST_CASE("design_dmc: L_min taken at the LOWEST impedance-spec frequency (MKF parity)", "[dmc][design]") {
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(dmc_spec());
    // MKF sizes L_min from Z at the LOWEST frequency (150 kHz, 800 Ω) — NOT the max-L rule CMC uses.
    CHECK(d.computedInductance == Approx(Kirchhoff::impedance_to_inductance(800.0, 150000.0)));
    CHECK(d.computedMinFrequency == Approx(150000.0));
    CHECK(d.computedMaxFrequency == Approx(500000.0));
    CHECK(d.computedImpedanceAtMinFreq == Approx(800.0));
    CHECK(d.numberOfWindings == 1);   // singlePhase
    CHECK(d.impedancePoints.size() == 2);
}

TEST_CASE("design_dmc: winding count from configuration; minimumInductance mode", "[dmc][design]") {
    json spec = dmc_spec();
    spec["configuration"] = "threePhaseWithNeutral";
    spec.erase("minimumImpedance");
    spec["minimumInductance"] = 1.2e-3;
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    CHECK(d.numberOfWindings == 4);
    CHECK(d.computedInductance == Approx(1.2e-3));
    CHECK(d.impedancePoints.empty());
}

TEST_CASE("design_dmc throws when no inductance target is derivable", "[dmc][design]") {
    json spec = dmc_spec();
    spec.erase("minimumImpedance");   // no minimumInductance either
    CHECK_THROWS(Kirchhoff::design_dmc(spec));
    json missing = dmc_spec();
    missing.erase("operatingCurrent");
    CHECK_THROWS(Kirchhoff::design_dmc(missing));
}

TEST_CASE("design_dmc: an EMPTY minimumImpedance array never shadows minimumInductance", "[dmc][design]") {
    // The UI serializes its blank impedance table as [] — the supplied minimumInductance must win.
    json spec = dmc_spec();
    spec["minimumImpedance"] = json::array();
    spec["minimumInductance"] = 1.2e-3;
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    CHECK(d.computedInductance == Approx(1.2e-3));
    CHECK(d.impedancePoints.empty());
    // Both modes populated → the stricter (larger) bound wins.
    json both = dmc_spec();   // impedance mode gives 0.849 mH at 150 kHz / 800 Ω
    both["minimumInductance"] = 5e-3;
    CHECK(Kirchhoff::design_dmc(both).computedInductance == Approx(5e-3));
}

TEST_CASE("design_dmc: a filterCapacitance switches the requirement to the LC inductance (ABT #78 b)",
          "[dmc][design]") {
    // A real DM EMI filter is an LC low-pass. When the design pairs the choke with a cap, the choke
    // must be sized by the LC cutoff — the SAME inductance propose_dmc_design synthesises — not by its
    // own reactance (Z/(2πf)), which would over-design it by ~70× and disagree with the ngspice sim.
    json spec = dmc_spec();
    spec["filterCapacitance"] = 1e-6;
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);

    const double chokeOnly = Kirchhoff::impedance_to_inductance(800.0, 150000.0);  // the OLD value
    const double proposedL = Kirchhoff::propose_dmc_design(spec)["inductance"].get<double>();
    CHECK(d.computedInductance == Approx(proposedL));       // design == propose (advise == verify)
    // The requirement is the stricter of the LC-filter inductance (WITH this cap) and the choke-only
    // impedance inductance, because the impedance points also reach the MagneticAdviser as
    // minimumImpedance, which it enforces on the choke alone. Both terms are computed explicitly here:
    // the LC term from the cap (binding point = lowest required cutoff, A = 20·log10(Z/R_load)).
    const double loadImpedance = 230.0 / 8.0;
    double lcInductance = 0.0;
    double lowestCutoff = std::numeric_limits<double>::max();
    for (const auto& [f, z] : {std::pair{150000.0, 800.0}, std::pair{500000.0, 1500.0}}) {
        const double atten = 20.0 * std::log10(z / loadImpedance);
        const double cutoff = f / std::pow(10.0, atten / 40.0);
        if (cutoff < lowestCutoff) {
            lowestCutoff = cutoff;
            lcInductance = 1.0 / (4.0 * M_PI * M_PI * cutoff * cutoff * 1e-6);
        }
    }
    REQUIRE(lcInductance > 0.0);
    CHECK(d.computedInductance == Approx(std::max(lcInductance, chokeOnly)).epsilon(1e-9));
    CHECK(d.impedancePoints.size() == 2);                   // points survive as CoreAdviser metadata
    CHECK(d.computedImpedanceAtMinFreq == Approx(800.0));   // diagnostics still describe the spec

    // The help-mode wizard re-sends propose's L as minimumInductance alongside the cap — same result.
    json help = spec;
    help["minimumInductance"] = proposedL;
    CHECK(Kirchhoff::design_dmc(help).computedInductance == Approx(proposedL));

    // An explicit L floor stricter than the LC value still wins (a caller demanding more inductance).
    json floored = spec;
    floored["minimumInductance"] = 10.0 * chokeOnly;
    CHECK(Kirchhoff::design_dmc(floored).computedInductance == Approx(10.0 * chokeOnly));

    // No cap → the choke IS the whole filter, so the choke-only bound is unchanged.
    CHECK(Kirchhoff::design_dmc(dmc_spec()).computedInductance == Approx(chokeOnly));
}

TEST_CASE("DMC help mode: the proposed inductance meets the impedance requirement, so the simulated "
          "ripple is the one a compliant choke carries", "[dmc][propose][excitation]") {
    // The DmcWizard default, help mode: 230 V, 3 A (R_load = 76.7 Ω), 1 µF, 20 dB at 150 kHz over the
    // 50 Ω LISN → |Z| ≥ 50·(10 − 1) = 450 Ω. The LC cutoff alone sizes 6.6 µH, but build_dmc_inputs
    // hands the 450 Ω point to the MagneticAdviser as minimumImpedance, which it enforces on the choke
    // alone: L ≥ 450/(2π·150 kHz) = 477 µH. Before the fix the wizard simulated the 6.6 µH choke
    // (8.9 A pk-pk ripple at 150 kHz) while the adviser could only accept ≥ 477 µH chokes, whose ripple
    // is ~V_n/Z — no compliant design existed for that excitation.
    json spec = {{"configuration", "singlePhaseBalanced"}, {"inputVoltage", {{"nominal", 230.0}, {"tolerance", 0.1}}},
                 {"operatingCurrent", 3.0}, {"lineFrequency", 50.0}, {"switchingFrequency", 100000.0},
                 {"ambientTemperature", 25.0}, {"filterCapacitance", 1e-6},
                 {"minimumImpedance", json::array({{{"frequency", 150000.0}, {"impedance", 450.0}}})}};
    const double impedanceL = Kirchhoff::impedance_to_inductance(450.0, 150000.0);   // 477 µH
    const double lcL = Kirchhoff::dmc_required_inductance(20.0 * std::log10(450.0 / (230.0 / 3.0)), 150000.0, 1e-6);
    REQUIRE(lcL < impedanceL);   // the premise: the LC bound is the weaker one here (6.6 µH)

    json p = Kirchhoff::propose_dmc_design(spec);
    const double L = p["inductance"].get<double>();
    CHECK(L == Approx(impedanceL));
    CHECK(p["capacitance"].get<double>() == Approx(1e-6));                       // the user's cap is kept
    CHECK(p["cutoffFrequency"].get<double>()
          == Approx(1.0 / (2.0 * M_PI * std::sqrt(L * 1e-6))).epsilon(1e-9));   // the realised pair

    // design_dmc emits the same, self-consistent requirement with or without the re-sent L.
    CHECK(Kirchhoff::design_dmc(spec).computedInductance == Approx(impedanceL));
    json help = spec;
    help["minimumInductance"] = L;
    MAS::Inputs in = Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(help));
    CHECK(in.get_design_requirements().get_magnetizing_inductance().get_minimum().value() == Approx(impedanceL));

    // The excitation the wizard builds: the LC deck simulated with that L. The noise source is
    // 0.1·V_in = 23 V at 150 kHz; with 2πfL = 450 Ω ≫ 1/(2πfC) ≈ 1 Ω the choke takes almost all of it,
    // so i_pk ≈ 23 V / 450 Ω = 51 mA (≈ 0.1 A pk-pk) on the 3 A DC, and v_L ≈ 2πfL·i.
    json wf = json::parse(Kirchhoff::api::simulate_dmc_waveforms(spec.dump(), L, 1e-6));
    if (!wf.value("success", false)) {
        WARN("ngspice unavailable: " + wf.value("error", std::string("(no error)")));
        return;
    }
    const auto& row = wf["converterWaveforms"].at(0);
    const std::vector<double> i = row["inductorCurrent"].get<std::vector<double>>();
    const std::vector<double> v = row["inductorVoltage"].get<std::vector<double>>();
    const auto [iMin, iMax] = std::minmax_element(i.begin(), i.end());
    const auto [vMin, vMax] = std::minmax_element(v.begin(), v.end());
    const double iPeakToPeak = *iMax - *iMin;
    const double vAmplitude = (*vMax - *vMin) / 2.0;
    INFO("i pk-pk=" << iPeakToPeak << " v amp=" << vAmplitude);
    CHECK(iPeakToPeak == Approx(2.0 * 23.0 / 450.0).epsilon(0.05));                 // ≈ 2·V_n/Z
    CHECK(iPeakToPeak == Approx(2.0 * vAmplitude / (2.0 * M_PI * 150000.0 * L)).epsilon(0.05));  // Faraday
    CHECK(iPeakToPeak < 0.2);   // vs the 8.9 A pk-pk of the LC-only 6.6 µH choke
}

TEST_CASE("build_dmc_inputs requires the switching frequency (no silent lineFrequency ripple)",
          "[dmc][inputs]") {
    json spec = dmc_spec();
    spec.erase("switchingFrequency");
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);   // design itself is fine without it
    CHECK_THROWS(Kirchhoff::build_dmc_inputs(d));           // MKF require_input parity
}

TEST_CASE("build_dmc_inputs: MKF-parity design requirements", "[dmc][inputs]") {
    json spec = dmc_spec();
    spec["configuration"] = "threePhase";
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    MAS::Inputs in = Kirchhoff::build_dmc_inputs(d);
    const auto& dr = in.get_design_requirements();

    CHECK(dr.get_application() == std::string("interferenceSuppression"));
    CHECK(dr.get_sub_application() == std::string("differentialModeNoiseFiltering"));
    // DMC DID set the topology in MKF (unlike CMC) — MagneticFilterSaturation routes off it.
    CHECK(dr.get_topology() == MAS::Topology::DIFFERENTIAL_MODE_CHOKE);
    // 3 windings → 2 exactly-1:1 turns ratios, all-primary isolation.
    REQUIRE(dr.get_turns_ratios().size() == 2);
    for (const auto& tr : dr.get_turns_ratios()) CHECK(tr.get_nominal() == Approx(1.0));
    const auto sides = dr.get_isolation_sides();
    REQUIRE(sides.has_value());
    CHECK(sides->size() == 3);
    for (auto s : *sides) CHECK(s == MAS::IsolationSide::PRIMARY);
    // L_min bound, impedance points forwarded.
    CHECK(dr.get_magnetizing_inductance().get_minimum().value() == Approx(d.computedInductance));
    CHECK_FALSE(dr.get_magnetizing_inductance().get_nominal().has_value());
    REQUIRE(dr.get_minimum_impedance().has_value());
    CHECK(dr.get_minimum_impedance()->size() == 2);
    // One operating point, one excitation per winding.
    REQUIRE(in.get_operating_points().size() == 1);
    CHECK(in.get_operating_points()[0].get_excitations_per_winding().size() == 3);
}

TEST_CASE("dmc_required_inductance + propose_dmc_design synthesize a consistent LC pair", "[dmc][propose]") {
    // The filter attenuates by |1 − ω²LC|: L = (1 + 10^(A/20))/(ω²C) (Alf 2026-12-23; was the 40 dB/dec slope).
    const double L = Kirchhoff::dmc_required_inductance(40.0, 100000.0, 1e-6);
    const double fc = 100000.0 / std::sqrt(1.0 + std::pow(10.0, 40.0 / 20.0));
    CHECK(L == Approx(1.0 / (4.0 * M_PI * M_PI * fc * fc * 1e-6)));

    json spec = dmc_spec();
    spec.erase("minimumImpedance");   // help mode: no impedance target yet
    CHECK_THROWS(Kirchhoff::propose_dmc_design(spec));   // no requirement stated: nothing to size for
    spec["targetAttenuation"] = json::array({{{"frequency", 100000.0}, {"attenuation", 40.0}}});
    json p = Kirchhoff::propose_dmc_design(spec);
    CHECK(p["inductance"].get<double>() > 0.0);
    CHECK(p["capacitance"].get<double>() > 0.0);
    CHECK(p["numberOfWindings"].get<int>() == 1);
    CHECK(p["configuration"].get<std::string>() == "singlePhase");
    // Re-derive the cutoff and check the LC pair reproduces it: fc = 1/(2π√LC).
    const double Lp = p["inductance"].get<double>(), Cp = p["capacitance"].get<double>();
    const double fcPair = 1.0 / (2.0 * M_PI * std::sqrt(Lp * Cp));
    CHECK(fcPair == Approx(p["cutoffFrequency"].get<double>()).epsilon(1e-6));
}

TEST_CASE("propose_dmc_design targets the MOST DEMANDING impedance point, not the lowest-frequency one",
          "[dmc][propose]") {
    // Rload = 230/8 = 28.75 Ω. Point 1 (150 kHz, 30 Ω) needs ~0.37 dB → required fc ≈ 147 kHz.
    // Point 2 (500 kHz, 5000 Ω) needs 44.8 dB → required fc ≈ 37.9 kHz — the binding requirement.
    // A lowest-frequency (or MKF front()) pick would design to point 1 and miss point 2 by ~30 dB.
    json spec = dmc_spec();
    spec["minimumImpedance"] = json::array({{{"frequency", 150000.0}, {"impedance", 30.0}},
                                            {{"frequency", 500000.0}, {"impedance", 5000.0}}});
    json p = Kirchhoff::propose_dmc_design(spec);
    const double expectedAtten = 20.0 * std::log10(5000.0 / 28.75);
    CHECK(p["targetAttenuation_dB"].get<double>() == Approx(expectedAtten).epsilon(1e-6));
    const double expectedCutoff = 500000.0 / std::sqrt(1.0 + std::pow(10.0, expectedAtten / 20.0));
    CHECK(p["cutoffFrequency"].get<double>() == Approx(expectedCutoff).epsilon(1e-6));
    // The proposed LC pair meets BOTH points on the 40 dB/dec slope.
    const double fc = p["cutoffFrequency"].get<double>();
    CHECK(40.0 * std::log10(500000.0 / fc) >= expectedAtten - 1e-9);
    CHECK(40.0 * std::log10(150000.0 / fc) >= 20.0 * std::log10(30.0 / 28.75) - 1e-9);
}

TEST_CASE("design_current_transformer: MKF-parity requirements + sensing operating point", "[ct][inputs]") {
    MAS::Inputs in = Kirchhoff::design_current_transformer(ct_spec());
    const auto& dr = in.get_design_requirements();

    CHECK(dr.get_topology() == MAS::Topology::CURRENT_TRANSFORMER);
    REQUIRE(dr.get_turns_ratios().size() == 1);
    CHECK(dr.get_turns_ratios()[0].get_nominal() == Approx(0.01));   // full precision (float-noise trim only)
    CHECK(dr.get_magnetizing_inductance().get_minimum().value() == Approx(0.159155e-6));  // 1 % magnetizing (ABT #3977); was a fixed 1 uH
    const auto sides = dr.get_isolation_sides();
    REQUIRE(sides.has_value());
    REQUIRE(sides->size() == 2);
    CHECK((*sides)[0] == MAS::IsolationSide::PRIMARY);
    CHECK((*sides)[1] == MAS::IsolationSide::SECONDARY);
    // Primary + secondary excitations.
    REQUIRE(in.get_operating_points().size() == 1);
    const auto& op = in.get_operating_points()[0];
    REQUIRE(op.get_excitations_per_winding().size() == 2);
    CHECK(op.get_conditions().get_ambient_temperature() == Approx(25.0));
    // Secondary current = primary·turnsRatio (MKF multiply convention): 20 A × 0.01 = 0.2 A.
    auto secCur = op.get_excitations_per_winding()[1].get_current();
    REQUIRE(secCur.has_value());
    REQUIRE(secCur->get_processed().has_value());
    CHECK(secCur->get_processed()->get_peak().value() == Approx(20.0 * 0.01).epsilon(0.02));
}

// ABT #3976: one peak current: the sizing's is the excitation's, a stated one is the winding's peak, not the line's rms
// plus a ripple; the neutral carries as much as a phase unless stated.
TEST_CASE("DMC: the proposal's peak current is the excitation's; the neutral is a phase's (ABT #3976)", "[dmc][dmc-currents]") {
    auto peak = [](const MAS::Inputs& in, size_t winding) {
        return in.get_operating_points()[0].get_excitations_per_winding().at(winding).get_current()->get_processed()->get_peak().value(); };
    json spec = dmc_spec();
    spec["operatingCurrent"] = 3.0;
    for (std::optional<double> stated : {std::optional<double>{}, std::optional<double>{5.0}}) {
        if (stated) spec["peakCurrent"] = *stated;
        const double expected = stated.value_or(3.0 * std::sqrt(2.0) + 0.2 * 3.0);
        const json proposal = Kirchhoff::propose_dmc_design(spec);
        CHECK(proposal["peakCurrent"].get<double>() == Approx(expected).epsilon(0.005));
        CHECK(peak(Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(spec)), 0) == Approx(expected).epsilon(0.005));
    }
    spec["currentRippleRatio"] = 0.1;   // both state the ripple
    CHECK_THROWS(Kirchhoff::design_dmc(spec));
    spec.erase("peakCurrent");
    CHECK(Kirchhoff::propose_dmc_design(spec)["peakCurrent"].get<double>() == Approx(3.0 * std::sqrt(2.0) + 0.3).epsilon(0.005));
    spec.erase("currentRippleRatio");
    spec["peakCurrent"] = 4.0;   // below the line's own 4.24 A
    CHECK_THROWS(Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(spec)));
    spec.erase("peakCurrent");
    spec["neutralCurrent"] = 1.0;   // no neutral winding
    CHECK_THROWS(Kirchhoff::design_dmc(spec));
    spec.erase("neutralCurrent");
    spec["configuration"] = "threePhaseWithNeutral";
    const auto balanced = Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(spec));
    CHECK(peak(balanced, 3) == Approx(peak(balanced, 0)).epsilon(1e-6));
    spec["neutralCurrent"] = 1.0;
    CHECK(peak(Kirchhoff::build_dmc_inputs(Kirchhoff::design_dmc(spec)), 3) == Approx(std::sqrt(2.0) + 0.6).epsilon(0.005));
}

// ABT #3977: Lm keeps the magnetizing current at the allowed part of the sensed one; it was a fixed 1 uH. Checked against
// the magnetizing current the operating point's own primary voltage drives through it.
TEST_CASE("design_current_transformer: Lm from the allowed magnetizing current (ABT #3977)", "[ct][ct-magnetizing]") {
    for (const char* label : {"sinusoidal", "unipolarRectangular", "unipolarTriangular"})
        for (double error : {0.01, 0.05}) {
            json spec = ct_spec();
            spec["waveformLabel"] = label;
            spec["maximumPrimaryCurrentPeak"] = 10.0;
            spec["frequency"] = 1000.0;
            spec["maximumDutyCycle"] = 0.5;
            if (error != 0.01) spec["maximumMagnetizingError"] = error;   // 1 % is the default
            const MAS::Inputs in = Kirchhoff::design_current_transformer(spec);
            const double lm = in.get_design_requirements().get_magnetizing_inductance().get_minimum().value();
            const auto wave = in.get_operating_points()[0].get_excitations_per_winding()[0].get_voltage()->get_waveform().value();
            const auto v = wave.get_data();
            const auto t = wave.get_time().value();
            double flux = 0.0, highest = 0.0, lowest = 0.0;
            for (size_t i = 1; i < v.size(); ++i) {
                flux += 0.5 * (v[i] + v[i - 1]) * (t[i] - t[i - 1]);
                highest = std::max(highest, flux);
                lowest = std::min(lowest, flux);
            }
            const double peakFlux = std::string(label) == "sinusoidal" ? 0.5 * (highest - lowest) : highest;
            INFO(label << " " << error << ": Lm " << lm * 1e6 << " uH, magnetizing " << peakFlux / lm << " A of 10 A");
            CHECK(peakFlux / lm == Approx(error * 10.0).epsilon(0.02));
        }
    json bad = ct_spec();
    bad["maximumMagnetizingError"] = 0.0;
    CHECK_THROWS(Kirchhoff::design_current_transformer(bad));
}

TEST_CASE("design_current_transformer keeps fine step-down ratios intact", "[ct][inputs]") {
    // A 1:250 sensing CT: turnsRatio = 0.004. MKF's roundFloat(.., 2) collapsed this to a 0.0 turns-
    // ratio requirement (and 1:150 → 0.01, a 50% error); the requirement must carry the real ratio.
    json spec = ct_spec();
    spec["turnsRatio"] = 0.004;
    MAS::Inputs in = Kirchhoff::design_current_transformer(spec);
    CHECK(in.get_design_requirements().get_turns_ratios()[0].get_nominal()
          == Approx(0.004).epsilon(1e-9));
}

TEST_CASE("design_current_transformer rejects bad spec", "[ct][design]") {
    json bad = ct_spec();
    bad["turnsRatio"] = 0.0;
    CHECK_THROWS(Kirchhoff::design_current_transformer(bad));
    json unsup = ct_spec();
    unsup["waveformLabel"] = "bipolarRectangular";   // not a CT-supported label
    CHECK_THROWS(Kirchhoff::design_current_transformer(unsup));
    json missing = ct_spec();
    missing.erase("burdenResistor");
    CHECK_THROWS(Kirchhoff::design_current_transformer(missing));
}

TEST_CASE("api::design_dmc / design_current_transformer envelopes + schema-clean Inputs", "[dmc][ct][api]") {
    json dmcOut = json::parse(Kirchhoff::api::design_dmc(dmc_spec().dump()));
    REQUIRE(dmcOut.contains("inputs"));
    REQUIRE(dmcOut.contains("dmcDiagnostics"));
    CHECK_FALSE(dmcOut["inputs"].contains("dmcDiagnostics"));
    CHECK(dmcOut["inputs"]["designRequirements"]["subApplication"] == "differentialModeNoiseFiltering");
    CHECK(dmcOut["dmcDiagnostics"]["computedInductance"].get<double>() > 0.0);
    CHECK(dmcOut["dmcDiagnostics"]["numberWindings"].get<int>() == 1);

    json propose = json::parse(Kirchhoff::api::propose_dmc_design(dmc_spec().dump()));
    CHECK(propose["inductance"].get<double>() > 0.0);

    json ctOut = json::parse(Kirchhoff::api::design_current_transformer(ct_spec().dump()));
    CHECK(ctOut["designRequirements"]["turnsRatios"][0]["nominal"].get<double>() == Approx(0.01));
    CHECK(ctOut["operatingPoints"][0]["excitationsPerWinding"].size() == 2);

    // Errors surface as the facade's "Exception: " string.
    CHECK(Kirchhoff::api::design_dmc("{}").rfind("Exception: ", 0) == 0);
    CHECK(Kirchhoff::api::design_current_transformer("{}").rfind("Exception: ", 0) == 0);
}

TEST_CASE("api::design_magnetic_inputs routes the DMC + CT particular cases", "[dmc][ct][api]") {
    // DMC alias → bare MAS::Inputs identical to design_dmc's "inputs".
    json viaAlias = json::parse(Kirchhoff::api::design_magnetic_inputs("differential_mode_choke", dmc_spec().dump()));
    json viaDmc = json::parse(Kirchhoff::api::design_dmc(dmc_spec().dump()))["inputs"];
    CHECK(viaAlias == viaDmc);
    CHECK(json::parse(Kirchhoff::api::design_magnetic_inputs("dmc", dmc_spec().dump())) == viaAlias);

    // CT alias → bare MAS::Inputs.
    json ctAlias = json::parse(Kirchhoff::api::design_magnetic_inputs("current_transformer", ct_spec().dump()));
    CHECK(ctAlias["designRequirements"]["topology"] == "currentTransformer");
}

TEST_CASE("api::simulate_dmc_waveforms + verify_dmc_attenuation run the LC decks", "[dmc][api][ngspice]") {
    json spec = dmc_spec();   // has minimumImpedance at 150 kHz + 500 kHz
    Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    const double L = d.computedInductance;

    json wf = json::parse(Kirchhoff::api::simulate_dmc_waveforms(spec.dump(), L));
    json ver = json::parse(Kirchhoff::api::verify_dmc_attenuation(spec.dump(), L, 0.0));
    if (!wf.value("success", false)) {
        WARN("ngspice unavailable: " + wf.value("error", std::string("(no error)")));
        CHECK(wf.contains("error"));
        return;
    }
    // One waveform entry per spec frequency, each with a finite DM attenuation.
    REQUIRE(wf["converterWaveforms"].is_array());
    CHECK(wf["converterWaveforms"].size() == 2);
    for (const auto& cw : wf["converterWaveforms"]) {
        CHECK(cw["time"].is_array());
        CHECK(std::isfinite(cw["dmAttenuation"].get<double>()));
        // ONE canonical steady-state period at the row's frequency, starting at t = 0 (SimWindow.hpp).
        // The raw 20-period window starting mid-simulation made MKF's sampler throw "Error while sampling
        // waveform in point: 0" when the DMC wizard handed a row to it as one period.
        const double f = cw["frequency"].get<double>();
        const auto& t = cw["time"];
        REQUIRE(t.size() >= 2);
        CHECK(t.front().get<double>() == 0.0);
        CHECK(t.back().get<double>() == Approx(1.0 / f).epsilon(1e-9));
        for (const char* sig : {"inputVoltage", "outputVoltage", "inductorCurrent", "inductorVoltage"})
            CHECK(cw[sig].size() == t.size());
        // The winding voltage is the voltage ACROSS the choke: its DC mean is ~0 (not the 230 V rail) and
        // its AC amplitude is omega*L*I_ac of the inductor current (the 10 mOhm ESR is outside the choke).
        auto ac_amp_and_mean = [](const json& v) {
            std::vector<double> x = v.get<std::vector<double>>();
            double mean = 0; for (double e : x) mean += e; mean /= x.size();
            double mx = -1e300, mn = 1e300; for (double e : x) { mx = std::max(mx, e); mn = std::min(mn, e); }
            return std::pair<double, double>{(mx - mn) / 2.0, mean};
        };
        const auto [vAmp, vMean] = ac_amp_and_mean(cw["inductorVoltage"]);
        const auto [iAmp, iMean] = ac_amp_and_mean(cw["inductorCurrent"]);
        INFO("f=" << f << " vAmp=" << vAmp << " vMean=" << vMean << " iAmp=" << iAmp << " iMean=" << iMean);
        CHECK(std::abs(vMean) < 0.05 * vAmp);
        CHECK(vAmp == Approx(2.0 * M_PI * f * L * iAmp).epsilon(0.05));
    }
    // verify returns one row per test point; with ngspice available every row must be a REAL
    // measurement (simulated:true) of the SAME filter, and this spec comfortably passes both points
    // (theoretical 47/68 dB vs required 28.9/34.3 dB).
    REQUIRE(ver.is_array());
    CHECK(ver.size() == 2);
    for (const auto& r : ver) {
        CHECK(r["simulated"].get<bool>());
        CHECK(std::isfinite(r["measuredAttenuation"].get<double>()));
        CHECK(r["passed"].get<bool>());
        CHECK(r["message"].get<std::string>().find("kHz") != std::string::npos);
    }
}

TEST_CASE("a proposed DMC filter reaches the attenuation asked for, and the check is strict", "[dmc][propose][verify][ngspice]") {
    if (!Kirchhoff::ngspice_in_process_available()) { WARN("no libngspice"); return; }
    for (double attenuation : {6.0, 20.0, 40.0, 60.0})
        for (double frequency : {150e3, 1e6})
            for (double current : {0.5, 20.0}) {
                INFO(attenuation << " dB at " << frequency << " Hz, " << current << " A");
                json spec = dmc_spec();
                spec.erase("minimumImpedance");
                spec["operatingCurrent"] = current;
                spec["targetAttenuation"] = json::array({{{"frequency", frequency}, {"attenuation", attenuation}}});
                const json p = Kirchhoff::propose_dmc_design(spec);
                const double L = p.at("inductance").get<double>();
                spec["filterCapacitance"] = p.at("capacitance");
                const Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
                CHECK(d.computedInductance == Approx(L));

                const json rows = Kirchhoff::verify_dmc_attenuation(d, L, 0.0);
                REQUIRE(rows.size() == 1);
                CHECK(rows[0].at("simulated").get<bool>());
                CHECK(rows[0].at("requiredAttenuation").get<double>() == Approx(attenuation));
                CHECK(rows[0].at("measuredAttenuation").get<double>() >= attenuation);
                // The simulator and the formula agree to a hundredth of a dB or so.
                CHECK(rows[0].at("measuredAttenuation").get<double>() ==
                      Approx(rows[0].at("theoreticalAttenuation").get<double>()).margin(0.02));
                CHECK(rows[0].at("passed").get<bool>());
                // Below the requirement is a fail, however close (the check used to pass at 90 % of the dB). At 20 A the
                // load's own damping adds attenuation, and the smaller choke can still meet it.
                if (current < 1.0) CHECK_FALSE(Kirchhoff::verify_dmc_attenuation(d, 0.9 * L, 0.0)[0].at("passed").get<bool>());
            }
}

TEST_CASE("the DMC check refuses when no attenuation is required, and a stated inductance is not raised",
          "[dmc][design][verify]") {
    json spec = dmc_spec();
    spec.erase("minimumImpedance");
    spec["minimumInductance"] = 10e-6;
    spec["filterCapacitance"] = 1e-6;
    const Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    CHECK(d.computedInductance == Approx(10e-6));   // was raised for an attenuation nobody asked for
    CHECK_THROWS(Kirchhoff::verify_dmc_attenuation(d, 10e-6, 0.0));
}

TEST_CASE("api::generate_dmc_ngspice_circuit returns the LC deck as netlist text", "[dmc][api][netlist]") {
    // The wizard's SPICE button: the deck simulate_dmc_waveforms runs, at the first test frequency (the
    // first impedance requirement) with the designed inductance — not the design JSON.
    json spec = dmc_spec();
    spec["filterCapacitance"] = 1e-6;
    const std::string net = Kirchhoff::api::generate_dmc_ngspice_circuit(spec.dump());
    INFO(net);
    REQUIRE(net.rfind("Exception", 0) != 0);
    CHECK(std::regex_search(net, std::regex(R"(^\s*\.tran\b)", std::regex::multiline)));
    CHECK(std::regex_search(net, std::regex(R"(^\s*\.end\b)", std::regex::multiline)));
    CHECK(net.find("@ 150 kHz") != std::string::npos);
    CHECK(std::regex_search(net, std::regex(R"(^Cfilt filter_out 0 1\.0+e-06)", std::regex::multiline)));
    const Kirchhoff::DmcDesign d = Kirchhoff::design_dmc(spec);
    std::smatch m;
    REQUIRE(std::regex_search(net, m, std::regex(R"(^Ldmc \S+ \S+ (\S+))", std::regex::multiline)));
    CHECK(std::stod(m[1]) == Approx(d.computedInductance).epsilon(1e-6));
    // A spec with no inductance target is an error, not a made-up choke.
    CHECK(Kirchhoff::api::generate_dmc_ngspice_circuit("{}").rfind("Exception: ", 0) == 0);
}
