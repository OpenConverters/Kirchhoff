// Advanced-path verification — KH honors PEAS pins already present in the spec/TAS, reproducing MKF's
// Advanced<Name> reference-design flow (AdvancedFlyback/AdvancedLlc take desiredInductance,
// desiredTurnsRatios, desiredResonant{Inductance,Capacitance} as constraints and size the rest around them).
//
// The user's question: "Advanced is supposed to be supported by current KH when we already pass a TAS with
// some PEAS already defined, right?" — this test answers it concretely: pinning magnetizingInductance /
// turnsRatios / resonant Lr,Cr in the design requirements flows through design_<topo> into the assembled
// TAS's magnetic MAS::Inputs, verbatim.

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "Kirchhoff.hpp"
#include "Dimension.hpp"       // PEAS::resolve_dimensional_values (typed DimensionWithTolerance overload)
#include "DimensionJson.hpp"   // PEAS::resolve_dimensional_values (nlohmann::json overload, for raw-json caps)

#include <cmath>
#include <string>

using json = nlohmann::json;

namespace {

json spec_for(double vin, double vout, double power, double fsw, double eta = 1.0) {
    json s;
    s["designRequirements"]["efficiency"] = eta;
    s["designRequirements"]["inputVoltage"] = {{"minimum", vin * 0.9}, {"nominal", vin}, {"maximum", vin * 1.1}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({ {{"name", "out"}, {"voltage", {{"nominal", vout}}}} });
    s["operatingPoints"] = json::array({ {{"inputVoltage", vin}, {"outputs", json::array({{{"power", power}}})}} });
    return s;
}

// Resolve the magnetizing inductance the assembled TAS carries for the named magnetic.
double tas_magnetizing_inductance(const json& tas, const std::string& name) {
    for (const auto& m : Kirchhoff::topology_waveforms(tas))
        if (m.name == name)
            return PEAS::resolve_dimensional_values(m.inputs.get_design_requirements().get_magnetizing_inductance());
    throw std::runtime_error("magnetic '" + name + "' not in TAS");
}

double tas_turns_ratio(const json& tas, const std::string& name, size_t idx) {
    for (const auto& m : Kirchhoff::topology_waveforms(tas)) {
        if (m.name != name) continue;
        const auto& trs = m.inputs.get_design_requirements().get_turns_ratios();
        REQUIRE(idx < trs.size());
        return PEAS::resolve_dimensional_values(trs.at(idx));
    }
    throw std::runtime_error("magnetic '" + name + "' not in TAS");
}

}  // namespace

TEST_CASE("advanced: flyback honors pinned inductance + turns ratio", "[advanced][flyback]") {
    const double pinnedL = 220e-6, pinnedN = 3.5;
    json spec = spec_for(48, 12, 30, 100000);
    spec["designRequirements"]["magnetizingInductance"]["nominal"] = pinnedL;
    spec["designRequirements"]["turnsRatios"] = json::array({ {{"nominal", pinnedN}} });

    json tas = Kirchhoff::build_flyback_tas(Kirchhoff::design_flyback(spec));
    CHECK(tas_magnetizing_inductance(tas, "T1") == Catch::Approx(pinnedL).epsilon(1e-6));
    CHECK(tas_turns_ratio(tas, "T1", 0) == Catch::Approx(pinnedN).epsilon(1e-6));
}

TEST_CASE("advanced: LLC honors pinned magnetizing inductance", "[advanced][llc]") {
    const double pinnedLm = 600e-6;
    json spec = spec_for(400, 12, 120, 100000);
    spec["designRequirements"]["magnetizingInductance"]["nominal"] = pinnedLm;

    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec));
    CHECK(tas_magnetizing_inductance(tas, "T1") == Catch::Approx(pinnedLm).epsilon(1e-6));
}

TEST_CASE("advanced: LLC honors pinned resonant Lr (and Cr)", "[advanced][llc]") {
    const double pinnedLr = 33e-6, pinnedCr = 22e-9;
    json spec = spec_for(400, 12, 120, 100000);
    spec["designRequirements"]["desiredResonantInductance"]["nominal"] = pinnedLr;
    spec["designRequirements"]["desiredResonantCapacitance"]["nominal"] = pinnedCr;
    // This tank needs more than the default 200 kHz to regulate the whole 360-440 V range with one turns ratio (ABT #4006).
    spec["config"]["resonantBandMax"] = 300e3;

    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec));
    // The pinned inductance is the whole tank's: the transformer's leakage and the separate inductor "Lr" (ABT #4227).
    double leakage = -1.0;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").contains("components"))
            for (const auto& c : st.at("circuit").at("components"))
                if (c.at("name") == "T1")
                    leakage = c.at("data").at("inputs").at("designRequirements").at("leakageInductance").at(0).at("nominal").get<double>();
    CHECK(leakage > 0.0);
    CHECK(tas_magnetizing_inductance(tas, "Lr") + leakage == Catch::Approx(pinnedLr).epsilon(1e-6));

    // Cr surfaces as the role="resonant" capacitor's designRequirements.capacitance — walk the circuit.
    double crFound = -1;
    for (const auto& st : tas.at("topology").at("stages")) {
        if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
        for (const auto& c : st.at("circuit").at("components")) {
            if (!c.contains("data") || !c.at("data").is_object()) continue;
            const auto& data = c.at("data");
            if (!data.contains("inputs") || !data.at("inputs").is_object()) continue;
            const auto& in = data.at("inputs");
            if (!in.contains("designRequirements") || !in.at("designRequirements").contains("capacitance")) continue;
            double cap = PEAS::resolve_dimensional_values(in.at("designRequirements").at("capacitance"));
            if (std::abs(cap - pinnedCr) < pinnedCr * 1e-3) crFound = cap;
        }
    }
    CHECK(crFound == Catch::Approx(pinnedCr).epsilon(1e-3));
}

TEST_CASE("advanced: PSFB and PSHB honor a pinned series inductance (ABT #100 P3)", "[advanced][psfb]") {
    const double pinnedLr = 8e-6;   // half the duty-limited default
    json spec = spec_for(400, 12, 240, 100000);
    spec["designRequirements"]["desiredSeriesInductance"]["nominal"] = pinnedLr;

    auto dPsfb = Kirchhoff::design_psfb(spec);
    CHECK(dPsfb.seriesInductance == Catch::Approx(pinnedLr));
    auto dPshb = Kirchhoff::design_pshb(spec);
    CHECK(dPshb.seriesInductance == Catch::Approx(pinnedLr));

    // unpinned it is as large as the duty limit allows (ABT #4227), and the duty-loss iteration
    // must run WITH the pinned value: a smaller Lr eats less commutation duty
    auto dFree = Kirchhoff::design_psfb(spec_for(400, 12, 240, 100000));
    CHECK(dFree.seriesInductance == Catch::Approx(16.41e-6).epsilon(0.01));
    CHECK(dPsfb.effectiveDuty > dFree.effectiveDuty);
}

TEST_CASE("advanced: esrRippleFraction config scales the ESR budget (ABT #100 P3)", "[advanced][buck]") {
    auto maxEsrOf = [](const json& tas) {
        double found = -1;
        for (const auto& st : tas.at("topology").at("stages")) {
            if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
            for (const auto& c : st.at("circuit").at("components")) {
                if (!c.contains("data") || !c.at("data").is_object()) continue;
                const auto& data = c.at("data");
                if (!data.contains("inputs")) continue;
                const auto& in = data.at("inputs");
                if (in.contains("designRequirements") && in.at("designRequirements").contains("maximumEsr"))
                    found = in.at("designRequirements").at("maximumEsr").get<double>();
            }
        }
        return found;
    };
    json spec = spec_for(48, 12, 60, 300000);
    json wide = spec;
    wide["config"]["esrRippleFraction"] = 0.02;   // 4x the 0.5% default
    double esrDefault = maxEsrOf(Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec)));
    double esrWide = maxEsrOf(Kirchhoff::build_buck_tas(Kirchhoff::design_buck(wide)));
    REQUIRE(esrDefault > 0);
    CHECK(esrWide == Catch::Approx(4.0 * esrDefault).epsilon(1e-6));
}

TEST_CASE("LLC/SRC center-tapped: one leakage entry per secondary half (ABT #172)", "[advanced][llc]") {
    auto leakEntries = [](const json& tas) -> size_t {
        for (const auto& st : tas.at("topology").at("stages")) {
            if (!st.contains("circuit") || !st.at("circuit").is_object()) continue;
            for (const auto& c : st.at("circuit").at("components")) {
                if (!c.contains("data") || !c.at("data").is_object()) continue;
                const auto& data = c.at("data");
                if (!data.contains("magnetic") || !data.contains("inputs")) continue;
                const auto& dr = data.at("inputs").at("designRequirements");
                if (dr.contains("leakageInductance") && dr.contains("turnsRatios") &&
                    dr.at("turnsRatios").size() >= 2)
                    return dr.at("leakageInductance").size();
            }
        }
        return 0;
    };
    // default LLC rectifier is CENTER_TAPPED: 2 secondary halves -> 2 symmetric entries
    json tas = Kirchhoff::build_llc_tas(Kirchhoff::design_llc(spec_for(400, 12, 120, 100000)));
    CHECK(leakEntries(tas) == 2);
    json tasSrc = Kirchhoff::build_src_tas(Kirchhoff::design_src(spec_for(400, 12, 120, 100000)));
    CHECK(leakEntries(tasSrc) == 2);
}
