// The api's coded error envelope for the component families' typed refusals (ApiError.hpp).
//
// Every PSMA family lowering (CAS, SAS, RAS, MAS, CIAS) and Kirchhoff's own assembler / catalogue resolver refuse with
// a typed exception whose reason is an enum. At the string api that refusal must cross as {code: the family's
// *_REFUSAL code, data: {reason: the enumerator's name, fields}}, for EVERY enumerator the pinned family defines, and
// building that report must never throw (a throw inside guarded() escapes the api: WASM aborts, PyKirchhoff gets a
// C++ logic_error instead of a KirchhoffError). The tests assert codes and enumerator names, never message text.
//
// What a test cannot show, the build does: ApiError.hpp compiles its name tables with -Wswitch as an error, so a
// family enumerator missing from the tables fails the Kirchhoff build instead of reaching a caller unnamed.

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

#include "ApiError.hpp"
#include "Fidelity.hpp"
#include "LoweringRequests.hpp"

using json = nlohmann::json;
using Kirchhoff::KirchhoffErrorCode;
namespace kapi = Kirchhoff::api;

namespace {

json envelope_of(const std::string& out) {
    INFO(out.substr(0, 400));
    REQUIRE(out.rfind(kapi::kErrorPrefix, 0) == 0);
    const json e = json::parse(out.substr(std::string(kapi::kErrorPrefix).size()));
    REQUIRE(e.contains("error"));
    return e.at("error");
}

// The envelope guarded() returns for the exception thrown by make(). guarded() must not let anything escape.
template <class F>
json envelope_thrown(F&& make) {
    std::string out;
    REQUIRE_NOTHROW(out = kapi::guarded([&]() -> std::string { make(); return "no exception"; }));
    return envelope_of(out);
}

const char* code_name(KirchhoffErrorCode c) { return Kirchhoff::to_string(c); }

// Every enumerator of E, thrown as Error(value), crosses as `code` with data.reason == its name.
template <class E, class Throw>
void check_every_reason(KirchhoffErrorCode code, Throw&& throw_with) {
    const auto values = kapi::reason_values(static_cast<E*>(nullptr));
    REQUIRE_FALSE(values.empty());
    for (const auto& [name, value] : values) {
        INFO("reason " << name);
        CHECK(std::string(kapi::reason_name(value)) == name);
        const json err = envelope_thrown([&] { throw_with(value); });
        CHECK(err.at("code") == code_name(code));
        CHECK(err.at("codeNumber") == static_cast<int>(code));
        CHECK(err.at("data").at("reason") == name);
        CHECK_FALSE(err.at("data").contains("reasonNumber"));
    }
}

}  // namespace

TEST_CASE("Every reason of every family crosses the api as its family code and enumerator name",
          "[api-error][refusal]") {
    using V = std::vector<std::string>;
    check_every_reason<Kirchhoff::AssemblerErrorReason>(KirchhoffErrorCode::ASSEMBLER_REFUSAL,
        [](auto r) { throw Kirchhoff::AssemblerError(r, V{"a.b"}, "m"); });
    check_every_reason<CTAS::CtasConversionReason>(KirchhoffErrorCode::CONTROLLER_CONVERSION_REFUSAL,
        [](auto r) { throw CTAS::CtasConversionError(r, V{"a.b"}, "m"); });
    check_every_reason<CAS::CasErrorReason>(KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL,
        [](auto r) { throw CAS::CasConversionError(r, V{"a.b"}, "m"); });
    check_every_reason<SAS::SasErrorReason>(KirchhoffErrorCode::SEMICONDUCTOR_CONVERSION_REFUSAL,
        [](auto r) { throw SAS::SasConversionError(r, V{"a.b"}, "m"); });
    check_every_reason<RAS::RasErrorReason>(KirchhoffErrorCode::RESISTOR_CONVERSION_REFUSAL,
        [](auto r) { throw RAS::RasConversionError(r, V{"a.b"}, "m"); });
    check_every_reason<MAS::MasErrorReason>(KirchhoffErrorCode::MAGNETIC_CONVERSION_REFUSAL,
        [](auto r) { throw MAS::MasConversionError(r, V{"a.b"}, "m"); });
    check_every_reason<CIAS::CiasConversionReason>(KirchhoffErrorCode::CIRCUIT_CONVERSION_REFUSAL,
        [](auto r) { throw CIAS::CiasConversionError(r, "a.b", "m"); });
    check_every_reason<AAS::AasConversionReason>(KirchhoffErrorCode::ANALOG_CONVERSION_REFUSAL,
        [](auto r) { throw AAS::AasConversionError(r, V{"operationalAmplifier"}, "m"); });
}

TEST_CASE("The reasons the PSMA lowerings added (CAS, SAS, RAS, CIAS typed refusals) are named",
          "[api-error][refusal]") {
    using S = std::string;
    CHECK(S(kapi::reason_name(CAS::CasErrorReason::MissingField)) == "MissingField");
    CHECK(S(kapi::reason_name(CAS::CasErrorReason::OriginNotSupported)) == "OriginNotSupported");
    CHECK(S(kapi::reason_name(SAS::SasErrorReason::OriginNotSupported)) == "OriginNotSupported");
    CHECK(S(kapi::reason_name(RAS::RasErrorReason::PerElementElectricalNotLowerable)) ==
          "PerElementElectricalNotLowerable");
    CHECK(S(kapi::reason_name(RAS::RasErrorReason::OriginNotSupported)) == "OriginNotSupported");
    using C = CIAS::CiasConversionReason;
    CHECK(S(kapi::reason_name(C::UnknownPin)) == "UnknownPin");
    CHECK(S(kapi::reason_name(C::UnknownDiscriminator)) == "UnknownDiscriminator");
    CHECK(S(kapi::reason_name(C::UnknownNature)) == "UnknownNature");
    CHECK(S(kapi::reason_name(C::UnsupportedDevice)) == "UnsupportedDevice");
    CHECK(S(kapi::reason_name(C::UnresolvedReference)) == "UnresolvedReference");
    CHECK(S(kapi::reason_name(C::NetAtTwoPorts)) == "NetAtTwoPorts");
    CHECK(S(kapi::reason_name(C::UnsupportedSimulator)) == "UnsupportedSimulator");
    CHECK(S(kapi::reason_name(C::BreakpointsNotMonotonic)) == "BreakpointsNotMonotonic");
    CHECK(S(kapi::reason_name(C::VariableRangeNotStated)) == "VariableRangeNotStated");
}

TEST_CASE("Every CAS ESR source has its enumerator's name (the capacitorEsr label)", "[api-error][esrdf]") {
    using ES = CAS::EsrSource;
    using P = std::pair<ES, std::string>;
    const std::vector<P> expected = {P{ES::STORED_MODEL_PARAMS, "STORED_MODEL_PARAMS"}, P{ES::ESR_POINTS, "ESR_POINTS"},
                                     P{ES::ESR_FROM_DF, "ESR_FROM_DF"}, P{ES::SCALAR_ESR, "SCALAR_ESR"},
                                     P{ES::CONSTANT_DF, "CONSTANT_DF"}, P{ES::ESR_SERIES_PLUS_DF, "ESR_SERIES_PLUS_DF"},
                                     P{ES::SCALAR_ESR_UNDER_DF_LIMIT, "SCALAR_ESR_UNDER_DF_LIMIT"},   // ruling 193
                                     P{ES::ESR_FROM_IMPEDANCE, "ESR_FROM_IMPEDANCE"}};
    CHECK(kapi::reason_values(static_cast<ES*>(nullptr)).size() == expected.size());
    for (const auto& [source, name] : expected) CHECK(std::string(kapi::reason_name(source)) == name);
}

TEST_CASE("Every SAS fit current source and stand-in has its enumerator's name (the semiconductorModels labels)",
          "[api-error][standin]") {
    using FC = SAS::FitCurrentSource;
    using PF = std::pair<FC, std::string>;
    const std::vector<PF> sources = {PF{FC::BODY_DIODE_CONTINUOUS_CURRENT, "BODY_DIODE_CONTINUOUS_CURRENT"},
                                     PF{FC::BODY_DIODE_CURVE_LAST_POINT, "BODY_DIODE_CURVE_LAST_POINT"},
                                     PF{FC::FORWARD_CURRENT, "FORWARD_CURRENT"},
                                     PF{FC::RECTIFIED_OUTPUT_CURRENT, "RECTIFIED_OUTPUT_CURRENT"}};
    CHECK(kapi::reason_values(static_cast<FC*>(nullptr)).size() == sources.size());
    for (const auto& [source, name] : sources) CHECK(std::string(kapi::reason_name(source)) == name);
    using SI = SAS::SemiconductorStandIn;
    CHECK(kapi::reason_values(static_cast<SI*>(nullptr)).size() == 2);
    CHECK(std::string(kapi::reason_name(SI::DIODE_FORWARD_POINT)) == "DIODE_FORWARD_POINT");
    CHECK(std::string(kapi::reason_name(SI::MOSFET_PRINTED_VALUES)) == "MOSFET_PRINTED_VALUES");
}

TEST_CASE("The reason the SAS diode-card fit added is named", "[api-error][refusal]") {
    // SAS 2b0ede6 (decision 10, 2026-12-08 evening): the fitted SPICE diode card misses the curve.
    CHECK(std::string(kapi::reason_name(SAS::SasErrorReason::DiodeCardFitNotPhysical)) == "DiodeCardFitNotPhysical");
}

TEST_CASE("Every CTAS frequency range status has its enumerator's name (the frequencyRangeStatus label)",
          "[api-error][abt3049][frequencyAccuracy]") {
    using FS = CTAS::FrequencyRangeStatus;
    using P = std::pair<FS, std::string>;
    const std::vector<P> expected = {P{FS::Within, "Within"}, P{FS::OutsideRecommendedRange, "OutsideRecommendedRange"},
                                     P{FS::FrequencyRangeNotPrinted, "FrequencyRangeNotPrinted"}};   // ruling 216
    CHECK(kapi::reason_values(static_cast<FS*>(nullptr)).size() == expected.size());
    for (const auto& [status, name] : expected) CHECK(std::string(kapi::reason_name(status)) == name);
}

TEST_CASE("The circuit-context labels of ruling 216 are named", "[api-error][ruling216]") {
    using T = CTAS::CtasContext::StrapTie;
    using L = CTAS::CtasContext::ModePinLevel;
    CHECK(kapi::reason_values(static_cast<T*>(nullptr)).size() == 2);
    CHECK(std::string(kapi::reason_name(T::AnalogGround)) == "AnalogGround");
    CHECK(std::string(kapi::reason_name(T::BiasSupply)) == "BiasSupply");
    CHECK(kapi::reason_values(static_cast<L*>(nullptr)).size() == 3);
    CHECK(std::string(kapi::reason_name(L::Low)) == "Low");
    CHECK(std::string(kapi::reason_name(L::High)) == "High");
    CHECK(std::string(kapi::reason_name(L::Open)) == "Open");
}

TEST_CASE("The configuration-strap kinds and assembler reasons of ruling 218 are named", "[api-error][ruling218]") {
    using K = CTAS::ConfigurationStrap::Kind;
    CHECK(kapi::reason_values(static_cast<K*>(nullptr)).size() == 4);
    CHECK(std::string(kapi::reason_name(K::TiedLow)) == "TiedLow");
    CHECK(std::string(kapi::reason_name(K::TiedHigh)) == "TiedHigh");
    CHECK(std::string(kapi::reason_name(K::ResistorToGround)) == "ResistorToGround");
    CHECK(std::string(kapi::reason_name(K::Open)) == "Open");
    CHECK(std::string(kapi::reason_name(Kirchhoff::AssemblerErrorReason::UnsupportedStrap)) == "UnsupportedStrap");
    CHECK(std::string(kapi::reason_name(Kirchhoff::AssemblerErrorReason::StrapLevelUnknown)) == "StrapLevelUnknown");
    CHECK(std::string(kapi::reason_name(Kirchhoff::AssemblerErrorReason::ClamplessSoftStartNeedsInitialConditions)) ==
          "ClamplessSoftStartNeedsInitialConditions");
}

TEST_CASE("The reasons SAS 78aeae7 and CIAS 1fa284e added for an integratedDriver MOSFET are named",
          "[api-error][refusal][ruling216]") {
    CHECK(std::string(kapi::reason_name(SAS::SasErrorReason::IntegratedDriverNoGate)) == "IntegratedDriverNoGate");
    CHECK(std::string(kapi::reason_name(CIAS::CiasConversionReason::IntegratedDriverNoGate)) == "IntegratedDriverNoGate");
}

TEST_CASE("The reasons the CTAS polynomialRC oscillator equation added are named", "[api-error][refusal][abt3049]") {
    using C = CTAS::CtasConversionReason;
    CHECK(std::string(kapi::reason_name(C::NoFrequencySolution)) == "NoFrequencySolution");
    CHECK(std::string(kapi::reason_name(C::AmbiguousFrequencySolution)) == "AmbiguousFrequencySolution");
}

TEST_CASE("The reason CTAS 428f8d0 added for a behaviour only drawn (UCC28610 cascode flyback) is named",
          "[api-error][refusal][abt3049]") {
    using C = CTAS::CtasConversionReason;
    CHECK(std::string(kapi::reason_name(C::UnprintedBehaviour)) == "UnprintedBehaviour");
}

TEST_CASE("The reasons CTAS 3560f0f added for a strapped configuration pin are named",
          "[api-error][refusal][ruling218]") {
    using C = CTAS::CtasConversionReason;
    CHECK(std::string(kapi::reason_name(C::StrapNotListed)) == "StrapNotListed");
    CHECK(std::string(kapi::reason_name(C::AmbiguousStrap)) == "AmbiguousStrap");
}

TEST_CASE("The reasons PSMA wp0a2 added (SAS curves and request, CAS ESR and request, MAS DATASHEET) are named",
          "[api-error][refusal]") {
    // SAS 115c826 + dadb580 (JunctionTemperatureNotStated) + 3f5f30f (InvalidValue) + aca0f6e (CossModelNotStated,
    // CossCapacitanceNotPositive), CAS 28017bd, MAS bb8391e (Alf 2026-12-08).
    using S = std::string;
    using SR = SAS::SasErrorReason;
    for (const auto& [r, n] : std::vector<std::pair<SR, S>>{
             {SR::CossCurveMissing, "CossCurveMissing"}, {SR::CossCurveStartsAbove1V, "CossCurveStartsAbove1V"},
             {SR::CossCurveInvalid, "CossCurveInvalid"}, {SR::BodyDiodeCurveMissing, "BodyDiodeCurveMissing"},
             {SR::BodyDiodeCurveInvalid, "BodyDiodeCurveInvalid"}, {SR::DiodeCurveMissing, "DiodeCurveMissing"},
             {SR::DiodeCurveInvalid, "DiodeCurveInvalid"}, {SR::DiodeFitNotPhysical, "DiodeFitNotPhysical"},
             {SR::CurveFamilyTemperatureNotStated, "CurveFamilyTemperatureNotStated"},
             {SR::CurveFamilyMembersAmbiguous, "CurveFamilyMembersAmbiguous"},
             {SR::CurveFamilyTemperatureOutsideRange, "CurveFamilyTemperatureOutsideRange"},
             {SR::CurveFamilyMembersDoNotOverlap, "CurveFamilyMembersDoNotOverlap"},
             {SR::FitRangeNotCovered, "FitRangeNotCovered"},
             {SR::PiecewiseLinearDiodeNotAvailable, "PiecewiseLinearDiodeNotAvailable"},
             {SR::InvalidRequest, "InvalidRequest"},
             {SR::JunctionTemperatureNotStated, "JunctionTemperatureNotStated"},
             {SR::InvalidValue, "InvalidValue"},
             {SR::CossModelNotStated, "CossModelNotStated"},
             {SR::CossCapacitanceNotPositive, "CossCapacitanceNotPositive"}}) {
        INFO(n);
        CHECK(S(kapi::reason_name(r)) == n);
    }
    using CR = CAS::CasErrorReason;
    CHECK(S(kapi::reason_name(CR::EsrMissing)) == "EsrMissing");
    CHECK(S(kapi::reason_name(CR::InvalidValue)) == "InvalidValue");
    CHECK(S(kapi::reason_name(CR::EsrFrequencyOutsideCurve)) == "EsrFrequencyOutsideCurve");
    CHECK(S(kapi::reason_name(CR::InvalidRequest)) == "InvalidRequest");
    CHECK(S(kapi::reason_name(CR::EsrBelowDissipationFactorShare)) == "EsrBelowDissipationFactorShare");
    CHECK(S(kapi::reason_name(CR::EsrAboveDissipationFactorLimit)) == "EsrAboveDissipationFactorLimit");   // ruling 193
    using MR = MAS::MasErrorReason;
    CHECK(S(kapi::reason_name(MR::DcResistanceMissing)) == "DcResistanceMissing");
    CHECK(S(kapi::reason_name(MR::LeakageMissing)) == "LeakageMissing");
    CHECK(S(kapi::reason_name(MR::DmImpedanceCurveInvalid)) == "DmImpedanceCurveInvalid");
    CHECK(S(kapi::reason_name(MR::DmImpedanceNotInductive)) == "DmImpedanceNotInductive");
}

TEST_CASE("The MAS chip-bead reasons and its DC-current label are named", "[api-error][refusal][bead]") {
    using S = std::string;
    using MR = MAS::MasErrorReason;
    CHECK(S(kapi::reason_name(MR::BeadSingleImpedancePoint)) == "BeadSingleImpedancePoint");
    CHECK(S(kapi::reason_name(MR::BeadImpedanceMagnitudeOnly)) == "BeadImpedanceMagnitudeOnly");
    CHECK(S(kapi::reason_name(MR::BeadImpedanceCurveInvalid)) == "BeadImpedanceCurveInvalid");
    CHECK(S(kapi::reason_name(MAS::BeadDcCurrentEffect::NO_DC_CURRENT_EFFECT)) == "NO_DC_CURRENT_EFFECT");
    CHECK(S(kapi::reason_name(MAS::BeadCapacitorPlace::NONE)) == "NONE");
    CHECK(S(kapi::reason_name(MAS::BeadCapacitorPlace::ACROSS_BOTH_SECTIONS)) == "ACROSS_BOTH_SECTIONS");
    CHECK(S(kapi::reason_name(MAS::BeadCapacitorPlace::ACROSS_FIRST_SECTION)) == "ACROSS_FIRST_SECTION");
    CHECK(S(kapi::reason_name(MAS::BeadDcResistanceSource::STATED)) == "STATED");
    CHECK(S(kapi::reason_name(MAS::BeadDcResistanceSource::MEASURED_AT_LOWEST_FREQUENCY)) == "MEASURED_AT_LOWEST_FREQUENCY");
}

TEST_CASE("Request refusals reach the api as their family code: SAS / CAS InvalidRequest, SAS "
          "JunctionTemperatureNotStated", "[api-error][refusal]") {
    const json s = envelope_thrown([] { SAS::SasLoweringRequest::spice_diode_card(std::nan(""), SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE); });
    CHECK(s.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
    CHECK(s.at("data").at("reason") == "InvalidRequest");
    const json c = envelope_thrown([] { CAS::CasLoweringRequest::at_switching_frequency(-1.0); });
    CHECK(c.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
    CHECK(c.at("data").at("reason") == "InvalidRequest");
    // A DATASHEET semiconductor lowered with the request Kirchhoff states when the caller gives no temperature.
    json bound;
    bound["semiconductor"]["diode"]["manufacturerInfo"]["datasheetInfo"] = json::object();
    const json a = envelope_thrown([&] {
        SAS::sas_to_cias(bound, PEAS::Fidelity(PEAS::Fidelity::Origin::DATASHEET),
                         Kirchhoff::sas_request(Kirchhoff::LoweringConditions{}));
    });
    CHECK(a.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
    CHECK(a.at("data").at("reason") == "JunctionTemperatureNotStated");
    CHECK(a.at("data").at("fields") == json::array({"junctionTemperature"}));
}

TEST_CASE("A lowering refused for its origin reaches the api as the family's code, OriginNotSupported",
          "[api-error][refusal]") {
    // MKF_MODEL is a MAS-only origin: CAS, SAS and RAS refuse it, typed. A capacitor refusal used to have no catch
    // in the api and crossed as UNCLASSIFIED.
    const PEAS::Fidelity mkf(PEAS::Fidelity::Origin::MKF_MODEL);
    json cap;
    cap["inputs"]["designRequirements"]["capacitance"]["nominal"] = 1e-6;
    const json c = envelope_thrown([&] { CAS::cas_to_cias(cap, mkf, CAS::CasLoweringRequest::at_switching_frequency(100e3)); });
    CHECK(c.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
    CHECK(c.at("codeNumber") == static_cast<int>(KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL));
    CHECK(c.at("data").at("reason") == "OriginNotSupported");

    json mosfet;
    mosfet["semiconductor"]["mosfet"] = json::object();
    const json s = envelope_thrown([&] { SAS::sas_to_cias(mosfet, mkf, SAS::SasLoweringRequest::spice_diode_card(25.0, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE)); });
    CHECK(s.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
    CHECK(s.at("data").at("reason") == "OriginNotSupported");

    json res;
    res["inputs"]["designRequirements"]["deviceType"] = "resistor";
    res["inputs"]["designRequirements"]["resistance"]["nominal"] = 10.0;
    const json r = envelope_thrown([&] { RAS::ras_to_cias(res, mkf); });
    CHECK(r.at("code") == "RESISTOR_CONVERSION_REFUSAL");
    CHECK(r.at("data").at("reason") == "OriginNotSupported");
}

TEST_CASE("A reason value that is no enumerator is reported, not thrown", "[api-error][refusal]") {
    // Only an integer cast into the enum can make one (a missing enumerator is a compile error). The report keeps
    // the family code and carries reason null + the number; guarded() returns it instead of throwing.
    const auto bogusSas = static_cast<SAS::SasErrorReason>(250);
    CHECK(kapi::reason_name(bogusSas) == nullptr);
    const json s = envelope_thrown([&] { throw SAS::SasConversionError(bogusSas, {"x"}, "m"); });
    CHECK(s.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
    CHECK(s.at("data").at("reason").is_null());
    CHECK(s.at("data").at("reasonNumber") == 250);
    CHECK(s.at("data").at("fields") == json::array({"x"}));

    const auto bogusCias = static_cast<CIAS::CiasConversionReason>(99);
    const json c = envelope_thrown([&] { throw CIAS::CiasConversionError(bogusCias, "f", "m"); });
    CHECK(c.at("code") == "CIRCUIT_CONVERSION_REFUSAL");
    CHECK(c.at("data").at("reason").is_null());
    CHECK(c.at("data").at("reasonNumber") == 99);

    const auto bogusCas = static_cast<CAS::CasErrorReason>(250);
    const json k = envelope_thrown([&] { throw CAS::CasConversionError(bogusCas, {}, "m"); });
    CHECK(k.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
    CHECK(k.at("data").at("reasonNumber") == 250);
}
