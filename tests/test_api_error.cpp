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

#include <string>
#include <type_traits>
#include <vector>

#include "ApiError.hpp"
#include "Fidelity.hpp"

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
}

TEST_CASE("A lowering refused for its origin reaches the api as the family's code, OriginNotSupported",
          "[api-error][refusal]") {
    // MKF_MODEL is a MAS-only origin: CAS, SAS and RAS refuse it, typed. A capacitor refusal used to have no catch
    // in the api and crossed as UNCLASSIFIED.
    const PEAS::Fidelity mkf(PEAS::Fidelity::Origin::MKF_MODEL);
    json cap;
    cap["inputs"]["designRequirements"]["capacitance"]["nominal"] = 1e-6;
    const json c = envelope_thrown([&] { CAS::cas_to_cias(cap, mkf); });
    CHECK(c.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
    CHECK(c.at("codeNumber") == static_cast<int>(KirchhoffErrorCode::CAPACITOR_CONVERSION_REFUSAL));
    CHECK(c.at("data").at("reason") == "OriginNotSupported");

    json mosfet;
    mosfet["semiconductor"]["mosfet"] = json::object();
    const json s = envelope_thrown([&] { SAS::sas_to_cias(mosfet, mkf); });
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

    const auto bogusCas = static_cast<CAS::CasErrorReason>(7);
    const json k = envelope_thrown([&] { throw CAS::CasConversionError(bogusCas, {}, "m"); });
    CHECK(k.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
    CHECK(k.at("data").at("reasonNumber") == 7);
}
