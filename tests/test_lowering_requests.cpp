// The PSMA wp0a2 lowering requests at Kirchhoff's call sites (src/LoweringRequests.hpp; Alf 2026-12-08).
//
//   [cas] a bound capacitor's ESR is read at the converter's own switching frequency (TAS designRequirements.
//         switchingFrequency, else the pwm stimulus'); stated nowhere -> AssemblerError MissingField.
//   [esrdf] outside the part's ESR curve the ESR comes from its dissipation factor at its test frequency and is
//         labelled ESR_FROM_DF (AssemblyReport::capacitorEsr, api "capacitorEsr"); without both it is refused.
//   [sas] a bound semiconductor is lowered at the analysis junction temperature the CALLER states
//         (AssemblyOptions::junctionTemperature, no default); none stated -> SAS refuses it,
//         SasErrorReason::JunctionTemperatureNotStated, never lowered at an assumed temperature. Kirchhoff asks for
//         SPICE diode cards.
//   [ideal] an ideal (REQUIREMENTS) deck states no temperature and lowers (replaces the 27 vs 150 degC inertness
//         check: no placeholder temperature is stated any more).
//   [paths] every path that assembles a deck takes the caller's junction temperature the same way: the core
//         extract_operating_point(NGSPICE) and component_waveforms, and their string-api forms (which the WASM
//         exports and the Python bindings call). Not stated -> SAS refuses; stated -> the part is lowered.
//   [capacitance] a capacitor whose capacitance alone is read (C_T, passive_value) is not lowered: no frequency,
//         no ESR.
//
// Real parts: Panasonic EEHZA1H220P (22 uF polymer hybrid, esrPoints 100 Hz..), Vishay 1N5404 (Vf(I) curve; MUR460 is Ambiguous in the catalogue: Vishay and Taiwan Semiconductor), read
// from KH_TAS_CATALOGUE_DIR. A missing catalogue directory FAILS these tests; it never skips them.

#include "Buck.hpp"
#include "Flyback.hpp"
#include "Llc.hpp"
#include "CatalogueResolver.hpp"
#include "LoweringRequests.hpp"
#include "TasAssembler.hpp"
#include "CasConverter.hpp"
#include "SasConverter.hpp"
#include "Fidelity.hpp"
#include "ConverterExtract.hpp"
#include "ComponentWaveforms.hpp"
#include "KirchhoffApi.hpp"
#include "ApiError.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <sys/stat.h>

using nlohmann::json;
using Catch::Approx;

#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

namespace {

std::string catalogue_dir() {
    const std::string d = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << d << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!d.empty());
    struct stat st{};
    REQUIRE(::stat(d.c_str(), &st) == 0);
    REQUIRE(S_ISDIR(st.st_mode));
    return d;
}

// The catalogue record behind TAS/data/<catalogue>.ndjson?partNumber=<pn>, through Kirchhoff's resolver.
json record(const std::string& catalogue, const std::string& pn) {
    json c = json::array({json{{"name", "X"}, {"data", "TAS/data/" + catalogue + ".ndjson?partNumber=" + pn}}});
    json stage;
    stage["name"] = "s";
    stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"components", c}, {"connections", json::array()}};
    json doc;
    doc["topology"]["stages"] = json::array({stage});
    const json d = Kirchhoff::resolve_catalogue_uris(doc, catalogue_dir());
    return d.at("topology").at("stages").at(0).at("circuit").at("components").at(0).at("data");
}

json buck_spec(double fsw) {
    json s;
    s["designRequirements"]["inputVoltage"] = {{"minimum", 20.0}, {"nominal", 24.0}, {"maximum", 28.0}};
    s["designRequirements"]["switchingFrequency"]["nominal"] = fsw;
    s["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 12.0}}}}});
    s["operatingPoints"] = json::array({{{"name", "op"}, {"inputVoltage", 24.0}, {"ambientTemperature", 25.0},
                                         {"outputs", json::array({{{"name", "out"}, {"power", 24.0}}})}}});
    return s;
}

// The data slot of component `ref` in a TAS document.
json& component_data(json& tas, const std::string& ref) {
    for (auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (auto& c : st.at("circuit").at("components"))
                if (c.at("name") == ref) return c.at("data");
    FAIL("no component " << ref);
    throw std::logic_error("unreachable");
}

// The value of the resistor card `name` in a deck ("<name> <n1> <n2> <value>").
std::optional<double> resistor_value(const std::string& deck, const std::string& name) {
    std::istringstream in(deck);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream l(line);
        std::string n, a, b, v;
        if (!(l >> n >> a >> b >> v)) continue;
        if (n == name) return std::stod(v);
    }
    return std::nullopt;
}

void api_ok(const std::string& out) {
    INFO(out.substr(0, 400));
    CHECK(out.rfind(Kirchhoff::api::kErrorPrefix, 0) != 0);
}

const PEAS::Fidelity kRequirements(PEAS::Fidelity::Origin::REQUIREMENTS);
const PEAS::Fidelity kDatasheet(PEAS::Fidelity::Origin::DATASHEET);

}  // namespace

TEST_CASE("A bound capacitor's ESR is read at the converter's switching frequency (EEHZA1H220P)",
          "[lowering-request][cas]") {
    const json cap = record("capacitors", "EEHZA1H220P");
    // What CAS reads off the part's esrPoints at 250 kHz, and that it is not what it reads at 100 kHz: a deck at
    // any other frequency would carry another ESR.
    const CAS::CasLowering at250 = CAS::cas_lower(cap, kDatasheet, CAS::CasLoweringRequest::at_switching_frequency(250e3));
    const CAS::CasLowering at100 = CAS::cas_lower(cap, kDatasheet, CAS::CasLoweringRequest::at_switching_frequency(100e3));
    REQUIRE(at250.esrSource == CAS::EsrSource::ESR_POINTS);
    REQUIRE(at250.esr.has_value());
    REQUIRE(at100.esr.has_value());
    CHECK(std::abs(*at250.esr / *at100.esr - 1.0) > 0.1);

    const Kirchhoff::BuckDesign d = Kirchhoff::design_buck(buck_spec(250e3));
    json tas = Kirchhoff::build_buck_tas(d);
    component_data(tas, "Cout") = cap;

    // designRequirements.switchingFrequency (250 kHz) is the frequency.
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, kRequirements);
    INFO(deck);
    const auto esr = resistor_value(deck, "RCout_Resr");
    REQUIRE(esr.has_value());
    CHECK(*esr == Approx(*at250.esr).epsilon(1e-6));

    // Without it, the pwm stimulus' frequency (the buck drives its switch at 250 kHz).
    json noDr = tas;
    noDr.at("inputs").at("designRequirements").erase("switchingFrequency");
    const std::string deck2 = Kirchhoff::tas_to_ngspice(noDr, kRequirements);
    const auto esr2 = resistor_value(deck2, "RCout_Resr");
    REQUIRE(esr2.has_value());
    CHECK(*esr2 == Approx(*at250.esr).epsilon(1e-6));
}

TEST_CASE("Outside the part's esrPoints a bound capacitor takes the ESR of its dissipation factor, labelled "
          "ESR_FROM_DF in the report and the api (381EL102M180K042)", "[lowering-request][cas][esrdf]") {
    // Ruling 42 (Alf 2026-12-12, ABT #3049). Cornell Dubilier 381EL102M180K042: esrPoints 120 Hz .. 20 kHz,
    // dissipationFactor 0.13 at 120 Hz, C 1 mF -> 0.13 / (2 pi 120 1e-3) = 0.17241785501621998 ohm (python).
    const json cap = record("capacitors", "381EL102M180K042");
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(buck_spec(250e3)));
    component_data(tas, "Cout") = cap;
    std::string stage;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (const auto& c : st.at("circuit").at("components"))
                if (c.at("name") == "Cout") stage = st.at("name");
    const double expected = 0.17241785501621998;

    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, kRequirements, Kirchhoff::AssemblyOptions{}, report);
    const auto esr = resistor_value(deck, "RCout_Resr");
    REQUIRE(esr.has_value());
    CHECK(*esr == Approx(expected).epsilon(1e-6));
    // Cout is the only DATASHEET capacitor: the ideal ones have no ESR and no entry.
    REQUIRE(report.capacitorEsr.size() == 1);
    const Kirchhoff::CapacitorEsr& r = report.capacitorEsr.front();
    CHECK(r.stage == stage);
    CHECK(r.component == "Cout");
    CHECK(r.source == CAS::EsrSource::ESR_FROM_DF);
    CHECK(r.esr == Approx(expected).epsilon(1e-12));
    CHECK(r.esrFrequency == std::optional<double>(120.0));
    CHECK(r.switchingFrequency == Approx(250e3).epsilon(1e-12));

    const std::string req = R"({"origin":"REQUIREMENTS"})";
    auto assembled = [&](const json& t) {
        return Kirchhoff::api::assemble_ngspice_circuit(t.dump(), req, "", Kirchhoff::api::LeakageProviderJson());
    };
    const std::string out = assembled(tas);
    api_ok(out);
    const json entries = json::parse(out).at("capacitorEsr");
    REQUIRE(entries.size() == 1);
    CHECK(entries.at(0) == Kirchhoff::to_json(r));
    CHECK(entries.at(0).at("source") == "ESR_FROM_DF");
    CHECK(entries.at(0).at("esrFrequency") == 120.0);

    // A part whose curve reaches 250 kHz is labelled as read off its curve.
    json onCurve = tas;
    component_data(onCurve, "Cout") = record("capacitors", "EEHZA1H220P");
    Kirchhoff::tas_to_ngspice(onCurve, kRequirements, Kirchhoff::AssemblyOptions{}, report);
    REQUIRE(report.capacitorEsr.size() == 1);
    CHECK(report.capacitorEsr.front().source == CAS::EsrSource::ESR_POINTS);
    CHECK(report.capacitorEsr.front().esrFrequency == std::optional<double>(report.capacitorEsr.front().switchingFrequency));

    // TEST INPUTS: the record without its DF, and without the frequency the DF holds at: refused, located on Cout.
    for (const char* key : {"dissipationFactor", "dissipationFactorFrequency"}) {
        INFO("without " << key);
        json t = tas;
        component_data(t, "Cout").at("capacitor").at("manufacturerInfo").at("datasheetInfo").at("electrical").erase(key);
        const std::string refused = assembled(t);
        REQUIRE(refused.rfind(Kirchhoff::api::kErrorPrefix, 0) == 0);
        const json e = json::parse(refused.substr(std::string(Kirchhoff::api::kErrorPrefix).size())).at("error");
        CHECK(e.at("code") == "CAPACITOR_CONVERSION_REFUSAL");
        CHECK(e.at("data").at("reason") == "EsrFrequencyOutsideCurve");
        CHECK(e.at("data").at("component") == "Cout");
    }
}

TEST_CASE("A capacitor lowering with no switching frequency stated anywhere is refused, MissingField",
          "[lowering-request][cas]") {
    const Kirchhoff::BuckDesign d = Kirchhoff::design_buck(buck_spec(250e3));
    json tas = Kirchhoff::build_buck_tas(d);
    tas.at("inputs").at("designRequirements").erase("switchingFrequency");
    tas.at("simulation").erase("stimulus");
    try {
        Kirchhoff::tas_to_ngspice(tas, kRequirements);
        FAIL("no throw");
    } catch (const Kirchhoff::AssemblerError& e) {
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
        REQUIRE(e.fields().size() == 1);
        CHECK(e.fields()[0] == "inputs.designRequirements.switchingFrequency");
    }
}

TEST_CASE("A bound semiconductor is refused when the caller states no junction temperature (1N5404)",
          "[lowering-request][sas]") {
    const json diode = record("diodes", "1N5404");
    // The part lowers once a junction temperature is stated: the refusal below is the missing temperature, not
    // the part.
    const SAS::SasLowering low = SAS::sas_lower(diode, kDatasheet, SAS::SasLoweringRequest::spice_diode_card(25.0, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE));
    REQUIRE(low.leaf.at("components").size() >= 1);

    const Kirchhoff::BuckDesign d = Kirchhoff::design_buck(buck_spec(250e3));
    json tas = Kirchhoff::build_buck_tas(d);
    component_data(tas, "D1") = diode;
    auto refused = [&](auto&& assemble) {
        try {
            assemble();
            FAIL("no throw");
        } catch (const SAS::SasConversionError& e) {
            CHECK(e.reason() == SAS::SasErrorReason::JunctionTemperatureNotStated);
            CHECK(e.fields() == std::vector<std::string>{"junctionTemperature"});
        }
    };
    // The forms without AssemblyOptions state none, and AssemblyOptions states none unless the caller sets it.
    refused([&] { Kirchhoff::tas_to_ngspice(tas, kRequirements); });
    refused([&] { Kirchhoff::tas_to_ngspice(tas, kRequirements, Kirchhoff::AssemblyOptions{}); });
    // Stated by the caller: the part is lowered from its datasheet at that temperature.
    Kirchhoff::AssemblyOptions at25;
    at25.junctionTemperature = 25.0;
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, kRequirements, at25);
    CHECK(deck.find("D1") != std::string::npos);
    // The same part forced ideal is lowered with no temperature (SAS does not read it).
    PEAS::Fidelity forcedIdeal = kRequirements;
    forcedIdeal.componentOrigins["D1"] = PEAS::Fidelity::Origin::REQUIREMENTS;
    CHECK_NOTHROW(Kirchhoff::tas_to_ngspice(tas, forcedIdeal));

    // The flyback brick states no junction temperature: DATASHEET is refused by SAS, REQUIREMENTS lowers.
    const Kirchhoff::FlybackDesign fd = Kirchhoff::design_flyback(buck_spec(100e3));
    try {
        Kirchhoff::build_flyback_brick(fd, kDatasheet);
        FAIL("no throw");
    } catch (const SAS::SasConversionError& e) {
        CHECK(e.reason() == SAS::SasErrorReason::JunctionTemperatureNotStated);
    }
    CHECK_NOTHROW(Kirchhoff::build_flyback_brick(fd, kRequirements));
}

TEST_CASE("The diode model each DATASHEET semiconductor was lowered with is reported (1N5404)",
          "[lowering-request][sas][standin]") {
    const json diode = record("diodes", "1N5404");
    const Kirchhoff::BuckDesign d = Kirchhoff::design_buck(buck_spec(250e3));
    json tas = Kirchhoff::build_buck_tas(d);
    component_data(tas, "D1") = diode;
    std::string stage;
    for (const auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (const auto& c : st.at("circuit").at("components"))
                if (c.at("name") == "D1") stage = st.at("name");
    // SAS's own report of the same lowering is what the entry carries.
    const SAS::SasLowering low = SAS::sas_lower(diode, kDatasheet,
        SAS::SasLoweringRequest::spice_diode_card(25.0, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE));
    REQUIRE(low.diodeCard.has_value());

    Kirchhoff::AssemblyOptions at25;
    at25.junctionTemperature = 25.0;
    Kirchhoff::AssemblyReport report;
    Kirchhoff::tas_to_ngspice(tas, kRequirements, at25, report);
    // D1 is the only DATASHEET semiconductor: the ideal switch has no diode model and no entry.
    REQUIRE(report.semiconductorModels.size() == 1);
    const Kirchhoff::SemiconductorModel& m = report.semiconductorModels.front();
    CHECK(m.stage == stage);
    CHECK(m.component == "D1");
    CHECK_FALSE(m.standIn.has_value());
    CHECK_FALSE(m.bodyDiodeCard.has_value());
    CHECK_FALSE(m.diodePointCard.has_value());
    REQUIRE(m.diodeCard.has_value());
    CHECK(m.diodeCard->ratedCurrentSource == SAS::FitCurrentSource::FORWARD_CURRENT);
    CHECK(m.diodeCard->currentMax == low.diodeCard->currentMax);
    CHECK(m.diodeCard->saturationCurrent == low.diodeCard->saturationCurrent);

    const std::string out = Kirchhoff::api::assemble_ngspice_circuit(tas.dump(), R"({"origin":"REQUIREMENTS"})", "",
                                                                     Kirchhoff::api::LeakageProviderJson(), 25.0);
    api_ok(out);
    const json entries = json::parse(out).at("semiconductorModels");
    REQUIRE(entries.size() == 1);
    CHECK(entries.at(0) == Kirchhoff::to_json(m));
    CHECK(entries.at(0).at("standIn").is_null());
    CHECK(entries.at(0).at("diode").at("currentSource") == "FORWARD_CURRENT");
    CHECK(entries.at(0).at("diode").at("forwardCurrentMax") == low.diodeCard->currentMax);
    CHECK_FALSE(entries.at(0).contains("bodyDiode"));
}

TEST_CASE("A diode without a forward curve runs through its printed point when the caller asks for the stand-in "
          "(B520C, ruling 141)", "[lowering-request][sas][standin]") {
    const json diode = record("diodes", "B520C");   // Schottky, V_F 0.55 V at 5 A, no forward curve
    const Kirchhoff::BuckDesign d = Kirchhoff::design_buck(buck_spec(250e3));
    json tas = Kirchhoff::build_buck_tas(d);
    component_data(tas, "D1") = diode;
    Kirchhoff::AssemblyOptions o;
    o.junctionTemperature = 25.0;
    // Without the stand-in the part is refused for its missing curve.
    try {
        Kirchhoff::tas_to_ngspice(tas, kRequirements, o);
        FAIL("no throw");
    } catch (const SAS::SasConversionError& e) {
        CHECK(e.reason() == SAS::SasErrorReason::DiodeCurveMissing);
    }
    // Asked for: lowered through its printed point, and reported.
    o.semiconductorStandIns["D1"] = SAS::SemiconductorStandIn::DIODE_FORWARD_POINT;
    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, kRequirements, o, report);
    CHECK(deck.find("D1") != std::string::npos);
    REQUIRE(report.semiconductorModels.size() == 1);
    const Kirchhoff::SemiconductorModel& m = report.semiconductorModels.front();
    CHECK(m.component == "D1");
    CHECK(m.standIn == std::optional<SAS::SemiconductorStandIn>(SAS::SemiconductorStandIn::DIODE_FORWARD_POINT));
    CHECK_FALSE(m.diodeCard.has_value());
    REQUIRE(m.diodePointCard.has_value());
    CHECK(m.diodePointCard->forwardVoltage == 0.55);
    CHECK(m.diodePointCard->forwardCurrent == 5.0);
    const json j = Kirchhoff::to_json(m);
    CHECK(j.at("standIn") == "DIODE_FORWARD_POINT");
    CHECK(j.at("diodePoint").at("forwardVoltage") == 0.55);

    // A stand-in SAS cannot apply (an ideal MOSFET) is refused by SAS, never ignored.
    Kirchhoff::AssemblyOptions onSwitch = o;
    onSwitch.semiconductorStandIns["Q1"] = SAS::SemiconductorStandIn::DIODE_FORWARD_POINT;
    try {
        Kirchhoff::tas_to_ngspice(tas, kRequirements, onSwitch);
        FAIL("no throw");
    } catch (const SAS::SasConversionError& e) {
        CHECK(e.reason() == SAS::SasErrorReason::InvalidRequest);
        CHECK(e.fields() == std::vector<std::string>{"standIn"});
    }
    // A key no lowered semiconductor has (a capacitor; no such component) is refused, typed.
    for (const std::string ref : {"Cout", "Dnone"}) {
        Kirchhoff::AssemblyOptions stray = o;
        stray.semiconductorStandIns[ref] = SAS::SemiconductorStandIn::DIODE_FORWARD_POINT;
        try {
            Kirchhoff::tas_to_ngspice(tas, kRequirements, stray);
            FAIL("no throw");
        } catch (const Kirchhoff::AssemblerError& e) {
            CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::InvalidAssemblyOption);
            CHECK(e.fields() == std::vector<std::string>{"semiconductorStandIns." + ref});
        }
    }
}

TEST_CASE("An ideal lowering with no junction temperature stated works", "[lowering-request][sas][ideal]") {
    // Every ideal converter deck below states no temperature (AssemblyOptions left unset): it assembles, and every
    // semiconductor seed of it lowers with a request stating none.
    std::vector<json> seeds;
    std::vector<json> decks;
    auto collect = [&](const json& tas) {
        decks.push_back(tas);
        for (const auto& st : tas.at("topology").at("stages"))
            if (st.contains("circuit") && st.at("circuit").is_object())
                for (const auto& c : st.at("circuit").at("components"))
                    if (c.at("data").is_object() && c.at("data").contains("semiconductor")) seeds.push_back(c.at("data"));
    };
    collect(Kirchhoff::build_buck_tas(Kirchhoff::design_buck(buck_spec(250e3))));
    json sync = buck_spec(250e3);
    sync["config"]["rectifier"] = "synchronous";
    collect(Kirchhoff::build_buck_tas(Kirchhoff::design_buck(sync)));
    json llc = buck_spec(100e3);
    llc["designRequirements"]["inputVoltage"] = {{"minimum", 360.0}, {"nominal", 400.0}, {"maximum", 440.0}};
    llc["operatingPoints"][0]["inputVoltage"] = 400.0;
    collect(Kirchhoff::build_llc_tas(Kirchhoff::design_llc(llc)));
    REQUIRE(seeds.size() >= 6);
    const Kirchhoff::LoweringConditions none;
    CHECK_FALSE(Kirchhoff::sas_request(none).junctionTemperature().has_value());
    CHECK(Kirchhoff::sas_request(none).diodeModel() == SAS::DiodeModel::SPICE_DIODE_CARD);
    // Every Kirchhoff lowering states the Coss model: the continuous piecewiseLinearCapacitance (continuous Coss, D6).
    CHECK(Kirchhoff::sas_request(none).cossModel() ==
          std::optional<SAS::CossModel>(SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE));
    for (const auto& s : seeds) {
        INFO(s.dump());
        CHECK_NOTHROW(SAS::sas_to_cias(s, kRequirements, Kirchhoff::sas_request(none)));
    }
    for (const auto& t : decks) CHECK_NOTHROW(Kirchhoff::tas_to_ngspice(t, kRequirements));
    // A stated temperature is passed on as stated.
    Kirchhoff::LoweringConditions stated;
    stated.junctionTemperature = 100.0;
    CHECK(Kirchhoff::sas_request(stated).junctionTemperature() == 100.0);
    CHECK(Kirchhoff::sas_request(stated).cossModel() ==
          std::optional<SAS::CossModel>(SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE));
}

TEST_CASE("A capacitor whose capacitance alone is read is not lowered: a DATASHEET part without ESR still yields it",
          "[lowering-request][capacitance]") {
    // EEHZA1H220P with every ESR source removed (TEST INPUT derived from the real record): CAS cannot lower it at
    // DATASHEET (EsrMissing), and its capacitance is still read, at no frequency.
    json cap = record("capacitors", "EEHZA1H220P");
    json& el = cap.at("capacitor").at("manufacturerInfo").at("datasheetInfo").at("electrical");
    for (const char* k : {"esrPoints", "dissipationFactor", "dissipationFactorFrequency", "esr"}) el.erase(k);
    try {
        CAS::cas_lower(cap, kDatasheet, CAS::CasLoweringRequest::at_switching_frequency(100e3));
        FAIL("no throw");
    } catch (const CAS::CasConversionError& e) {
        CHECK(e.reason() == CAS::CasErrorReason::EsrMissing);
    }
    const double expected = PEAS::resolve_dimensional_values(el.at("capacitance"));
    CHECK(expected == Approx(22e-6).epsilon(1e-9));
    CHECK(Kirchhoff::capacitor_capacitance(cap, kDatasheet, "CT") == expected);

    // A seed: inputs.designRequirements.capacitance, through the resolver ({min, max} -> the mid-point).
    json seed;
    seed["capacitor"] = json::object();
    seed["inputs"]["designRequirements"]["capacitance"] = {{"minimum", 0.9e-9}, {"maximum", 1.1e-9}};
    CHECK(Kirchhoff::capacitor_capacitance(seed, kRequirements, "CT") == Approx(1e-9).epsilon(1e-12));

    // Nothing stated: MissingField naming the field, never a default.
    json bare = cap;
    bare.at("capacitor").at("manufacturerInfo").at("datasheetInfo").at("electrical").erase("capacitance");
    try {
        Kirchhoff::capacitor_capacitance(bare, kDatasheet, "CT");
        FAIL("no throw");
    } catch (const Kirchhoff::AssemblerError& e) {
        CHECK(e.reason() == Kirchhoff::AssemblerErrorReason::MissingField);
        CHECK(e.fields() == std::vector<std::string>{"capacitor.manufacturerInfo.datasheetInfo.electrical.capacitance"});
    }
}

namespace {

// The buck of the [sas] case with D1 bound to the 1N5404 datasheet record.
json buck_with_datasheet_diode() {
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(buck_spec(250e3)));
    component_data(tas, "D1") = record("diodes", "1N5404");
    return tas;
}

template <class F>
void refused_without_tj(F&& run) {
    try {
        run();
        FAIL("no throw");
    } catch (const SAS::SasConversionError& e) {
        CHECK(e.reason() == SAS::SasErrorReason::JunctionTemperatureNotStated);
        CHECK(e.fields() == std::vector<std::string>{"junctionTemperature"});
    }
}

// The string api's coded refusal for an unstated junction temperature.
void api_refused_without_tj(const std::string& out) {
    INFO(out.substr(0, 400));
    REQUIRE(out.rfind(Kirchhoff::api::kErrorPrefix, 0) == 0);
    const json e = json::parse(out.substr(std::string(Kirchhoff::api::kErrorPrefix).size())).at("error");
    CHECK(e.at("code") == "SEMICONDUCTOR_CONVERSION_REFUSAL");
    CHECK(e.at("data").at("reason") == "JunctionTemperatureNotStated");
}

}  // namespace

TEST_CASE("extract_operating_point(NGSPICE) lowers a DATASHEET diode at the caller's junction temperature, refuses "
          "it without one", "[lowering-request][sas][paths]") {
    const json tas = buck_with_datasheet_diode();
    using Kirchhoff::ExtractEngine;
    refused_without_tj([&] { Kirchhoff::extract_operating_point(tas, ExtractEngine::NGSPICE, "", kRequirements); });
    refused_without_tj([&] {
        Kirchhoff::extract_operating_point(tas, ExtractEngine::NGSPICE, "", kRequirements, std::nullopt);
    });
    const MAS::OperatingPoint op =
        Kirchhoff::extract_operating_point(tas, ExtractEngine::NGSPICE, "", kRequirements, 25.0);
    CHECK_FALSE(op.get_excitations_per_winding().empty());

    // The string api (WASM extract_operating_point, PyKirchhoff extract_operating_point).
    const std::string t = tas.dump();
    const std::string req = R"({"origin":"REQUIREMENTS"})";
    api_refused_without_tj(Kirchhoff::api::extract_operating_point(t, "ngspice", "", req));
    api_refused_without_tj(Kirchhoff::api::extract_operating_point(t, "ngspice", "", req, std::nullopt));
    api_ok(Kirchhoff::api::extract_operating_point(t, "ngspice", "", req, 25.0));
}

TEST_CASE("component_waveforms lowers a DATASHEET diode at the caller's junction temperature, refuses it without one",
          "[lowering-request][sas][paths]") {
    const json tas = buck_with_datasheet_diode();
    const json window = json::object();
    refused_without_tj([&] { Kirchhoff::component_waveforms(tas, kRequirements, window); });
    refused_without_tj([&] { Kirchhoff::component_waveforms(tas, kRequirements, window, std::nullopt); });
    const json w = Kirchhoff::component_waveforms(tas, kRequirements, window, 25.0);
    CHECK_FALSE(w.at("components").empty());

    // The string api (WASM component_waveforms, PyKirchhoff component_waveforms).
    const std::string t = tas.dump();
    const std::string req = R"({"origin":"REQUIREMENTS"})";
    api_refused_without_tj(Kirchhoff::api::component_waveforms(t, req, "{}"));
    api_refused_without_tj(Kirchhoff::api::component_waveforms(t, req, "{}", std::nullopt));
    api_ok(Kirchhoff::api::component_waveforms(t, req, "{}", 25.0));
}
