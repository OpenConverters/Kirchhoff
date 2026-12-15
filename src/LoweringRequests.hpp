#pragma once

// The lowering requests Kirchhoff states to SAS and CAS (PSMA wp0a2: SAS SasLoweringRequest, CAS CasLoweringRequest;
// Alf 2026-12-08). Neither request has a default: every lowering states one.
//
//   SAS: Kirchhoff renders diodes as SPICE D cards (DiodeModel::SPICE_DIODE_CARD). The analysis junction temperature
//        is the one the CALLER states (AssemblyOptions::junctionTemperature, the api's junctionTemperature): there is
//        no default and Kirchhoff never assumes one. SAS refuses a DATASHEET lowering without it
//        (SasErrorReason::JunctionTemperatureNotStated, SAS dadb580); a REQUIREMENTS (ideal) lowering never reads it
//        and is lowered with none stated.
//   CAS: the converter's operating switching frequency (a DATASHEET capacitor's ESR is read there). Not stated ->
//        AssemblerError MissingField naming where it is read from (never an assumed frequency). The TAS assembler
//        derives it where the design states none (deriveSwitchingFrequency: the pwm stimulus, else the controller's
//        clock from its R_T / C_T, ruling 20 of ABT #3049) only when a lowering first needs it, so the controller clock
//        is known before the first part that needs it is lowered; the derivation throws its own typed refusal.
//
// A capacitor whose CAPACITANCE alone is read (a controller's C_T timing capacitor, passive_value) is not lowered at
// all: capacitor_capacitance reads the value through PEAS::resolve_dimensional_values, so it needs no frequency and
// no ESR (Alf 2026-12-08).

#include <functional>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "CasConverter.hpp"
#include "DimensionJson.hpp"   // PEAS::resolve_dimensional_values — JSON overload
#include "Fidelity.hpp"
#include "SasConverter.hpp"
#include "TasAssembler.hpp"

namespace Kirchhoff {

// What the caller and the design state for the family lowerings. Unset = not stated.
struct LoweringConditions {
    std::optional<double> junctionTemperature;   // analysis junction temperature [degC], from the caller
    std::optional<double> switchingFrequency;    // the converter's operating switching frequency [Hz]
    // Where switchingFrequency is read from, for the MissingField refusal when it is absent.
    std::string switchingFrequencySource = "inputs.designRequirements.switchingFrequency";
    // The stand-in the caller asked for on this part (AssemblyOptions::semiconductorStandIns); none: its full model.
    std::optional<SAS::SemiconductorStandIn> semiconductorStandIn;
    // When switchingFrequency is unset: derives it on first need, or throws the typed refusal saying why it cannot
    // (never returns a default). Empty: nothing to derive from (MissingField naming switchingFrequencySource).
    std::function<double()> deriveSwitchingFrequency;
};

// The SAS request: SPICE diode cards at the stated junction temperature, or none stated (SAS refuses a DATASHEET
// lowering then; an ideal lowering does not read it). A DATASHEET MOSFET's Coss curve is lowered as the PEAS
// piecewiseLinearCapacitance atom (C linear between the measured points, Q quadratic per segment; CIAS emits two
// exact pwl tables on ngspice, the closed uramp sum on LTspice): the Coss model Kirchhoff simulates with (Alf,
// continuous Coss, D6).
// With a stand-in stated for the part, the same request with_stand_in (SAS refuses one that does not apply to the part).
inline SAS::SasLoweringRequest sas_request(const LoweringConditions& c) {
    const SAS::SasLoweringRequest r =
        SAS::SasLoweringRequest::spice_diode_card(c.junctionTemperature, SAS::CossModel::PIECEWISE_LINEAR_CAPACITANCE);
    return c.semiconductorStandIn ? r.with_stand_in(*c.semiconductorStandIn) : r;
}

// The CAS request for the part `ref`: the operating switching frequency, whatever the origin.
inline CAS::CasLoweringRequest cas_request(const LoweringConditions& c, const std::string& ref) {
    if (!c.switchingFrequency && c.deriveSwitchingFrequency)
        return CAS::CasLoweringRequest::at_switching_frequency(c.deriveSwitchingFrequency());
    if (!c.switchingFrequency)
        throw AssemblerError(AssemblerErrorReason::MissingField, {c.switchingFrequencySource},
                             "Kirchhoff: capacitor '" + ref + "' is lowered at the converter's switching frequency, "
                             "and the design states none (" + c.switchingFrequencySource + ")");
    return CAS::CasLoweringRequest::at_switching_frequency(*c.switchingFrequency);
}

// A capacitor's capacitance [F] without lowering it: the field CAS's own lowering reads at this origin, resolved with
// PEAS::resolve_dimensional_values. REQUIREMENTS: inputs.designRequirements.capacitance. DATASHEET:
// capacitor.manufacturerInfo.datasheetInfo.electrical.capacitance, or modelParams.cs when the fidelity allows stored
// model parameters and the record states it (as CAS does). MKF_MODEL is a MAS-only origin: refused, as CAS refuses
// it. A missing value throws AssemblerError MissingField naming the field (never a default).
inline double capacitor_capacitance(const nlohmann::json& d, const PEAS::Fidelity& f, const std::string& ref) {
    using Origin = PEAS::Fidelity::Origin;
    auto missing = [&](const std::string& field) -> AssemblerError {
        return AssemblerError(AssemblerErrorReason::MissingField, {field},
                              "Kirchhoff: capacitor '" + ref + "' states no " + field);
    };
    if (f.origin == Origin::MKF_MODEL)
        throw CAS::CasConversionError(CAS::CasErrorReason::OriginNotSupported, {},
                                      "CAS: MKF_MODEL origin is only valid for MAS (magnetic)");
    if (f.origin == Origin::REQUIREMENTS) {
        const char* field = "inputs.designRequirements.capacitance";
        if (!d.contains("inputs") || !d.at("inputs").is_object() || !d.at("inputs").contains("designRequirements")
            || !d.at("inputs").at("designRequirements").is_object()
            || !d.at("inputs").at("designRequirements").contains("capacitance"))
            throw missing(field);
        return PEAS::resolve_dimensional_values(d.at("inputs").at("designRequirements").at("capacitance"));
    }
    const char* field = "capacitor.manufacturerInfo.datasheetInfo.electrical.capacitance";
    if (!d.contains("capacitor") || !d.at("capacitor").is_object()
        || !d.at("capacitor").contains("manufacturerInfo")
        || !d.at("capacitor").at("manufacturerInfo").contains("datasheetInfo"))
        throw missing("capacitor.manufacturerInfo.datasheetInfo");
    const nlohmann::json& ds = d.at("capacitor").at("manufacturerInfo").at("datasheetInfo");
    if (f.allowStoredModelParams && ds.contains("modelParams") && ds.at("modelParams").is_object()
        && ds.at("modelParams").contains("cs") && ds.at("modelParams").at("cs").is_number())
        return ds.at("modelParams").at("cs").get<double>();
    if (!ds.contains("electrical") || !ds.at("electrical").is_object() || !ds.at("electrical").contains("capacitance"))
        throw missing(field);
    return PEAS::resolve_dimensional_values(ds.at("electrical").at("capacitance"));
}

}  // namespace Kirchhoff
