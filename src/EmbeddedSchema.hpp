#pragma once

// Kirchhoff::embedded_schema_rejection — does a component document parse into the typed structs the family converters
// will read it through?
//
// RAS / CAS / SAS read a part through quicktype structs generated at build time from the schema copies Kirchhoff is
// built against (deps/RAS, deps/CAS, deps/SAS and their deps/PEAS). A document those structs reject (typically a
// catalogue record using an enum value added to the schemas after Kirchhoff's pins, e.g. PEAS terminalFinish 'tin')
// makes the generated from_json throw a bare std::runtime_error with no path and no code, which used to escape the
// assembler untyped. The assembler calls this for every component before lowering anything and refuses a rejected
// document with AssemblerErrorReason::ComponentNotSchemaConformant, located on the component.
//
// Only the parses the converters themselves make are tried, under the same fidelity conditions (RAS/CAS: the part when
// the component is real, inputs.designRequirements when it is REQUIREMENTS; SAS: the device when it is real), so a
// document the converters would never parse is not refused here. Families read as raw JSON (AAS, CTAS, CIAS, MAS's
// datasheet path) have no generated parse to try.

#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include "Fidelity.hpp"

namespace Kirchhoff {

struct EmbeddedSchemaRejection {
    std::string path;     // the document path whose generated parse failed, e.g. "resistor", "semiconductor.mosfet"
    std::string detail;   // the generated parser's own message (for people; not a contract)
};

// nullopt: every parse the family converter will make of `data` at fidelity `f` succeeds (or there is none).
std::optional<EmbeddedSchemaRejection> embedded_schema_rejection(const nlohmann::json& data, const PEAS::Fidelity& f);

namespace detail {   // one translation unit per family: the quicktype headers cannot share one (they each define
                     // nlohmann::adl_serializer for the same std::variant types)
std::optional<EmbeddedSchemaRejection> ras_rejection(const nlohmann::json& data, bool requirements);
std::optional<EmbeddedSchemaRejection> cas_rejection(const nlohmann::json& data, bool requirements);
std::optional<EmbeddedSchemaRejection> sas_rejection(const nlohmann::json& semiconductor);
}  // namespace detail

}  // namespace Kirchhoff
