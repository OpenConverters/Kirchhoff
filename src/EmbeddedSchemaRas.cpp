#include "EmbeddedSchemaParse.hpp"
#include "RAS.hpp"   // quicktype structs generated from deps/RAS (+ deps/PEAS)

namespace Kirchhoff::detail {

// RasConverter: REQUIREMENTS reads inputs.designRequirements as RAS::DesignRequirements, DATASHEET reads the part as
// RAS::Resistor (varistor and thermistor are read as raw JSON).
std::optional<EmbeddedSchemaRejection> ras_rejection(const nlohmann::json& data, bool requirements) {
    if (requirements) {
        if (const nlohmann::json* dr = design_requirements(data))
            return try_parse<RAS::DesignRequirements>(*dr, "inputs.designRequirements");
        return std::nullopt;
    }
    return try_parse<RAS::Resistor>(data.at("resistor"), "resistor");
}

}  // namespace Kirchhoff::detail
