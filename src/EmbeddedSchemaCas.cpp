#include "EmbeddedSchemaParse.hpp"
#include "CAS.hpp"   // quicktype structs generated from deps/CAS (+ deps/PEAS)

namespace Kirchhoff::detail {

// CasConverter: REQUIREMENTS reads inputs.designRequirements as CAS::DesignRequirements, DATASHEET reads the part as
// CAS::Capacitor.
std::optional<EmbeddedSchemaRejection> cas_rejection(const nlohmann::json& data, bool requirements) {
    if (requirements) {
        if (const nlohmann::json* dr = design_requirements(data))
            return try_parse<CAS::DesignRequirements>(*dr, "inputs.designRequirements");
        return std::nullopt;
    }
    return try_parse<CAS::Capacitor>(data.at("capacitor"), "capacitor");
}

}  // namespace Kirchhoff::detail
