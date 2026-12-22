#include "EmbeddedSchema.hpp"

namespace Kirchhoff {

std::optional<EmbeddedSchemaRejection> embedded_schema_rejection(const nlohmann::json& data, const PEAS::Fidelity& f) {
    if (!data.is_object()) return std::nullopt;
    const bool requirements = f.origin == PEAS::Fidelity::Origin::REQUIREMENTS;
    if (data.contains("resistor")) return detail::ras_rejection(data, requirements);
    if (data.contains("capacitor")) return detail::cas_rejection(data, requirements);
    if (data.contains("semiconductor") && data.at("semiconductor").is_object() && !requirements)
        return detail::sas_rejection(data.at("semiconductor"));
    return std::nullopt;
}

}  // namespace Kirchhoff
