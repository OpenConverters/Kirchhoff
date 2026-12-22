#pragma once
// Internal to EmbeddedSchema*.cpp: one generated parse, and the inputs.designRequirements lookup.

#include <exception>
#include <optional>
#include <string>
#include <nlohmann/json.hpp>
#include "EmbeddedSchema.hpp"

namespace Kirchhoff::detail {

// Run one generated parse. The try holds nothing but the generated from_json, so any exception it throws (quicktype's
// bare runtime_error for an enum value or union it does not know, nlohmann's type_error for a wrong JSON type) means
// exactly one thing: the document does not conform to the schema copy the struct was generated from.
template <class T>
std::optional<EmbeddedSchemaRejection> try_parse(const nlohmann::json& j, const std::string& path) {
    try {
        (void)j.get<T>();
        return std::nullopt;
    } catch (const std::exception& e) {
        return EmbeddedSchemaRejection{path, e.what()};
    }
}

inline const nlohmann::json* design_requirements(const nlohmann::json& data) {
    if (!data.contains("inputs") || !data.at("inputs").is_object()) return nullptr;
    const nlohmann::json& in = data.at("inputs");
    return in.contains("designRequirements") ? &in.at("designRequirements") : nullptr;
}

}  // namespace Kirchhoff::detail
