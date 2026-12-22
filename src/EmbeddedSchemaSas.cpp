#include "EmbeddedSchemaParse.hpp"
#include "SAS.hpp"   // quicktype structs generated from deps/SAS (+ deps/PEAS)

namespace Kirchhoff::detail {

// SasConverter: a real device is read as its generated struct (an ideal one as raw JSON; the caller checks fidelity).
std::optional<EmbeddedSchemaRejection> sas_rejection(const nlohmann::json& s) {
    if (s.contains("mosfet")) return try_parse<SAS::Mosfet>(s.at("mosfet"), "semiconductor.mosfet");
    if (s.contains("diode")) return try_parse<SAS::Diode>(s.at("diode"), "semiconductor.diode");
    if (s.contains("bjt")) return try_parse<SAS::Bjt>(s.at("bjt"), "semiconductor.bjt");
    if (s.contains("optocoupler")) return try_parse<SAS::Optocoupler>(s.at("optocoupler"), "semiconductor.optocoupler");
    return std::nullopt;
}

}  // namespace Kirchhoff::detail
