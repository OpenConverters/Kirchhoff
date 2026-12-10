#pragma once

// CatalogueResolver — resolve the catalogue URIs a TAS document's CIAS bricks carry as component data
// (e.g. "TAS/data/magnetics.ndjson?partNumber=744824310") into the catalogue records they name, IN MEMORY.
//
// The resolved document exists only inside tas_to_spice: it is never written and never returned to the
// caller (ABT #2705, Alf 2026-12-01). A record matches a URI when
// manufacturerInfo.datasheetInfo.part.partNumber OR manufacturerInfo.reference EQUALS the queried part number
// exactly. The URI may add "&manufacturer=<name>" (CIAS, ABT #3539): then only records whose matching
// manufacturerInfo.name EQUALS that name match. Several matching records are Ambiguous and are never narrowed by
// picking one.
//
// Each catalogue file is streamed once per call for all the part numbers the document asks of it (the
// resistor and capacitor catalogues are several GB: they are never loaded whole).

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace Kirchhoff {

// Why a catalogue URI could not be resolved. Callers branch on this, never on the message text.
enum class CatalogueUriError {
    Malformed,          // not of the form TAS/data/<catalogue>.ndjson?partNumber=<pn>[&manufacturer=<name>] (any other
                        // key, a repeated key, a raw '=' / '?' in a value, a bad %XX escape)
    UnknownCatalogue,   // <catalogue-dir>/<catalogue>.ndjson does not exist
    NotFound,           // no record of that catalogue states that part number (by that manufacturer, if asked)
    Ambiguous,          // more than one record states it (by that manufacturer, if asked)
};

const char* to_string(CatalogueUriError e);

struct CatalogueUriFailure {
    std::string component;   // "<stage>.<component>"
    std::string uri;
    CatalogueUriError reason;
    size_t matches = 0;      // records matched (Ambiguous: >= 2)
};

// Thrown when one or more URIs of the document cannot be resolved. reason() is the first failure's reason;
// failures() lists every unresolved URI of the document, so one call reports them all.
class CatalogueUriException : public std::runtime_error {
public:
    explicit CatalogueUriException(std::vector<CatalogueUriFailure> failures);
    CatalogueUriError reason() const { return failures_.front().reason; }
    const std::vector<CatalogueUriFailure>& failures() const { return failures_; }
private:
    std::vector<CatalogueUriFailure> failures_;
};

// A copy of tasDoc in which every brick component whose `data` is a catalogue URI string carries the
// matching catalogue record instead. Throws CatalogueUriException when any URI cannot be resolved.
nlohmann::json resolve_catalogue_uris(const nlohmann::json& tasDoc, const std::string& catalogueDir);

} // namespace Kirchhoff
