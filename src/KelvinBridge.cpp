// Kirchhoff -> Kelvin bridge: the KH::api component-sourcing verbs forward to Kelvin (the shared
// deterministic selector), so selection logic lives in exactly one place. Kept in its own TU (part
// of the `kirchhoff` core lib) so KirchhoffApi.cpp itself carries no Kelvin include — every target
// that links `kirchhoff` gets these, and the WASM/shared-API builds inherit them via the core lib.
#include "KirchhoffApi.hpp"
#include "ApiError.hpp"     // guarded(): the api's coded error envelope, the same at every entry point
#include "KelvinRequest.hpp" // the seed keys that stay in the TAS but are not sent to Kelvin (ABT #3693)

#include <string>

#include <nlohmann/json.hpp>

#include "CrossRef.hpp"   // kelvin::crossref::cross_reference_json
#include "Index.hpp"     // kelvin::shard_format_version
#include "KelvinApi.hpp"  // kelvin::api::Engine / select_components / bind_part
#include "Select.hpp"     // kelvin::NoCandidates

using json = nlohmann::json;

namespace Kirchhoff {
namespace api {

std::string select_components(const std::string& tasJson, const std::string& dataDir,
                              const std::string& cacheDir, const std::string& optionsJson) {
    return guarded([&] {
        kelvin::api::Engine engine(dataDir, cacheDir, /*quiet=*/true);
        json options = optionsJson.empty() ? json::object() : json::parse(optionsJson);
        // Kelvin reads the seeds of a COPY without the design-only keys; the caller's TAS is not touched.
        const json searchTas = kelvin_request::search_tas(json::parse(tasJson));
        return kelvin::api::select_components(engine, searchTas, options).dump();
    });
}

std::string bind_part(const std::string& tasJson, const std::string& ref,
                      const std::string& envelopeJson) {
    return guarded([&] {
        return kelvin::api::bind_part(json::parse(tasJson), ref, json::parse(envelopeJson)).dump();
    });
}

// --- browser sourcing: a persistent in-module engine fed prebuilt shard bytes ---------------
namespace {
kelvin::api::Engine& web_engine() {
    static kelvin::api::Engine engine("", "", /*quiet=*/true);  // no filesystem; shards loaded by bytes
    return engine;
}
}  // namespace

std::string kelvin_load_shard(const std::string& family, const std::string& shardBytes) {
    return guarded([&] {
        kelvin::ShardMeta m = web_engine().load_shard_bytes(family, shardBytes);
        return json{{"family", kelvin::family_name(m.family)},
                    {"rowCount", m.row_count},
                    {"buildId", m.build_id}}
            .dump();
    });
}

unsigned kelvin_shard_format_version() { return kelvin::shard_format_version(); }

std::string kelvin_select(const std::string& category, const std::string& reqJson,
                          const std::string& optionsJson) {
    try {
        // reqJson is one component's designRequirements seed; Kelvin gets it without the keys that are
        // design context, not part limits (KelvinRequest.hpp).
        const json seed = reqJson.empty() ? json::object() : json::parse(reqJson);
        const json req = kelvin_request::search_requirements(kelvin_request::seed_family_of_category(category), seed);
        json options = optionsJson.empty() ? json::object() : json::parse(optionsJson);
        return web_engine().select(category, req, options).dump();
    } catch (const kelvin::NoCandidates& e) {
        return json{{"error", "NoCandidates"},
                    {"category", e.category},
                    {"rejections", e.rejections},
                    {"totalRowsConsidered", e.total_rows_considered}}
            .dump();
    } catch (...) {
        return current_exception_error();
    }
}

std::string cross_reference_string(const std::string& category, const std::string& originalJson,
                                   const std::string& candidatesJson, const std::string& optionsJson) {
    try {
        return kelvin::crossref::cross_reference_json(category, json::parse(originalJson),
                                                      json::parse(candidatesJson), json::parse(optionsJson))
            .dump();
    } catch (...) {
        return current_exception_error();
    }
}

}  // namespace api
}  // namespace Kirchhoff
