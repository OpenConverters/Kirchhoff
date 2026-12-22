// Kirchhoff -> Kelvin bridge: the KH::api component-sourcing verbs forward to Kelvin (the shared
// deterministic selector), so selection logic lives in exactly one place. Kept in its own TU (part
// of the `kirchhoff` core lib) so KirchhoffApi.cpp itself carries no Kelvin include — every target
// that links `kirchhoff` gets these, and the WASM/shared-API builds inherit them via the core lib.
#include "KirchhoffApi.hpp"
#include "ApiError.hpp"     // guarded(): the api's coded error envelope, the same at every entry point
#include "KelvinRequest.hpp" // the request Kirchhoff builds from its own seeds; caller requests pass through (ABT #3693)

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
        // The TAS's seeds are Kirchhoff's own: Kelvin reads a COPY whose seeds are the requests Kirchhoff builds
        // from them (KelvinRequest.hpp); the caller's TAS is not touched.
        const json tas = json::parse(tasJson);
        const json searchTas = kelvin_request::search_tas(tas);
        json result = kelvin::api::select_components(engine, searchTas, options);
        // Every key left out is listed per component with its reason (notSent), so a limit hand-written into
        // the TAS under one of those names is never dropped without notice.
        kelvin_request::annotate_not_sent(result, tas);
        return result.dump();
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

namespace detail {
std::string kelvin_select_via(const KelvinSelectFn& select, const std::string& category,
                              const std::string& reqJson, const std::string& optionsJson) {
    try {
        // The caller's requirements reach Kelvin as written: a key Kelvin does not read is Kelvin's to refuse
        // (ABT #3693). Kirchhoff's own seeds are reduced to a request by kelvin_seed_request, not here.
        const json req = reqJson.empty() ? json::object() : json::parse(reqJson);
        const json options = optionsJson.empty() ? json::object() : json::parse(optionsJson);
        return select(category, req, options).dump();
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
}  // namespace detail

std::string kelvin_select(const std::string& category, const std::string& reqJson,
                          const std::string& optionsJson) {
    return detail::kelvin_select_via(
        [](const std::string& cat, const json& req, const json& options) {
            return web_engine().select(cat, req, options);
        },
        category, reqJson, optionsJson);
}

std::string kelvin_seed_request(const std::string& tasJson, const std::string& ref) {
    return guarded([&] { return kelvin_request::seed_request_for(json::parse(tasJson), ref).dump(); });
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
