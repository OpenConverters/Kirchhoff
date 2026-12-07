#include "CatalogueResolver.hpp"

#include <cctype>
#include <fstream>
#include <map>
#include <set>
#include <sys/stat.h>

namespace Kirchhoff {

using nlohmann::json;

const char* to_string(CatalogueUriError e) {
    switch (e) {
        case CatalogueUriError::Malformed:        return "Malformed";
        case CatalogueUriError::UnknownCatalogue: return "UnknownCatalogue";
        case CatalogueUriError::NotFound:         return "NotFound";
        case CatalogueUriError::Ambiguous:        return "Ambiguous";
    }
    return "?";
}

namespace {

std::string describe(const std::vector<CatalogueUriFailure>& failures) {
    std::string s = "TasAssembler: " + std::to_string(failures.size()) + " catalogue URI(s) cannot be resolved:";
    for (const auto& f : failures) {
        s += "\n  " + f.component + " '" + f.uri + "': " + to_string(f.reason);
        if (f.reason == CatalogueUriError::Ambiguous)
            s += " (" + std::to_string(f.matches) + " records state this part number; none is picked)";
    }
    return s;
}

struct ParsedUri { std::string catalogue, partNumber; };

// %XX -> the byte XX (two hex digits). The URI grammar forbids '%&=?' raw in a part number, so a part number holding
// one is written percent-encoded ("DFE201612E-1R0M=P2" -> "DFE201612E-1R0M%3DP2"). '+' is NOT a space here. A '%'
// not followed by two hex digits makes the URI Malformed (false).
bool percent_decode(const std::string& in, std::string& out) {
    out.clear();
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] != '%') { out += in[i]; continue; }
        if (i + 2 >= in.size()) return false;
        const unsigned char h = static_cast<unsigned char>(in[i + 1]), l = static_cast<unsigned char>(in[i + 2]);
        if (!std::isxdigit(h) || !std::isxdigit(l)) return false;
        out += static_cast<char>(std::stoi(in.substr(i + 1, 2), nullptr, 16));
        i += 2;
    }
    return true;
}

// TAS/data/<catalogue>.ndjson?partNumber=<part number>. The part number is everything after '=', percent-decoded,
// and is compared verbatim (part numbers carry spaces and slashes: "CMPT3904 LEAD FREE", "GBU4K-E3/45").
bool parse_uri(const std::string& uri, ParsedUri& out) {
    static const std::string prefix = "TAS/data/";
    static const std::string mid = ".ndjson?partNumber=";
    if (uri.compare(0, prefix.size(), prefix) != 0) return false;
    const size_t m = uri.find(mid, prefix.size());
    if (m == std::string::npos) return false;
    const std::string cat = uri.substr(prefix.size(), m - prefix.size());
    if (cat.empty()) return false;
    for (char c : cat)
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_')) return false;
    std::string pn;
    if (!percent_decode(uri.substr(m + mid.size()), pn)) return false;
    if (pn.empty()) return false;
    out = {cat, pn};
    return true;
}

bool file_exists(const std::string& p) {
    struct stat st{};
    return ::stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

// Every string value of a `"<key>":` occurrence in one NDJSON line (a cheap pre-filter; the exact match
// is decided on the parsed record).
void string_values_of(const std::string& line, const std::string& quotedKey, std::vector<std::string>& out) {
    size_t pos = 0;
    while ((pos = line.find(quotedKey, pos)) != std::string::npos) {
        size_t i = pos + quotedKey.size();
        pos = i;
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
        if (i >= line.size() || line[i] != ':') continue;
        ++i;
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
        if (i >= line.size() || line[i] != '"') continue;
        const size_t start = ++i;
        bool escaped = false;
        while (i < line.size() && line[i] != '"') {
            if (line[i] == '\\') { escaped = true; ++i; }
            ++i;
        }
        if (i >= line.size()) continue;
        std::string raw = line.substr(start, i - start);
        if (escaped) raw = json::parse("\"" + raw + "\"").get<std::string>();
        out.push_back(std::move(raw));
    }
}

// The manufacturerInfo objects of a catalogue record: under the discriminator ({"magnetic": {...}}) or one
// level further for the families with a sub-kind ({"semiconductor": {"diode": {...}}}).
std::vector<const json*> manufacturer_infos(const json& rec) {
    std::vector<const json*> out;
    if (!rec.is_object()) return out;
    for (const auto& [k, v] : rec.items()) {
        if (!v.is_object()) continue;
        if (v.contains("manufacturerInfo") && v.at("manufacturerInfo").is_object())
            out.push_back(&v.at("manufacturerInfo"));
        for (const auto& [k2, v2] : v.items())
            if (v2.is_object() && v2.contains("manufacturerInfo") && v2.at("manufacturerInfo").is_object())
                out.push_back(&v2.at("manufacturerInfo"));
    }
    return out;
}

bool states_part_number(const json& rec, const std::string& pn) {
    for (const json* mi : manufacturer_infos(rec)) {
        if (mi->contains("reference") && mi->at("reference").is_string() && mi->at("reference").get<std::string>() == pn)
            return true;
        if (mi->contains("datasheetInfo") && mi->at("datasheetInfo").is_object()) {
            const json& di = mi->at("datasheetInfo");
            if (di.contains("part") && di.at("part").is_object() && di.at("part").contains("partNumber")
                && di.at("part").at("partNumber").is_string()
                && di.at("part").at("partNumber").get<std::string>() == pn)
                return true;
        }
    }
    return false;
}

} // namespace

CatalogueUriException::CatalogueUriException(std::vector<CatalogueUriFailure> failures)
    : std::runtime_error(describe(failures)), failures_(std::move(failures)) {}

json resolve_catalogue_uris(const json& tasDoc, const std::string& catalogueDir) {
    json doc = tasDoc;
    struct Site { json* data; std::string component, uri; ParsedUri parsed; };
    std::vector<Site> sites;
    std::vector<CatalogueUriFailure> failures;

    if (doc.contains("topology") && doc.at("topology").contains("stages"))
        for (auto& stage : doc.at("topology").at("stages")) {
            if (!stage.contains("circuit") || !stage.at("circuit").is_object()
                || !stage.at("circuit").contains("components"))
                continue;
            const std::string sname = stage.value("name", std::string());
            for (auto& comp : stage.at("circuit").at("components")) {
                if (!comp.contains("data") || !comp.at("data").is_string()) continue;
                const std::string uri = comp.at("data").get<std::string>();
                const std::string where = sname + "." + comp.value("name", std::string());
                ParsedUri p;
                if (!parse_uri(uri, p)) {
                    failures.push_back({where, uri, CatalogueUriError::Malformed, 0});
                    continue;
                }
                sites.push_back({&comp.at("data"), where, uri, p});
            }
        }

    // catalogue -> part numbers wanted of it
    std::map<std::string, std::set<std::string>> wanted;
    for (const auto& s : sites) wanted[s.parsed.catalogue].insert(s.parsed.partNumber);

    // (catalogue, part number) -> every matching record
    std::map<std::pair<std::string, std::string>, std::vector<json>> found;
    std::set<std::string> missingCatalogues;
    static const std::string kPartNumber = "\"partNumber\"", kReference = "\"reference\"";
    for (const auto& [cat, pns] : wanted) {
        const std::string path = catalogueDir + "/" + cat + ".ndjson";
        if (!file_exists(path)) { missingCatalogues.insert(cat); continue; }
        std::ifstream in(path, std::ios::binary);
        if (!in)
            throw std::runtime_error("TasAssembler: cannot open catalogue '" + path + "'");
        std::string line;
        std::vector<std::string> values;
        bool first = true;
        while (std::getline(in, line)) {
            if (first) {
                first = false;
                if (line.rfind("version https://git-lfs.github.com/spec/", 0) == 0)
                    throw std::runtime_error("TasAssembler: catalogue '" + path + "' is an unfetched git-LFS "
                                             "pointer, not data (run git lfs pull)");
            }
            values.clear();
            string_values_of(line, kPartNumber, values);
            string_values_of(line, kReference, values);
            std::set<std::string> hits;
            for (const auto& v : values)
                if (pns.count(v)) hits.insert(v);
            if (hits.empty()) continue;
            const json rec = json::parse(line);
            for (const auto& pn : hits)
                if (states_part_number(rec, pn)) found[{cat, pn}].push_back(rec);
        }
    }

    for (auto& s : sites) {
        if (missingCatalogues.count(s.parsed.catalogue)) {
            failures.push_back({s.component, s.uri, CatalogueUriError::UnknownCatalogue, 0});
            continue;
        }
        auto it = found.find({s.parsed.catalogue, s.parsed.partNumber});
        const size_t n = (it == found.end()) ? 0 : it->second.size();
        if (n == 0) { failures.push_back({s.component, s.uri, CatalogueUriError::NotFound, 0}); continue; }
        if (n > 1)  { failures.push_back({s.component, s.uri, CatalogueUriError::Ambiguous, n}); continue; }
        *s.data = it->second.front();
    }
    if (!failures.empty()) throw CatalogueUriException(std::move(failures));
    return doc;
}

} // namespace Kirchhoff
