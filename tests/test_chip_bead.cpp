// Chip beads in a deck (Alf, 2026-12-12): MAS lowers a DATASHEET chip bead to its DC resistance in series with at most two
// sections of (L parallel R) and at most one capacitor, fitted to the maker's whole curve, with no DC-current effect.
//
//   [ac] the bead's subcircuit, run in ngspice (.ac, in process), has the maker's |Z| over the whole curve.
//   [report] a bead in an assembled circuit is listed in AssemblyReport::chipBeads and the api's "chipBeads", typed.
//
// Real parts: Murata BLM41PG600SH1 (TI PMP10111, FB1) and BLM31SN500SN1 (TI PMP20774, L1), and the hard ones:
// BLM18KG102SH1 (falls 250-fold past its peak), BLM03BB100SN1 (states a maximum DC resistance above what Murata measured),
// BLM18SP300SH1 (its curve has a series capacitor of the measurement in it). Read from KH_TAS_CATALOGUE_DIR. A missing catalogue directory FAILS these tests; it never skips them.

#include "ApiError.hpp"
#include "Buck.hpp"
#include "CatalogueResolver.hpp"
#include "CiasCircuitConverter.hpp"
#include "KirchhoffApi.hpp"
#include "MasConverter.hpp"
#include "NgspiceRunner.hpp"
#include "TasAssembler.hpp"

#include <nlohmann/json.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <complex>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using nlohmann::json;

#ifndef KH_TAS_CATALOGUE_DIR
#define KH_TAS_CATALOGUE_DIR ""
#endif

namespace {

// The catalogue record of a magnetic, through Kirchhoff's resolver.
json magnetic_record(const std::string& pn) {
    const std::string dir = KH_TAS_CATALOGUE_DIR;
    INFO("KH_TAS_CATALOGUE_DIR='" << dir << "' (configure with -DKH_TAS_CATALOGUE_DIR=<TAS/data>)");
    REQUIRE(!dir.empty());
    json stage;
    stage["name"] = "s";
    stage["circuit"] = json{{"name", "b"}, {"ports", json::array()}, {"connections", json::array()},
                            {"components", json::array({json{{"name", "X"},
                                                             {"data", "TAS/data/magnetics.ndjson?partNumber=" + pn}}})}};
    json doc;
    doc["topology"]["stages"] = json::array({stage});
    return Kirchhoff::resolve_catalogue_uris(doc, dir)
        .at("topology").at("stages").at(0).at("circuit").at("components").at(0).at("data");
}

// The maker's whole |Z| curve: {frequency, |Z|} at each stated point.
std::vector<std::pair<double, double>> maker_curve(const json& record) {
    std::vector<std::pair<double, double>> curve;
    for (const auto& p : record.at("magnetic").at("manufacturerInfo").at("datasheetInfo").at("electrical").at(0)
                               .at("impedancePoints"))
        curve.emplace_back(p.at("frequency").get<double>(), p.at("impedance").at("magnitude").get<double>());
    REQUIRE(!curve.empty());
    return curve;
}

// |Z| of the network MAS reports for a bead (MasConverter.hpp, ChipBeadModel), worked out here from its elements.
double reported_impedance(const MAS::ChipBeadModel& m, double f) {
    using C = std::complex<double>;
    const C s(0.0, 2.0 * std::acos(-1.0) * f);
    const C capacitor = m.capacitance ? s * *m.capacitance : C(0.0);
    C z(0.0);
    for (size_t i = 0; i < m.sections.size(); ++i) {
        C y = 1.0 / m.sections[i].resistance + 1.0 / (s * m.sections[i].inductance);
        if (i == 0 && m.capacitorPlace == MAS::BeadCapacitorPlace::ACROSS_FIRST_SECTION) y += capacitor;
        z += 1.0 / y;
    }
    if (m.capacitorPlace == MAS::BeadCapacitorPlace::ACROSS_BOTH_SECTIONS) z = 1.0 / (1.0 / z + capacitor);
    return std::abs(z + m.dcResistance);
}

struct BeadBuck {
    json tas;
    std::string stage, component;   // where the bead is
};

BeadBuck buck_with_bead() {
    // TEST INPUT: a buck whose inductor slot holds the bead. It only takes the bead through the assembler; its
    // waveforms mean nothing and no test reads them.
    json spec;
    spec["designRequirements"]["inputVoltage"] = {{"minimum", 20.0}, {"nominal", 24.0}, {"maximum", 28.0}};
    spec["designRequirements"]["switchingFrequency"]["nominal"] = 250e3;
    spec["designRequirements"]["outputs"] = json::array({{{"name", "out"}, {"voltage", {{"nominal", 12.0}}}}});
    spec["operatingPoints"] = json::array({{{"name", "op"}, {"inputVoltage", 24.0}, {"ambientTemperature", 25.0},
                                            {"outputs", json::array({{{"name", "out"}, {"power", 24.0}}})}}});
    json tas = Kirchhoff::build_buck_tas(Kirchhoff::design_buck(spec));
    BeadBuck out;
    for (auto& st : tas.at("topology").at("stages"))
        if (st.contains("circuit") && st.at("circuit").is_object())
            for (auto& c : st.at("circuit").at("components"))
                if (c.at("data").is_object() && c.at("data").contains("magnetic")) {
                    out.stage = st.at("name");
                    out.component = c.at("name");
                    c["data"] = magnetic_record("BLM41PG600SH1");
                }
    REQUIRE(!out.component.empty());
    out.tas = std::move(tas);
    return out;
}

const PEAS::Fidelity kDatasheet(PEAS::Fidelity::Origin::DATASHEET);

}  // namespace

TEST_CASE("A chip bead's subcircuit has the maker's impedance in ngspice", "[bead][ac][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    // limit: rms |Z| error over every point of the maker's curve (what the fit's target is defined on); the fit's own is 1.4 / 0.001 / 18.6 / 4.1 %.
    const std::vector<std::pair<std::string, double>> parts{
        {"BLM41PG600SH1", 0.02}, {"BLM31SN500SN1", 1e-3}, {"BLM18KG102SH1", 0.20}, {"BLM03BB100SN1", 0.06}};
    for (const auto& [pn, limit] : parts) {
        double sum = 0.0;
        size_t count = 0;
        const json record = magnetic_record(pn);
        const MAS::MasLowering low = MAS::mas_lower(record, kDatasheet, "bead", 0);
        const json& leaf = low.leaf;
        const std::string subckt = CIAS::CiasCircuitConverter(CIAS::CircuitSimulator::Ngspice).to_subckt_json(leaf);
        for (const auto& [f, zMaker] : maker_curve(record)) {
            std::ostringstream deck;
            deck.precision(17);
            // 1 A AC through the bead: its voltage is its impedance.
            deck << "* chip bead " << pn << "\n" << subckt << "\nI1 0 a AC 1\nXbead a 0 bead\n.ac lin 1 " << f << " " << f
                 << "\n.end\n";
            INFO(pn << " at " << f << " Hz\n" << deck.str());
            const auto r = Kirchhoff::run_ngspice_in_process(deck.str());
            REQUIRE(r.success);
            REQUIRE(r.vectors.count("a") == 1);
            REQUIRE(r.vectorsImag.count("a") == 1);
            const double z = std::hypot(r.vectors.at("a").back(), r.vectorsImag.at("a").back());
            INFO("ngspice |Z| " << z << ", maker " << zMaker);
            CHECK(std::abs(z / reported_impedance(low.chipBead.value(), f) - 1.0) < 1e-5);   // the reported network, exactly
            sum += (z / zMaker - 1.0) * (z / zMaker - 1.0);
            ++count;
        }
        INFO(pn);
        CHECK(std::sqrt(sum / static_cast<double>(count)) < limit);
    }
}

TEST_CASE("The beads that were hardest to fit are within the target, or say that they are not", "[bead][fit]") {
    auto model = [](const char* pn) { return MAS::mas_lower(magnetic_record(pn), kDatasheet, "bead", 0).chipBead.value(); };
    const auto steep = model("BLM18KG102SH1");
    CHECK(steep.withinTarget);
    CHECK(steep.rmsImpedanceError < MAS::BEAD_IMPEDANCE_ERROR_TARGET);
    CHECK(steep.dcResistanceSource == MAS::BeadDcResistanceSource::STATED);
    const auto measured = model("BLM03BB100SN1");           // states at most 0.4 ohm, measured 0.16 ohm at 1 MHz
    CHECK(measured.withinTarget);
    CHECK(measured.dcResistanceSource == MAS::BeadDcResistanceSource::MEASURED_AT_LOWEST_FREQUENCY);
    CHECK(std::abs(measured.dcResistance - 0.16) < 1e-3);
    const auto artefact = model("BLM18SP300SH1");           // capacitive below 1.9 MHz although it conducts DC
    CHECK_FALSE(artefact.withinTarget);
    CHECK(artefact.rmsImpedanceError > MAS::BEAD_IMPEDANCE_ERROR_TARGET);
}

TEST_CASE("A chip bead in an assembled circuit is reported with its fit and its DC-current label", "[bead][report]") {
    const auto [tas, stage, component] = buck_with_bead();
    Kirchhoff::AssemblyReport report;
    const std::string deck = Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS),
                                                       Kirchhoff::AssemblyOptions{}, report);
    REQUIRE(report.chipBeads.size() == 1);
    const Kirchhoff::ChipBead& b = report.chipBeads.front();
    CHECK(b.stage == stage);
    CHECK(b.component == component);
    CHECK(b.model.dcCurrentEffect == MAS::BeadDcCurrentEffect::NO_DC_CURRENT_EFFECT);
    REQUIRE(b.model.sections.size() == 2);

    // The deck's cards carry the reported elements.
    std::map<std::string, double> cards;
    std::istringstream in(deck);
    for (std::string line; std::getline(in, line);) {
        std::istringstream l(line);
        std::string n, p, m, v;
        if ((l >> n >> p >> m >> v) && (n[0] == 'R' || n[0] == 'L' || n[0] == 'C') && n.find(component) != std::string::npos)
            cards[n] = std::stod(v);
    }
    INFO(deck);
    auto has = [&](double value) {
        for (const auto& [n, v] : cards) if (std::abs(v / value - 1.0) < 1e-5) return true;
        return false;
    };
    CHECK(cards.size() == 6);
    CHECK(has(b.model.dcResistance));
    REQUIRE(b.model.capacitance.has_value());
    CHECK(has(*b.model.capacitance));
    for (const auto& s : b.model.sections) {
        CHECK(has(s.inductance));
        CHECK(has(s.resistance));
    }

    const std::string out = Kirchhoff::api::assemble_ngspice_circuit(tas.dump(), R"({"origin":"REQUIREMENTS"})", "",
                                                                     Kirchhoff::api::LeakageProviderJson());
    REQUIRE(out.rfind(Kirchhoff::api::kErrorPrefix, 0) != 0);
    const json entries = json::parse(out).at("chipBeads");
    REQUIRE(entries.size() == 1);
    CHECK(entries.at(0) == Kirchhoff::to_json(b));
    CHECK(entries.at(0).at("dcCurrentEffect") == "NO_DC_CURRENT_EFFECT");
    CHECK(entries.at(0).at("capacitorPlace") == "ACROSS_FIRST_SECTION");
    CHECK(entries.at(0).at("dcResistanceSource") == "STATED");
    CHECK(entries.at(0).at("withinTarget") == true);
}

TEST_CASE("simulate_ngspice reports the chip beads of the circuit it ran", "[bead][report][ngspice]") {
    REQUIRE(Kirchhoff::ngspice_in_process_available());
    const auto [tas, stage, component] = buck_with_bead();
    Kirchhoff::AssemblyReport report;
    Kirchhoff::tas_to_ngspice(tas, PEAS::Fidelity(PEAS::Fidelity::Origin::REQUIREMENTS), Kirchhoff::AssemblyOptions{}, report);
    const std::string out = Kirchhoff::api::simulate_ngspice(tas.dump(), R"({"origin":"REQUIREMENTS"})");
    REQUIRE(out.rfind(Kirchhoff::api::kErrorPrefix, 0) != 0);
    const json result = json::parse(out);
    INFO(result.at("error").dump());
    CHECK(result.at("success") == true);
    REQUIRE(result.at("chipBeads").size() == 1);
    CHECK(result.at("chipBeads").at(0) == Kirchhoff::to_json(report.chipBeads.at(0)));
}
