#include "RangeTurnsRatio.hpp"
#include "KirchhoffConfig.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace Kirchhoff {

double range_turns_ratio(const RangeTurnsRatioRequest& request,
                         const std::function<TwoSidedRegulationCheck(double, double)>& regulationAt) {
    const double vinMin = request.inputVoltageMin, vinNom = request.inputVoltageNominal, vinMax = request.inputVoltageMax;
    const double preferred = request.preferred;
    std::vector<double> corners{vinMin};
    if (vinNom > vinMin && vinNom < vinMax) corners.push_back(vinNom);
    corners.push_back(vinMax);
    auto regulates_range = [&](double n) {
        return std::all_of(corners.begin(), corners.end(), [&](double v) { return regulationAt(n, v).regulates(); });
    };
    // The ratios for which every input of the range regulates, with the tank's gain curve held at the shape it has
    // around `n` (the required gain scales as N forward, 1/N reverse). Re-evaluated at the new ratio until it holds
    // there (one step when the tank is sized from N, whose normalised gain curve does not depend on N).
    auto ratio_window = [&](double n) -> std::optional<std::pair<double, double>> {
        double lo = 0.0, hi = std::numeric_limits<double>::infinity();
        for (const double v : corners) {
            const auto chk = regulationAt(n, v);
            if (!chk.reachable) return std::nullopt;
            const double g = chk.requiredGain, gMin = chk.reachable->minimum, gMax = chk.reachable->maximum;
            if (!request.reverse) {
                lo = std::max(lo, n * gMin / g);
                hi = std::min(hi, n * gMax / g);
            } else {
                lo = std::max(lo, n * g / gMax);
                if (gMin > 0.0) hi = std::min(hi, n * g / gMin);
            }
        }
        if (!(lo < hi)) return std::nullopt;
        return std::make_pair(lo, hi);
    };
    // The ratio nearest the unity ratio that keeps cfg::kClllcRatioGainMargin of gain in hand at every corner:
    // the window of working ratios is shrunk by that margin at each stated end and the unity ratio is clamped
    // into it (kept when it lies at least the margin inside). A window narrower than the margin at both ends is
    // refused.
    constexpr double m = cfg::kClllcRatioGainMargin;
    double N = preferred;
    bool converged = false;
    for (int it = 0; it < 20; ++it) {
        const auto w = ratio_window(N);
        if (!w) break;
        const auto [lo, hi] = *w;
        const double loM = lo * (1.0 + m);
        const double hiM = std::isfinite(hi) ? hi / (1.0 + m) : hi;
        if (!(loM <= hiM)) {
            std::ostringstream e;
            e << request.who << ": the turns ratios that let the tank deliver " << request.outputVoltage << " V over the whole input "
              << "range [" << vinMin << ", " << vinMax << "] V inside the switching band"
              << (request.reverse ? " (reverse power flow)" : "") << " lie in [" << lo << ", " << hi
              << "], too narrow to keep a " << 100.0 * m << " % gain margin at both ends of the range. Widen the "
              << "switching band, narrow the input range, or change the quality factor / inductance ratio";
            throw std::invalid_argument(e.str());
        }
        const double next = std::clamp(preferred, loM, hiM);
        if (std::abs(next - N) <= 0.01 * m * N) {   // settled to a hundredth of the margin it keeps
            converged = true;
            break;
        }
        N = next;
    }
    const bool covered = converged && regulates_range(N);
    if (!covered) {
        // Refused, naming the first input of the range the unity-at-nominal ratio cannot regulate, with the gains.
        for (const double v : corners) {
            const auto chk = regulationAt(preferred, v);
            if (chk.regulates()) continue;
            std::ostringstream m;
            m << request.who << ": no turns ratio lets the tank deliver " << request.outputVoltage << " V over the whole input range ["
              << vinMin << ", " << vinMax << "] V inside the switching band" << (request.reverse ? " (reverse power flow)" : "")
              << ": with the ratio " << preferred << " (" << request.preferredMeaning
              << ") the design cannot be evaluated at the input voltage " << v << " V: it needs a tank gain of "
              << chk.requiredGain;
            if (chk.reachable)
                m << ", but the regulation branch only reaches [" << chk.reachable->minimum << ", "
                  << chk.reachable->maximum << "]";
            else
                m << ", but the tank input is capacitive at the top of the band (no regulation branch)";
            m << ". Widen the switching band, narrow the input range, or change the quality factor / inductance ratio";
            throw std::invalid_argument(m.str());
        }
        throw std::logic_error(request.who + ": the input range is not covered, yet every input regulates");
    }
    return N;
}

}  // namespace Kirchhoff
