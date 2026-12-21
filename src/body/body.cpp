#include "avatelier/body/body.hpp"
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace avatelier
{
double circumference_mm(std::span<const float> xyz, Ring ring)
{
    if (xyz.size() % 3 || ring.size() < 3)
        throw std::invalid_argument("invalid xyz or ring size");
    std::unordered_set<std::uint32_t> seen;
    for (auto v : ring)
    {
        if (v >= xyz.size() / 3 || !seen.insert(v).second)
            throw std::invalid_argument("invalid or repeated ring vertex");
    }
    double length = 0;
    size_t a = size_t(ring.back()) * 3;
    for (auto v : ring)
    {
        size_t b = size_t(v) * 3;
        double edge =
            std::hypot(double(xyz[a]) - xyz[b], double(xyz[a + 1]) - xyz[b + 1], double(xyz[a + 2]) - xyz[b + 2]);
        if (!std::isfinite(edge) || edge <= 0)
            throw std::invalid_argument("invalid ring edge");
        length += edge;
        a = b;
    }
    return length * 1000;
}

Fit fit_channel(const std::function<double(double)> &measure, double target, double tolerance)
{
    if (!measure || !std::isfinite(target) || target <= 0 || !std::isfinite(tolerance) || tolerance <= 0)
        throw std::invalid_argument("expected positive finite millimetres and a measure function");
    auto sample = [&](double w) {
        double mm = measure(w);
        if (!std::isfinite(mm) || mm <= 0)
            throw std::invalid_argument("invalid measurement");
        return Fit{std::abs(mm - target) <= tolerance ? FitStatus::matched : FitStatus::precision_limit, w, mm,
                   mm - target};
    };
    auto low = sample(0), high = sample(1);
    if (low.measured_mm > high.measured_mm)
        std::swap(low, high);
    if (low.status == FitStatus::matched)
        return low;
    if (high.status == FitStatus::matched)
        return high;
    if (low.residual_mm > 0 || high.residual_mm < 0)
    {
        auto nearest = low.residual_mm > 0 ? low : high;
        nearest.status = FitStatus::unreachable;
        return nearest;
    }
    for (int i = 0; i < 32; ++i)
    {
        auto mid = sample((low.weight + high.weight) / 2);
        if (mid.status == FitStatus::matched)
            return mid;
        if (mid.residual_mm < 0)
            low = mid;
        else
            high = mid;
    }
    return -low.residual_mm <= high.residual_mm ? low : high;
}
} // namespace avatelier
