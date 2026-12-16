#pragma once
#include <cstdint>
#include <functional>
#include <span>

namespace avatelier
{
using Ring = std::span<const std::uint32_t>;
/// Packed xyz in metres. Supply ordered vertices without repeating the first.
double circumference_mm(std::span<const float> xyz, Ring ring);

enum class FitStatus
{
    matched,
    unreachable,
    precision_limit
};
struct Fit
{
    FitStatus status;
    double weight;
    double measured_mm;
    double residual_mm; // measured minus requested
};
/// Contract: one continuous monotone channel on [0,1], all other inputs fixed.
/// For unreachable targets return the closer endpoint and an explicit status.
Fit fit_channel(const std::function<double(double)> &measure_mm, double target_mm, double tolerance_mm = 0.1);
} // namespace avatelier
