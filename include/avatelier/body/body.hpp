/** @file
 * @ingroup measurements
 * @brief Closed-ring measurements and single-channel fitting.
 */
#pragma once
#include <cstdint>
#include <functional>
#include <span>

namespace avatelier
{
/// Borrowed, zero-based vertex indices in polygon traversal order.
using Ring = std::span<const std::uint32_t>;
/// Packed xyz in metres. Supply ordered vertices without repeating the first.
/// @param xyz Flat array of complete XYZ triples.
/// @param ring At least three distinct vertex indices. The last edge closes automatically.
/// @return Sum of the Euclidean edge lengths in millimetres.
/// @throws std::invalid_argument For malformed triples, repeated or out-of-range indices,
/// or non-finite or zero edge lengths.
double circumference_mm(std::span<const float> xyz, Ring ring);

/// Outcome of a bounded scalar fit. Check this before applying a weight.
enum class FitStatus
{
    matched,
    unreachable,
    precision_limit
};
/// Best sampled result. A positive residual means the measurement exceeds the target.
struct Fit
{
    FitStatus status;
    double weight;
    double measured_mm;
    double residual_mm; // measured minus requested
};
/// Contract: one continuous monotone channel on [0,1], all other inputs fixed.
/// For unreachable targets return the closer endpoint and an explicit status.
/// @param measure_mm Callback returning a positive finite measurement in mm for a trial weight.
/// @param target_mm Positive finite requested length in mm.
/// @param tolerance_mm Positive absolute error allowance in mm.
/// @return FitStatus::matched within tolerance, FitStatus::unreachable outside the attainable
/// interval, or FitStatus::precision_limit if 32 bisections do not reach tolerance.
/// @throws std::invalid_argument For an empty callback or invalid lengths or tolerance.
Fit fit_channel(const std::function<double(double)> &measure_mm, double target_mm, double tolerance_mm = 0.1);
} // namespace avatelier
