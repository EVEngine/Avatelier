/** @file
 * @ingroup adapters
 * @brief Conversion to an EVEngine animation hierarchy.
 */
#pragma once
#include "animation/AnimSkeleton.h"
#include "avatelier/body/skeleton.hpp"
#include <memory>
namespace avatelier
{
/// Convert a generated bind hierarchy to the engine's metre-based local TRS.
std::unique_ptr<eve::animation::AnimSkeleton> to_engine_skeleton(const Skeleton &skeleton);
} // namespace avatelier
