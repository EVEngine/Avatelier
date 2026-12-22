#include "avatelier/engine/evskeleton.hpp"
namespace avatelier
{
std::unique_ptr<eve::animation::AnimSkeleton> to_engine_skeleton(const Skeleton &skeleton)
{
    auto out = std::make_unique<eve::animation::AnimSkeleton>();
    for (auto &j : skeleton.joints)
    {
        int id = out->addBone(j.name, j.parent);
        out->setBindPosition(id, float(j.local_mm.x / 1000), float(j.local_mm.y / 1000), float(j.local_mm.z / 1000));
    }
    return out;
}
} // namespace avatelier
