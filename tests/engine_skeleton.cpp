#include "avatelier/engine/evskeleton.hpp"
#include <cmath>

int main()
{
    avatelier::Skeleton input;
    input.joints.push_back({"root", -1, {0, 900, 0}, {}});
    input.joints.push_back({"child", 0, {-250, 100, 500}, {}});
    auto skeleton = avatelier::to_engine_skeleton(input);
    return !(skeleton->getBoneCount() == 2 && skeleton->findBone("child") == 1 &&
             skeleton->getParent(0) == -1 && skeleton->getParent(1) == 0 &&
             std::abs(skeleton->getBindPositionX(1) + .25f) < 1e-6f &&
             std::abs(skeleton->getBindPositionY(1) - .1f) < 1e-6f &&
             std::abs(skeleton->getBindPositionZ(1) - .5f) < 1e-6f);
}
