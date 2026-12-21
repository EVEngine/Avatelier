#pragma once
#include <string>

namespace avatelier {
struct LiveLaunch {
    std::string root;
    std::string garment;
    std::string mode = "live";
    std::string solver;
    int steps = 0;
    int sweeps = 0;
    int yarn = 0;
};
extern LiveLaunch liveLaunch;
}
