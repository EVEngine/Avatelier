#include "avatelier/pose/autopose.hpp"
#include <iostream>
#include <fstream>
#include <cmath>
#ifdef AVATELIER_PROTORES
#include "avatelier/pose/protores.hpp"
#endif
#ifdef AVATELIER_SMPL_VULKAN
#include "avatelier/pose/smpl_vulkan.hpp"
#endif
#include <sstream>
#include <stdexcept>
#include <chrono>
using namespace avatelier;

int main(int argc, char **argv)
try
{
    AutoPose solver;
    bool smpl = argc > 1 && std::string(argv[1]) == "--smplik";
#ifndef AVATELIER_PROTORES
    if (smpl) throw std::runtime_error("Build with AVATELIER_PROTORES and AVATELIER_SMPL_VULKAN");
#endif
#ifdef AVATELIER_PROTORES
    std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "--smplik")
    {
#ifdef AVATELIER_SMPL_VULKAN
        if (argc != 3) throw std::invalid_argument("--smplik requires an external ONNX path");
        solver.setPredictor(loadSmplVulkan(argv[2], solver.controls()));
#else
        throw std::runtime_error("Build with AVATELIER_SMPL_VULKAN=ON");
#endif
    }
    else if (mode != "--mlp" && mode != "--ik" && mode != "--fk")
    {
        auto predict = loadProtoRes(std::filesystem::path(argv[0]).parent_path() / "protores.onnx");
        solver.setPredictor(predict);
        if (mode == "--parity" && argc == 3)
        {
            std::ifstream file(argv[2]);
            double maxError = 0;
            for (int expected : {1,2,4,15})
            {
                int n;
                if (!(file >> n) || n != expected)
                    return 2;
                std::array<double,60> x{};
                for (int j=0; j<n; ++j)
                {
                    int i;
                    double a,b,c;
                    if (!(file >> i >> a >> b >> c) || i<0 || i>=15)
                        return 2;
                    auto rest = std::next(solver.controls().begin(),i)->second;
                    x[4*i] = 3*(a-rest.x)/927.5;
                    x[4*i+1] = 3*(b-rest.y)/927.5;
                    x[4*i+2] = 3*(c-rest.z)/927.5;
                    x[4*i+3] = 1;
                }
                for (double actual : predict(x))
                {
                    double reference;
                    if (!(file >> reference) || !std::isfinite(actual))
                        return 2;
                    maxError = std::max(maxError,std::abs(reference-actual));
                }
            }
            std::cout << "EVEngine vs PyTorch max error " << maxError << std::endl;
            return maxError < .001 ? 0 : 1;
        }
    }
#endif
    if (argc == 2 && std::string(argv[1]) == "--test")
    {
        auto p = solver.controls();
        p["pelvis"].y -= 130;
        p["wrist.L"].y += 280;
        p["wrist.L"].z += 140;
        p["ankle.R"].y += 160;
        p["ankle.R"].z += 180;
        auto predicted = solver.predict({{"wrist.L", p.at("wrist.L")}});
        if (!(predicted.at("elbow.L") > 1 && solver.solve({}, 0).pose.at("elbow.L") == 0))
            throw std::runtime_error("neural prediction");
        for (auto names : {std::vector<std::string>{"pelvis"}, {"wrist.L"}, {"wrist.L","wrist.R"}, {"ankle.R"}})
        {
            PosePins pins;
            for (auto k : names)
                pins[k] = p.at(k);
            auto start = std::chrono::steady_clock::now();
            auto o = solver.solve(pins);
            std::cout << names.front() << " target/floor/balance mm " << o.target_error_mm << ' '
                      << o.floor_error_mm << ' ' << o.imbalance_mm << " ms "
                      << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count() << '\n';
            if (!(o.target_error_mm < 20 && o.floor_error_mm < 8))
                throw std::runtime_error("pose tolerance");
        }
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--fk")
    {
        MotionRig rig({});
        std::string row;
        while (std::getline(std::cin, row))
        {
            MotionRequest r;
            r.automatic = AutoContact::off;
            std::istringstream stream(row);
            std::string key;
            while (stream >> key)
                if (!(stream >> r.pose[key]))
                    return 2;
            auto result = rig.solve(r);
            for (auto &[k, rest] : solver.controls())
            {
                auto p = result.skeleton.at(k).world_mm;
                std::cout << p.x << " " << p.y << " " << p.z << " ";
            }
            std::cout << "\n";
        }
        return 0;
    }
    std::cout.precision(10);
    std::string line;
    while (std::getline(std::cin, line))
    {
        std::istringstream input(line);
        PosePins pins;
        std::string name;
        unsigned steps;
        if (!(input >> steps))
            return 2;
        while (input >> name)
        {
            auto &p = pins[name];
            if (!(input >> p.x >> p.y >> p.z))
                return 2;
        }
        auto o = solver.solve(pins, steps, !(argc == 2 && std::string(argv[1]) == "--ik"), smpl);
        std::cout << o.target_error_mm << ' ' << o.floor_error_mm << ' ' << o.imbalance_mm;
        for (auto &[k, bind] : solver.controls())
        {
            auto p = o.skeleton.at(k).world_mm;
            std::cout << ' ' << k << ' ' << p.x << ' ' << p.y << ' ' << p.z;
        }
        std::cout << " |";
        for (auto &[k, v] : o.pose)
            if (v != 0)
                std::cout << ' ' << k << '=' << v;
        std::cout << std::endl;
    }
}
catch (const std::exception &e)
{
    std::cerr << e.what() << '\n';
    return 1;
}
