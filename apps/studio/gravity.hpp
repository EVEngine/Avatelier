#pragma once
#include "avatelier/body/body_layers.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
namespace eve
{
struct StudioGravity : avatelier::LayerStack
{
    std::string pending, command, response;
    int argument = 0;
    // Single-slot local inbox. Commands expire so a closed Studio cannot
    // apply an old change on its next launch.
    bool poll(const std::filesystem::path &root)
    {
        namespace fs = std::filesystem;
        std::error_code ec;
        auto path = root / "gravity.request";
        if (!fs::exists(path, ec))
            return false;
        auto busy = root / "gravity.processing";
        fs::rename(path, busy, ec);
        if (ec)
            return false;
        std::string id, action;
        double expires = 0;
        int select = 0;
        P g;
        int parameter = 0;
        std::ifstream in(busy);
        bool valid = bool(in >> id >> expires >> action >> select >> g.x >> g.y >> g.z);
        if (action == "load" || action == "seek")
            valid = valid && bool(in >> parameter) && parameter >= 0;
        in.close();
        fs::remove(busy, ec);
        double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        if (!valid || expires < now || id.size() != 32 ||
            id.find_first_not_of("0123456789abcdef") != std::string::npos || !(std::hypot(g.x, g.y, g.z) <= 30000))
            return false;
        pending = id;
        command = action;
        argument = parameter;
        response.clear();
        if (action == "enable")
        {
            enabled = true;
            acceleration = g;
            error.clear();
        }
        if (action == "disable")
        {
            enabled = false;
            invalidate();
        }
        if (action == "reset")
        {
            invalidate();
            acceleration = {0, -9810, 0};
        }
        return select && action == "enable";
    }
    void reply(const std::filesystem::path &root, bool female, bool visible, float meshPeak)
    {
        if (pending.empty())
            return;
        auto out = root / ("gravity-" + pending + ".tmp");
        auto target = root / ("gravity-" + pending + ".reply");
        pending.clear();
        std::ofstream file(out);
        if (!response.empty())
            file << response << "\n";
        else
        {
            file << female << " " << enabled << " " << (visible && active) << " " << frames << " " << acceleration.x
                 << " " << acceleration.y << " " << acceleration.z << " " << (visible && active ? meshPeak : 0.f)
                 << "\n";
            if (!error.empty())
                file << "error " << error << "\n";
            else if (visible && active && tissue)
                for (auto &b : tissue->stats())
                    file << b.name << " " << b.vertices << " " << b.cells << " " << b.surface_mm.x << " "
                         << b.surface_mm.y << " " << b.surface_mm.z << " " << b.volume_error << "\n";
        }
        file.close();
        std::error_code ec;
        if (file)
            std::filesystem::rename(out, target, ec);
    }
};
} // namespace eve
