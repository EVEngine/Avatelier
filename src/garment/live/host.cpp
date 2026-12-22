#include "common/Module.h"
#include "launch.hpp"
#include "graphics/Graphics.h"
#include "graphics/Mesh.h"
#include "graphics/Texture.h"
#include "graphics/vulkan/Graphics.h"
#include "solver.hpp"
#include "window/Window.h"
#include <SDL2/SDL.h>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <simplesquirrel/simplesquirrel.hpp>
#include <sstream>
#include <thread>

namespace eve
{
class Avatelier : public Module
{
  public:
    Module_REG(Avatelier);
    using Clock = std::chrono::steady_clock;
    using Mesh = graphics::Mesh;
    graphics::Graphics *gfx = nullptr;
    std::unique_ptr<avatelier::LiveCloth> cloth, alternate;
    graphics::Texture *albedo = nullptr;
    graphics::Texture *skinTexture()
    {
        return albedo;
    }
    void createSkinTexture()
    {
        // Linear RGBA. One axis encodes signed distance to the fitted jersey trim.
        constexpr int size = 512;
        std::vector<uint8_t> texels(size * size * 4);
        uint32_t seed = 17;
        for (int y = 0; y < size; ++y)
            for (int x = 0; x < size; ++x)
            {
                int edge = x - size / 2;
                seed = 1664525u * seed + 1013904223u;
                float fleck = (float(seed >> 24) / 255.f - .5f);
                std::array<float, 3> color = edge >= 0    ? std::array<float, 3>{158, 80, 50}
                                             : edge >= -5 ? std::array<float, 3>{12, 44, 50}
                                                          : std::array<float, 3>{6, 20, 27};
                int start = 4 * (size * y + x);
                for (int k = 0; k < 3; k++)
                    texels[start + k] = uint8_t(std::round(color[k] * (1 + fleck * (edge >= 0 ? .038f : .085f))));
                texels[start + 3] = 255;
            }
        albedo = gfx->newTexture(size, size, texels.data(), false, false);
        if (!albedo)
            throw std::runtime_error("skin texture allocation failed");
    }
    bool soft = true, elastic = true;
    float peakSkin = 0;
    int style()
    {
        const auto &value = avatelier::liveLaunch.garment;
        if (value.empty()) return 0;
        for(int i=1;i<=5;i++) if(value==styles[i]) return i;
        return 0;
    }
    const char *styles[6]={"","oxford","hoodie","dress","blazer","outfit"};
    std::filesystem::path framePath()
    {
        return root / (style() ? std::string("build/sewing/")+styles[style()]+"-gait-frames" :
                      six() ? "build/sewing/six-frames" : "build/neural/frames");
    }
    bool six()
    {
        return avatelier::liveLaunch.garment=="6";
    }
    bool shirt()
    {
        return render.shirt;
    }
    bool skinEnabled()
    {
        return elastic;
    }
    avatelier::RenderDevice render{};
    using Vertex = graphics::vulkan::MeshVertex;
    static_assert(sizeof(Vertex) == 88 && offsetof(Vertex, pos) == 0 && offsetof(Vertex, normal) == 12 &&
                  offsetof(Vertex, color) == 56 && offsetof(Vertex, tangent) == 72);
    void bindDress()
    {
        auto *mesh = static_cast<graphics::vulkan::GpuMesh *>(skirt->gpuHandle);
        mesh->residentVertexOverride = cloth->vertexBuffer();
        skirt->boundsRadius = 0.f;
        static_cast<graphics::vulkan::GpuMesh *>(body->gpuHandle)->residentVertexOverride = cloth->bodyBuffer();
        body->boundsRadius = 0.f;
    }
    void shutdown()
    {
        if (skirt)
            static_cast<graphics::vulkan::GpuMesh *>(skirt->gpuHandle)->residentVertexOverride = vk::Buffer{};
        if (body)
            static_cast<graphics::vulkan::GpuMesh *>(body->gpuHandle)->residentVertexOverride = vk::Buffer{};
        body = nullptr;
        skirt = nullptr;
        alternate.reset();
        cloth.reset();
    }
    std::unique_ptr<avatelier::LiveCloth> makeCloth(bool drape)
    {
        return std::make_unique<avatelier::LiveCloth>((root / "data/garment/nedo.bin").string().c_str(),
                                                      (root / (style()==5 ? "data/patterns/blazer.ava" : style() ? std::string("data/patterns/")+styles[style()]+".ava" : six() ? "data/patterns/six_panel.ava" : render.shirt ? "data/patterns/side_slit.ava"
                                                               : drape      ? "data/patterns/drape.ava"
                                                                            : "data/patterns/graded.ava"))
                                                          .string()
                                                          .c_str(),
                                                      &render);
    }
    bool isSoft()
    {
        return soft;
    }
    Mesh *body = nullptr, *skirt = nullptr;
    std::filesystem::path root;
    int mode = 0, move = 0, frame = 0, seen = 0, rendered = 0;
    int previousAction = -1, previousFrame = 0;
    bool probe = false;
    bool paused = false, cycle = true, reset = true;
    double summary = 0;
    Clock::time_point last{}, deadline{};
    static constexpr auto period = std::chrono::nanoseconds(33333333);
    std::ostringstream csv;
    bool keys[SDL_NUM_SCANCODES] = {};
    bool pressed(SDL_Scancode sc)
    {
        bool down = SDL_GetKeyboardFocus() && SDL_GetKeyboardState(nullptr)[sc];
        bool edge = down && !keys[sc];
        keys[sc] = down;
        return edge;
    }
    Mesh *createMesh(const avatelier::SurfaceMesh &s)
    {
        auto m = gfx->newMeshFromArrays(s.xyz.data(), s.normals.data(), nullptr, int(s.xyz.size() / 3),
                                        s.indices.data(), int(s.indices.size()));
        if (!m)
            throw std::runtime_error("failed to create mesh");
        return m;
    }
    int init()
    {
        if (avatelier::liveLaunch.root.empty())
            throw std::runtime_error("Use the live executable");
        root = avatelier::liveLaunch.root;
        std::string name = avatelier::liveLaunch.mode.empty() ? "live" : avatelier::liveLaunch.mode;
        probe = name == "probe";
        mode = (probe || name == "bench") ? 1 : name == "capture" ? 2 : name == "movie" ? 3 : name == "paced" ? 4 : 0;
        gfx = graphics::Graphics::create();
        auto *backend = dynamic_cast<graphics::vulkan::Graphics *>(gfx);
        if (!backend)
            throw std::runtime_error("live cloth requires Vulkan");
        auto &d = backend->getDevice();
        render = {d.physical_device.instance, d.instance, d.getQueue(vkb::QueueType::graphics),
                  d.get_queue_index(vkb::QueueType::graphics)};
        if (const char *quality = std::getenv("AVATELIER_QUALITY"))
            render.highQuality = std::string_view(quality) == "high";
        std::cout << "live 30 Hz" << std::endl;
        elastic = std::getenv("AVATELIER_RIGID") == nullptr;
        render.shirt = !avatelier::liveLaunch.garment.empty();
        render.audit = render.shirt && mode == 2;
        render.walk = style()!=0;
        cloth = makeCloth(true);
        createSkinTexture();
        body = createMesh(cloth->figure);
        skirt = createMesh(cloth->dress);
        bindDress();
        if (mode == 3)
            std::filesystem::create_directories(framePath());
        if (mode == 2 || mode == 3)
            gfx->setScreenReadbackEnabled(true);
        csv << "action,frame,frame_ms,render_callbacks";
        if (mode == 4)
            csv << ",work_ms,slack_ms";
        csv << "\n";
        return mode;
    }
    Mesh *getBody()
    {
        return body;
    }
    Mesh *getSkirt()
    {
        return skirt;
    }
    void mark()
    {
        ++rendered;
    }
    int fps = 0;
    int getFps()
    {
        return fps;
    }
    float getTravel(){return cloth->travel;}
    int getFrame()
    {
        return frame;
    }
    bool isPaused()
    {
        return paused;
    }
    bool automatic()
    {
        return cycle;
    }
    int tick()
    {
        const char *labels[] = {"Walk", "Squat", "Spin", "Walk"};
        if (render.shirt)
        {
            labels[0] = "Shoulders";
            labels[1] = "Sides";
            labels[2] = style() ? "Lower" : "Drape";
        }
        // Only the diagnostic drains the graphics queue. Ordinary playback overlaps
        // CPU pose work with rendering and keeps a fixed 30 Hz schedule.
        double work = 0, slack = 0;
        if (mode == 4 && previousAction >= 0)
        {
            vk::Queue(render.queue).waitIdle();
            auto done = Clock::now();
            work = std::chrono::duration<double, std::milli>(done - last).count();
            slack = std::chrono::duration<double, std::milli>(deadline - done).count();
        }
        if ((!mode || mode == 4) && deadline != Clock::time_point{})
        {
            // Leave a small margin for Windows timer rounding. Use the same
            // absolute deadline for playback and the queue-drained benchmark.
            std::this_thread::sleep_until(deadline - std::chrono::microseconds(1600));
            while (Clock::now() < deadline)
                std::this_thread::yield();
        }
        auto now = Clock::now();
        double ms = last == Clock::time_point{} ? 0. : std::chrono::duration<double, std::milli>(now - last).count();
        last = now;
        if (!mode || mode == 4)
        {
            if (deadline == Clock::time_point{} || (!mode && now > deadline + period))
                deadline = now;
            deadline += period;
        }
        if (mode && previousAction >= 0)
        {
            if (mode == 1 || mode == 4)
            {
                csv << labels[previousAction] << "," << previousFrame << "," << ms << "," << rendered;
                if (mode == 4)
                    csv << "," << work << "," << slack;
                csv << "\n";
            }
            if (mode == 3)
            {
                auto path =
                    framePath() / (std::to_string(previousAction * 120 + previousFrame) + ".png");
                if (!gfx->saveFramePng(path.string()))
                    throw std::runtime_error("frame readback failed");
            }
            if (mode == 2 && (render.shirt ? (previousFrame == 1 || previousFrame == 64 || previousFrame == 120)
                                           : previousFrame == (previousAction == 0   ? 40
                                                               : previousAction == 1 ? 58
                                                                                     : 39)))
            {
                bool ok = gfx->saveFramePng((root / (style()?"build/sewing":"build/neural") /
                                             ((style()?std::string(styles[style()])+(std::getenv("AVATELIER_REFERENCE_BEND")?"-reference-":"-gait-"):"")+std::string(labels[previousAction]) +
                                              (render.shirt ? std::to_string(previousFrame) : "") + ".png"))
                                                .string());
                std::cout << "Capture " << labels[previousAction] << " " << ok << std::endl;
            }
            if ((probe && previousFrame == 4) || (previousAction == (style()?3:2) && previousFrame == 120))
            {
                if (mode == 1 || mode == 4)
                {
                    std::ofstream file(root / (probe ? "build/neural/probe.csv" : "build/neural/render.csv"));
                    file << csv.str();
                    file.close();
                    if (!file)
                        throw std::runtime_error("cannot write benchmark");
                }
                cloth->finish();
                return -1;
            }
        }
        rendered = 0;
        if (pressed(SDL_SCANCODE_ESCAPE))
            return -1;
        if (!mode)
        {
            if (render.shirt && pressed(SDL_SCANCODE_R))
            {
                move = frame = 0;
                reset = true;
                paused = false;
            }
            if (!render.shirt && pressed(SDL_SCANCODE_F))
            {
                if (!alternate)
                    alternate = makeCloth(!soft);
                std::swap(cloth, alternate);
                soft = !soft;
                bindDress();
                reset = true;
                frame = 0;
                paused = false;
            }
            if (pressed(SDL_SCANCODE_S))
            {
                elastic = !elastic;
                if (render.shirt)
                    move = 0;
                reset = true;
                frame = 0;
                paused = false;
            }
            if (pressed(SDL_SCANCODE_SPACE))
                paused = !paused;
            if (pressed(SDL_SCANCODE_A))
                cycle = true;
            for (int i = 0; !render.shirt && i < 3; i++)
                if (pressed(SDL_Scancode(SDL_SCANCODE_1 + i)))
                {
                    move = i;
                    frame = 0;
                    cycle = false;
                    reset = true;
                    paused = false;
                }
        }
        summary += ms;
        ++seen;
        if (summary > 500. || ms == 0.)
        {
            std::ostringstream title;
            title << "Avatelier    /    " << labels[move]
                  << (paused  ? "   PAUSED"
                      : cycle ? "   AUTO"
                              : "")
                  << (render.shirt ? "      |      R Restart    S Skin    Space Pause    Esc Exit"
                                   : "      |      1 Walk    2 Squat    3 Spin    A Auto    Space Pause    Esc Exit");
            if (summary > 0)
            {
                fps = int(seen * 1000 / summary + .5);
                title << "      |      " << fps << " fps";
            }
            window::Window::create()->setWindowTitle(title.str());
            seen = 0;
            summary = 0;
        }
        if (paused)
            return move;
        if (frame == 120)
        {
            frame = 0;
            if (cycle)
                move = (move + 1) % (style()?4:3);
            if (render.shirt && move == 0)
                reset = true;
        }
        ++frame;
        cloth->elastic = elastic;
        cloth->step(move, frame, reset);
        peakSkin = std::max(peakSkin, cloth->lastSkinMm);
        if (frame == 120)
        {
            std::cout << labels[move] << " peak_skin_mm " << peakSkin << std::endl;
            peakSkin = 0;
        }
        reset = false;

        const int warmupFrames = probe ? 2 : 12;
        if (mode && previousAction == -1 && frame <= warmupFrames)
        {
            if (frame == warmupFrames)
            {
                frame = 0;
                reset = true;
                previousAction = -2;
            }
        }
        else
        {
            previousAction = move;
            previousFrame = frame;
        }
        return move;
    }
};
Module_IMPL(Avatelier, new Avatelier());
void Avatelier::expose(ssq::Table &table)
{
    auto cls = table.addClass(name, Avatelier::create, false);
    expose(cls);
}
void Avatelier::expose(ssq::Class &cls)
{
    cls.addFunc("shutdown", &Avatelier::shutdown);
    cls.addFunc("init", &Avatelier::init);
    cls.addFunc("body", &Avatelier::getBody);
    cls.addFunc("skirt", &Avatelier::getSkirt);
    cls.addFunc("tick", &Avatelier::tick);
    cls.addFunc("fps", &Avatelier::getFps);
    cls.addFunc("travel", &Avatelier::getTravel);
    cls.addFunc("frame", &Avatelier::getFrame);
    cls.addFunc("skinTexture", &Avatelier::skinTexture);
    cls.addFunc("style", &Avatelier::style);
    cls.addFunc("six", &Avatelier::six);
    cls.addFunc("shirt", &Avatelier::shirt);
    cls.addFunc("skin", &Avatelier::skinEnabled);
    cls.addFunc("soft", &Avatelier::isSoft);
    cls.addFunc("paused", &Avatelier::isPaused);
    cls.addFunc("automatic", &Avatelier::automatic);
    cls.addFunc("mark", &Avatelier::mark);
}
} // namespace eve
