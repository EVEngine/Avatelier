#include "atelier_studio.hpp"
#include <glm/glm.hpp>
#include <stdexcept>

namespace eve {
graphics::Mesh *AtelierStudio::paintMesh() { return canvas.mesh; }

int AtelierStudio::solverFrame() { return sim ? sim->frame : 0; }

void AtelierStudio::shutdownDrape() {
    if (activePattern < 0)
        return;
    if (canvas.mesh)
        static_cast<graphics::vulkan::GpuMesh *>(canvas.mesh->gpuHandle)->residentVertexOverride = vk::Buffer{};
    sim.reset();
    std::swap(canvas, boards[activePattern]);
    activePattern = -1;
}

void AtelierStudio::advanceDrape() {
    pose.apply(current, opening, 0, 0);
    contactFrame(1.f / 30);
    for (size_t j = 0; j < sim->sources.size(); j++) {
        auto i = sim->sources[j];
        auto [p, n] = skinContact.sample(pose, i, FittedCloth::point(restP[i]), FittedCloth::point(restN[i]));
        sim->body[j] = {p.x, p.y, p.z};
        sim->normals[j] = {n.x, n.y, n.z};
    }
    sim->step();
}

void AtelierStudio::rasterBoard(GarmentPaint &canvas, const avatelier::StudioDrape &d) {
    const int N = GarmentPaint::N;
    canvas.mask.assign(N * N, 0);
    for (auto i : d.indices)
        canvas.corners.push_back({{}, {}, {d.uv[i][0], d.uv[i][1]}});
    auto cross = [](glm::vec2 a, glm::vec2 b) { return a.x * b.y - a.y * b.x; };
    for (size_t k = 0; k < d.indices.size(); k += 3) {
        auto a = canvas.corners[k].uv * float(N), b = canvas.corners[k + 1].uv * float(N),
             c = canvas.corners[k + 2].uv * float(N);
        float area = cross(b - a, c - a);
        if (std::abs(area) < 1e-8f)
            continue;
        for (int y = int(std::min({a.y, b.y, c.y})); y <= std::max({a.y, b.y, c.y}); y++)
            for (int x = int(std::min({a.x, b.x, c.x})); x <= std::max({a.x, b.x, c.x}); x++) {
                glm::vec2 p(x + .5f, y + .5f);
                float u = cross(p - a, c - a) / area, v = cross(b - a, p - a) / area;
                if (x >= 0 && x < N && y >= 0 && y < N && u >= 0 && v >= 0 && u + v <= 1)
                    canvas.mask[y * N + x] = d.panel[d.indices[k]];
            }
    }
}

void AtelierStudio::prepareBoard(int id, GarmentPaint &canvas, avatelier::StudioDrape &d) {
    if (canvas.mask.empty())
        rasterBoard(canvas, d);
    auto &s = d.surface;
    // XPBD supplies the vertex buffer, so skip immutable mesh processing.
    const unsigned tri[] = {0, 1, 2};
    auto mesh = gfx->newMeshFromArrays(s.xyz.data(), s.normals.data(), nullptr, 3, tri, 3);
    if (!mesh || !gfx->updateMeshVertices(mesh, s.xyz.data(), s.normals.data(), nullptr, int(s.xyz.size() / 3),
                                          s.indices.data(), int(s.indices.size())))
        throw std::runtime_error("Cannot stage pattern mesh");
    if (!mesh || !canvas.upload(gfx, root, test, mesh))
        throw std::runtime_error("Cannot create pattern atlas");
    mesh->boundsRadius = 0;
    const char *names[] = {"oxford", "dress", "blazer", "hoodie", "layered"};
    canvas.path = root / (std::string(test ? "test-" : "") + names[id] + ".png");
}

graphics::Mesh *AtelierStudio::solvePattern(int id) {
    if (id == activePattern)
        return canvas.mesh;
    auto *backend = dynamic_cast<graphics::vulkan::Graphics *>(gfx);
    if (!backend || !fitting || restP.empty() || id < 0 || id >= 5)
        return nullptr;
    shutdownDrape();
    sim = std::make_unique<avatelier::StudioDrape>(renderDevice(), root / "patterns", id,
                                                   (pose.female ? 1398.f : 1407.f) * pose.height, restP,
                                                   models[val[0] != 0].body.f);
    return showPattern(id);
}

avatelier::RenderDevice AtelierStudio::renderDevice() {
    auto *backend = dynamic_cast<graphics::vulkan::Graphics *>(gfx);
    if (!backend)
        throw std::runtime_error("Vulkan required for drape");
    auto &d = backend->getDevice();
    avatelier::RenderDevice device{d.physical_device.instance, d.instance, d.getQueue(vkb::QueueType::graphics),
                                   d.get_queue_index(vkb::QueueType::graphics)};
    return device;
}

graphics::Mesh *AtelierStudio::showPattern(int id) {
    std::swap(canvas, boards[id]);
    activePattern = id;
    opening = 2;
    elapsed = pose.sideBend = pose.forwardBend = pose.elbow = 0;
    if (!canvas.mesh)
        prepareBoard(id, canvas, *sim);
    advanceDrape();
    static_cast<graphics::vulkan::GpuMesh *>(canvas.mesh->gpuHandle)->residentVertexOverride = sim->buffer();
    return canvas.mesh;
}
} // namespace eve
