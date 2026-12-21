#include <algorithm>
#include <fstream>
#include <glm/glm.hpp>
#include <glm/gtx/intersect.hpp>
#include <iostream>
#include <unordered_map>
#include <vector>
// Read paired CPU-skinned body and garment snapshots produced by Studio.
using V = glm::vec3;
using I = unsigned;
struct Triangle {
  V v[3], lo, hi;
  Triangle(const std::vector<V> &p, const I *f) {
    for (int k = 0; k < 3; k++)
      v[k] = p.at(f[k]);
    lo = glm::min(v[0], glm::min(v[1], v[2]));
    hi = glm::max(v[0], glm::max(v[1], v[2]));
  }
  bool hits(const Triangle &other) const {
    for (int k = 0; k < 3; k++) {
      glm::vec<2, double> uv;
      double t;
      if (glm::intersectRayTriangle(
              glm::dvec3(v[k]), glm::dvec3(v[(k + 1) % 3] - v[k]),
              glm::dvec3(other.v[0]), glm::dvec3(other.v[1]),
              glm::dvec3(other.v[2]), uv, t) &&
          t >= 0 && t <= 1)
        return true;
    }
    return false;
  }
  auto cells(auto visit) const {
    auto a = glm::ivec3(glm::floor(lo * 80.f)),
         b = glm::ivec3(glm::floor(hi * 80.f));
    for (int i = a.x; i <= b.x; i++)
      for (int j = a.y; j <= b.y; j++)
        for (int k = a.z; k <= b.z; k++)
          if (visit(i * 1000000 + j * 1000 + k))
            return true;
    return false;
  }
};
int main(int argc, char **argv) {
  for (int arg = 1; arg < argc; arg++) {
    std::ifstream file(argv[arg], std::ios::binary);
    auto read = [&](auto &v) {
      I size = 0;
      if (!file.read((char *)&size, 4) || size > 9000000)
        throw std::runtime_error("invalid snapshot");
      v.resize(size);
      if (!file.read((char *)v.data(), sizeof(v[0]) * size))
        throw std::runtime_error("short snapshot");
    };
    std::vector<V> body, cloth;
    std::vector<I> bf, cf;
    read(body);
    read(bf);
    read(cloth);
    read(cf);
    std::unordered_map<int, std::vector<I>> grid;
    for (I i = 0; i < cf.size(); i += 3)
      Triangle(cloth, &cf[i]).cells([&](int key) {
        grid[key].push_back(i);
        return false;
      });
    std::vector<bool> flagged(cf.size() / 3);
    std::ofstream log(std::string(argv[arg]) + ".csv");
    for (I j = 0; j < bf.size(); j += 3) {
      Triangle b(body, &bf[j]);
      b.cells([&](int key) {
        auto entry = grid.find(key);
        if (entry == grid.end())
          return false;
        for (I i : entry->second) {
          if (flagged[i / 3])
            continue;
          Triangle a(cloth, &cf[i]);
          if (glm::any(glm::lessThan(a.hi, b.lo)) ||
              glm::any(glm::lessThan(b.hi, a.lo)))
            continue;
          if (a.hits(b) || b.hits(a)) {
            flagged[i / 3] = true;
            V c = (a.lo + a.hi) * .5f;
            log << i / 3 << "," << c.x << "," << c.y << "," << c.z << "\n";
          }
        }
        return false;
      });
    }
    std::cout << argv[arg] << " "
              << std::count(flagged.begin(), flagged.end(), true) << "/"
              << flagged.size() << " cloth triangles intersect body\n";
  }
}
