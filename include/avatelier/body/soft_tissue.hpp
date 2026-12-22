/** @file
 * @ingroup physiology
 * @brief Layered soft-tissue simulation.
 */
#pragma once
#include <array>
#include <span>
#include <vector>
namespace avatelier
{
struct TissuePoint
{
    double x = 0, y = 0, z = 0;
};
struct TissueCapsule
{
    TissuePoint a, b;
    double radius;
    TissuePoint motion{}; // Translation per step in cm
    double friction = 0, bulge = 0;
};
struct TissuePair
{
    int a, b;
    TissuePoint normal;
    double gap = 0;
    // Same separating axis expressed in each local frame.
    TissuePoint normalB = normal;
};
class SoftTissue
{
  public:
    using Point = TissuePoint;
    using Face = std::array<int, 3>;
    // cm, seconds, unit particle masses. Corresponding vertices form triangular prisms.
    SoftTissue(std::vector<Point> inner, std::vector<Point> outer, std::vector<Face> faces,
               std::vector<int> pinned = {}, double prestrain = 0);
    void step(double dt, std::span<const TissueCapsule> obstacles = {}, std::span<const TissuePair> pairs = {});
    const auto &positions() const
    {
        return x;
    }
    // A streamed patch can be re-indexed on every step. Transport relative
    // displacement (cm) and velocity (cm/s), never absolute world positions.
    void restoreParticle(size_t i, Point displacement, Point velocity)
    {
        auto origin=rest.at(i);
        x.at(i)={origin.x+displacement.x,origin.y+displacement.y,origin.z+displacement.z};
        v.at(i)=velocity;
    }
    const auto &velocities() const { return v; }
    const auto &triangles() const
    {
        return faces;
    }

  private:
    struct Edge
    {
        int a, b;
        double length;
    };
    std::vector<Point> base, rest, x, v;
    std::vector<Face> faces;
    std::vector<Edge> edges;
    std::vector<std::array<int, 4>> hinges;
    std::vector<double> volumes, area;
    std::vector<int> fixed;
    std::vector<Point> normals;
    double prestrain;
};
} // namespace avatelier
