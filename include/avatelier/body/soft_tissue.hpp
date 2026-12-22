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
/// Cartesian triple for the local tissue solver. Positions and translations use centimetres and
/// velocities use cm/s.
struct TissuePoint
{
    double x = 0, y = 0, z = 0;
};
/// Rounded obstacle defined by endpoint positions and radius in cm. Motion is the translation over one
/// step for frictional contact.
struct TissueCapsule
{
    TissuePoint a, b;
    double radius;
    TissuePoint motion{}; // Translation per step in cm
    double friction = 0, bulge = 0;
};
/// Separation constraint between particles a and b. Express the separating axis in each local frame and
/// the minimum gap in cm.
struct TissuePair
{
    int a, b;
    TissuePoint normal;
    double gap = 0;
    // Same separating axis expressed in each local frame.
    TissuePoint normalB = normal;
};
/// Stateful two-layer particle solver for triangular tissue patches. Keep the instance between substeps
/// to retain motion.
/// Particle masses are normalized to one. The support layer and skin share triangle connectivity.
class SoftTissue
{
  public:
    using Point = TissuePoint;
    using Face = std::array<int, 3>;
    /// Build prisms from corresponding inner and outer vertices in cm and shared triangle indices. Pin
    /// boundary indices as needed. Prestrain must be at least zero and less than one.
    /// @param inner Inner support points in cm.
    /// @param outer Corresponding skin points in cm.
    /// @param faces Shared triangle indices.
    /// @param pinned Fixed particle indices.
    /// @param prestrain Initial fractional strain in [0,1).
    SoftTissue(std::vector<Point> inner, std::vector<Point> outer, std::vector<Face> faces,
               std::vector<int> pinned = {}, double prestrain = 0);
    /// Integrate one positive substep of at most 1/30 second against capsules and particle pairs.
    /// Invalid step sizes or constraints raise std::invalid_argument.
    /// @param dt Positive duration up to 1/30 second.
    /// @param obstacles Capsule contacts in cm.
    /// @param pairs Particle separation constraints.
    void step(double dt, std::span<const TissueCapsule> obstacles = {}, std::span<const TissuePair> pairs = {});
    /// Borrow current outer particle positions in cm in the original vertex order. Copy them to retain
    /// a previous frame.
    /// @return Borrowed outer particle positions in cm.
    const auto &positions() const
    {
        return x;
    }
    /// Restore particle i after remapping a patch. Supply displacement from its rest point in cm and
    /// velocity in cm/s. An invalid index throws std::out_of_range.
    /// @param i Particle index in the current patch.
    /// @param displacement Offset from rest in cm.
    /// @param velocity Velocity in cm/s.
    void restoreParticle(size_t i, Point displacement, Point velocity)
    {
        auto origin=rest.at(i);
        x.at(i)={origin.x+displacement.x,origin.y+displacement.y,origin.z+displacement.z};
        v.at(i)=velocity;
    }
    /// Borrow current particle velocities in cm/s using the same ordering as positions().
    /// @return Borrowed particle velocities in cm/s.
    const auto &velocities() const { return v; }
    /// Borrow the triangle indices shared by the inner and outer surfaces for rendering or topology
    /// checks.
    /// @return Borrowed triangle connectivity.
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
