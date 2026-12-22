/** @file
 * @ingroup clothing
 * @brief Pattern compilation, sewing, fabric and simulation.
 */
#pragma once
#include "avatelier/body/anatomy.hpp"
#include <array>
#include <functional>
#include <iosfwd>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace avatelier
{
/// Pattern diagnostic. The line is one-based, or zero for errors without a source line.
struct PatternError : std::runtime_error
{
    int line;
    PatternError(int n, const char *message) : std::runtime_error(message), line(n)
    {
    }
};
struct Fabric
{
    std::string name;
    double gsm, stretch, shear, bend, damping, friction, drag;
};
void validate_fabric(const Fabric &);
Fabric fabric_preset(std::string_view name);
/// Owned panel geometry, material and constraints. Vertex positions are in millimetres.
struct Garment
{
    using Point = std::array<double, 3>;
    struct Face
    {
        std::string panel;
        std::array<int, 3> vertices;
        std::array<int, 3> corners;
    };
    struct Seam
    {
        std::string a, b;
        std::vector<int> particles;
        bool closed = false;
        // Aligned, independent second edge only in deferred assembly mode.
        std::vector<int> partners;
        bool attachment = false; // Independent second constraint group at sleeve junctions.
    };
    struct DartLine
    {
        std::string panel;
        int intake_mm;
        std::vector<int> particles;
    };
    enum class Kind
    {
        Stretch,
        Shear,
        Bend
    };
    struct Spring
    {
        int a, b;
        double length, weight;
        Kind kind;
    };
    struct Fold
    {
        std::array<int, 4> ids;
        double angle;
    };
    std::vector<Fold> folds;
    int waistband_mm = 0;
    bool woven = false;
    double warp = 1, weft = 1, band_anchor = 0, band_ratio = 1, release = 0;
    std::vector<bool> warp_edges, band_edges;
    double crease_nmm = 0;
    std::vector<Spring> springs;
    Fabric fabric = fabric_preset("cotton");
    int curves = 0;
    std::vector<DartLine> darts;
    std::vector<Point> positions_mm;
    std::vector<Point> flat_mm;
    std::vector<Face> faces;
    std::vector<Seam> seams;
    // Free layer vertex, support vertex, and two oriented tangent neighbours.
    std::vector<std::array<int, 4>> layer_samples;
    // Registered two-garment assembly. The outer particles precede the inner ones.
    // Each entry maps an outer particle to a corresponding inner particle, or -1
    // where the inner panel ends. No spring or seam connects the two garments.
    std::vector<int> inner_support;
    double inner_bend = 0;
    std::vector<bool> pinned;
    double max_strain = 0;
    std::map<std::string, double> values;
    double clearance_mm = -1, min_gap_mm = 0;
    int inside_samples = 0, sample_count = 0;
    /// Write the assembled Wavefront OBJ in metres.
    void obj(std::ostream &) const;
    /// Serialize the cloth model as JSON.
    void cloth_model(std::ostream &) const;
    /// Write the flat sewing diagram as SVG.
    void sewing_svg(std::ostream &) const;
    /// Write static fit, seam and strain diagnostics as JSON.
    void report(std::ostream &) const;
};
double fold_angle(const Garment &, const Garment::Fold &);
enum class Action
{
    Still,
    Walk,
    Turn,
    Spin,
    FastSpin,
    Sit,
    Raise,
    Squat
};
/// Cloth frame diagnostics. Frame zero represents the initial state before integration.
struct Motion
{
    int frame = 0;
    std::vector<Garment::Point> body_mm;
    double yaw_rad = 0;
    size_t contact_projections = 0;
    size_t neural_accepted = 0;
    size_t inside_vertices = 0;
    double min_body_distance_mm = 0;
    double seconds = 0, wind = 0, mass_g = 0, hem_y_mm = 0, hem_z_mm = 0, peak_strain = 0;
};
/// Synchronous frame observer. Copy data you need after the callback returns.
using FrameSink = std::function<void(const Motion &, const Garment &)>;
/// Solver settings. Zero separation disables self-contact. Iterations must be in [1,128].
struct SimulationOptions
{
    double separation_mm = 3.5;
    bool continuous_bending = true;
    Action action = Action::Still;
    int iterations = 18;
    bool measure_contacts = false;
    // Per substep, normalized gradient/history features (N x 9) -> displacement (N x 3, meters).
    std::function<std::vector<float>(std::vector<float> &)> neural_step;
};
/// Advance a compiled garment at 24 frames per second.
/// @param[in,out] garment Mesh and constraints. Positions are updated in place.
/// @param recipe Body used for sizing and collision geometry.
/// @param frames Number of frames to advance, from 1 to 1440.
/// @param gust_m_s Peak wind along Z in metres per second, from -10 to 10.
/// @param sink Optional callback receiving frame zero and each subsequent frame.
/// @param options Contact, bending, motion and solver settings.
/// @return Diagnostics for the final frame.
/// @throws std::invalid_argument For invalid simulation bounds or missing particles or springs.
Motion simulate(Garment &garment, const BodyRecipe &recipe, int frames, double gust_m_s, const FrameSink &sink = {},
                SimulationOptions options = {});
enum class Sewing { Weld, Deferred };
/// Parse Pattern 1 text and assemble panel geometry and constraints.
/// @param source UTF-8 pattern contents, not a file path.
/// @param recipe Measurements for expressions and body-dependent placement.
/// @param sewing Weld coincident seam partners or keep the pairs for deferred sewing.
/// @return An owned garment that can be inspected, exported or simulated.
/// @throws PatternError For syntax errors or invalid pattern constraints.
/// @see simulate
Garment compile_pattern(std::string_view source, const BodyRecipe &recipe = {}, Sewing sewing = Sewing::Weld);
} // namespace avatelier
