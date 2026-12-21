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
    void obj(std::ostream &) const;
    void cloth_model(std::ostream &) const;
    void sewing_svg(std::ostream &) const;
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
using FrameSink = std::function<void(const Motion &, const Garment &)>;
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
Motion simulate(Garment &, const BodyRecipe &, int frames, double gust_m_s, const FrameSink &sink = {},
                SimulationOptions options = {});
enum class Sewing { Weld, Deferred };
Garment compile_pattern(std::string_view source, const BodyRecipe &recipe = {}, Sewing sewing = Sewing::Weld);
} // namespace avatelier
