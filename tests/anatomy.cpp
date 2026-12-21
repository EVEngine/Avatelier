#include "avatelier/body/anatomy.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace avatelier;
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("anatomy invariant failed");
}
void close(double a, double b)
{
    check(std::abs(a - b) < .001);
}
double distance(PointMm a, PointMm b)
{
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}
int main()
{
    BodyRecipe r;
    auto neutral = evaluate_body(r);
    check(neutral.mesh.xyz == mannequin().xyz);
    auto &a = neutral.left;
    r.left = {1.2, .8, 12, 4, 5};
    auto result = evaluate_body(r);
    auto &b = result.left;
    close(distance(a.shoulder, a.elbow) * 1.2, distance(b.shoulder, b.elbow));
    close(distance(a.elbow, a.wrist) * .8, distance(b.elbow, b.wrist));
    close(distance(b.shoulder, b.origin), distance(b.shoulder, b.elbow) * .12);
    close(distance(b.elbow, b.insertion), distance(b.elbow, b.wrist) * .18);
    check(b.upper_mm > a.upper_mm && b.forearm_mm > a.forearm_mm);
    check(neutral.mesh.triangles == result.mesh.triangles && a.upper_ring == b.upper_ring);
    for (auto row : neutral.mesh.right_arm.rows)
        for (auto i : row)
            for (unsigned j = 0; j < 3; j++)
                check(result.mesh.xyz[i * 3 + j] == neutral.mesh.xyz[i * 3 + j]);
    close(circumference_mm(result.mesh.xyz, result.mesh.waist), 800);
    check(evaluate_body(r).mesh.xyz == result.mesh.xyz);
    r.left.muscle_mm = 0;
    auto fit = fit_upper_arm(r, Side::left, b.upper_mm, .01);
    check(fit.status == FitStatus::matched && r.left.muscle_mm == 0);
    close(fit.weight, .6);
    check(fit_upper_arm(r, Side::right, 2000).status == FitStatus::unreachable);
    r.left = {};
    r.left.tendon_mm = 6;
    auto t = evaluate_body(r);
    close(t.left.upper_mm, a.upper_mm);
    check(circumference_mm(t.mesh.xyz, t.left.elbow_ring) > circumference_mm(neutral.mesh.xyz, a.elbow_ring));
    r.left.upper_scale = std::numeric_limits<double>::quiet_NaN();
    try
    {
        evaluate_body(r);
        return 1;
    }
    catch (const std::invalid_argument &)
    {
    }
}
