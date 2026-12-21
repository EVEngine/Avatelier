#pragma once
#include "avatelier/body/tissue_field.hpp"
#include <algorithm>
#include <cmath>
namespace avatelier::field
{
using P = PointMm;
inline P operator+(P a, P b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline P operator-(P a, P b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline P operator*(P a, double t)
{
    return {a.x * t, a.y * t, a.z * t};
}
inline double dot(P a, P b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline P cross(P a, P b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double len(P a)
{
    return std::sqrt(dot(a, a));
}
inline P unit(P a)
{
    return a * (1 / std::max(1e-12, len(a)));
}
inline P read(const AnatomyPart &m, size_t i)
{
    return {1000. * m.xyz[3 * i], 1000. * m.xyz[3 * i + 1], 1000. * m.xyz[3 * i + 2]};
}
inline void write(AnatomyPart &m, size_t i, P p)
{
    m.xyz[3 * i] = float(.001 * p.x);
    m.xyz[3 * i + 1] = float(.001 * p.y);
    m.xyz[3 * i + 2] = float(.001 * p.z);
}
} // namespace avatelier::field
