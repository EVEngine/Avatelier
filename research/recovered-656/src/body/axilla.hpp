#pragma once
#include "avatelier/body/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace avatelier::detail
{
// Bind-pose contact along Z (X for the lateral slips). Coordinates in metres.
// Process closed components separately to avoid filling gaps between ribs.
struct ContactSurface
{
    const AnatomyPart &mesh;
    int axis;
    double minX = 10, minY = 10, maxX = -10, maxY = -10;
    ContactSurface(const AnatomyPart &m, int direction) : mesh(m), axis(direction)
    {
        for (size_t k = 0; k < mesh.xyz.size(); k += 3)
        {
            double x = mesh.xyz[k + 2 - axis], y = mesh.xyz[k + 1];
            minX = std::min(minX, x);
            maxX = std::max(maxX, x);
            minY = std::min(minY, y);
            maxY = std::max(maxY, y);
        }
    }
    void separate(AnatomyPart &part, double margin, int direction) const
    {
        auto &v = part.xyz;
        const auto &p = mesh.xyz;
        // Preserve the parallel loft sections of each serratus slip.
        // Independent contact pushes can reverse the order of nearby rings.
        constexpr size_t ring = 24;
        const bool slip = part.name.starts_with("serratus_") && !part.sheetColumns &&
                          v.size() >= 3 * (ring + 2) && (v.size() - 6) % (3 * ring) == 0;
        std::vector<float> shifts(slip ? (v.size() / 3 - 2) / ring : 0);
        size_t offset = part.sheetColumns ? v.size() / 2 : 0;
        size_t cap = part.sheetColumns ? 3 * part.sheetColumns : 3;
        for (size_t i = cap; i < v.size() - offset - cap; i += 3)
        {
            double x = v[i + 2 - axis], y = v[i + 1];
            if (x < minX || x > maxX || y < minY || y > maxY)
                continue;
            double low = 10, high = -10;
            for (auto tri : mesh.triangles)
            {
                auto a = 3 * tri[0], b = 3 * tri[1], c = 3 * tri[2];
                double ay = p[a + 1], by = p[b + 1], cy = p[c + 1];
                if ((ay < y && by < y && cy < y) || (ay > y && by > y && cy > y))
                    continue;
                double ax = p[a + 2 - axis], bx = p[b + 2 - axis], cx = p[c + 2 - axis];
                double det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
                if (std::abs(det) < 1e-13)
                    continue;
                double u = ((x - ax) * (cy - ay) - (y - ay) * (cx - ax)) / det;
                double w = ((y - ay) * (bx - ax) - (x - ax) * (by - ay)) / det;
                if (u < 0 || w < 0 || u + w > 1)
                    continue;
                double z = (1 - u - w) * p[a + axis] + u * p[b + axis] + w * p[c + axis];
                low = std::min(low, z);
                high = std::max(high, z);
            }
            if (low > high)
                continue;
            double a = v[i + axis], b = v[i + offset + axis];
            double down = low - margin - std::max(a, b), up = high + margin - std::min(a, b);
            if (down >= 0 || up <= 0)
                continue;
            double shift = direction ? (direction > 0 ? up : down) : (up < -down ? up : down);
            // Limit large corrections at insertions. Move both faces together
            // to preserve sheet thickness and the shared boundaries.
            float dz = float(std::clamp(shift, -16 * margin, 16 * margin));
            if (slip)
            {
                auto &shiftRing = shifts[(i / 3 - 1) / ring];
                if (std::abs(dz) > std::abs(shiftRing))
                    shiftRing = dz;
                continue;
            }
            v[i + axis] += dz;
            if (offset)
                v[i + offset + axis] += dz;
        }
        if (slip)
        {
            double chord[3], length2 = 0;
            for (int d = 0; d < 3; ++d)
            {
                chord[d] = v[v.size() - 3 + d] - v[d];
                length2 += chord[d] * chord[d];
            }
            if (length2 < 1e-12)
                return;
            // Remove the axial component so each ring keeps its original
            // distance along the chord between the two fixed attachments.
            for (size_t k = 0; k < shifts.size(); ++k)
            {
                if (shifts[k] == 0)
                    continue;
                for (size_t j = 0; j < ring; ++j)
                    for (int d = 0; d < 3; ++d)
                        v[3 * (1 + k * ring + j) + d] +=
                            float(shifts[k] * ((axis == d) - chord[axis] * chord[d] / length2));
            }
        }
    }
};

inline void resolve_axilla(std::vector<AnatomyPart> &parts, const std::string &side, double scale)
{
    for (auto &m : parts)
    {
        if (!m.name.ends_with(side) || m.tissue != Tissue::muscle)
            continue;
        bool slip = m.name.starts_with("serratus_"), teres = m.name.starts_with("teres_");
        bool cap = m.name.starts_with("deltoid_");
        if (!slip && !teres && !cap && !m.sheetColumns)
            continue;
        for (const auto &b : parts)
        {
            if (b.tissue != Tissue::bone || !b.name.ends_with(side))
                continue;
            bool rib = b.name.starts_with("rib") || b.name.starts_with("cartilage");
            bool blade = b.name.starts_with("scapul");
            if (slip && rib)
                ContactSurface(b, 0).separate(m, .0006 * scale, side == ".L" ? 1 : -1);
            else if ((blade && (slip || teres || cap || m.sheetColumns)) ||
                     (rib && m.name.starts_with("pectoralis")) || b.name.starts_with("humer") ||
                     b.name.starts_with("clavicle") || b.name.starts_with("acromion") || b.name.starts_with("coracoid"))
                ContactSurface(b, 2).separate(m, .0006 * scale, 0);
        }
    }
    for (auto &sheet : parts)
    {
        if (!sheet.sheetColumns || !sheet.name.ends_with(side))
            continue;
        bool lat = sheet.name.starts_with("latissimus"), pec = sheet.name.starts_with("pectoralis");
        for (const auto &bed : parts)
        {
            if (!bed.name.ends_with(side))
                continue;
            if (lat && (bed.name.starts_with("serratus_") || bed.name.starts_with("teres_")))
                ContactSurface(bed, 2).separate(sheet, .0008 * scale, -1);
            if (lat && bed.name.starts_with("trapezius"))
                ContactSurface(bed, 2).separate(sheet, .0008 * scale, 1);
            if (pec && bed.name.starts_with("deltoid_anterior"))
                ContactSurface(bed, 2).separate(sheet, .0008 * scale, -1);
        }
        // A deeper layer may have been pushed into the blade by trapezius.
        // Give the rigid surface the final say on that contact.
        if (lat)
            for (const auto &b : parts)
                if (b.name.starts_with("scapul") && b.name.ends_with(side))
                    ContactSurface(b, 2).separate(sheet, .0008 * scale, -1);
    }
    // Thin sheets can straddle a slip without any sheet vertex inside
    // it. Check the opposite direction as well, keeping both caps fixed.
    for (auto &m : parts)
    {
        if (!m.name.ends_with(side) || !(m.name.starts_with("serratus_") || m.name.starts_with("teres_")))
            continue;
        for (const auto &sheet : parts)
            if (sheet.name.starts_with("latissimus") && sheet.name.ends_with(side))
                ContactSurface(sheet, 2).separate(m, .00045 * scale, 1);
        for (const auto &b : parts)
            if (b.tissue == Tissue::bone && b.name.ends_with(side))
            {
                if (b.name.starts_with("rib"))
                    ContactSurface(b, 0).separate(m, .0006 * scale, side == ".L" ? 1 : -1);
                if (b.name.starts_with("scapul") || b.name.starts_with("humer"))
                    ContactSurface(b, 2).separate(m, .0006 * scale, 0);
            }
    }
}
} // namespace avatelier::detail
