// Included in character.cpp alongside Cage and its vector helpers.
void build_eyes(Cage &cage, const FaceControls &f, double cartoon)
{
    auto &m = cage.out;
    auto &bones = m.skeleton.joints;
    const int head = int(&m.skeleton.at("head") - bones.data());
    const double yaw = f.gaze_yaw * tau / 720, pitch = -f.gaze_pitch * tau / 720;
    m.eye_rotation = {std::cos(yaw) * std::sin(pitch), std::sin(yaw) * std::cos(pitch),
                      -std::sin(yaw) * std::sin(pitch), std::cos(yaw) * std::cos(pitch)};
    const double scale = (m.skeleton.at("crown").world_mm.y - m.skeleton.at("head").world_mm.y) / 202.;
    auto add = [&](P p, int bone, Vec3 color) {
        Id i = Id(m.positions.size());
        m.positions.push_back(vec(mul(p, .001)));
        m.fat_mm.push_back(0);
        if (!m.colors.empty())
            m.colors.push_back(color);
        SkinWeight w{};
        w.joints[0] = std::uint16_t(bone);
        w.weights[0] = 1;
        m.skin.push_back(w);
        return i;
    };
    auto position = [&](Id i) {
        auto a = m.positions[i];
        return P{1000. * a[0], 1000. * a[1], 1000. * a[2]};
    };
    // Each original face has 4^3 contiguous descendants after subdivision.
    // Remove only the two innermost eyelid strips and their temporary cap.
    const auto bodyCount = m.positions.size();
    const auto originalCount = m.quads.size();
    std::vector<bool> removed(originalCount);
    for (auto patch : cage.eyes)
    {
        std::map<std::pair<Id, Id>, int> boundary;
        for (size_t i = 64 * patch.first; i < 64 * patch.end; ++i)
        {
            removed[i] = true;
            auto q = m.quads[i];
            for (int k = 0; k < 4; ++k)
            {
                auto a = q[k], b = q[(k + 1) % 4];
                if (!boundary.erase({b, a}))
                    boundary[{a, b}] = 1;
            }
        }
        std::map<Id, Id> next;
        for (auto [edge, unused] : boundary)
            next.emplace(edge.first, edge.second);
        RingIds rim;
        Id start = patch.corner;
        for (size_t j = 0; j < boundary.size(); ++j)
        {
            rim.push_back(start);
            start = next.at(start);
        }
        if (start != patch.corner || rim.size() != 96)
            throw std::logic_error("invalid eye boundary");
        const int count = int(rim.size());
        P center = mix(position(rim[0]), position(rim[count / 2]), .5);
        const int side = center.x > 0 ? 1 : -1;
        const double open = f.lid_open(side > 0);
        const double half = .5 * (position(rim[0]).x - position(rim[count / 2]).x);
        const double radius = std::max(16.2 * scale, .86 * half);
        // The lower orbital rim can project well beyond the upper one.
        // Anchor the cornea to both so the lower lid has no deep shelf.
        const double top = position(rim[count / 4]).z;
        const double bottom = position(rim[3 * count / 4]).z;
        center.z = std::lerp(top, bottom, .84) - radius;
        // Leave room for the socket behind the lower lid and lateral canthus.
        // Smoothly lift any nearby exterior skin that would clip the globe.
        const double shell = radius + 1.65 * scale;
        for (Id i = 0; i < m.positions.size(); ++i)
        {
            P p = sub(position(i), center);
            double r2 = p.x * p.x + p.y * p.y;
            if (p.z <= 0 || r2 >= shell * shell)
                continue;
            double dz = std::sqrt(shell * shell - r2) - p.z;
            if (dz > -2 * scale)
                m.positions[i][2] += float(.001 * (dz > 2 * scale ? dz : std::pow(dz + 2 * scale, 2) / (8 * scale)));
        }
        const int eye = int(bones.size());
        bones.push_back({side > 0 ? "eye.L" : "eye.R", head, sub(center, bones[head].world_mm), center});
        const auto outer = rim;
        // The first strip of the cheek is much narrower than the new
        // lid strips. Follow its radial edges across the join so the
        // orbital contour can be relaxed in physical distance.
        std::map<std::pair<Id, Id>, Id> outward;
        for (size_t j = 0; j < originalCount; ++j)
        {
            if (removed[j])
                continue;
            const auto &q = m.quads[j];
            const P delta = sub(position(q[0]), center);
            if (dot(delta, delta) > 9 * radius * radius)
                continue;
            for (int k = 0; k < 4; ++k)
                outward[{q[k], q[(k + 3) % 4]}] = q[(k + 1) % 4];
        }
        const Id lidStart = Id(m.positions.size());
        auto direction = [&](int i, double angle) {
            const double a = tau * i / count;
            return P{std::sin(angle) * std::cos(a), std::sin(angle) * std::sin(a), std::cos(angle)};
        };
        auto pole = [&](const RingIds &r, Id id, bool reverse) {
            for (int i = 0; i < count; i += 2)
            {
                std::array<Id, 4> q{id, r[i], r[i + 1], r[(i + 2) % count]};
                // The exported diagonal joins corners 1 and 3. Send it
                // through the pole, avoiding a nearly collinear rim triangle.
                std::rotate(q.begin(), q.begin() + 3, q.end());
                if (reverse)
                    std::swap(q[0], q[2]);
                m.quads.push_back(q);
            }
        };
        // Roll the margin over the ocular surface and back into a closed
        // socket. The opening stays narrowly separated even during a blink.
        for (int layer = 1; layer <= 9; ++layer)
        {
            RingIds row;
            for (int i = 0; i < count; ++i)
            {
                double a = tau * i / count;
                double u = std::cos(a), h = std::sin(a);
                double x = (.69 + .06 * cartoon) * half * u;
                // Round the nasal corner into a shallow tear lake. Both
                // margins descend together, keeping the blink gap intact.
                const double medial = std::exp(-std::pow((1 + side * u) / .19, 2));
                double arch = std::pow(std::abs(h), 2.2 - .72 * open);
                // The relaxed upper lid covers the top of the iris. Offset
                // its peak nasally and the lower lid's low point temporally.
                double y = (.065 * side * x + scale * arch * (1 + .58 * cartoon * open) *
                                                  (-.8 - .9 * open + open * (h > 0 ? 4.95 + .15 * f.gaze_pitch - 1.3 * side * u
                                                                        : -2.85 + .07 * f.gaze_pitch - 1.25 * side * u))) +
                           scale * (.13 * h - .72 * medial);
                double z = std::sqrt(std::max(0., radius * radius - x * x - y * y));
                P edge{x, y, z};
                P p;
                double shade = 1;
                if (layer <= 6)
                {
                    double t = layer / 6.;
                    p = mix(sub(position(outer[i]), center), edge, t);
                    // Keep the upper fold full, taper the lower lid into
                    // the cheek and roll the margin back onto the globe.
                    const double upper = std::clamp(.5 + 2 * h, 0., 1.);
                    // The upper fold unfurls during a blink. Keep both
                    // endpoints fixed and taper the crease at the canthi.
                    const double fold = open * std::max(0., h) * std::exp(-std::pow((t - .22) / .16, 2));
                    const double roll = std::lerp(.25, .87, upper);
                    p.z += scale * (roll * std::sin(t * tau / 2) + t * 1.15);
                    p.z -= scale * .86 * fold;
                    const double margin = std::pow(t, 4);
                    // Blink morphs share the base colors. Let the changing
                    // normals provide the shadow inside the fold.
                    shade = 1 - margin * std::lerp(.24, .83, upper);
                }
                else
                {
                    double t = (layer - 7) * .18;
                    p = mix(edge, mul(direction(i, 1.45), radius), t);
                    p = mul(unit(p), radius + .83 * scale);
                    shade = layer == 7 ? .17 : .42;
                }
                const double limit = radius + (layer <= 6 ? 1.15 : .34) * scale;
                if (dot(p, p) < limit * limit)
                    p.z = std::sqrt(limit * limit - p.x * p.x - p.y * p.y);
                // The caruncle stays on the socket when the globe rotates.
                // Roll the lower wet margin forward and soften its pigment.
                const double wet = medial * std::exp(-std::pow((layer - 6.) / 1.2, 2)) *
                                   std::clamp(.74 - h, 0., 1.);
                p.z += scale * .48 * wet;
                auto point = plus(center, p);
                // Keep socket motion independent of lid opening. This also
                // preserves clearance when the GLB blink and smile add up.
                if (layer <= 6)
                    detail::upper_expression(point, f, side, scale, side * p.x / scale, p.y / scale, p.z / scale,
                                             std::min(1., layer / 4.));
                else if (layer < 9)
                {
                    const P rest = point;
                    detail::upper_expression(point, f, side, scale, side * x / scale, 0, 0, 1.);
                    point = mix(rest, point, (9 - layer) * .5);
                }
                row.push_back(add(point, head, {float(std::lerp(shade, .74, wet)),
                                                float(std::lerp(shade, .29, wet)),
                                                float(std::lerp(shade, .25, wet))}));
            }
            cage.join(row, rim);
            rim = std::move(row);
        }
        // Fair the lower lid and lateral canthus while preserving the
        // wet margin and socket clearance. Work in projected distance
        // to avoid a kink where the sampling density changes.
        for (int i = 0; i < count; ++i)
        {
            const double angle = tau * i / count;
            const double lateral = side * std::cos(angle);
            // Carry the cheek pad under the lid. Fade towards the tear
            // duct and preserve the crease above the upper eyelid.
            const double lower = std::clamp((-std::sin(angle) - .15) / .65, 0., 1.);
            const double temple = std::clamp((lateral - .35) / .55, 0., 1.);
            const double w = 1 - (1 - temple) * (1 - lower);
            if (w <= 0)
                continue;
            const Id first = lidStart + i;
            RingIds line{first + 3 * count, first + 2 * count, first + count, first, outer[i]};
            Id neighbor = outer[(i + 1) % count];
            for (int step = 0; step < 16; ++step)
            {
                auto a = outward.find({line.back(), neighbor});
                if (a == outward.end())
                    break;
                auto b = outward.find({a->second, line.back()});
                if (b == outward.end())
                    break;
                line.push_back(a->second);
                neighbor = b->second;
            }
            for (int pass = 0; pass < 22; ++pass)
                for (size_t j = 1; j + 1 < line.size(); ++j)
                {
                    P a = position(line[j - 1]), b = position(line[j]), c = position(line[j + 1]);
                    double left = std::hypot(a.x - b.x, a.y - b.y);
                    double right = std::hypot(c.x - b.x, c.y - b.y);
                    double z = std::lerp(a.z, c.z, left / std::max(1e-9, left + right));
                    // Fade across the cheek beyond the first eight rings.
                    // Stopping abruptly in the tear trough leaves a ledge.
                    const double fade = std::clamp((20. - j) / 6., 0., 1.);
                    const double support = j < 12 ? 1. : lower * fade * fade * (3 - 2 * fade);
                    // Relax both sides of the tear trough. Only allow
                    // inward motion on the cheek outside the socket shell.
                    const P d = sub(b, center);
                    const double floor = center.z + std::sqrt(std::max(0., shell * shell - d.x * d.x - d.y * d.y));
                    const double inset = lower * std::max(0., b.z - floor);
                    const double step = std::max(-inset, z - b.z);
                    m.positions[line[j]][2] += float(.00075 * w * w * (3 - 2 * w) * support * step);
                }
        }
        // Blend across the ends of the radial strips. Fit a local plane
        // in projected coordinates so uneven quad spacing cannot pull
        // the cheek towards the nose or shrink the outline.
        std::map<Id, RingIds> cheek;
        for (const auto &[edge, neighbor] : outward)
        {
            P d = mul(sub(position(edge.first), center), 1 / scale);
            if (d.y < -7 && d.y > -39 && side * d.x > -16 && side * d.x < 26 && d.z > -4)
                cheek[edge.first].push_back(neighbor);
        }
        std::vector<std::pair<Id, float>> update;
        for (int pass = 0; pass < 24; ++pass)
        {
            update.clear();
            for (const auto &[id, ring] : cheek)
            {
                if (ring.size() < 3)
                    continue;
                const P p = position(id), d = sub(p, center);
                double xx = 0, xy = 0, yy = 0, xz = 0, yz = 0;
                P sum{};
                for (auto j : ring)
                {
                    P e = sub(position(j), p);
                    sum = plus(sum, e);
                    xx += e.x * e.x;
                    xy += e.x * e.y;
                    yy += e.y * e.y;
                    xz += e.x * e.z;
                    yz += e.y * e.z;
                }
                double det = xx * yy - xy * xy;
                if (det < 1e-8 || det < .05 * xx * yy)
                    continue;
                double dx = (xz * yy - yz * xy) / det, dy = (yz * xx - xz * xy) / det;
                double residual = (sum.z - dx * sum.x - dy * sum.y) / ring.size();
                double u = side * d.x / scale, h = -d.y / scale;
                auto fade = [](double t) {
                    t = std::clamp(t, 0., 1.);
                    return t * t * (3 - 2 * t);
                };
                double w = fade((u + 16) / 10) * fade((26 - u) / 10) *
                           fade((h - 7) / 8) * fade((39 - h) / 14) * fade((d.z / scale + 4) / 10);
                double floor = std::sqrt(std::max(0., shell * shell - d.x * d.x - d.y * d.y));
                double dz = std::max(std::min(0., floor - d.z), .65 * w * residual);
                update.emplace_back(id, float(.001 * dz));
            }
            for (auto [id, dz] : update)
                m.positions[id][2] += dz;
        }
        // Only the forepart of the socket follows the lid. Build the
        // rear transition from the unposed throat.
        const auto throat = rim;
        for (int j = 1; j < 30; ++j)
        {
            RingIds row;
            for (int i = 0; i < count; ++i)
            {
                P d = j < 9 ? unit(mix(unit(sub(position(throat[i]), center)), direction(i, 1.48), j / 9.))
                            : direction(i, 1.48 + (tau / 2 - 1.48) * (j - 9) / 21.);
                row.push_back(add(plus(center, mul(d, radius + .42 * scale)), head, {.35f, .35f, .35f}));
            }
            cage.join(row, rim);
            rim = std::move(row);
        }
        pole(rim, add(plus(center, {0, 0, -radius - .42 * scale}), head, {.35f, .35f, .35f}), false);
        if (f.smile || f.left_brow || f.right_brow)
            for (Id i = 0; i < bodyCount; ++i)
            {
                P p = position(i);
                if (p.x * side <= 0)
                    continue;
                P d = mul(sub(p, center), 1 / scale);
                detail::upper_expression(p, f, side, scale, side * d.x, d.y, d.z);
                m.positions[i] = vec(mul(p, .001));
            }
        // The spherical mesh is rigidly weighted. Rotating the bone moves
        // the iris and pupil while preserving clearance from the lids.
        RingIds previous;
        for (int j = 1; j < 96; ++j)
        {
            const double angle = tau * j / 192;
            const double r = 2 * radius * std::sin(angle / 2) / (scale * (1 + .32 * cartoon));
            RingIds row;
            for (int i = 0; i < count; ++i)
            {
                const auto color = detail::eye_pigment(r, tau * i / count);
                row.push_back(add(plus(center, mul(direction(i, angle), radius)), eye, color));
            }
            if (previous.empty())
                pole(row, add(plus(center, {0, 0, radius}), eye, {.012f, .012f, .012f}), false);
            else
                cage.join(previous, row);
            previous = std::move(row);
        }
        pole(previous, add(plus(center, {0, 0, -radius}), eye, detail::eye_pigment(30, 0)), true);
    }
    if (f.focus_mm > 0)
    {
        const P left = m.skeleton.at("eye.L").world_mm, right = m.skeleton.at("eye.R").world_mm;
        const P midpoint = mix(left, right, .5);
        const P forward{std::sin(2 * yaw) * std::cos(2 * pitch), -std::sin(2 * pitch),
                        std::cos(2 * yaw) * std::cos(2 * pitch)};
        auto aim = [&](P origin) {
            const P ray = plus(forward, mul(sub(midpoint, origin), 1 / f.focus_mm));
            const double a = .5 * std::atan2(ray.x, ray.z);
            const double b = -.5 * std::atan2(ray.y, std::hypot(ray.x, ray.z));
            return std::array<double, 4>{std::cos(a) * std::sin(b), std::sin(a) * std::cos(b),
                                         -std::sin(a) * std::sin(b), std::cos(a) * std::cos(b)};
        };
        m.focused_eyes = std::array{aim(left), aim(right)};
    }
    // Compact the discarded caps and regenerate area-weighted normals.
    std::vector<Id> index(m.positions.size(), Cage::skip);
    size_t faces = 0;
    for (size_t i = 0; i < m.quads.size(); ++i)
        if (i >= originalCount || !removed[i])
        {
            for (auto id : m.quads[i])
                index[id] = 0;
            m.quads[faces++] = m.quads[i];
        }
    m.quads.resize(faces);
    Id n = 0;
    for (Id i = 0; i < index.size(); ++i)
        if (index[i] != Cage::skip)
        {
            index[i] = n;
            m.positions[n] = m.positions[i];
            m.skin[n] = m.skin[i];
            m.fat_mm[n] = m.fat_mm[i];
            if (!m.colors.empty())
                m.colors[n] = m.colors[i];
            ++n;
        }
    m.positions.resize(n);
    m.skin.resize(n);
    m.fat_mm.resize(n);
    if (!m.colors.empty())
        m.colors.resize(n);
    std::vector<P> normals(n);
    for (auto &q : m.quads)
    {
        for (auto &i : q)
            i = index[i];
        auto normal = cross(sub(position(q[2]), position(q[0])), sub(position(q[3]), position(q[1])));
        for (auto i : q)
            normals[i] = plus(normals[i], normal);
    }
    m.normals.clear();
    for (auto a : normals)
        m.normals.push_back(vec(unit(a)));
}
