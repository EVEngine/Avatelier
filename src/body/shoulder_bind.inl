// Signed volume divided by cubed RMS edge length. Maintain common
// winding across the cavity even if a template cell starts inverted.
double quality(const std::vector<P> &p, const Cell &t)
{
    double l2 = 0;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < i; j++)
        {
            auto d = p[t.id[i]] - p[t.id[j]];
            l2 += dot(d, d);
        }
    return determinant(p, t.id) / std::max(1e-15, std::pow(l2 / 6, 1.5));
}
void rebuild_bind(std::vector<P> &p, const std::vector<bool> &fixed, std::vector<Cell> &cells, size_t start,
                  ShoulderStudy &out)
{
    auto count = cells.size();
    for (int pass = 0; pass < 240; pass++)
    {
        bool done = true;
        for (size_t j = start; j < count; j++)
        {
            auto &t = cells[pass % 2 ? count - 1 - (j - start) : j];
            auto [a, b, c, d] = t.id;
            auto A = p[a] - p[d], B = p[b] - p[d], C = p[c] - p[d];
            auto bc = cross(B, C);
            double size = dot(A, A) + dot(B, B) + dot(C, C) + dot(A - B, A - B) + dot(A - C, A - C) + dot(B - C, B - C);
            double goal = std::max(.22 * t.rest, .009 * size * std::sqrt(size / 6) / 6);
            double diff = goal - dot(A, bc);
            if (diff <= 1e-6 * goal)
                continue;
            done = false;
            std::array<P, 4> g{bc, cross(C, A), cross(A, B), {}};
            g[3] = (g[0] + g[1] + g[2]) * (-1);
            double norm = 0;
            for (int i = 0; i < 4; i++)
                if (!fixed[t.id[i]])
                    norm += dot(g[i], g[i]);
            if (norm < 1e-16)
                continue;
            for (int i = 0; i < 4; i++)
                if (!fixed[t.id[i]])
                    p[t.id[i]] = p[t.id[i]] + g[i] * std::min(1.12 * diff / norm, .35 / std::sqrt(norm));
        }
        if (done)
            break;
    }
    // 2-to-3 bistellar flips preserve the six external faces. Require a
    // new diagonal, positive subvolumes and improved worst quality.
    std::map<std::array<int, 3>, std::pair<size_t, int>> shared;
    std::set<std::pair<int, int>> links;
    std::vector<bool> used(count);
    for (size_t i = start; i < count; i++)
        for (int a : cells[i].id)
            for (int b : cells[i].id)
                if (a < b)
                    links.emplace(a, b);
    for (size_t i = start; i < count; i++)
        for (int j = 0; j < 4 && !used[i]; j++)
        {
            auto v = cells[i].id;
            std::array<int, 3> f{v[(j + 1) % 4], v[(j + 2) % 4], v[(j + 3) % 4]};
            std::sort(f.begin(), f.end());
            auto [it, fresh] = shared.emplace(f, std::pair{i, v[j]});
            auto [k, b] = it->second;
            int a = v[j];
            if (fresh || used[k] || links.contains(std::minmax(a, b)))
                continue;
            double q = std::min(quality(p, cells[i]), quality(p, cells[k]));
            if (q > .07)
                continue;
            auto [u, w, z] = f;
            Cell t{{a, b, u, w}, 0}, s{{a, b, w, z}, 0}, h{{a, b, z, u}, 0};
            if (determinant(p, t.id) < 0)
                for (auto e : {&t, &s, &h})
                    std::swap(e->id[0], e->id[1]);
            if (std::min({quality(p, t), quality(p, s), quality(p, h)}) <= std::max(.01, q * 1.1))
                continue;
            double before = determinant(p, cells[i].id) + determinant(p, cells[k].id);
            if (std::abs(before - determinant(p, t.id) - determinant(p, s.id) - determinant(p, h.id)) > 1e-8 * before)
                continue;
            used[i] = used[k] = true;
            links.insert(std::minmax(a, b));
            cells[i] = t;
            cells[k] = s;
            cells.push_back(h);
            out.flips23++;
        }
    // Optimize signed mean-ratio quality after connectivity changes. Include
    // the derivative of the RMS edge scale so uniform expansion cannot
    // improve quality. Pins stay fixed and the accepted worst cell must improve.
    auto initial = p;
    auto worst = [&](const Nodes &v) {
        double q = 1;
        for (size_t i = start; i < cells.size(); i++)
            q = std::min(q, quality(v, cells[i]));
        return q;
    };
    auto energy = [&](const Nodes &v, Nodes &grad) {
        std::fill(grad.begin(), grad.end(), P{});
        double loss = 0;
        for (size_t i = start; i < cells.size(); i++)
        {
            auto &t = cells[i];
            auto [a, b, c, d] = t.id;
            auto center = (v[a] + v[b] + v[c] + v[d]) * .25;
            double l2 = 0;
            for (int id : t.id)
            {
                auto q = v[id] - center;
                l2 += dot(q, q) * (2. / 3);
            }
            l2 = std::max(1e-12, l2);
            double inv = 1 / (l2 * std::sqrt(l2)), q = determinant(v, t.id) * inv;
            double e = q - .047;
            if (e >= 0)
                continue;
            loss += e * e;
            auto A = v[a] - v[d], B = v[b] - v[d], C = v[c] - v[d];
            std::array<P, 4> g{cross(B, C), cross(C, A), cross(A, B), {}};
            g[3] = (g[0] + g[1] + g[2]) * (-1);
            for (int j = 0; j < 4; j++)
            {
                int id = t.id[j];
                if (!fixed[id])
                    grad[id] = grad[id] + (g[j] * inv - (v[id] - center) * (2 * q / l2)) * e;
            }
        }
        for (size_t i = 0; i < v.size(); i++)
        {
            auto delta = v[i] - initial[i];
            loss += 1e-6 * dot(delta, delta);
            grad[i] = grad[i] + delta * 1e-6;
        }
        return .5 * loss;
    };
    minimize(p, energy);
    if (!(worst(p) > worst(initial)))
        p = initial;
    for (size_t i = start; i < cells.size(); i++)
    {
        auto &t = cells[i];
        double vol = determinant(p, t.id);
        if (vol > 0)
            t.rest = vol;
    }
}

struct TransferMesh
{
    std::vector<int> host;
    std::vector<P> nodes;
    std::vector<Edge> springs;
    void build(ShoulderStudy &out, const std::vector<int> &ids, int w, const std::vector<P> &p, const std::vector<P> &x)
    {
        int n = int(ids.size()), rows = w ? n / (2 * w) : (n - 2) / 24 + 2, width = w ? w : 24;
        for (bool end : {false, true})
        {

            std::vector<int> prev;
            for (int r = 0; r <= 4; r++)
            {
                int row = end ? rows - 1 - r : r;
                std::vector<int> next;
                for (int j = 0; j < width; j++)
                {
                    if (!w && !r && j)
                    {
                        next.push_back(next.front());
                        continue;
                    }
                    int h = ids[w ? n / 2 + row * w + j : !r ? (end ? n - 1 : 0) : 1 + (row - 1) * 24 + j];
                    next.push_back(int(host.size()) + int(out.transfer_mm.size()));
                    host.push_back(h);
                    nodes.push_back(x[h]);
                }
                if (r)
                {
                    auto face = [&](int a, int b, int c) {
                        if (a == b || a == c || b == c)
                            return;
                        (r <= 2 ? out.tendon_faces : out.aponeurosis_faces).push_back({a, b, c});
                    };
                    for (int j = 0; j < width; j++)
                    {
                        int k = (j + 1) % width;
                        if (k || !w)
                        {
                            face(prev[j], prev[k], next[k]);
                            face(prev[j], next[k], next[j]);
                        }
                        auto spring = [&](int a, int b, double stiffness) {
                            a -= int(out.transfer_mm.size());
                            b -= int(out.transfer_mm.size());
                            springs.push_back({a, b, len(p[host[a]] - p[host[b]]), stiffness, 0});
                        };
                        spring(prev[j], next[j], r <= 2 ? .72 : .32);
                        if (k || !w)
                        {
                            spring(next[j], next[k], .18);
                            spring(prev[j], next[k], .14);
                        }
                    }
                }
                prev = next;
            }
        }
    }
    void solve(std::vector<P> &x, const std::vector<bool> &fixed)
    {
        for (size_t i = 0; i < nodes.size(); i++)
            nodes[i] = nodes[i] + (x[host[i]] - nodes[i]) * .75;
        for (auto e : springs)
        {
            auto d = nodes[e.b] - nodes[e.a];
            double l = len(d);
            if (l <= e.length || l < 1e-9)
                continue;
            auto step = d * (.5 * e.fiber * (l - e.length) / l);
            nodes[e.a] = nodes[e.a] + step;
            nodes[e.b] = nodes[e.b] - step;
        }
        for (size_t i = 0; i < nodes.size(); i++)
        {
            int h = host[i];
            if (!fixed[h])
                x[h] = x[h] + (nodes[i] - x[h]) * .18;
        }
    }
};
