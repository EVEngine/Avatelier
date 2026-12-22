#pragma once
#include "field_math.hpp"
#include "shoulder_layers.hpp"
#include <stdexcept>
namespace avatelier
{
// Sample a thickened union of muscle and fascial sheets, fill cavities
// from the exterior, then extract a shared-vertex surface net.
using namespace field;
// Tangential membrane with a bounded normal component. Limit movement
// relative to the extracted support to avoid collapse at the axillary fold.
inline void tension(AnatomyPart &m, P arm, P tip, double scale, double side)
{
    std::vector<P> support, x;
    for (size_t i=0;i<m.xyz.size()/3;++i) support.push_back(read(m,i));
    x=support;
    std::vector<P> force(x.size());
    std::vector<double> weight(x.size());
    auto shaft=unit(tip-arm);
    for (int it=0;it<14;++it)
    {
        std::fill(force.begin(),force.end(),P{});
        std::fill(weight.begin(),weight.end(),0.);
        for (auto f:m.triangles)
            for (int j=0;j<3;++j)
            {
                int a=f[j],b=f[(j+1)%3];
                P d=x[b]-x[a];
                double l=len(d);
                if (l<1e-8) continue;
                double along=dot(d,shaft)/l;
                double w=(1+.8*along*along)/l;
                force[a]=force[a]+d*w;
                weight[a]+=w;
            }
        for (size_t i=0;i<x.size();++i)
        {
            P q=(support[i]-arm)*(1./scale);
            double reach=std::exp(-dot(q,q)/22000.);
            P shift=x[i]-support[i];
            P update=shift*.94+force[i]*(.72*reach/std::max(weight[i],1e-8));
            update=update*std::min(1.,3.2*scale/std::max(1.e-8,len(update)));
            x[i]=support[i]+update;
        }
    }
    for (size_t i=0;i<x.size();++i)
    {
        P q=(x[i]-arm)*(1./scale);
        double slope=std::exp(-std::pow((side*q.x+42)/52,2)-std::pow(q.z/73,2));
        x[i].y+=scale*std::clamp(q.y/34,0.,1.)*slope*std::exp(-std::pow((q.y-30)/55,2))*3.;
        // Spread the superior shoulder into the clavicular slope during flexion.
        double flex=std::clamp(shaft.z,0.,1.);
        double axial=dot(q,shaft);
        double apex=std::exp(-std::pow((side*q.x-.30*axial)/70,2)-std::pow((axial-78)/70,2));
        x[i].y-=scale*flex*apex*std::clamp((q.y-14)/34,0.,1.)*6.;
        write(m,i,x[i]);
    }
}

static AnatomyPart extract_layer(const ShoulderStudy &s, double pitch, const Dimensions *dims, bool skin,
                                 bool regional_wrap = false, bool sculpt_heads = false)
{
    using namespace field;
    if (!std::isfinite(pitch) || pitch < 2 || pitch > 12 || s.solid_nodes_mm.empty())
        throw std::invalid_argument("envelope resolution");
    P lo = s.solid_nodes_mm.front(), hi = lo;
    auto include = [&](P p) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    };
    for (auto p : s.solid_nodes_mm)
        include(p);
    for(auto &m:s.arm_heads) for(size_t i=0;i<m.xyz.size()/3;++i) include(read(m,i));
    for (auto p : s.fascia_mm)
        include(p);
    // The study contains a subset of the torso muscles. Continue the
    // underlying chest wall, neck and arm through the cut boundaries.
    P arm{}, tip{};
    double side = 1, scale = 1;
    if (dims)
    {
        auto &d = *dims;
        if (!(d.height_mm > 0 && d.chest_mm > 0 && d.shoulder_mm > 0 && d.waist_mm > 0))
            throw std::invalid_argument("layer dimensions");
        scale = d.height_mm / 1750.;
        for (auto &m : s.bones)
            if (m.name.starts_with("humerus."))
            {
                arm = read(m, 0);
                tip = read(m, m.xyz.size() / 3 - 1);
                side = m.name.ends_with(".L") ? 1. : -1.;
            }
        if (len(tip - arm) < 1)
            throw std::invalid_argument("missing upper arm");
        double pad = 80 * scale;
        for (P a : {arm, tip})
        {
            include(a + P{pad, pad, pad});
            include(a - P{pad, pad, pad});
        }
        include({-side * 60 * scale, .51 * d.height_mm, -.17 * d.chest_mm});
        include({side * .24 * d.chest_mm, .93 * d.height_mm, .17 * d.chest_mm});
    }
    int border = dims ? int(32. / pitch) + 8 : 6;
    lo = lo - P{1, 1, 1} * (pitch * border);
    auto extent = (hi - lo) * (1. / pitch);
    if (std::max({extent.x, extent.y, extent.z}) > 700)
        throw std::length_error("envelope extent");
    int nx = int(extent.x) + border + 2, ny = int(extent.y) + border + 2, nz = int(extent.z) + border + 2;
    if (double(nx) * ny * nz > 24000000)
        throw std::length_error("envelope grid");
    const int size = nx * ny * nz, step[] = {1, nx, nx * ny};
    std::vector<float> grid(size), scratch(size);
    auto point = [&](int i) { return lo + P{double(i % nx), double(i / nx % ny), double(i / (nx * ny))} * pitch; };
    double region = 1, membrane = 0;
    std::vector<float> padding(dims ? size : 0);
    const bool sculpt = !s.solved.empty() && s.solved.front().elasticInsertion;
    const double forward = sculpt && dims ? std::clamp((tip.z-arm.z)/(310*scale),0.,1.) : 0.;
    bool onFan = false;
    bool upper=false;
    double migrated=0;
    auto paint = [&](P a, P b, P c) {
        int n = 1 + int(1.4 * std::max({len(a - b), len(b - c), len(c - a)}) / pitch);
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n - i; j++)
            {
                auto p = (a - lo + (b - a) * (double(i) / n) + (c - a) * (double(j) / n)) * (1. / pitch);
                int id = int(p.x + .5) + nx * (int(p.y + .5) + ny * int(p.z + .5));
                if (dims)
                {
                    double depth = std::clamp(adipose(*dims, point(id), region) + membrane, 1.6 * pitch, 30.);
                    if (regional_wrap)
                    {
                        // Reduce padding near the thoracic margin, retain the membrane gap.
                        auto q = point(id);
                        double lateral = std::clamp((std::abs(q.x)/dims->shoulder_mm - .28)/.17, 0., 1.);
                        double low = std::clamp((arm.y-q.y)/(74*scale), 0., 1.);
                        depth = std::max(1.35*pitch, depth*(1 - .38*lateral*low));
                    }
                    if (sculpt)
                    {
                        auto q = (point(id)-arm)*(1./scale);
                        double groove = (side*q.x+29-.28*q.y)/14.;
                        double cap = (side*q.x-16)/38.;
                        double fade = std::exp(-q.y*q.y/3600.);
                        depth = std::max(1.35*pitch, depth-scale*fade*
                            (2.8*std::exp(-groove*groove)*std::clamp(q.z/28.,0.,1.)+(1.8-6.5*forward)*std::exp(-cap*cap)));
                    }
                    if (onFan)
                    {
                        // A shared outer sheet already includes the three crests.
                        // Avoid adding the old pad a second time over its flanks.
                        auto q = (point(id)-arm)*(1./scale);
                        double flank = std::clamp((std::abs(q.z)-10)/30.,0.,1.);
                        depth = std::max(1.35*pitch,depth-(1.7+3.1*flank)*scale);
                    }
                    if(onFan && migrated>0)
                        depth=std::clamp( .78*migrated+(skin?1.5:0.)*scale,1.12*pitch,16.*scale);
                    if(upper) depth=std::clamp(depth,1.25*pitch,2.*pitch);
                    padding[id] = std::max(padding[id], float(depth / pitch));
                    continue;
                }
                for (int z = -1; z <= 1; z++)
                    for (int y = -1; y <= 1; y++)
                        for (int x = -1; x <= 1; x++)
                            grid[id + x + nx * (y + ny * z)] = 1;
            }
    };
    for (auto &m : s.solved)
    {
        onFan = !s.deltoid_surface.xyz.empty() && m.group.starts_with("deltoid");
        if (onFan && !s.cap_fat_mm.empty()) continue;
        region = m.group.starts_with("pectoralis")   ? 1.04
                 : m.group.starts_with("deltoid")    ? .57
                 : m.group.starts_with("latissimus") ? .88
                                                     : .7;
        for (auto f : m.triangles)
            paint(read(m, f[0]), read(m, f[1]), read(m, f[2]));
    }
    if (!s.cap_fat_mm.empty())
    {
        onFan=true;
        for (auto f:s.deltoid_surface.triangles)
        {
            migrated=0;
            for (auto j:f) migrated+=s.cap_fat_mm[j%525]/3;
            auto &m=s.deltoid_surface;
            paint(read(m,f[0]),read(m,f[1]),read(m,f[2]));
        }
    }
    onFan = false;
    upper=true;
    region=.36;
    for(auto &m:s.arm_heads)
        for(auto f:m.triangles) paint(read(m,f[0]),read(m,f[1]),read(m,f[2]));
    for(auto f:s.arm_sheet.triangles)
        paint(read(s.arm_sheet,f[0]),read(s.arm_sheet,f[1]),read(s.arm_sheet,f[2]));
    for(auto f:s.septa.triangles)paint(read(s.septa,f[0]),read(s.septa,f[1]),read(s.septa,f[2]));
    for(auto f:s.pectoral_sheet.triangles)
        paint(read(s.pectoral_sheet,f[0]),read(s.pectoral_sheet,f[1]),read(s.pectoral_sheet,f[2]));
    upper=false;
    region = .48;
    for (auto faces : {&s.anterior_fold, &s.fascia_faces, &s.posterior_fold})
        for (auto f : *faces)
        {
            if (dims)
                membrane = (s.membrane_mm.at(f[0]) + s.membrane_mm.at(f[1]) + s.membrane_mm.at(f[2])) / 6.;
            paint(s.fascia_mm[f[0]], s.fascia_mm[f[1]], s.fascia_mm[f[2]]);
        }
    if (dims)
        for (int i = 0; i < size; i++)
            if (padding[i] > 0)
            {
                int n = int(padding[i]);
                double r2 = padding[i] * padding[i];
                for (int z = -n; z <= n; z++)
                    for (int y = -n; y <= n; y++)
                        for (int x = -n; x <= n; x++)
                            if (x * x + y * y + z * z <= r2)
                                grid[i + x + nx * (y + ny * z)] = 1;
            }
    if (dims)
    {
        auto &d = *dims;
        double fullness = std::clamp((d.waist_mm / d.height_mm - .4) / .22, 0., 1.);
        double shoulder = d.shoulder_mm / 420.;
        // Shoulder girdle support slopes from the sternum toward the posed
        // humeral head. Leave the inferior axillary space unconstrained.
        P sternum{side*18*scale,.773*d.height_mm,36*scale};
        P girdle=arm-sternum;
        double span2=std::max(1.,dot(girdle,girdle));
        P shaft = tip - arm;
        double len2 = dot(shaft, shaft);
        P axis=unit(shaft),lateral=unit(cross(P{0,0,1},axis)*side);
        if(axis.z>.001)lateral=unit(P{double(side),0,0}-axis*(side*axis.x));
        P anterior=cross(axis,lateral)*side;
        auto paddingAt=[&](int offset,double t,double angle,double rest){
            int k=offset+24*int(std::round(24*t))+(24+int(std::round(angle*12/3.14159265)))%24;
            return std::clamp(.21*(s.regional_depth[k]/scale-rest),-1.5,2.)*scale*(4*t*(1-t));
        };
        for (int i = 0; i < size; i++)
        {
            auto p = point(i);
            double h = p.y / d.height_mm, x = side * p.x;
            double along = std::clamp(dot(p - arm, shaft) / len2, 0., 1.);
            auto radial = p - (arm + shaft * along);
            double radius = (37 + 8 * std::sin(along * 3.141592653589793) + 9 * fullness - 9 * along) * shoulder;
            if (!s.cap_fat_mm.empty())
            {
                double blend=std::exp(-std::pow((along-.37)/.235,2));
                radius-=1.8*shoulder*blend*std::max(0.,shaft.z/std::sqrt(len2));
            }
            if (!s.arm_heads.empty())
            {
                // Replace the round proximal support with a tapered bed.
                double belly=std::exp(-std::pow((along-.49)/.29,2));
                radius+=s.arm_support*shoulder*(4.5*belly-4.*std::exp(-std::pow((along-.16)/.16,2)));
            }
            if(!s.regional_depth.empty() && dot(radial,radial)<4*radius*radius)
                radius+=paddingAt(0,along,std::atan2(dot(radial,anterior),dot(radial,lateral)),8.);
            double u=std::clamp(dot(p-sternum,girdle)/span2,0.,1.);
            auto v=p-sternum-girdle*u;
            if (regional_wrap)
            {
                // Continuous sloping neck-to-acromion bed, fading with elevation.
                double rest = std::clamp((.807*d.height_mm-arm.y)/(35*scale), 0., 1.);
                v.y -= (1-u)*(7+62*rest)*scale;
            }
            v.y*=1.16;
            v.z*=.85;
            double cap=(39+9*u+4*fullness)*scale;
            if (regional_wrap)
                cap += 14 * (1-u) * scale * std::clamp((.807*d.height_mm-arm.y)/(35*scale), 0., 1.);
            double shoulderDistance = dot(v,v);
            if (sculpt_heads)
            {
                // Blend the clavicular bed into a broad, flatter acromion.
                double shelf = std::clamp((u-.64)/.36,0.,1.);
                double a = std::abs(v.x), b = std::abs(v.y), c = std::abs(v.z);
                double corner = std::pow(std::pow(a,3)+std::pow(b,3)+std::pow(c,3),2./3.);
                shoulderDistance += .75*shelf*(corner-shoulderDistance);
            }
            bool inside = dot(radial, radial) < radius * radius || shoulderDistance<cap*cap;
            if (h > .52 && h < .92 && x > -28 * scale)
            {
                double neck = std::clamp((h - .741) / .085, 0., 1.);
                neck = neck * neck * (3 - 2 * neck);
                double base = std::clamp((h - .55) / .16, 0., 1.);
                double girth = (1 - base) * d.waist_mm + base * d.chest_mm;
                double width = (regional_wrap ? .156 : .163) * girth * (1 - neck) + 55 * scale * neck;
                double depth = (regional_wrap ? .097 : .105) * girth * (1 - neck) + 58 * scale * neck;
                double z = p.z + (1 - neck) * 4 * scale + neck * 17 * scale;
                if(!s.regional_depth.empty() && h>=.595 && h<=.811)
                {
                    double pad=paddingAt(600,(h-.595)/.216,std::atan2(z/depth,x/width),9.);
                    width+=pad;depth+=pad;
                }
                inside |= x * x / (width * width) + z * z / (depth * depth) < 1;
            }
            if (inside)
                grid[i] = 1;
            // Preserve an open inferior cavity before filling enclosed voids.
            if(s.linked && s.opening>.001 && x>0 && p.y<arm.y)
            {
                double dx=(x-side*arm.x)/scale, z=(p.z-arm.z)/scale;
                double low=(arm.y-p.y)/scale;
                double u=(dx-9)/53.,v=(z-3)/44.;
                double roof=88-.44*dx;
                if(u*u+v*v<s.opening && low>roof+38*(u*u+v*v)+65*(1-s.opening))
                    grid[i]=0;
            }
        }
    }
    std::vector<int> queue{0};
    grid[0] = -1;
    for (size_t i = 0; i < queue.size(); i++)
    {
        for (int h : step)
            for (int j : {queue[i] - h, queue[i] + h})
                if (j >= 0 && j < size && grid[j] == 0)
                {
                    queue.push_back(j);
                    grid[j] = -1;
                }
    }
    for (auto &v : grid)
        v = v < 0 ? 0 : 1;
    for (int pass = 0; pass < (dims ? 17 : 4); pass++)
        for (int h : step)
        {
            for (int i = h; i < size - h; i++)
                scratch[i] = (grid[i - h] + 2 * grid[i] + grid[i + h]) * .25f;
            grid.swap(scratch);
        }
    AnatomyPart result{"envelope", Tissue::muscle, {}, {}};
    std::vector<int> ids(size, -1);
    const double iso = regional_wrap ? (skin ? .37 : .47) : (skin ? .328 : .4461);
    auto inside = [&](int i) { return grid[i] > iso; };
    // A checkerboard face produces four quads sharing one dual edge.
    // Fill the nearer of its two outside samples. Each change is monotone.
    bool changed;
    do
    {
        changed = false;
        for (int z = 1; z < nz - 1; z++)
            for (int y = 1; y < ny - 1; y++)
                for (int x = 1; x < nx - 1; x++)
                {
                    int a = x + nx * (y + ny * z);
                    for (int axis = 0; axis < 3; axis++)
                    {
                        int b = a + step[axis], c = a + step[(axis + 1) % 3], d = b + c - a;
                        if (inside(a) == inside(d) && inside(b) == inside(c) && inside(a) != inside(b))
                        {
                            int u = inside(a) ? b : a, v = inside(a) ? c : d;
                            grid[grid[u] > grid[v] ? u : v] = float(iso + .025);
                            changed = true;
                        }
                    }
                }
    } while (changed);
    for (int z = 1; z < nz - 1; z++)
        for (int y = 1; y < ny - 1; y++)
            for (int x = 1; x < nx - 1; x++)
            {
                int a = x + nx * (y + ny * z);
                P sum{};
                int count = 0;
                for (int axis = 0; axis < 3; axis++)
                {
                    int h = step[axis], u = step[(axis + 1) % 3], v = step[(axis + 2) % 3];
                    for (int b : {a, a + u, a + v, a + u + v})
                        if (inside(b) != inside(b + h))
                        {
                            double t = (iso - grid[b]) / (grid[b + h] - grid[b]);
                            sum = sum + point(b) * (1 - t) + point(b + h) * t;
                            count++;
                        }
                }
                if (!count)
                    continue;
                ids[a] = int(result.xyz.size() / 3);
                auto p = sum * (.001 / count);
                for (double d : {p.x, p.y, p.z})
                    result.xyz.push_back(float(d));
                for (int axis = 0; axis < 3; axis++)
                    if (inside(a) != inside(a + step[axis]))
                    {
                        int u = step[(axis + 1) % 3], v = step[(axis + 2) % 3];
                        if (!inside(a))
                            std::swap(u, v);
                        auto id = [&](int i) {
                            if (ids[i] < 0)
                                throw std::runtime_error("incomplete envelope");
                            return unsigned(ids[i]);
                        };
                        result.triangles.push_back({id(a), id(a - u), id(a - u - v)});
                        result.triangles.push_back({id(a), id(a - u - v), id(a - v)});
                    }
            }
    // Filtering may pinch off a tiny enclosed void. Return the connected
    // exterior skin only, with compact indices and no orphaned vertices.
    size_t n = result.xyz.size() / 3;
    if (!n)
        throw std::runtime_error("empty shoulder envelope");
    std::vector<size_t> parent(n), counts(n), index(n);
    for (size_t i = 0; i < n; i++)
        parent[i] = i;
    auto root = [&](size_t i) {
        while (i != parent[i])
        {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    for (auto t : result.triangles)
    {
        parent[root(t[1])] = root(t[0]);
        parent[root(t[2])] = root(t[0]);
    }
    for (size_t i = 0; i < n; i++)
        counts[root(i)]++;
    auto largest = size_t(std::max_element(counts.begin(), counts.end()) - counts.begin());
    if (counts[largest] != n)
    {
        size_t next = 0;
        for (size_t i = 0; i < n; i++)
            if (root(i) == largest)
            {
                index[i] = next;
                for (int j = 0; j < 3; j++)
                    result.xyz[3 * next + j] = result.xyz[3 * i + j];
                next++;
            }
        result.xyz.resize(3 * next);
        std::erase_if(result.triangles, [&](auto t) { return root(t[0]) != largest; });
        for (auto &t : result.triangles)
            for (auto &i : t)
                i = unsigned(index[i]);
    }
    // Fair the chest-to-cap seam on the connected exterior mesh.
    if(s.linked && dims)
    {
        size_t count=result.xyz.size()/3;
        std::vector<int> degree(count);
        for(auto f:result.triangles)for(auto i:f)degree[i]+=2;
        for(int pass=0;pass<4;++pass)
        {
            std::vector<P> lap(count);
            for(auto f:result.triangles)for(auto i:f)for(auto j:f)if(i!=j)
                lap[i]=lap[i]+read(result,j)-read(result,i);
            for(size_t i=0;i<count;++i)if(degree[i])
            {
                auto p=read(result,i),q=(p-arm)*(1./scale);
                double w=std::exp(-std::pow((side*q.x+34)/53,2)-std::pow((q.y+42)/75,2)
                                  -std::pow((q.z-56)/53,2));
                write(result,i,p+lap[i]*(.56*w/degree[i]));
            }
        }
    }
    if (sculpt_heads && dims)
        for (size_t i = 0; i < result.xyz.size()/3; ++i)
        {
            auto p = read(result,i), q = (p-arm)*(1./scale);
            double lateral = side*q.x;
            double falloff = std::exp(-std::pow((q.y+12)/56,2)-std::pow(q.z/68,2));
            double outside = std::clamp((lateral-8)/32,0.,1.);
            double clefts = std::exp(-std::pow((q.z-21-.23*q.y)/9,2))+
                            std::exp(-std::pow((q.z+23+.18*q.y)/10,2));
            p.x += side*scale*outside*falloff*(-1.5+2.8*forward-2.4*clefts);
            // Lift the medial shelf into the clavicular slope without inflating the distal arm.
            double slope = std::exp(-std::pow((lateral+52)/56,2)-std::pow(q.z/66,2));
            p.y += scale*std::clamp(q.y/28,0.,1.)*slope*std::exp(-std::pow((q.y-34)/45,2))*12.;
            p.y -= scale*std::clamp(q.y/31,0.,1.)*falloff*
                   std::exp(-std::pow((lateral-9)/33,2))*2.5;
            write(result,i,p);
        }
    if (skin && dims && !s.cap_fat_mm.empty()) tension(result,arm,tip,scale,side);
    if (dims && !s.arm_heads.empty())
    {
        // Shared four-view fit, in normalized millimetres. Apply to both
        // tissue envelopes to avoid a discontinuity at the skin interface.
        P axis=unit(tip-arm);
        for(size_t i=0;i<result.xyz.size()/3;++i)
        {
            P p=read(result,i),q=(p-arm)*(1./scale);
            double t=dot(q,axis);
            P radial=q-axis*t;
            double d=len(radial);
            double correction=(-2.*std::exp(-std::pow((t-67)/56,2))-4.*std::exp(-std::pow((t-147)/65,2)))
                              *std::exp(-std::pow((d-48)/24,2));
            write(result,i,p+radial*(scale*correction/std::max(1.,d)));
        }
    }
    return result;
}
AnatomyPart shoulder_envelope(const ShoulderStudy &s, double pitch)
{
    return extract_layer(s, pitch, nullptr, false);
}
} // namespace avatelier

