// Orthographic depth buffer for the offline bone inspection tool.
#include <algorithm>
#include <cmath>
#include <cstdint>
struct Point { double x, y, z; };
extern "C" void draw(int w, int h, float *depth, uint8_t *rgb, const Point *points,
                     int n, const int32_t *faces, int color)
{
    for (int i = 0; i < n; ++i, faces += 3)
    {
        auto a = points[faces[0]], b = points[faces[1]], c = points[faces[2]];
        double dx = b.x-a.x, dy = b.y-a.y, dz = b.z-a.z;
        double ex = c.x-a.x, ey = c.y-a.y, ez = c.z-a.z;
        double nx = dy*ez-dz*ey, ny = dz*ex-dx*ez, nz = dx*ey-dy*ex;
        if (std::abs(nz) < 1e-10) continue;
        double light = .44 + .56*std::max(0., (.82*nz-.32*nx-.47*ny)
            *std::copysign(1., nz)/std::sqrt(nx*nx+ny*ny+nz*nz));
        int x0 = std::max(0, int(std::min({a.x,b.x,c.x})));
        int y0 = std::max(0, int(std::min({a.y,b.y,c.y})));
        int x1 = std::min(w-1, int(std::max({a.x,b.x,c.x})));
        int y1 = std::min(h-1, int(std::max({a.y,b.y,c.y})));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x)
            {
                double u = ((x-a.x)*ey-(y-a.y)*ex)/nz;
                double v = ((y-a.y)*dx-(x-a.x)*dy)/nz;
                if (u < 0 || v < 0 || u+v > 1) continue;
                double z = a.z+u*dz+v*ez;
                int j = y*w+x;
                if (z <= depth[j]) continue;
                depth[j] = z;
                for (int k = 0; k < 3; ++k)
                    rgb[3*j+k] = light*((color >> (16-8*k)) & 255);
            }
    }
}
