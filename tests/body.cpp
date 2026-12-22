#include "avatelier/body/body.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace avatelier;
void check(bool ok)
{
    if (!ok)
        throw std::runtime_error("body test failed");
}
template <class F> void invalid(F fn)
{
    try
    {
        fn();
    }
    catch (const std::invalid_argument &)
    {
        return;
    }
    throw std::runtime_error("expected invalid argument");
}
int main()
{
    std::array<float, 9> triangle{0, 0, 0, 3, 0, 0, 3, 4, 0};
    using Indices = std::array<std::uint32_t, 3>;
    check(circumference_mm(triangle, Indices{0, 1, 2}) == 12000);
    invalid([&] { circumference_mm(triangle, Indices{0, 1, 3}); });
    invalid([&] { circumference_mm(triangle, Indices{0, 1, 1}); });
    triangle[0] = std::numeric_limits<float>::infinity();
    invalid([&] { circumference_mm(triangle, Indices{0, 1, 2}); });
    auto measure = [](double w) { return 1000 - 400 * w * w; };
    auto fit = fit_channel(measure, 725);
    check(fit.status == FitStatus::matched && std::abs(fit.residual_mm) <= 0.1);
    check(measure(fit.weight) == fit.measured_mm);
    auto miss = fit_channel(measure, 550);
    check(miss.status == FitStatus::unreachable && miss.weight == 1 && miss.residual_mm == 50);
    check(fit_channel(measure, 1000).weight == 0);
    check(fit_channel([](double) { return 700.; }, 800).status == FitStatus::unreachable);
    check(fit_channel([](double w) { return 600 + std::round(w) * 400; }, 800).status == FitStatus::precision_limit);
    invalid([&] { fit_channel(measure, -1); });
    invalid([] { fit_channel([](double) { return NAN; }, 700); });
}
