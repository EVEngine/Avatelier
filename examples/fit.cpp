#include "avatelier/body.hpp"
#include <array>
#include <charconv>
#include <iostream>
#include <stdexcept>
#include <string_view>

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    std::string_view input(argv[1]);
    double target{};
    auto [ptr, ec] = std::from_chars(input.data(), input.data() + input.size(), target);
    if (ec != std::errc{} || ptr != input.data() + input.size())
        return 2;
    try
    {
        // Synthetic square section, perimeter 600 to 1000 mm. No human assets required.
        auto result = avatelier::fit_channel(
            [](double w) {
                float s = static_cast<float>(0.15 + 0.1 * w);
                std::array<float, 12> xyz{0, 0, 0, s, 0, 0, s, 0, s, 0, 0, s};
                return avatelier::circumference_mm(xyz, std::array<std::uint32_t, 4>{0, 1, 2, 3});
            },
            target);
        using enum avatelier::FitStatus;
        auto status = result.status == matched       ? "matched"
                      : result.status == unreachable ? "unreachable"
                                                     : "precision_limit";
        std::cout << "{\"status\":\"" << status << "\",\"weight\":" << result.weight
                  << ",\"measured_mm\":" << result.measured_mm << ",\"residual_mm\":" << result.residual_mm << "}\n";
        return result.status == matched ? 0 : 1;
    }
    catch (const std::invalid_argument &)
    {
        return 2;
    }
}
