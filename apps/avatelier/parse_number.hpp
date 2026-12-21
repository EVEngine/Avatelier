#pragma once
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <string_view>

// Both tools retain the initial C locale. Restrict strtod to decimal input.
inline bool parse_number(const char *text, double &value)
{
    std::string_view input(text);
    if (input.empty() || input.front() == '+' || input.find_first_not_of("0123456789+-.eE") != input.npos)
        return false;
    char *end = nullptr;
    errno = 0;
    double number = std::strtod(text, &end);
    if (errno == ERANGE || *end || !std::isfinite(number))
        return false;
    value = number;
    return true;
}
