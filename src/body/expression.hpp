#pragma once
#include "avatelier/garment/garment.hpp"
#include <cmath>
#include <sstream>
namespace avatelier::detail
{
// Numeric arguments are whitespace-delimited. A let expression may span the whole line.
struct Expression
{
    std::string_view s;
    const std::map<std::string, double> &vars;
    int line, step;
    size_t pos = 0;
    void check(bool ok, const char *message) const
    {
        if (!ok)
            throw PatternError(line, message);
    }
    char peek()
    {
        while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r'))
            ++pos;
        return pos < s.size() ? s[pos] : '\0';
    }
    bool take(char c)
    {
        if (peek() != c)
            return false;
        ++pos;
        return true;
    }
    double primary(int depth)
    {
        check(depth < 32, "expression nesting limit");
        if (take('-'))
            return -primary(depth + 1);
        if (take('('))
        {
            auto v = sum(depth + 1);
            check(take(')'), "missing closing parenthesis");
            return v;
        }
        char c = peek();
        size_t first = pos;
        auto digit = [](char x) { return x >= '0' && x <= '9'; };
        if (digit(c) || c == '.')
        {
            while (pos < s.size() && digit(s[pos]))
                ++pos;
            if (pos < s.size() && s[pos] == '.')
            {
                ++pos;
                while (pos < s.size() && digit(s[pos]))
                    ++pos;
            }
            std::istringstream token{std::string(s.substr(first, pos - first))};
            double n;
            check(bool(token >> n) && token.eof(), "invalid number");
            return n;
        }
        while (pos < s.size())
        {
            char x = s[pos];
            if (!digit(x) && !(x >= 'a' && x <= 'z') && !(x >= 'A' && x <= 'Z') && x != '_' && x != '.')
                break;
            ++pos;
        }
        check(pos > first, "expected value");
        std::string key(s.substr(first, pos - first));
        if (!take('('))
        {
            auto it = vars.find(key);
            check(it != vars.end(), "unknown measurement or variable");
            return it->second;
        }
        double a = sum(depth + 1);
        if (key == "min" || key == "max")
        {
            check(take(','), "expected comma");
            double b = sum(depth + 1);
            a = key == "min" ? std::min(a, b) : std::max(a, b);
        }
        else if (key == "round")
            a = std::round(a);
        else if (key == "snap" || key == "up")
        {
            check(step > 0, "grid requires step");
            a = step * (key == "snap" ? std::round(a / step) : std::ceil(a / step));
        }
        else
            throw PatternError(line, "unknown function");
        check(take(')'), "expected closing parenthesis");
        return a;
    }
    double product(int depth)
    {
        double a = primary(depth);
        while (true)
        {
            if (take('*'))
                a *= primary(depth);
            else if (take('/'))
            {
                double b = primary(depth);
                check(b != 0, "division by zero");
                a /= b;
            }
            else
                return a;
            check(std::isfinite(a), "numeric overflow");
        }
    }
    double sum(int depth)
    {
        double a = product(depth);
        while (true)
        {
            if (take('+'))
                a += product(depth);
            else if (take('-'))
                a -= product(depth);
            else
                return a;
            check(std::isfinite(a), "numeric overflow");
        }
    }
    double eval()
    {
        check(s.size() <= 1024, "expression too long");
        double n = sum(0);
        peek();
        check(pos == s.size() && std::abs(n) <= 100000, "invalid expression or value out of range");
        return n;
    }
};
} // namespace avatelier::detail
