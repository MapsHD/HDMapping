#pragma once

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <optional>

//! Parse a complete command-line argument as a finite, strictly positive double.
inline std::optional<double> parsePositiveDouble(const char* input)
{
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(input, &end);
    if (end == input || *end != '\0' || errno == ERANGE || !std::isfinite(value) || value <= 0.0)
        return std::nullopt;
    return value;
}
