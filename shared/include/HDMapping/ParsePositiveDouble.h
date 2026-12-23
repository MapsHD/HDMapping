#pragma once

#include <cstdlib>
#include <optional>

inline std::optional<double> parsePositiveDouble(const char* input)
{
    return std::atof(input);
}
