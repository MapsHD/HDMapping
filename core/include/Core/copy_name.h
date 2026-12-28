#pragma once

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <string>

//! Copies the UTF-8 string `name` into the fixed-size buffer `destination`, always null-terminated. A name that doesn't
//! fit is shortened between characters: half a character is invalid UTF-8 and makes saving it to JSON throw.
template<std::size_t N>
void copy_name(char (&destination)[N], const std::string& name)
{
    std::size_t length = std::min(name.size(), N - 1);
    if (length < name.size())
    {
        while (length > 0 && (static_cast<unsigned char>(name[length]) & 0xC0) == 0x80)
            length--;
    }
    std::memcpy(destination, name.data(), length);
    destination[length] = '\0';
}
