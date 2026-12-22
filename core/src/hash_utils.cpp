#include <pch/pch.h>

#include <Core/hash_utils.h>

static constexpr auto kBitsPerComponentGrid2D = 32; // 2 components (x, y) - sum to 32 bits, all bits used in hash
static constexpr auto kBitsPerComponentGrid3D = 21; // 3 components (x, y, z) - sum to 63 bits, 1 bit unused in hash

uint64_t get_index_2d(const int32_t x, const int32_t y)
{
    static constexpr auto shift_x = kBitsPerComponentGrid2D * 1;
    static constexpr auto shift_y = kBitsPerComponentGrid2D * 0;

    static constexpr auto mask_x = ((1ull << kBitsPerComponentGrid2D) - 1) << shift_x;
    static constexpr auto mask_y = ((1ull << kBitsPerComponentGrid2D) - 1) << shift_y;

    const auto x_part = ((static_cast<uint64_t>(x) << shift_x) & (mask_x));
    const auto y_part = ((static_cast<uint64_t>(y) << shift_y) & (mask_y));

    return x_part | y_part;
}

uint64_t get_rgd_index_2d(const Eigen::Vector3d& p, const Eigen::Vector2d& b)
{
    const double floor_p_div_b_x = std::floor(p.x() / b.x());
    const double floor_p_div_b_y = std::floor(p.y() / b.y());

    const int32_t x = static_cast<int32_t>(floor_p_div_b_x);
    const int32_t y = static_cast<int32_t>(floor_p_div_b_y);

    return get_index_2d(x, y);
}

uint64_t get_index_3d(const int32_t x, const int32_t y, const int32_t z)
{
    static constexpr auto shift_x = kBitsPerComponentGrid3D * 2;
    static constexpr auto shift_y = kBitsPerComponentGrid3D * 1;
    static constexpr auto shift_z = kBitsPerComponentGrid3D * 0;

    static constexpr auto mask_x = ((1ull << kBitsPerComponentGrid3D) - 1) << shift_x;
    static constexpr auto mask_y = ((1ull << kBitsPerComponentGrid3D) - 1) << shift_y;
    static constexpr auto mask_z = ((1ull << kBitsPerComponentGrid3D) - 1) << shift_z;

    const auto x_part = ((static_cast<uint64_t>(x) << shift_x) & (mask_x));
    const auto y_part = ((static_cast<uint64_t>(y) << shift_y) & (mask_y));
    const auto z_part = ((static_cast<uint64_t>(z) << shift_z) & (mask_z));

    return x_part | y_part | z_part;
}

uint64_t get_rgd_index_3d(const Eigen::Vector3d& p, const Eigen::Vector3d& b)
{
    const double floor_p_div_b_x = std::floor(p.x() / b.x());
    const double floor_p_div_b_y = std::floor(p.y() / b.y());
    const double floor_p_div_b_z = std::floor(p.z() / b.z());

    const int32_t x = static_cast<int32_t>(floor_p_div_b_x);
    const int32_t y = static_cast<int32_t>(floor_p_div_b_y);
    const int32_t z = static_cast<int32_t>(floor_p_div_b_z);

    return get_index_3d(x, y, z);
}

int32_t get_index_in_set(const std::set<int32_t>& set, const int32_t query)
{
    auto it = set.find(query);

    if (it == set.end())
    {
        return -1;
    }

    return std::distance(set.begin(), it);
}
