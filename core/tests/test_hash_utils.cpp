#include <doctest.h>

#include <Core/hash_utils.h>

#include <cstdint>
#include <set>

// The LIO trajectory depends on these keys: which points share a cell, and the key order (decimation keeps points in it).

TEST_CASE("3D grid key layout: 21 bits per axis, x in the highest bits")
{
    CHECK(get_index_3d(0, 0, 0) == 0ull);
    CHECK(get_index_3d(1, 2, 3) == 0x0000040000400003ull);
    CHECK(get_index_3d(-1, 0, 0) == 0x7FFFFC0000000000ull);
    CHECK(get_index_3d(0, -1, 0) == 0x000003FFFFE00000ull);
    CHECK(get_index_3d(0, 0, -1) == 0x00000000001FFFFFull);
}

TEST_CASE("2D grid key layout: 32 bits per axis, x in the highest bits")
{
    CHECK(get_index_2d(0, 0) == 0ull);
    CHECK(get_index_2d(1, 2) == 0x0000000100000002ull);
    CHECK(get_index_2d(-1, 0) == 0xFFFFFFFF00000000ull);
    CHECK(get_index_2d(0, -1) == 0x00000000FFFFFFFFull);
}

TEST_CASE("Grid cells have the same size on both sides of zero")
{
    // x / cell, expected cell; binary fractions, so the division is exact
    const struct
    {
        double position;
        int32_t cell;
    } samples[] = { { -2.0, -2 }, { -1.5, -2 }, { -1.0, -1 }, { -0.5, -1 }, { 0.0, 0 }, { 0.5, 0 }, { 1.0, 1 }, { 1.5, 1 } };

    // a different cell size per axis catches swapped axes
    const Eigen::Vector3d size(0.25, 0.5, 2.0);
    for (const auto& sample : samples)
    {
        const double position = sample.position;
        const int32_t cell = sample.cell;
        CAPTURE(position);
        CHECK(get_rgd_index_3d({ position * size.x(), 0.0, 0.0 }, size) == get_index_3d(cell, 0, 0));
        CHECK(get_rgd_index_3d({ 0.0, position * size.y(), 0.0 }, size) == get_index_3d(0, cell, 0));
        CHECK(get_rgd_index_3d({ 0.0, 0.0, position * size.z() }, size) == get_index_3d(0, 0, cell));

        CHECK(get_rgd_index_2d({ position * size.x(), 0.0, 7.0 }, size.head<2>()) == get_index_2d(cell, 0));
        CHECK(get_rgd_index_2d({ 0.0, position * size.y(), 7.0 }, size.head<2>()) == get_index_2d(0, cell));
    }
}

TEST_CASE("Grid keys do not collide up to the ends of the range")
{
    const int32_t cells_3d[] = { -(1 << 20), -65536, -32769, -1, 0, 1, 32768, 65536, (1 << 20) - 1 };
    std::set<uint64_t> keys_3d;
    for (const int32_t x : cells_3d)
        for (const int32_t y : cells_3d)
            for (const int32_t z : cells_3d)
                keys_3d.insert(get_index_3d(x, y, z));
    CHECK(keys_3d.size() == 9 * 9 * 9);

    const int32_t cells_2d[] = { INT32_MIN, -(1 << 20), -65536, -1, 0, 1, 65536, 1 << 20, INT32_MAX };
    std::set<uint64_t> keys_2d;
    for (const int32_t x : cells_2d)
        for (const int32_t y : cells_2d)
            keys_2d.insert(get_index_2d(x, y));
    CHECK(keys_2d.size() == 9 * 9);
}
