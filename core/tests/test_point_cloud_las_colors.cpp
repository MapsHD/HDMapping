#include <doctest.h>

#include <Core/e57_utils.h>
#include <Core/point_cloud.h>

#include <laszip/laszip_api.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
    //! Writes LAS 1.2 point format 3, one point per entry of rgb16 (16-bit LAS RGB).
    bool write_rgb_las(const std::filesystem::path& path, const std::vector<std::array<uint16_t, 3>>& rgb16, bool compress = false)
    {
        laszip_POINTER writer = nullptr;
        if (laszip_create(&writer))
            return false;

        laszip_header* header = nullptr;
        laszip_point* point = nullptr;
        bool ok = laszip_get_header_pointer(writer, &header) == 0;
        if (ok)
        {
            header->version_major = 1;
            header->version_minor = 2;
            header->point_data_format = 3;
            header->point_data_record_length = 34;
            header->x_scale_factor = 0.001;
            header->y_scale_factor = 0.001;
            header->z_scale_factor = 0.001;
            ok = laszip_open_writer(writer, path.string().c_str(), compress) == 0 && laszip_get_point_pointer(writer, &point) == 0;
        }

        for (size_t i = 0; ok && i < rgb16.size(); ++i)
        {
            laszip_F64 xyz[3] = { static_cast<double>(i), 0.0, 0.0 };
            for (int c = 0; c < 3; ++c)
                point->rgb[c] = rgb16[i][c];
            ok = laszip_set_coordinates(writer, xyz) == 0 && laszip_write_point(writer) == 0 && laszip_update_inventory(writer) == 0;
        }

        if (point)
            ok = laszip_close_writer(writer) == 0 && ok;
        laszip_destroy(writer);
        return ok;
    }
} // namespace

TEST_CASE("PointCloud::load_pc rejects a missing scan and an incomplete LAZ header")
{
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto folder = std::filesystem::temp_directory_path() / ("hdmapping_open_scan_" + std::to_string(stamp));
    REQUIRE(std::filesystem::create_directory(folder));
    const auto path = folder / "scan.laz";

    PointCloud pc;
    CHECK_FALSE(pc.load_pc(path.string(), false));

    REQUIRE(write_rgb_las(path, { { 1, 2, 3 } }, true));
    std::filesystem::resize_file(path, 227); // Keep the LAS 1.2 header but omit the LASzip variable-length record.
    CHECK_FALSE(pc.load_pc(path.string(), false));
    CHECK(std::filesystem::remove(path));
    CHECK(std::filesystem::remove(folder));
}

TEST_CASE("PointCloud::load_pc: LAS RGB loads as 0..1 and survives E57 export")
{
    // 8-bit value v stored as v << 8 (HDMapping's LazWriter) and as v * 257 (full 16-bit scale).
    const std::vector<std::array<uint16_t, 3>> rgb16 = {
        { 0, 0, 0 },
        { 1 << 8, 128 << 8, 255 << 8 },
        { 1 * 257, 128 * 257, 65535 },
    };
    const std::vector<std::array<int, 3>> rgb8 = {
        { 0, 0, 0 },
        { 1, 128, 255 },
        { 1, 128, 255 },
    };

    const std::filesystem::path folder = std::filesystem::temp_directory_path();
    const std::filesystem::path las_path = folder / "hdmapping_test_point_cloud_las_colors.las";
    const std::filesystem::path e57_path = folder / "hdmapping_test_point_cloud_las_colors.e57";

    REQUIRE(write_rgb_las(las_path, rgb16));

    PointCloud pc;
    REQUIRE(pc.load_pc(las_path.string(), false));
    REQUIRE(pc.colors.size() == rgb8.size());
    for (size_t i = 0; i < rgb8.size(); ++i)
        for (int c = 0; c < 3; ++c)
            CHECK(pc.colors[i][c] == doctest::Approx(rgb8[i][c] / 255.0));

    mandeye::e57io::E57WriteScan scan;
    scan.name = "scan";
    scan.points = &pc.points_local;
    scan.colors = &pc.colors;
    std::string error;
    REQUIRE(mandeye::e57io::save_e57(e57_path.string(), { scan }, error));

    std::vector<mandeye::e57io::E57Scan> loaded;
    REQUIRE(mandeye::e57io::load_e57(e57_path.string(), loaded, error));
    REQUIRE(loaded.size() == 1);
    REQUIRE(loaded[0].colors.size() == rgb8.size());
    for (size_t i = 0; i < rgb8.size(); ++i)
        for (int c = 0; c < 3; ++c)
            CHECK(loaded[0].colors[i][c] * 255.0 == doctest::Approx(rgb8[i][c]));

    std::filesystem::remove(las_path);
    std::filesystem::remove(e57_path);
}
