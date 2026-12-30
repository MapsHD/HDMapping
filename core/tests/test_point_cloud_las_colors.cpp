#include <doctest.h>

#include <Core/e57_utils.h>
#include <Core/export_laz.h>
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
    //! Writes a LAS 1.2 file, one point per entry of rgb16 (16-bit LAS RGB). Point format 3 when with_rgb,
    //! else format 1 (rgb16 is then not stored).
    bool write_las(
        const std::filesystem::path& path, const std::vector<std::array<uint16_t, 3>>& rgb16, bool with_rgb, bool compress = false)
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
            header->point_data_format = with_rgb ? 3 : 1;
            header->point_data_record_length = with_rgb ? 34 : 28;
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

    REQUIRE(write_las(path, { { 1, 2, 3 } }, true, true));
    std::filesystem::resize_file(path, 227); // Keep the LAS 1.2 header but omit the LASzip variable-length record.
    CHECK_FALSE(pc.load_pc(path.string(), false));
    CHECK(std::filesystem::remove(path));
    CHECK(std::filesystem::remove(folder));
}

TEST_CASE("PointCloud::load_pc: LAS RGB loads as 8-bit and survives E57 export")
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

    REQUIRE(write_las(las_path, rgb16, true));

    PointCloud pc;
    REQUIRE(pc.load_pc(las_path.string(), false));
    CHECK_FALSE(pc.las_without_rgb);
    REQUIRE(pc.colors.size() == rgb8.size());
    for (size_t i = 0; i < rgb8.size(); ++i)
        for (int c = 0; c < 3; ++c)
            CHECK(static_cast<int>(pc.colors[i][c]) == rgb8[i][c]);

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

TEST_CASE("PointCloud::load_pc: LAS without RGB leaves colors empty")
{
    const std::filesystem::path las_path = std::filesystem::temp_directory_path() / "hdmapping_test_point_cloud_las_no_colors.las";
    REQUIRE(write_las(las_path, { { 0, 0, 0 }, { 0, 0, 0 } }, false));

    PointCloud pc;
    REQUIRE(pc.load_pc(las_path.string(), false));
    CHECK(pc.points_local.size() == 2);
    CHECK(pc.colors.empty());
    CHECK(pc.las_without_rgb);

    std::filesystem::remove(las_path);
}

TEST_CASE("PointCloud::load_pc rejects a truncated LAS point")
{
    const auto temp = std::filesystem::temp_directory_path();
    std::filesystem::path folder;
    unsigned index = 0;
    do
    {
        folder = temp / ("hdmapping_truncated_point_" + std::to_string(index++));
    } while (!std::filesystem::create_directory(folder));

    const auto path = folder / "truncated.las";
    REQUIRE(write_las(path, { { 1, 2, 3 }, { 4, 5, 6 } }, true));
    std::filesystem::resize_file(path, std::filesystem::file_size(path) - 1);

    PointCloud pc;
    CHECK_FALSE(pc.load_pc(path.string(), false));
    CHECK(std::filesystem::remove(path));
    CHECK(std::filesystem::remove(folder));
}

TEST_CASE("save_all_to_las: RGB is written only on request, grey for clouds without colours")
{
    Session session;
    auto& clouds = session.point_clouds_container.point_clouds;
    clouds.resize(2);
    for (auto& pc : clouds)
    {
        pc.points_local = { Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0) };
        pc.intensities = { 10, 20 };
        pc.timestamps = { 1.0, 2.0 };
    }
    clouds[0].colors = { { 0, 0, 0 }, { 1, 128, 255 } };
    clouds[1].colors = { { 0, 0, 0 }, { 0, 0, 0 } };
    CHECK(clouds[0].has_colors());
    CHECK_FALSE(clouds[1].has_colors());

    const std::filesystem::path path = std::filesystem::temp_directory_path() / "hdmapping_test_save_all_to_las_colors.laz";
    PointCloud pc;

    REQUIRE(save_all_to_las(session, path.string(), false, false));
    REQUIRE(pc.load_pc(path.string(), false));
    CHECK(pc.las_without_rgb);

    REQUIRE(save_all_to_las(session, path.string(), false, false, true));
    REQUIRE(pc.load_pc(path.string(), false));
    REQUIRE(pc.colors.size() == 4);
    CHECK(pc.colors[0] == std::array<uint8_t, 3>{ 0, 0, 0 });
    CHECK(pc.colors[1] == std::array<uint8_t, 3>{ 1, 128, 255 });
    CHECK(pc.colors[2] == std::array<uint8_t, 3>{ 89, 89, 89 }); // lowest intensity: 0.35 * 255
    CHECK(pc.colors[3] == std::array<uint8_t, 3>{ 255, 255, 255 }); // highest intensity

    std::filesystem::remove(path);
}
