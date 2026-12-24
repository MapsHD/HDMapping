#include <doctest.h>

#include "laz_csv_source.h"
#include <Core/export_laz.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <stdexcept>

TEST_CASE("LazCsvSource rejects a truncated LAZ instead of returning the points read so far")
{
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto folder = std::filesystem::temp_directory_path() / ("hdmapping_laz_" + std::to_string(stamp));
    REQUIRE(std::filesystem::create_directory(folder));
    const auto path = folder / "lidar0000.laz";
    std::ofstream(folder / "imu0000.csv") << "1000000000 0 0 0 0 0 1 0\n";
    std::ofstream(folder / "lidar0000.sn") << "0 MID360\n";

    constexpr size_t count = 1000;
    std::vector<double> timestamps(count);
    std::iota(timestamps.begin(), timestamps.end(), 1.0);
    REQUIRE(exportLaz(path.string(), std::vector<Eigen::Vector3d>(count, { 1, 2, 3 }), std::vector<unsigned short>(count), timestamps));

    std::string error;
    const auto source = LazCsvSource::open({ folder }, error);
    REQUIRE(source);
    const PointFilter filter{ true, 0.3, 70.0 };
    REQUIRE(source->loadPoints(0, filter).size() == count);

    std::filesystem::resize_file(path, std::filesystem::file_size(path) / 2);
    CHECK_THROWS_WITH_AS(source->loadPoints(0, filter), doctest::Contains("lidar0000.laz"), std::runtime_error);
    std::filesystem::remove_all(folder);
}
