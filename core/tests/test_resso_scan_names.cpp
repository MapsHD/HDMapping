#include <doctest.h>

#include <Core/point_clouds.h>

#include <chrono>
#include <filesystem>
#include <fstream>

TEST_CASE("RESSO matches poses by the full scan name, including spaces")
{
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = fs::temp_directory_path() / ("hdmapping resso " + std::to_string(stamp));
    REQUIRE(fs::create_directory(dir));
    const auto file = dir / "poses.reg";
    std::ofstream(file, std::ios::binary) << "2\r\nscan_0.laz\r\n1 0 0 5\r\n0 1 0 0\r\n0 0 1 0\r\n0 0 0 1\r\n"
                                          << "scan 1.laz\r\n1 0 0 12.5\r\n0 1 0 0\r\n0 0 1 0\r\n0 0 0 1\r\n";

    PointClouds imported;
    // Cache mode reads the pose file without opening the scans.
    REQUIRE(imported.load(dir.string(), file.string(), false, 0.1, 0.1, 0.1, true));
    REQUIRE(imported.point_clouds.size() == 2);
    CHECK(imported.point_clouds[1].file_name == "scan 1.laz");

    PointClouds scans;
    scans.point_clouds.resize(2);
    auto& spaced = scans.point_clouds[0];
    spaced.file_name = (dir / "scan 1.laz").string();
    spaced.m_initial_pose.setIdentity();
    scans.point_clouds[1].file_name = (dir / "scan_0.laz").string();
    REQUIRE(scans.update_initial_poses_from_RESSO(dir.string(), file.string()));
    CHECK(spaced.m_initial_pose.translation().x() == 12.5);
    REQUIRE(scans.update_poses_from_RESSO(dir.string(), file.string()));
    CHECK(spaced.m_pose.translation().x() == 12.5);
    CHECK(scans.point_clouds[1].m_pose.translation().x() == 5);
    REQUIRE(scans.update_poses_from_RESSO_inverse(dir.string(), file.string()));
    CHECK(spaced.m_pose.translation().x() == -12.5);

    CHECK(fs::remove(file));
    CHECK(fs::remove(dir));
}

TEST_CASE("Saving and reloading poses preserves large translations")
{
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path();
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto file = dir / ("poses-" + std::to_string(stamp) + ".reg");
    PointClouds clouds;
    auto& scan = clouds.point_clouds.emplace_back();
    scan.file_name = (dir / "scan.laz").string();
    scan.m_pose.setIdentity();
    scan.m_pose.translation().x() = 456789.123;
    REQUIRE(clouds.save_poses(file.string(), false));
    scan.m_pose.setIdentity();
    REQUIRE(clouds.update_poses_from_RESSO(dir.string(), file.string()));
    CHECK(scan.m_pose.translation().x() - 456789.123 == 0.0);
    CHECK(fs::remove(file));
}
