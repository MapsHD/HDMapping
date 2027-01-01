#include <doctest.h>

#include <Core/copy_name.h>
#include <Core/session.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

TEST_CASE("Session keeps ground control points and control points when saved and loaded")
{
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto file = fs::temp_directory_path() / ("hdmapping-session-" + std::to_string(stamp) + ".mjs");

    GroundControlPoint gcp{};
    std::strcpy(gcp.name, "gcp 1");
    gcp.x = 1.5;
    gcp.y = -2.5;
    gcp.z = 3.5;
    gcp.sigma_x = 0.01;
    gcp.sigma_y = 0.02;
    gcp.sigma_z = 0.03;
    gcp.lidar_height_above_ground = 0.15;
    gcp.index_to_node_inner = 4;
    gcp.index_to_node_outer = 7;

    ControlPoint cp{};
    std::strcpy(cp.name, "cp 1");
    cp.x_source_local = 10.5;
    cp.y_source_local = 11.5;
    cp.z_source_local = 12.5;
    cp.x_target_global = 456789.123;
    cp.y_target_global = 5432100.456;
    cp.z_target_global = 101.5;
    cp.sigma_x = 0.04;
    cp.sigma_y = 0.05;
    cp.sigma_z = 0.06;
    cp.index_to_pose = -1;
    cp.is_z_0 = true;

    Session saved;
    saved.ground_control_points.gpcs.push_back(gcp);
    saved.control_points.cps.push_back(cp);
    REQUIRE(saved.save(file.string(), "", "", false));

    Session loaded;
    const bool load_ok = loaded.load(file.string(), false, 0.1, 0.1, 0.1, false);
    CHECK(fs::remove(file));
    REQUIRE(load_ok);

    REQUIRE(loaded.ground_control_points.gpcs.size() == 1);
    const auto& loaded_gcp = loaded.ground_control_points.gpcs.front();
    CHECK(std::string(loaded_gcp.name) == gcp.name);
    CHECK(loaded_gcp.x == gcp.x);
    CHECK(loaded_gcp.y == gcp.y);
    CHECK(loaded_gcp.z == gcp.z);
    CHECK(loaded_gcp.sigma_x == gcp.sigma_x);
    CHECK(loaded_gcp.sigma_y == gcp.sigma_y);
    CHECK(loaded_gcp.sigma_z == gcp.sigma_z);
    CHECK(loaded_gcp.lidar_height_above_ground == gcp.lidar_height_above_ground);
    CHECK(loaded_gcp.index_to_node_inner == gcp.index_to_node_inner);
    CHECK(loaded_gcp.index_to_node_outer == gcp.index_to_node_outer);

    REQUIRE(loaded.control_points.cps.size() == 1);
    const auto& loaded_cp = loaded.control_points.cps.front();
    CHECK(std::string(loaded_cp.name) == cp.name);
    CHECK(loaded_cp.x_source_local == cp.x_source_local);
    CHECK(loaded_cp.y_source_local == cp.y_source_local);
    CHECK(loaded_cp.z_source_local == cp.z_source_local);
    CHECK(loaded_cp.x_target_global == cp.x_target_global);
    CHECK(loaded_cp.y_target_global == cp.y_target_global);
    CHECK(loaded_cp.z_target_global == cp.z_target_global);
    CHECK(loaded_cp.sigma_x == cp.sigma_x);
    CHECK(loaded_cp.sigma_y == cp.sigma_y);
    CHECK(loaded_cp.sigma_z == cp.sigma_z);
    CHECK(loaded_cp.index_to_pose == cp.index_to_pose);
    CHECK(loaded_cp.is_z_0 == cp.is_z_0);
}

TEST_CASE("Session::load replaces the session loaded before")
{
    namespace fs = std::filesystem;
    const auto stamp = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto file_with_points = fs::temp_directory_path() / ("hdmapping-session-a-" + stamp + ".mjs");
    const auto file_empty = fs::temp_directory_path() / ("hdmapping-session-b-" + stamp + ".mjs");

    Session with_points;
    with_points.ground_control_points.gpcs.push_back(GroundControlPoint{});
    with_points.control_points.cps.push_back(ControlPoint{});
    REQUIRE(with_points.save(file_with_points.string(), "", "", false));
    REQUIRE(Session{}.save(file_empty.string(), "", "", false));

    Session session;
    const auto load = [&](const fs::path& file)
    {
        return session.load(file.string(), false, 0.1, 0.1, 0.1, false);
    };

    // Opened twice: the control points are not doubled
    REQUIRE(load(file_with_points));
    REQUIRE(load(file_with_points));
    CHECK(session.ground_control_points.gpcs.size() == 1);
    CHECK(session.control_points.cps.size() == 1);

    // Another session does not get them
    REQUIRE(load(file_empty));
    CHECK(session.ground_control_points.gpcs.empty());
    CHECK(session.control_points.cps.empty());

    CHECK(fs::remove(file_with_points));
    CHECK(fs::remove(file_empty));
}

TEST_CASE("copy_name shortens a long name between UTF-8 characters")
{
    char name[8];
    copy_name(name, "1234567");
    CHECK(std::string(name) == "1234567");
    copy_name(name, "12345678");
    CHECK(std::string(name) == "1234567");
    copy_name(name, "12345\xC5\x82"); // fits exactly
    CHECK(std::string(name) == "12345\xC5\x82");
    copy_name(name, "123456\xC5\x82"); // the 2-byte character doesn't fit
    CHECK(std::string(name) == "123456");
}

TEST_CASE("Session with control point names longer than the name buffer loads and saves")
{
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto file = fs::temp_directory_path() / ("hdmapping-session-names-" + std::to_string(stamp) + ".mjs");

    // The last character that would fit is cut in half by the 63-byte limit.
    const std::string expected(62, 'a');
    const std::string long_name = expected + "\xC5\x82" + std::string(200, 'b');
    {
        std::ofstream out(file);
        out << R"({"Session Settings": {}, "laz_file_names": [], "ground_control_points": [{"name": ")" << long_name
            << R"(", "index_to_node_inner": -1, "index_to_node_outer": -1}], "control_points": [{"name": ")" << long_name
            << R"(", "index_to_pose": -1}]})";
    }

    Session session;
    const bool load_ok = session.load(file.string(), false, 0.1, 0.1, 0.1, false);
    bool save_ok = false;
    if (load_ok)
        CHECK_NOTHROW(save_ok = session.save(file.string(), "", "", false));
    CHECK(fs::remove(file));

    REQUIRE(load_ok);
    CHECK(save_ok);
    REQUIRE(session.ground_control_points.gpcs.size() == 1);
    CHECK(std::string(session.ground_control_points.gpcs.front().name) == expected);
    REQUIRE(session.control_points.cps.size() == 1);
    CHECK(std::string(session.control_points.cps.front().name) == expected);
}

TEST_CASE("add_unlinked shortens a long name between UTF-8 characters")
{
    const std::string expected(62, 'a');
    const std::vector<std::string> names{ expected + "\xC5\x82" };
    const std::vector<Eigen::Vector3d> positions{ Eigen::Vector3d(1.0, 2.0, 3.0) };

    GroundControlPoints gcps;
    REQUIRE(gcps.add_unlinked(names, positions, 0.1) == 1);
    CHECK(std::string(gcps.gpcs.front().name) == expected);

    ControlPoints cps;
    REQUIRE(cps.add_unlinked(names, positions, 0.1) == 1);
    CHECK(std::string(cps.cps.front().name) == expected);
}
