#include <doctest.h>

#include <Core/point_clouds.h>
#include <Core/trajectory_metadata.h>

#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

//! The columns of one row by name; every column must have a value.
static std::map<std::string, double> parse_row(const LidarHessian* node)
{
    std::istringstream header(trajectory_metadata_header());
    std::istringstream row("1000 4 " + trajectory_metadata_values(node));
    std::map<std::string, double> result;
    std::string name;
    while (header >> name)
        REQUIRE(static_cast<bool>(row >> result[name]));
    CHECK(result.size() == 40);
    CHECK_FALSE(static_cast<bool>(row >> name));
    return result;
}

TEST_CASE("trajectory metadata: values are in the columns the header names")
{
    LidarHessian node;
    node.hessian.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
    node.hessian(1, 5) = node.hessian(5, 1) = 0.25;
    node.add_normal(Eigen::Vector3d::UnitY());
    node.add_normal(Eigen::Vector3d::UnitY());

    auto row = parse_row(&node);
    CHECK(row["timestamp_nanoseconds"] == 1000.0);
    CHECK(row["node"] == 4.0);
    CHECK(row["optimized"] == 1.0);
    CHECK(row["num_normals"] == 2.0);
    CHECK(row["hessian_x_x"] == 1.0);
    CHECK(row["hessian_y_rz"] == 0.25);
    CHECK(row["hessian_rz_rz"] == 6.0);
    CHECK(row["normals_y_y"] == 2.0);
    CHECK(row["eigenvalue_translation_z"] == doctest::Approx(3.0));
    CHECK(row["eigenvalue_rotation_x"] == doctest::Approx(4.0));
    CHECK(row["eigenvalue_normals_y"] == doctest::Approx(2.0));
}

TEST_CASE("trajectory metadata: zeros for a node without usable constraints")
{
    LidarHessian broken;
    broken.hessian(0, 0) = std::numeric_limits<double>::quiet_NaN();
    broken.num_normals = 7;
    for (const LidarHessian* node : { static_cast<const LidarHessian*>(nullptr), static_cast<const LidarHessian*>(&broken) })
    {
        auto row = parse_row(node);
        CHECK(row["optimized"] == 0.0);
        CHECK(row["num_normals"] == 0.0);
        CHECK(row["hessian_x_x"] == 0.0);
    }
}

//! A folder of its own, removed at the end.
struct MetadataFolder
{
    std::filesystem::path path = std::filesystem::temp_directory_path() / "hdmapping_trajectory_metadata_test";
    MetadataFolder()
    {
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~MetadataFolder()
    {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

static LidarHessian example_node()
{
    LidarHessian node;
    node.hessian.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
    node.hessian(1, 5) = node.hessian(5, 1) = 0.25;
    node.add_normal(Eigen::Vector3d::UnitY());
    return node;
}

TEST_CASE("load_trajectory_metadata: reads what step 1 writes")
{
    const MetadataFolder folder;
    const auto file = folder.path / trajectory_metadata_file_name("0");
    const LidarHessian node = example_node();
    std::ofstream(file) << trajectory_metadata_header() << "\n100 7 " << trajectory_metadata_values(&node) << "\n200 7 "
                        << trajectory_metadata_values(&node) << "\n300 8 " << trajectory_metadata_values(nullptr) << "\n";

    TrajectoryMetadata metadata;
    std::string error;
    REQUIRE(load_trajectory_metadata(file, { 100.0, 200.0, 300.0 }, metadata, error));
    REQUIRE(metadata.nodes.size() == 2);
    CHECK(metadata.node_of_pose == std::vector<size_t>{ 0, 0, 1 });
    CHECK(metadata.nodes[0].node == 7);
    CHECK_FALSE(metadata.nodes[0].at_rest);
    CHECK(metadata.nodes[0].num_normals == 1);
    CHECK((metadata.nodes[0].hessian - node.hessian).norm() < 1e-9);
    CHECK((metadata.nodes[0].normals - node.normals).norm() < 1e-9);
    CHECK(metadata.nodes[1].at_rest);

    // another trajectory: rejected, and what was loaded stays
    CHECK_FALSE(load_trajectory_metadata(file, { 100.0, 250.0, 300.0 }, metadata, error));
    CHECK_FALSE(load_trajectory_metadata(file, { 100.0, 200.0 }, metadata, error));
    CHECK_FALSE(load_trajectory_metadata(file, { 100.0, 200.0, 300.0, 400.0 }, metadata, error));
    CHECK_FALSE(error.empty());
    CHECK(metadata.node_of_pose.size() == 3);

    std::ofstream(file) << trajectory_metadata_header() << "\n100 7 1 5 broken\n";
    CHECK_FALSE(load_trajectory_metadata(file, { 100.0 }, metadata, error));
}

TEST_CASE("load_whu_tls: trajectory metadata is optional and a bad file does not fail the session")
{
    const MetadataFolder folder;
    const auto file = folder.path / trajectory_metadata_file_name("0");
    std::ofstream(folder.path / "trajectory_lio_0.csv") << "header\n100 1 0 0 0 0 1 0 0 0 0 1 0 100 0 0 0 \n";
    const LidarHessian node = example_node();

    // load_cache_mode: the trajectories are read, the point clouds are not
    const auto load = [&](PointClouds& scans)
    {
        std::vector<std::string> files = { (folder.path / "scan_lio_0.laz").string() };
        REQUIRE(scans.load_whu_tls(files, false, 0.0, 0.0, 0.0, false, true));
        REQUIRE(scans.point_clouds.size() == 1);
        CHECK(scans.point_clouds[0].local_trajectory.size() == 1);
    };

    PointClouds without;
    load(without);
    CHECK(without.point_clouds[0].trajectory_metadata.empty());

    std::ofstream(file) << trajectory_metadata_header() << "\n100 0 " << trajectory_metadata_values(&node) << "\n";
    PointClouds with;
    load(with);
    CHECK(with.point_clouds[0].trajectory_metadata.nodes.size() == 1);

    std::ofstream(file) << "damaged\n";
    PointClouds damaged;
    load(damaged);
    CHECK(damaged.point_clouds[0].trajectory_metadata.empty());
}
