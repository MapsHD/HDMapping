#include <doctest.h>

#include "../trajectory_metadata.h"

#include <limits>
#include <map>
#include <sstream>
#include <string>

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
