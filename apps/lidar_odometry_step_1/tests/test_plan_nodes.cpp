#include <doctest.h>

#include "../lidar_odometry_utils.h"

namespace
{
    // Pose times 0, 0.1, 0.2, ... for `count` poses
    std::vector<double> poseTimes(size_t count)
    {
        std::vector<double> times;
        for (size_t i = 0; i < count; i++)
            times.push_back(0.1 * static_cast<double>(i));
        return times;
    }
} // namespace

TEST_CASE("plan_nodes: no rest gives chunks and drops the remainder")
{
    const auto nodes = plan_nodes(poseTimes(105), 10, {}, 1.0, true);
    REQUIRE(nodes.size() == 10);
    for (size_t i = 0; i < nodes.size(); i++)
    {
        CHECK(nodes[i].begin == i * 10);
        CHECK(nodes[i].end == (i + 1) * 10);
        CHECK(nodes[i].segment == -1);
    }
}

TEST_CASE("plan_nodes: chunks entirely inside a stretch at rest become one node")
{
    // chunk c covers poses [10c, 10c + 10), times [c, c + 0.9]; rest from 2.5 s to 6.85 s holds chunks 3, 4 and 5
    const auto nodes = plan_nodes(poseTimes(100), 10, { { 2.5, 6.85 } }, 1.0, true);
    REQUIRE(nodes.size() == 8);
    CHECK(nodes[2].end == 30);
    CHECK(nodes[3].begin == 30);
    CHECK(nodes[3].end == 60);
    CHECK(nodes[3].segment == 0);
    CHECK(nodes[4].begin == 60);
    CHECK(nodes[4].segment == -1);
}

TEST_CASE("plan_nodes: short stretches stay ordinary chunks")
{
    SUBCASE("shorter than the minimum duration")
    {
        const auto nodes = plan_nodes(poseTimes(100), 10, { { 2.5, 6.85 } }, 5.0, true);
        CHECK(nodes.size() == 10);
    }
    SUBCASE("only one whole chunk inside")
    {
        const auto nodes = plan_nodes(poseTimes(100), 10, { { 2.5, 3.95 } }, 1.0, true);
        CHECK(nodes.size() == 10);
    }
}

TEST_CASE("plan_nodes: a stretch at rest before the first pose counts from the first pose")
{
    auto times = poseTimes(100);
    for (double& t : times)
        t += 100.0;
    // 90 s at rest before the trajectory starts, 1.95 s after it: too short once cut to the trajectory
    CHECK(plan_nodes(times, 10, { { 10.0, 101.95 } }, 3.0, true).size() == 10);

    const auto nodes = plan_nodes(times, 10, { { 10.0, 104.95 } }, 3.0, true);
    REQUIRE(nodes.size() == 6);
    CHECK(nodes[0].begin == 0);
    CHECK(nodes[0].end == 50);
    CHECK(nodes[0].segment == 0);
}

TEST_CASE("plan_nodes: two stretches at rest")
{
    const auto nodes = plan_nodes(poseTimes(100), 10, { { 0.0, 1.95 }, { 2.0, 9.95 } }, 1.0, true);
    REQUIRE(nodes.size() == 2);
    CHECK(nodes[0].end == 20);
    CHECK(nodes[0].segment == 0);
    CHECK(nodes[1].begin == 20);
    CHECK(nodes[1].end == 100);
    CHECK(nodes[1].segment == 1);
}

TEST_CASE("plan_nodes: without merging the chunks of a stretch at rest stay chunks, marked with it")
{
    const auto nodes = plan_nodes(poseTimes(100), 10, { { 2.5, 6.85 } }, 1.0, false);
    REQUIRE(nodes.size() == 10);
    for (size_t i = 0; i < nodes.size(); i++)
    {
        CHECK(nodes[i].begin == i * 10);
        CHECK(nodes[i].end == (i + 1) * 10);
        CHECK(nodes[i].segment == (i >= 3 && i <= 5 ? 0 : -1));
    }
}

TEST_CASE("node_points_end_time: a node takes points up to the first pose of the next node")
{
    std::vector<double> times = poseTimes(25); // nodes [0, 10) and [10, 20), a remainder of 5 poses
    const auto nodes = plan_nodes(times, 10, {}, 1.0, true);
    REQUIRE(nodes.size() == 2);
    CHECK(node_points_end_time(times, nodes[0], 0.15) == times[10]);
    CHECK(node_points_end_time(times, nodes[1], 0.15) == times[20]);
}

TEST_CASE("node_points_end_time: no pose after the node or a gap in the IMU data ends the window at the last pose")
{
    std::vector<double> times = poseTimes(20);
    const auto nodes = plan_nodes(times, 10, {}, 1.0, true);
    REQUIRE(nodes.size() == 2);
    CHECK(node_points_end_time(times, nodes[1], 0.15) == times[19]);
    for (size_t i = 10; i < times.size(); i++)
        times[i] += 1.0;
    CHECK(node_points_end_time(times, nodes[0], 0.15) == times[9]);
}

TEST_CASE("parse_stationary_mode")
{
    CHECK(parse_stationary_mode("off") == StationaryMode::Off);
    CHECK(parse_stationary_mode("merge") == StationaryMode::Merge);
    CHECK(parse_stationary_mode("skip_map_update") == StationaryMode::SkipMapUpdate);
    CHECK(parse_stationary_mode("Merge") == StationaryMode::Off);
    CHECK(parse_stationary_mode("") == StationaryMode::Off);
}
