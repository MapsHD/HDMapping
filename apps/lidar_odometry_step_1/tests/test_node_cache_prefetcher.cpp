#include <doctest.h>

#include "../node_cache_prefetcher.h"

#include <atomic>
#include <chrono>
#include <filesystem>
#include <stdexcept>

namespace fs = std::filesystem;

static Point3Di makePoint(int index)
{
    Point3Di p{};
    p.point = Eigen::Vector3d(index, 2.0 * index, -0.5 * index);
    p.timestamp = 1000.0 + index * 1e-3;
    p.intensity = static_cast<float>(index);
    p.index_pose = index / 10;
    p.lidarid = static_cast<uint8_t>(index % 2);
    p.index_point = index;
    return p;
}

static bool samePoint(const Point3Di& a, const Point3Di& b)
{
    return a.point == b.point && a.timestamp == b.timestamp && a.intensity == b.intensity && a.index_pose == b.index_pose &&
        a.lidarid == b.lidarid && a.index_point == b.index_point;
}

static WorkerData makeWorker(const std::string& name)
{
    WorkerData worker;
    worker.original_points_cache_file_name = fs::temp_directory_path() / (name + "_original.cache");
    worker.intermediate_points_cache_file_name = fs::temp_directory_path() / (name + "_intermediate.cache");
    return worker;
}

static WorkerData namedWorker(const std::string& name)
{
    WorkerData worker;
    worker.intermediate_points_cache_file_name = name;
    return worker;
}

TEST_CASE("NodeCachePrefetcher: returns what load_intermediate_points reads from the node's cache files")
{
    const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
    WorkerData worker = makeWorker("hdmapping_test_node_cache_prefetcher_" + std::to_string(tick));
    std::vector<Point3Di> original;
    for (int i = 0; i < 1000; i++)
        original.push_back(makePoint(i));
    std::vector<uint32_t> indices;
    for (uint32_t i = 0; i < 1000; i += 3)
        indices.push_back(999 - i);
    REQUIRE(save_vector_data(worker.original_points_cache_file_name.string(), original));
    REQUIRE(save_vector_data(worker.intermediate_points_cache_file_name.string(), indices));
    worker.original_points_count = original.size();
    worker.intermediate_points_count = indices.size();

    std::vector<Point3Di> direct;
    REQUIRE(load_intermediate_points(worker, direct));

    NodeCachePrefetcher prefetcher;
    prefetcher.request(worker);
    std::vector<Point3Di> prefetched;
    CHECK(prefetcher.take(prefetched));
    REQUIRE(prefetched.size() == direct.size());
    for (size_t i = 0; i < direct.size(); i++)
        CHECK(samePoint(prefetched[i], direct[i]));

    fs::remove(worker.original_points_cache_file_name);
    fs::remove(worker.intermediate_points_cache_file_name);
}

TEST_CASE("NodeCachePrefetcher: missing cache files give false and no points, like load_intermediate_points")
{
    NodeCachePrefetcher prefetcher;
    prefetcher.request(makeWorker("hdmapping_test_node_cache_prefetcher_missing"));
    std::vector<Point3Di> out;
    CHECK_FALSE(prefetcher.take(out));
    CHECK(out.empty());
}

TEST_CASE("NodeCachePrefetcher: a failed read hands over no points")
{
    NodeCachePrefetcher prefetcher(
        [](const WorkerData&, std::vector<Point3Di>& out)
        {
            out.push_back(makePoint(1));
            return false;
        });
    prefetcher.request(namedWorker("partial"));
    std::vector<Point3Di> out;
    CHECK_FALSE(prefetcher.take(out));
    CHECK(out.empty());
}

TEST_CASE("NodeCachePrefetcher: hands over the nodes in the order they were requested")
{
    std::vector<std::string> read;
    NodeCachePrefetcher prefetcher(
        [&read](const WorkerData& files, std::vector<Point3Di>& out)
        {
            const std::string name = files.intermediate_points_cache_file_name.string();
            read.push_back(name);
            out.push_back(makePoint(std::stoi(name)));
            return true;
        });
    for (int i = 0; i < 5; i++)
    {
        prefetcher.request(namedWorker(std::to_string(i)));
        std::vector<Point3Di> out;
        CHECK(prefetcher.take(out));
        REQUIRE(out.size() == 1);
        CHECK(out[0].index_point == i);
    }
    CHECK(read == std::vector<std::string>{ "0", "1", "2", "3", "4" });
}

TEST_CASE("NodeCachePrefetcher: an exception from the read is thrown by take, and the next read still works")
{
    NodeCachePrefetcher prefetcher(
        [](const WorkerData& files, std::vector<Point3Di>& out)
        {
            if (files.intermediate_points_cache_file_name == "bad")
                throw std::runtime_error("read failed");
            out.push_back(makePoint(7));
            return true;
        });
    std::vector<Point3Di> out;
    prefetcher.request(namedWorker("bad"));
    CHECK_THROWS_WITH_AS(prefetcher.take(out), "read failed", std::runtime_error);
    CHECK(out.empty());

    prefetcher.request(namedWorker("good"));
    CHECK(prefetcher.take(out));
    CHECK(out.size() == 1);
}

TEST_CASE("NodeCachePrefetcher: the destructor waits for a read in progress")
{
    std::atomic<bool> started{ false };
    std::atomic<bool> finished{ false };
    {
        NodeCachePrefetcher prefetcher(
            [&started, &finished](const WorkerData&, std::vector<Point3Di>&)
            {
                started = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                finished = true;
                return true;
            });
        prefetcher.request(namedWorker("slow"));
        while (!started)
            std::this_thread::yield();
    }
    CHECK(finished);
}

TEST_CASE("NodeCachePrefetcher: destroyed with a request that was never taken")
{
    NodeCachePrefetcher prefetcher;
    prefetcher.request(makeWorker("hdmapping_test_node_cache_prefetcher_missing"));
}
