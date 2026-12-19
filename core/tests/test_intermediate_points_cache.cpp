#include <doctest.h>

#include <Core/structures.h>

#include <filesystem>
#include <vector>

namespace
{
    std::vector<Point3Di> make_points(int count)
    {
        std::vector<Point3Di> points(count);
        for (int i = 0; i < count; ++i)
        {
            points[i].point = Eigen::Vector3d(0.1 * i, -0.2 * i, 1.0 / (i + 1));
            points[i].timestamp = 1000.0 + 1e-6 * i;
            points[i].intensity = static_cast<float>(i);
            points[i].index_pose = i / 2;
            points[i].lidarid = static_cast<uint8_t>(i % 3);
            points[i].rgb[1] = static_cast<uint8_t>(i);
            points[i].index_point = 100 + i;
        }
        return points;
    }

    WorkerData make_worker(const std::string& name)
    {
        const std::filesystem::path folder = std::filesystem::temp_directory_path();
        WorkerData worker;
        worker.original_points_cache_file_name = folder / (name + "_original.cache");
        worker.intermediate_points_cache_file_name = folder / (name + "_intermediate.cache");
        return worker;
    }

    void remove_files(const WorkerData& worker)
    {
        std::error_code ignored;
        std::filesystem::remove(worker.original_points_cache_file_name, ignored);
        std::filesystem::remove(worker.intermediate_points_cache_file_name, ignored);
    }
} // namespace

TEST_CASE("load_intermediate_points returns the indexed original points in index order")
{
    const WorkerData worker = make_worker("hdmapping_test_intermediate_points");
    const std::vector<Point3Di> original = make_points(6);
    const std::vector<uint32_t> indices{ 4, 0, 5 };
    REQUIRE(save_vector_data(worker.original_points_cache_file_name.string(), original));
    REQUIRE(save_vector_data(worker.intermediate_points_cache_file_name.string(), indices));

    std::vector<Point3Di> loaded;
    REQUIRE(load_intermediate_points(worker, loaded));
    REQUIRE(loaded.size() == indices.size());
    for (size_t i = 0; i < indices.size(); ++i)
    {
        const Point3Di& expected = original[indices[i]];
        CHECK(loaded[i].point == expected.point);
        CHECK(loaded[i].timestamp == expected.timestamp);
        CHECK(loaded[i].intensity == expected.intensity);
        CHECK(loaded[i].index_pose == expected.index_pose);
        CHECK(loaded[i].lidarid == expected.lidarid);
        CHECK(loaded[i].rgb[1] == expected.rgb[1]);
        CHECK(loaded[i].index_point == expected.index_point);
    }
    remove_files(worker);
}

TEST_CASE("load_intermediate_points rejects an index past the original points and a missing file")
{
    const WorkerData worker = make_worker("hdmapping_test_intermediate_points_bad");
    std::vector<Point3Di> loaded;
    CHECK_FALSE(load_intermediate_points(worker, loaded));

    REQUIRE(save_vector_data(worker.original_points_cache_file_name.string(), make_points(3)));
    REQUIRE(save_vector_data(worker.intermediate_points_cache_file_name.string(), std::vector<uint32_t>{ 1, 3 }));
    CHECK_FALSE(load_intermediate_points(worker, loaded));
    remove_files(worker);
}

TEST_CASE("load_intermediate_points rejects an empty index file and a different number of elements than step 1 wrote")
{
    WorkerData worker = make_worker("hdmapping_test_intermediate_points_count");
    REQUIRE(save_vector_data(worker.original_points_cache_file_name.string(), make_points(6)));
    REQUIRE(save_vector_data(worker.intermediate_points_cache_file_name.string(), std::vector<uint32_t>{}));
    std::vector<Point3Di> loaded;
    CHECK_FALSE(load_intermediate_points(worker, loaded));

    REQUIRE(save_vector_data(worker.intermediate_points_cache_file_name.string(), std::vector<uint32_t>{ 4, 0 }));
    worker.intermediate_points_count = 3;
    CHECK_FALSE(load_intermediate_points(worker, loaded));
    worker.intermediate_points_count = 2;
    CHECK(load_intermediate_points(worker, loaded));
    worker.intermediate_points_count = 0;
    CHECK(load_intermediate_points(worker, loaded));

    worker.original_points_count = 7;
    CHECK_FALSE(load_intermediate_points(worker, loaded));
    worker.original_points_count = 6;
    CHECK(load_intermediate_points(worker, loaded));
    remove_files(worker);
}
