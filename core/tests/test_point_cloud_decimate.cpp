#include <doctest.h>

#include <Core/point_cloud.h>

TEST_CASE("PointCloud::decimate keeps one point per occupied voxel")
{
    for (size_t voxels : { 1, 2, 3 })
    {
        CAPTURE(voxels);
        PointCloud pc;
        // Either point in the first voxel may be kept. Intensity identifies its x coordinate in centimetres.
        pc.points_local = { { 0.25, 0, 0 }, { 0, 0, 0 }, { 1, 0, 0 }, { 2, 0, 0 } };
        pc.intensities = { 25, 0, 100, 200 };
        pc.points_local.resize(voxels + 1);
        pc.intensities.resize(voxels + 1);

        pc.decimate(1.0, 1.0, 1.0);

        CHECK(pc.points_local.size() == voxels);
        REQUIRE(pc.intensities.size() == pc.points_local.size());
        for (size_t i = 0; i < pc.points_local.size(); ++i)
        {
            const double x = pc.points_local[i].x();
            CHECK(static_cast<size_t>(x) == i);
            CHECK(pc.intensities[i] == 100 * x);
        }
    }
}
