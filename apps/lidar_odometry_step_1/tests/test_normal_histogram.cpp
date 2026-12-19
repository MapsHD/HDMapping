#include <doctest.h>

#include "../lidar_odometry_utils.h"

#include <cmath>

// The bin is a cell 0.02 x 0.02 x 0.02 of the normal-vector components, so two normals 60 degrees apart never share
// it. (A single weighted sum 50 (x+1) + 5000 (y+1) + 500000 (z+1) cut to an integer put these two in one bin.)
TEST_CASE("normal_vector_bucket_index: each component is binned on its own")
{
    const double z = std::sqrt(0.75);
    const double x2 = -std::sqrt(1.0 - 0.01 * 0.01 - z * z);
    const int a = normal_vector_bucket_index(0.5, 0.0, z);
    const int b = normal_vector_bucket_index(x2, 0.01, z);
    CHECK(a != b);

    // (0.5, 0, 0.866): x bin 75, y bin 50, z bin 93
    CHECK(a == 75 + 50 * 101 + 93 * 101 * 101);

    // normals in the same 0.02 cell share the bin
    CHECK(normal_vector_bucket_index(0.501, 0.001, 0.861) == normal_vector_bucket_index(0.519, 0.019, 0.879));

    // all bins fit the 101^3 table
    CHECK(normal_vector_bucket_index(-0.99999, -0.99999, -0.99999) == 0);
    CHECK(normal_vector_bucket_index(0.99999, 0.99999, 0.99999) == 99 + 99 * 101 + 99 * 101 * 101);
    CHECK(normal_vector_bucket_index(1.0, 1.0, 1.0) < 101 * 101 * 101);
}
