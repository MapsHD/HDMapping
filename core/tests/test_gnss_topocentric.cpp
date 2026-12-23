#include <doctest.h>

#include <Core/gnss.h>

TEST_CASE("topocentric projection round trip without GNSS poses")
{
    GNSS gnss;
    gnss.WGS84ReferenceLatitude = 52.4;
    gnss.WGS84ReferenceLongitude = 16.9;
    gnss.setWGS84ReferenceFromFirstPose = false;

    const std::vector<Eigen::Vector3d> lla{ { 52.4, 16.9, 0.0 }, { 52.401, 16.902, 12.5 }, { 52.399, 16.898, -3.0 } };
    const auto enu = gnss.project_lla_using_proj(lla);
    REQUIRE(enu.size() == lla.size());
    const auto back = gnss.unproject_using_proj(enu);
    REQUIRE(back.size() == lla.size());
    for (size_t i = 0; i < lla.size(); i++)
    {
        CHECK(back[i].x() == doctest::Approx(lla[i].x()).epsilon(1e-10));
        CHECK(back[i].y() == doctest::Approx(lla[i].y()).epsilon(1e-10));
        CHECK(back[i].z() == doctest::Approx(lla[i].z()).epsilon(1e-6));
    }
    // About 111 m per 0.001 deg of latitude.
    CHECK(enu[1].y() == doctest::Approx(111.3).epsilon(0.01));
}
