#include <doctest.h>

#include <Core/control_point_importer.h>

#include <filesystem>
#include <fstream>

TEST_CASE("control point importer: chosen by extension, case ignored")
{
    CHECK(findControlPointImporter("a/points.kmz") != nullptr);
    CHECK(findControlPointImporter("a/points.KML") != nullptr);
    CHECK(findControlPointImporter("a/points.csv") == nullptr);
    CHECK(findControlPointImporter("a/points") == nullptr);

    const auto filter = controlPointFileFilter();
    REQUIRE(filter.size() == 4);
    CHECK(filter[1] == "*.kmz *.kml");
    CHECK(filter[3] == "*");
}

TEST_CASE("control point importer: first point sets the reference, heights are ellipsoid heights")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_control_points.kml";
    {
        std::ofstream out(path);
        out << R"(<kml><Document>
<Placemark><name>A</name><Point><coordinates>16.9,52.4,100</coordinates></Point></Placemark>
<Placemark><name>B</name><Point><coordinates>16.9,52.401,110</coordinates></Point></Placemark>
</Document></kml>)";
    }
    GNSS gnss;
    const auto projected = loadProjectedControlPoints(path, gnss, Eigen::Vector3d(1.0, 2.0, 3.0));
    std::filesystem::remove(path);

    REQUIRE(projected);
    REQUIRE(projected->points.size() == 2);
    CHECK(projected->points[1].name == "B");
    CHECK(gnss.WGS84ReferenceLatitude == doctest::Approx(52.4));
    CHECK(gnss.WGS84ReferenceLongitude == doctest::Approx(16.9));
    CHECK(projected->positions[0].x() == doctest::Approx(-1.0).epsilon(1e-6));
    CHECK(projected->positions[0].y() == doctest::Approx(-2.0).epsilon(1e-6));
    CHECK(projected->positions[1].y() - projected->positions[0].y() == doctest::Approx(111.3).epsilon(1e-3));
    // Up is the ellipsoid height (the origin is on the ellipsoid without GNSS poses), minus the offset.
    CHECK(projected->positions[0].z() == doctest::Approx(97.0).epsilon(1e-6));
    CHECK(projected->positions[1].z() == doctest::Approx(107.0).epsilon(1e-4));
}
