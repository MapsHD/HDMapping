#include <doctest.h>

#include <Core/georeferenced_export.h>
#include <Core/gnss.h>

#include <laszip/laszip_api.h>
#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <vector>

TEST_CASE("georeferenced export: EPSG code of each CRS")
{
    CHECK(GNSS::crtEpsgCode(CRTs::PUWG92_ID, 52.2, 20.94) == 2180);
    CHECK(GNSS::crtEpsgCode(CRTs::WEBMERC_ID, 52.2, 20.94) == 3857);
    CHECK(GNSS::crtEpsgCode(CRTs::UTM_AUTO_ID, 52.2, 20.94) == 32634);
    CHECK(GNSS::crtEpsgCode(CRTs::UTM_AUTO_ID, -26.02, 27.71) == 32735);
    CHECK(GNSS::crtEpsgCode("unknown", 52.2, 20.94) == 0);
}

TEST_CASE("georeferenced export: a geoid is stored by file name")
{
    CHECK(GNSS::geoid_file_name("/data/proj/pl_gugik_geoid2021-PL-EVRF2007-NH.tif") == "pl_gugik_geoid2021-PL-EVRF2007-NH.tif");
    CHECK(GNSS::geoid_file_name("") == "");
    CHECK(GNSS::geoid_file_name("WGS84Ellipsoid") == "");
    CHECK(GNSS::find_geoid("") == "");
    CHECK(GNSS::find_geoid("hdmapping_no_such_geoid.tif") == "");
}

TEST_CASE("georeferenced export: GeoJSON is longitude, latitude, height")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_export.geojson";
    GeoJsonFeature point;
    point.lla = { { 52.2, 20.94, 140.5 } };
    point.properties = { { "name", "A" } };
    GeoJsonFeature line;
    line.lla = { { 52.2, 20.94, 140.0 }, { 52.21, 20.95, 141.0 } };
    REQUIRE(writeGeoJson(path, { point, line, GeoJsonFeature{} }));
    std::ifstream in(path);
    const auto json = nlohmann::json::parse(in);
    in.close();
    std::filesystem::remove(path);

    CHECK(json["type"] == "FeatureCollection");
    REQUIRE(json["features"].size() == 2);
    CHECK(json["features"][0]["geometry"]["type"] == "Point");
    CHECK(json["features"][0]["geometry"]["coordinates"][0] == doctest::Approx(20.94));
    CHECK(json["features"][0]["geometry"]["coordinates"][1] == doctest::Approx(52.2));
    CHECK(json["features"][0]["geometry"]["coordinates"][2] == doctest::Approx(140.5));
    CHECK(json["features"][0]["properties"]["name"] == "A");
    CHECK(json["features"][1]["geometry"]["type"] == "LineString");
    CHECK(json["features"][1]["geometry"]["coordinates"].size() == 2);
}

TEST_CASE("georeferenced export: thinned line keeps both ends")
{
    const std::vector<Eigen::Vector3d> line = { { 0, 0, 0 }, { 0.1, 0, 0 }, { 0.6, 0, 0 }, { 0.7, 0, 0 }, { 1.2, 0, 0 }, { 1.3, 0, 0 } };
    const auto thin = thinPolyline(line, 0.5);
    REQUIRE(thin.size() == 4);
    CHECK(thin[1].x() == doctest::Approx(0.6));
    CHECK(thin[2].x() == doctest::Approx(1.2));
    CHECK(thin[3].x() == doctest::Approx(1.3));
}

TEST_CASE("georeferenced export: LAZ in a CRS carries its EPSG code")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_crs.laz";
    const std::vector<Eigen::Vector3d> lla = { { 52.2, 20.94, 140.0 }, { 52.2001, 20.9401, 141.0 } };
    REQUIRE(exportLazInCrs(path.string(), lla, { 1, 2 }, { 0.0, 0.1 }, CRTs::PUWG92_ID, ""));

    laszip_POINTER reader = nullptr;
    REQUIRE(laszip_create(&reader) == 0);
    laszip_BOOL compressed = 0;
    REQUIRE(laszip_open_reader(reader, path.string().c_str(), &compressed) == 0);
    laszip_header* header = nullptr;
    REQUIRE(laszip_get_header_pointer(reader, &header) == 0);
    // GeoKeyDirectory: header (version 1, revision 1.0, 3 keys), then GTModelType, GTRasterType, ProjectedCSType.
    std::vector<laszip_U16> directory;
    for (laszip_U32 i = 0; i < header->number_of_variable_length_records; i++)
    {
        const auto& vlr = header->vlrs[i];
        if (vlr.record_id == 34735)
        {
            const auto* keys = reinterpret_cast<const laszip_U16*>(vlr.data);
            directory.assign(keys, keys + vlr.record_length_after_header / 2);
        }
    }
    const double x = header->x_offset;
    const auto count = header->number_of_point_records;
    laszip_close_reader(reader);
    laszip_destroy(reader);
    std::filesystem::remove(path);

    const std::vector<laszip_U16> expected = { 1, 1, 0, 3, 1024, 0, 1, 1, 1025, 0, 1, 1, 3072, 0, 1, 2180 };
    CHECK(directory == expected);
    CHECK(count == 2);
    CHECK(x > 600000.0); // PUWG92 easting near Warsaw
}
