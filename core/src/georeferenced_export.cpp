#include <Core/export_laz.h>
#include <Core/georeferenced_export.h>
#include <Core/gnss.h>

#include <spdlog/spdlog.h>

#include <fstream>

bool exportLazInCrs(
    const std::string& file_name,
    const std::vector<Eigen::Vector3d>& lla,
    const std::vector<unsigned short>& intensity,
    const std::vector<double>& timestamps,
    const std::string& crt,
    const std::string& geoid,
    const std::vector<unsigned short>* point_source_ids,
    const std::vector<std::array<uint8_t, 3>>* colors)
{
    if (lla.empty())
    {
        spdlog::warn("No points to save to '{}'", file_name);
        return false;
    }
    auto points = GNSS().CRTConvert(lla, crt, geoid);
    if (points.size() != lla.size())
    {
        spdlog::error("Can't convert the points to {} (PROJ failed)", crt);
        return false;
    }
    // Coordinates are stored relative to the first point, which becomes the file offset.
    const Eigen::Vector3d offset = points.front();
    for (auto& p : points)
        p -= offset;
    const int epsg = GNSS::crtEpsgCode(crt, lla.front().x(), lla.front().y());
    spdlog::info(
        "Saving {} points to '{}' in {} (EPSG:{}), heights: {}", points.size(), file_name, crt, epsg, geoid.empty() ? "ellipsoid" : geoid);
    return exportLaz(file_name, points, intensity, timestamps, offset.x(), offset.y(), offset.z(), point_source_ids, colors, epsg);
}

bool writeGeoJson(const std::filesystem::path& path, const std::vector<GeoJsonFeature>& features)
{
    nlohmann::json collection = { { "type", "FeatureCollection" }, { "features", nlohmann::json::array() } };
    for (const auto& feature : features)
    {
        if (feature.lla.empty())
            continue;
        nlohmann::json coordinates = nlohmann::json::array();
        for (const auto& v : feature.lla)
            coordinates.push_back({ v.y(), v.x(), v.z() });
        nlohmann::json geometry;
        if (feature.lla.size() == 1)
            geometry = { { "type", "Point" }, { "coordinates", coordinates.front() } };
        else
            geometry = { { "type", "LineString" }, { "coordinates", coordinates } };
        collection["features"].push_back({ { "type", "Feature" }, { "geometry", geometry }, { "properties", feature.properties } });
    }
    std::ofstream out(path);
    out << collection.dump(1);
    return out.good();
}

std::vector<Eigen::Vector3d> thinPolyline(const std::vector<Eigen::Vector3d>& vertices, double spacing_m)
{
    std::vector<Eigen::Vector3d> kept;
    for (const auto& v : vertices)
        if (kept.empty() || (v - kept.back()).norm() >= spacing_m)
            kept.push_back(v);
    if (vertices.size() > 1 && kept.back() != vertices.back())
        kept.push_back(vertices.back());
    return kept;
}
