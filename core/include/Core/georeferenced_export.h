#pragma once

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

//! Writes WGS84 points (latitude, longitude, ellipsoid height) to a LAS/LAZ file in `crt`, one of CRTs::SupportedCRTs,
//! with heights above `geoid` (one of GNSS::get_available_geoids(); the ellipsoid if empty). The CRS's EPSG code goes
//! in the header. `point_source_ids` is optional, as are `colors` (one per point, or empty). Returns false, after logging why, if
//! conversion or writing fails.
bool exportLazInCrs(
    const std::string& file_name,
    const std::vector<Eigen::Vector3d>& lla,
    const std::vector<unsigned short>& intensity,
    const std::vector<double>& timestamps,
    const std::string& crt,
    const std::string& geoid,
    const std::vector<unsigned short>* point_source_ids = nullptr,
    const std::vector<std::array<uint8_t, 3>>* colors = nullptr);

//! A GeoJSON feature: a Point with one vertex, a LineString with more. Vertices are WGS84 (latitude, longitude,
//! ellipsoid height).
struct GeoJsonFeature
{
    std::vector<Eigen::Vector3d> lla;
    nlohmann::json properties = nlohmann::json::object();
};

//! Writes `features` as a GeoJSON FeatureCollection (RFC 7946: longitude, latitude, height), which QGIS and other GIS
//! tools open as it is. Returns false if the file can't be written.
bool writeGeoJson(const std::filesystem::path& path, const std::vector<GeoJsonFeature>& features);

//! Keeps the first vertex, then each vertex at least `spacing_m` from the last kept one, and the last vertex: a lighter
//! trajectory line for GIS. Input and output are in a metric frame such as ENU.
std::vector<Eigen::Vector3d> thinPolyline(const std::vector<Eigen::Vector3d>& vertices, double spacing_m);
