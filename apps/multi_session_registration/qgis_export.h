#pragma once

#include "project_control_points.h"
#include "session_store.h"

#include <filesystem>
#include <string>

//! Georeferenced exports of a step 3 project: point clouds in a projected CRS, and GeoJSON for QGIS.
namespace qgis_export
{
    //! Merges the visible scans of the visible loaded sessions, with their current poses, and writes them to a LAS/LAZ
    //! file in `crt` (one of CRTs::SupportedCRTs) with heights above the georeference's geoid, the CRS in the header. point_source_ID =
    //! session position among the loaded sessions. with_rgb: write RGB if a scan has colours; scans without colours get grey
    //! from their intensity. Returns false, after logging why, on error.
    bool savePointCloudsInCrs(
        const std::string& file_name,
        const SessionStore& sessions,
        const Georeference& georeference,
        const std::string& crt,
        bool with_rgb = false);

    //! Writes control_points.geojson (GCPs and CPs, with their RMS residual) and trajectories.geojson (one line per loaded
    //! session) in WGS84 to `folder`, ready to drop on QGIS. Returns false, after logging why, on error.
    bool exportGeoJson(const std::filesystem::path& folder, const ProjectControlPoints& points, const SessionStore& sessions);
} // namespace qgis_export
