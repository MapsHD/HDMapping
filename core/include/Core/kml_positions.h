#pragma once

#include <Core/gnss.h>
#include <Core/kml_placemarks.h>

#include <Eigen/Core>

#include <filesystem>
#include <optional>
#include <vector>

namespace kml
{
    //! Point placemarks of a KMZ/KML file and their horizontal positions in the topocentric (ENU) frame of a GNSS.
    struct ProjectedPlacemarks
    {
        std::vector<PointPlacemark> placemarks;
        std::vector<Eigen::Vector2d> positions_xy; //!< East and north [m] of each placemark, minus the offset
    };

    //! Loads the point placemarks of `path` and projects them with `gnss`. The first source to set the WGS84 reference
    //! keeps it: if `gnss` has none yet, the first placemark becomes it and a later GNSS load keeps it. KML heights are
    //! ignored (Google Earth clamps them to the ground). Returns std::nullopt, after logging why, if the file can't be
    //! read, holds no point placemark or PROJ fails.
    std::optional<ProjectedPlacemarks> load_projected_placemarks(
        const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector2d& offset_xy = Eigen::Vector2d::Zero());
} // namespace kml
