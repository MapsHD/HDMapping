#include <Core/kml_positions.h>

#include <spdlog/spdlog.h>

namespace kml
{
    std::optional<ProjectedPlacemarks> load_projected_placemarks(
        const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector2d& offset_xy)
    {
        auto placemarks = load_point_placemarks(path);
        if (!placemarks)
        {
            spdlog::error("Can't read KML/KMZ file '{}'", path.string());
            return std::nullopt;
        }
        if (placemarks->empty())
        {
            spdlog::warn("No point placemarks in '{}'", path.string());
            return std::nullopt;
        }

        if (gnss.WGS84ReferenceLatitude == 0.0 && gnss.WGS84ReferenceLongitude == 0.0)
        {
            gnss.WGS84ReferenceLatitude = placemarks->front().latitude_deg;
            gnss.WGS84ReferenceLongitude = placemarks->front().longitude_deg;
            gnss.setWGS84ReferenceFromFirstPose = false;
            spdlog::info(
                "No WGS84 reference yet: set it from placemark '{}' (lat {:.8f}, lon {:.8f})",
                placemarks->front().name,
                gnss.WGS84ReferenceLatitude,
                gnss.WGS84ReferenceLongitude);
        }

        std::vector<Eigen::Vector3d> lla;
        for (const auto& p : *placemarks)
            lla.emplace_back(p.latitude_deg, p.longitude_deg, gnss.topocentric_reference_height());
        const auto enu = gnss.project_lla_using_proj(lla);
        if (enu.size() != lla.size())
        {
            spdlog::error("Can't project KML points to the session frame (PROJ failed)");
            return std::nullopt;
        }

        ProjectedPlacemarks result;
        result.placemarks = std::move(*placemarks);
        for (const auto& e : enu)
            result.positions_xy.push_back(e.head<2>() - offset_xy);
        return result;
    }
} // namespace kml
