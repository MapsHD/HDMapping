#include "qgis_export.h"

#include <Core/cloud_rgb.h>
#include <Core/georeferenced_export.h>

#include <spdlog/spdlog.h>

namespace qgis_export
{
    bool savePointCloudsInCrs(
        const std::string& file_name, const SessionStore& sessions, const Georeference& georeference, const std::string& crt, bool with_rgb)
    {
        std::vector<Eigen::Vector3d> enu;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;
        std::vector<unsigned short> point_source_ids;
        std::vector<std::array<uint8_t, 3>> colors;
        const std::vector<SessionID> ids = sessions.loadedIds();
        with_rgb = with_rgb &&
            std::any_of(
                       ids.begin(),
                       ids.end(),
                       [&](SessionID id)
                       {
                           const Session& session = sessions.at(id);
                           return session.visible && any_visible_colors(session.point_clouds_container.point_clouds);
                       });
        for (size_t k = 0; k < ids.size(); k++)
        {
            const Session& session = sessions.at(ids[k]);
            if (!session.visible)
                continue;
            const Eigen::Vector3d& offset = session.point_clouds_container.offset;
            const auto psid = static_cast<unsigned short>(std::min<size_t>(k, 65535));
            for (const auto& pc : session.point_clouds_container.point_clouds)
            {
                if (!pc.visible)
                    continue;
                const CloudRgb rgb(pc);
                for (size_t i = 0; i < pc.points_local.size(); i++)
                {
                    enu.push_back(pc.m_pose * pc.points_local[i] + offset);
                    intensity.push_back(i < pc.intensities.size() ? pc.intensities[i] : 0);
                    timestamps.push_back(i < pc.timestamps.size() ? pc.timestamps[i] : 0.0);
                    point_source_ids.push_back(psid);
                    if (with_rgb)
                        colors.push_back(rgb.at(i));
                }
            }
        }
        const auto lla = georeference.toWgs84(enu);
        if (lla.size() != enu.size())
        {
            spdlog::error("Can't convert the points to WGS84: no georeference, no visible points, or PROJ failed");
            return false;
        }
        return exportLazInCrs(file_name, lla, intensity, timestamps, crt, georeference.geoid, &point_source_ids, &colors);
    }

    bool exportGeoJson(const std::filesystem::path& folder, const ProjectControlPoints& points, const SessionStore& sessions)
    {
        const auto residuals = points.residuals(sessions);
        std::vector<Eigen::Vector3d> enu;
        std::vector<GeoJsonFeature> control_points;
        const auto add = [&](const char* type,
                             size_t i,
                             const std::string& name,
                             const Eigen::Vector3d& position,
                             const Eigen::Vector3d& sigma,
                             size_t links)
        {
            enu.push_back(position);
            GeoJsonFeature feature;
            feature.properties = { { "type", type },          { "name", name },         { "east", position.x() },
                                   { "north", position.y() }, { "up", position.z() },   { "sigma_x", sigma.x() },
                                   { "sigma_y", sigma.y() },  { "sigma_z", sigma.z() }, { "links", links } };
            const double rms = ProjectControlPoints::rmsResidual(residuals, std::string(type) == "GCP", i);
            if (rms >= 0.0)
                feature.properties["rms_residual"] = rms;
            control_points.push_back(feature);
        };
        for (size_t i = 0; i < points.gcps.size(); i++)
        {
            const auto& g = points.gcps[i];
            add("GCP", i, g.name, g.position, g.sigma, g.links.size());
            control_points.back().properties["lidar_height_above_ground"] = g.lidar_height_above_ground;
        }
        for (size_t i = 0; i < points.cps.size(); i++)
        {
            const auto& c = points.cps[i];
            add("CP", i, c.name, c.position, c.sigma, c.links.size());
            control_points.back().properties["is_z_0"] = c.is_z_0;
        }
        const auto lla = points.georeference.toWgs84(enu);
        if (lla.size() != enu.size())
        {
            spdlog::error("Can't convert the GCPs and CPs to WGS84: no georeference or PROJ failed");
            return false;
        }
        for (size_t i = 0; i < lla.size(); i++)
            control_points[i].lla = { lla[i] };

        std::vector<GeoJsonFeature> trajectories;
        for (const SessionID id : sessions.loadedIds())
        {
            const Session& session = sessions.at(id);
            std::vector<Eigen::Vector3d> nodes;
            for (const auto& pc : session.point_clouds_container.point_clouds)
                for (const auto& node : pc.local_trajectory)
                    nodes.push_back(session.point_clouds_container.offset + pc.m_pose * node.m_pose.translation());
            GeoJsonFeature trajectory;
            trajectory.lla = points.georeference.toWgs84(thinPolyline(nodes, 0.5));
            // e.g. continousScanning_0008/session.mjs: the recording folder tells sessions with the same file name apart.
            const std::filesystem::path file(session.session_file_name);
            trajectory.properties = { { "session_id", id },
                                      { "name", (file.parent_path().parent_path().filename() / file.filename()).generic_string() },
                                      { "ground_truth", session.is_ground_truth } };
            trajectories.push_back(trajectory);
        }

        if (!writeGeoJson(folder / "control_points.geojson", control_points) ||
            !writeGeoJson(folder / "trajectories.geojson", trajectories))
        {
            spdlog::error("Can't write GeoJSON to '{}'", folder.string());
            return false;
        }
        spdlog::info(
            "Wrote {} GCP/CP(s) and {} trajectory(ies) for QGIS to '{}'", control_points.size(), trajectories.size(), folder.string());
        return true;
    }
} // namespace qgis_export
