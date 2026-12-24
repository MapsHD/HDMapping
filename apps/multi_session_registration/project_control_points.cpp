#include "project_control_points.h"

#include <Core/control_point_importer.h>
#include <Core/gnss.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace
{
    //! GNSS that projects with the georeference as its WGS84 reference.
    GNSS gnssOf(const Georeference& georeference)
    {
        GNSS gnss;
        gnss.WGS84ReferenceLatitude = georeference.latitude_deg;
        gnss.WGS84ReferenceLongitude = georeference.longitude_deg;
        gnss.setWGS84ReferenceFromFirstPose = false;
        return gnss;
    }

    bool nameTaken(const ProjectControlPoints& points, const std::string& name)
    {
        return std::any_of(
                   points.gcps.begin(),
                   points.gcps.end(),
                   [&](const ProjectGcp& g)
                   {
                       return g.name == name;
                   }) ||
            std::any_of(
                   points.cps.begin(),
                   points.cps.end(),
                   [&](const ProjectCp& c)
                   {
                       return c.name == name;
                   });
    }

    bool isOutlier(const Eigen::Vector3d& delta, const Eigen::Vector3d& sigma, bool z_only)
    {
        for (int i = z_only ? 2 : 0; i < 3; i++)
            if (std::abs(delta[i]) > 3.0 * sigma[i])
                return true;
        return false;
    }
} // namespace

std::optional<Eigen::Vector3d> Georeference::toWgs84(const Eigen::Vector3d& enu) const
{
    const auto lla = toWgs84(std::vector<Eigen::Vector3d>{ enu });
    if (lla.size() != 1)
        return std::nullopt;
    return lla.front();
}

std::vector<Eigen::Vector3d> Georeference::toWgs84(const std::vector<Eigen::Vector3d>& enu) const
{
    if (!is_set || enu.empty())
        return {};
    auto lla = gnssOf(*this).unproject_using_proj(enu);
    if (lla.size() != enu.size())
        return {};
    return lla;
}

std::optional<int> ProjectControlPoints::importKml(
    const std::filesystem::path& path, bool as_gcp, double sigma_xy, double lidar_height_above_ground)
{
    GNSS gnss = gnssOf(georeference);
    const auto projected = loadProjectedControlPoints(path, gnss);
    if (!projected)
        return std::nullopt;
    if (!georeference.is_set)
    {
        georeference.is_set = true;
        georeference.latitude_deg = gnss.WGS84ReferenceLatitude;
        georeference.longitude_deg = gnss.WGS84ReferenceLongitude;
    }

    int added = 0;
    for (size_t k = 0; k < projected->points.size(); k++)
    {
        const std::string& name = projected->points[k].name;
        const bool taken = as_gcp ? std::any_of(
                                        gcps.begin(),
                                        gcps.end(),
                                        [&](const ProjectGcp& g)
                                        {
                                            return g.name == name;
                                        })
                                  : std::any_of(
                                        cps.begin(),
                                        cps.end(),
                                        [&](const ProjectCp& c)
                                        {
                                            return c.name == name;
                                        });
        if (taken)
        {
            spdlog::info("Point '{}' already exists, skipped", name);
            continue;
        }
        const Eigen::Vector3d& position = projected->positions[k];
        const Eigen::Vector3d sigma = Eigen::Vector3d::Constant(sigma_xy);
        if (as_gcp)
        {
            ProjectGcp gcp;
            gcp.name = name;
            gcp.position = position;
            gcp.sigma = sigma;
            gcp.lidar_height_above_ground = lidar_height_above_ground;
            gcps.push_back(gcp);
        }
        else
        {
            ProjectCp cp;
            cp.name = name;
            cp.position = position;
            cp.sigma = sigma;
            cps.push_back(cp);
        }
        added++;
    }
    spdlog::info(
        "Imported {} of {} point(s) from '{}' as unlinked {}. Link each",
        added,
        projected->points.size(),
        path.string(),
        as_gcp ? "GCPs" : "CPs");
    return added;
}

void ProjectControlPoints::removeLinksTo(SessionID id)
{
    for (auto& gcp : gcps)
        std::erase_if(
            gcp.links,
            [&](const NodeLink& l)
            {
                return l.session == id;
            });
    for (auto& cp : cps)
        std::erase_if(
            cp.links,
            [&](const PointLink& l)
            {
                return l.session == id;
            });
}

std::vector<LinkResidual> ProjectControlPoints::residuals(const SessionStore& sessions) const
{
    std::vector<LinkResidual> result;
    for (size_t i = 0; i < gcps.size(); i++)
    {
        const ProjectGcp& gcp = gcps[i];
        const Eigen::Vector3d target = gcp.position + Eigen::Vector3d(0.0, 0.0, gcp.lidar_height_above_ground);
        for (size_t k = 0; k < gcp.links.size(); k++)
        {
            const auto world = linkWorld(gcp.links[k], sessions);
            if (!world)
                continue;
            LinkResidual r;
            r.is_gcp = true;
            r.point = i;
            r.link = k;
            r.delta = *world - target;
            r.is_outlier = isOutlier(r.delta, gcp.sigma, false);
            result.push_back(r);
        }
    }
    for (size_t i = 0; i < cps.size(); i++)
    {
        const ProjectCp& cp = cps[i];
        for (size_t k = 0; k < cp.links.size(); k++)
        {
            const auto world = linkWorld(cp.links[k], sessions);
            if (!world)
                continue;
            LinkResidual r;
            r.is_gcp = false;
            r.point = i;
            r.link = k;
            if (cp.is_z_0)
                r.delta = Eigen::Vector3d(0.0, 0.0, world->z());
            else
                r.delta = *world - cp.position;
            r.is_outlier = isOutlier(r.delta, cp.sigma, cp.is_z_0);
            result.push_back(r);
        }
    }
    return result;
}

double ProjectControlPoints::rmsResidual(const std::vector<LinkResidual>& residuals, bool is_gcp, size_t point)
{
    double sum = 0.0;
    int count = 0;
    for (const auto& r : residuals)
        if (r.is_gcp == is_gcp && r.point == point)
        {
            sum += r.delta.squaredNorm();
            count++;
        }
    return count > 0 ? std::sqrt(sum / count) : -1.0;
}

bool ProjectControlPoints::exportCsv(const std::filesystem::path& path, const SessionStore& sessions) const
{
    std::ofstream out(path);
    if (!out.good())
        return false;

    const auto all_residuals = residuals(sessions);
    const auto rms = [&](bool is_gcp, size_t point)
    {
        return rmsResidual(all_residuals, is_gcp, point);
    };

    out << std::fixed;
    out << "type,name,east,north,up,latitude,longitude,ellipsoid_height,sigma_x,sigma_y,sigma_z,lidar_height_above_ground,"
           "links,rms_residual\n";
    const auto row = [&](const char* type,
                         const std::string& name,
                         const Eigen::Vector3d& position,
                         const Eigen::Vector3d& sigma,
                         double lidar_height,
                         size_t links,
                         double residual)
    {
        std::string quoted = name;
        for (size_t at = quoted.find('"'); at != std::string::npos; at = quoted.find('"', at + 2))
            quoted.insert(at, 1, '"');
        out << type << ",\"" << quoted << "\"," << std::setprecision(4) << position.x() << "," << position.y() << "," << position.z()
            << ",";
        if (const auto lla = georeference.toWgs84(position))
            out << std::setprecision(9) << lla->x() << "," << lla->y() << "," << std::setprecision(4) << lla->z() << ",";
        else
            out << ",,,";
        out << std::setprecision(4) << sigma.x() << "," << sigma.y() << "," << sigma.z() << "," << lidar_height << "," << links << ",";
        if (residual >= 0.0)
            out << residual;
        out << "\n";
    };
    for (size_t i = 0; i < gcps.size(); i++)
        row("GCP", gcps[i].name, gcps[i].position, gcps[i].sigma, gcps[i].lidar_height_above_ground, gcps[i].links.size(), rms(true, i));
    for (size_t i = 0; i < cps.size(); i++)
        row("CP", cps[i].name, cps[i].position, cps[i].sigma, 0.0, cps[i].links.size(), rms(false, i));
    return out.good();
}

std::optional<Eigen::Vector3d> linkWorld(const NodeLink& link, const SessionStore& sessions)
{
    if (!sessions.contains(link.session) || !sessions.isLoaded(link.session))
        return std::nullopt;
    const auto& point_clouds = sessions.at(link.session).point_clouds_container.point_clouds;
    if (link.scan < 0 || link.scan >= static_cast<int>(point_clouds.size()))
        return std::nullopt;
    const auto& pc = point_clouds[link.scan];
    if (link.node < 0 || link.node >= static_cast<int>(pc.local_trajectory.size()))
        return std::nullopt;
    return pc.m_pose * pc.local_trajectory[link.node].m_pose.translation();
}

std::optional<Eigen::Vector3d> linkWorld(const PointLink& link, const SessionStore& sessions)
{
    if (!sessions.contains(link.session) || !sessions.isLoaded(link.session))
        return std::nullopt;
    const auto& point_clouds = sessions.at(link.session).point_clouds_container.point_clouds;
    if (link.scan < 0 || link.scan >= static_cast<int>(point_clouds.size()))
        return std::nullopt;
    return point_clouds[link.scan].m_pose * link.local;
}

std::string uniquePointName(const ProjectControlPoints& points, const std::string& prefix)
{
    for (int i = 1;; i++)
    {
        const std::string name = prefix + std::to_string(i);
        if (!nameTaken(points, name))
            return name;
    }
}
