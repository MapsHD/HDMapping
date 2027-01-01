#include <pch/pch.h>

#include <Core/copy_name.h>
#include <Core/ground_control_points.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstring>

int GroundControlPoints::add_unlinked(const std::vector<std::string>& names, const std::vector<Eigen::Vector3d>& positions, double sigma)
{
    int added = 0;
    for (size_t k = 0; k < positions.size() && k < names.size(); k++)
    {
        GroundControlPoint gcp{};
        copy_name(gcp.name, names[k]);
        const bool name_taken = std::any_of(
            gpcs.begin(),
            gpcs.end(),
            [&](const GroundControlPoint& g)
            {
                return std::strcmp(g.name, gcp.name) == 0;
            });
        if (name_taken)
        {
            spdlog::info("GCP '{}' already exists, skipped", gcp.name);
            continue;
        }

        gcp.x = positions[k].x();
        gcp.y = positions[k].y();
        gcp.z = positions[k].z();
        gcp.sigma_x = sigma;
        gcp.sigma_y = sigma;
        gcp.sigma_z = sigma;
        gcp.lidar_height_above_ground = default_lidar_height_above_ground;
        gcp.index_to_node_inner = -1;
        gcp.index_to_node_outer = -1;
        gpcs.push_back(gcp);
        added++;
    }
    return added;
}
