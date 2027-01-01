#include <pch/pch.h>

#include <Core/control_points.h>
#include <Core/copy_name.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstring>

int ControlPoints::count_linked(const PointClouds& point_clouds_container) const
{
    return static_cast<int>(std::count_if(
        cps.begin(),
        cps.end(),
        [&](const ControlPoint& cp)
        {
            return is_linked(cp, point_clouds_container);
        }));
}

int ControlPoints::add_unlinked(const std::vector<std::string>& names, const std::vector<Eigen::Vector3d>& positions, double sigma)
{
    int added = 0;
    for (size_t k = 0; k < positions.size() && k < names.size(); k++)
    {
        ControlPoint cp{};
        copy_name(cp.name, names[k]);
        const bool name_taken = std::any_of(
            cps.begin(),
            cps.end(),
            [&](const ControlPoint& c)
            {
                return std::strcmp(c.name, cp.name) == 0;
            });
        if (name_taken)
        {
            spdlog::info("CP '{}' already exists, skipped", cp.name);
            continue;
        }

        cp.x_target_global = positions[k].x();
        cp.y_target_global = positions[k].y();
        cp.z_target_global = positions[k].z();
        cp.sigma_x = sigma;
        cp.sigma_y = sigma;
        cp.sigma_z = sigma;
        cp.index_to_pose = -1;
        cps.push_back(cp);
        added++;
    }
    return added;
}
