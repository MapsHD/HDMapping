#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

//! Tells which points cannot have left their map cells since their last lookup, from how far their poses have moved.
class CellExitTracker
{
public:
    CellExitTracker(size_t num_points, size_t num_chunks, const std::vector<Eigen::Affine3d>& trajectory)
        : previous_trajectory(trajectory)
        , path(trajectory.size(), 0.0)
        , point_limits(num_points, -1.0)
        , chunk_limits(num_chunks * trajectory.size(), -1.0)
    {
    }

    //! Adds the motion since the last call to the path of each pose.
    void add_motion(const std::vector<Eigen::Affine3d>& trajectory)
    {
        for (size_t pose = 0; pose < path.size(); ++pose)
        {
            const Eigen::Affine3d& now = trajectory[pose];
            const Eigen::Affine3d& before = previous_trajectory[pose];
            path[pose] += std::max((now.linear() - before.linear()).norm(), (now.translation() - before.translation()).norm());
        }
        previous_trajectory = trajectory;
    }

    //! False if no point of the chunk can have left its cell.
    bool chunk_needs_lookup(size_t chunk) const
    {
        const double* limits = chunk_limits.data() + chunk * path.size();
        for (size_t pose = 0; pose < path.size(); ++pose)
            if (!(path[pose] < limits[pose]))
                return true;
        return false;
    }

    //! Call before going through all points of a chunk.
    void start_chunk(size_t chunk)
    {
        std::fill_n(chunk_limits.begin() + chunk * path.size(), path.size(), std::numeric_limits<double>::infinity());
    }

    //! False if the point cannot have left its cell.
    bool point_needs_lookup(size_t chunk, size_t point, int pose)
    {
        if (!(path[pose] < point_limits[point]))
            return true;
        lower_chunk_limit(chunk, point, pose);
        return false;
    }

    //! Stores how far the pose may move before the point, `range` from the sensor, can cover `wall_distance`.
    void set_limit(size_t chunk, size_t point, int pose, double range, double wall_distance)
    {
        // |dR * p + dt| <= |dR| * range + |dt| <= path * (range + 1)
        point_limits[point] = path[pose] + wall_distance / (range + 1.0);
        lower_chunk_limit(chunk, point, pose);
    }

    //! Distance from the point to the nearest wall of its cell, reduced to cover rounding errors.
    static double wall_distance(const Eigen::Vector3d& point, const Eigen::Vector3d& cell_size)
    {
        const Eigen::Array3d cell = point.array() / cell_size.array();
        const Eigen::Array3d offset = cell - cell.floor();
        return (offset.min(1.0 - offset) * cell_size.array()).minCoeff() - 1e-12 * (1000.0 + point.lpNorm<1>());
    }

private:
    void lower_chunk_limit(size_t chunk, size_t point, int pose)
    {
        double& limit = chunk_limits[chunk * path.size() + pose];
        limit = std::min(limit, point_limits[point]);
    }

    std::vector<Eigen::Affine3d> previous_trajectory;
    std::vector<double> path; //!< per pose: upper bound of its motion so far
    std::vector<double> point_limits; //!< path at which the point may leave its cell
    std::vector<double> chunk_limits; //!< smallest point limit per chunk and pose
};
