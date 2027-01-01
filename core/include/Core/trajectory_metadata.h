#pragma once

#include <Core/lidar_hessian.h>

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

//! Name of the file that goes with trajectory_lio_<scan>.csv: one row per pose of that file, in the same order.
//! Space separated, with a header. A node's LiDAR constraints are repeated for each of its poses.
//! The matrices are in the axes of the scan, as the poses of that file: rotate them by the scan's pose to get map axes.
std::string trajectory_metadata_file_name(const std::string& scan);

//! Column names: timestamp and node, then those of trajectory_metadata_values().
std::string trajectory_metadata_header();

//! The columns that are the same for all poses of a node: optimized, num_normals, upper triangles of the Hessian and of the
//! normals table (row by row), then the eigenvalues of translation, rotation and normals as in directional_balance(),
//! all in the axes of the matrices given.
//! All zero for a node without constraints (nullptr: at rest or not processed) or with values that are not finite.
std::string trajectory_metadata_values(const LidarHessian* lidar_hessian);

//! Contents of one trajectory_metadata_<scan>.csv, in the axes of the scan. Empty when the scan has none.
struct TrajectoryMetadata
{
    std::vector<LidarHessian> nodes; //!< at_rest is set for a node that step 1 did not optimize; node_rotation is not in the file
    std::vector<size_t> node_of_pose; //!< index into nodes, one per pose of the trajectory

    bool empty() const
    {
        return node_of_pose.empty();
    }
};

//! @param timestamps of the poses of the trajectory that the file goes with [ns]; the rows must have the same ones
//! @param metadata replaced on success, left as it is otherwise
//! @param error why the file was rejected
bool load_trajectory_metadata(
    const std::filesystem::path& file, const std::vector<double>& timestamps, TrajectoryMetadata& metadata, std::string& error);
