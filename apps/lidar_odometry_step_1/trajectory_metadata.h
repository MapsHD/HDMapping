#pragma once

#include "lidar_hessian.h"

#include <string>

//! Name of the file that goes with trajectory_lio_<scan>.csv: one row per pose of that file, in the same order.
//! Space separated, with a header. A node's LiDAR constraints are repeated for each of its poses.
//! The matrices are in the axes of the scan, as the poses of that file: rotate them by the scan's pose to get map axes.
std::string trajectory_metadata_file_name(int scan);

//! Column names: timestamp and node, then those of trajectory_metadata_values().
std::string trajectory_metadata_header();

//! The columns that are the same for all poses of a node: optimized, num_normals, upper triangles of the Hessian and of the
//! normals table (row by row), then the eigenvalues of translation, rotation and normals as in directional_balance(),
//! all in the axes of the matrices given.
//! All zero for a node without constraints (nullptr: at rest or not processed) or with values that are not finite.
std::string trajectory_metadata_values(const LidarHessian* lidar_hessian);
