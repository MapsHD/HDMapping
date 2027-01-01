#pragma once

#include "point_to_point_sums.h"

#include <Eigen/Dense>

#include <vector>

//! Sums the per-pose AtPA of one node. Its Tait-Bryan rotations are converted to rotations about the map axes, as
//! om, fi, ka are degenerate by themselves at fi = +-90 deg; a pose exactly there is skipped.
Eigen::Matrix<double, 6, 6> sum_lidar_hessian(const std::vector<PointToPointSums>& pose_sums, const std::vector<Eigen::Affine3d>& poses);
