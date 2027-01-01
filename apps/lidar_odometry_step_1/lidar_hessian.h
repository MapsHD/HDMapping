#pragma once

#include "point_to_point_sums.h"

#include <Eigen/Dense>

#include <cstddef>
#include <string>
#include <vector>

//! Constraints that the LiDAR points alone give to one node (worker) of step 1, for display and
//! export (trajectory_metadata.h); the odometry does not use them.
//! The motion model, the fixed origin and the damping are left out: they would hide a direction the scan does not see.
struct LidarHessian
{
    //! Order x, y, z [m], then rotations about the x, y, z axes of the map [rad] through the sensor.
    Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix3d normals = Eigen::Matrix3d::Zero(); //!< sum of n * n^T over the matched bucket normals, unweighted
    size_t num_normals = 0;
    size_t node = 0;
    bool at_rest = false; //!< the node was not optimized, so it has no matrices
    Eigen::Matrix3d node_rotation = Eigen::Matrix3d::Identity(); //!< of the node's first pose in the map, when the matrices were computed

    void add_normal(const Eigen::Vector3d& normal);
};

//! The same constraints with the matrices in other axes: rotation takes vectors from the present axes to the new ones.
//! node_rotation follows, so it stays the node's rotation relative to the axes of the matrices.
LidarHessian rotate_lidar_hessian(const LidarHessian& lidar_hessian, const Eigen::Matrix3d& rotation);

//! How evenly a symmetric 3x3 information matrix constrains the three directions.
struct DirectionalBalance
{
    Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero(); //!< in x, y, z order: each at the axis its direction is closest to
    Eigen::Matrix3d directions = Eigen::Matrix3d::Zero(); //!< unit eigenvectors in columns, in the order of eigenvalues
    //! 3 * smallest eigenvalue / trace: 0 when a direction is not constrained, 1 when all three are constrained equally.
    double balance = 0.0;
};

//! All zero for a matrix that is not finite or has no positive trace.
DirectionalBalance directional_balance(const Eigen::Matrix3d& information);

//! Radii of an ellipsoid along balance.directions, proportional to 1 / eigenvalue: size for the largest eigenvalue, longer
//! for the others, at most 20 * size. All zero when there are no constraints.
Eigen::Vector3d inverse_eigenvalue_radii(const DirectionalBalance& balance, double size);

//! Sums the per-pose AtPA of one node. Its Tait-Bryan rotations are converted to rotations about the map axes, as
//! om, fi, ka are degenerate by themselves at fi = +-90 deg; a pose exactly there is skipped.
Eigen::Matrix<double, 6, 6> sum_lidar_hessian(const std::vector<PointToPointSums>& pose_sums, const std::vector<Eigen::Affine3d>& poses);

//! Entries scaled to [-1, 1] for colouring: by the largest diagonal entry of the translation and of the rotation block,
//! as their units differ.
Eigen::Matrix<double, 6, 6> scale_hessian_for_colors(const Eigen::Matrix<double, 6, 6>& hessian);

//! One line of the interpretation of a LidarHessian.
struct LidarHessianNote
{
    std::string text;
    bool warning = false;
};

//! Explains the eigenvalues and matrices in words: translation, rotation, normals, coupling and a summary, in this order.
//! The limits are rules of thumb, not calibrated on recordings.
std::vector<LidarHessianNote> interpret_lidar_hessian(const LidarHessian& lidar_hessian);
