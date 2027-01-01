#include "lidar_hessian.h"

#include <Core/transformations.h>

#include <algorithm>
#include <array>
#include <cmath>

void LidarHessian::add_normal(const Eigen::Vector3d& normal)
{
    if (normal.squaredNorm() == 0.0) // a bucket with too few points has no normal
        return;
    normals += normal * normal.transpose();
    ++num_normals;
}

DirectionalBalance directional_balance(const Eigen::Matrix3d& information)
{
    DirectionalBalance result;
    const double trace = information.trace();
    if (!information.allFinite() || trace <= 0.0)
        return result;

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(information);
    const Eigen::Matrix3d& vectors = solver.eigenvectors();

    // the one-to-one assignment of eigenvectors to axes that aligns them best
    std::array<int, 3> order = { 0, 1, 2 };
    std::array<int, 3> best = order;
    double best_alignment = -1.0;
    do
    {
        double alignment = 0.0;
        for (int axis = 0; axis < 3; ++axis)
            alignment += vectors(axis, order[axis]) * vectors(axis, order[axis]);
        if (alignment > best_alignment)
        {
            best_alignment = alignment;
            best = order;
        }
    } while (std::next_permutation(order.begin(), order.end()));

    for (int axis = 0; axis < 3; ++axis)
    {
        result.eigenvalues[axis] = solver.eigenvalues()[best[axis]];
        result.directions.col(axis) = vectors.col(best[axis]) * (vectors(axis, best[axis]) < 0.0 ? -1.0 : 1.0);
    }
    result.balance = std::clamp(3.0 * solver.eigenvalues()[0] / trace, 0.0, 1.0);
    return result;
}

Eigen::Matrix<double, 6, 6> sum_lidar_hessian(const std::vector<PointToPointSums>& pose_sums, const std::vector<Eigen::Affine3d>& poses)
{
    Eigen::Matrix<double, 6, 6> result = Eigen::Matrix<double, 6, 6>::Zero();
    for (size_t p = 0; p < std::min(pose_sums.size(), poses.size()); ++p)
    {
        const PoseTerms terms(pose_tait_bryan_from_affine_matrix(poses[p]));
        if (std::abs(terms.cos_fi) < 1e-6)
            continue;

        Eigen::Matrix<double, 6, 6> tait_bryan;
        size_t k = 0;
        for (int row = 0; row < 6; ++row)
            for (int col = 0; col <= row; ++col)
                tait_bryan(row, col) = tait_bryan(col, row) = pose_sums[p].values[k++];

        // columns: map axes of the rotations by om, fi and ka, for R = Rx(om) * Ry(fi) * Rz(ka)
        Eigen::Matrix3d axes;
        axes << 1.0, 0.0, terms.sin_fi, //
            0.0, terms.cos_om, -terms.sin_om * terms.cos_fi, //
            0.0, terms.sin_om, terms.cos_om * terms.cos_fi;

        Eigen::Matrix<double, 6, 6> to_tait_bryan = Eigen::Matrix<double, 6, 6>::Identity();
        to_tait_bryan.block<3, 3>(3, 3) = axes.inverse();
        result += to_tait_bryan.transpose() * tait_bryan * to_tait_bryan;
    }
    return result;
}

Eigen::Matrix<double, 6, 6> scale_hessian_for_colors(const Eigen::Matrix<double, 6, 6>& hessian)
{
    const double translation = hessian.diagonal().head<3>().maxCoeff();
    const double rotation = hessian.diagonal().tail<3>().maxCoeff();
    if (!hessian.allFinite() || translation <= 0.0 || rotation <= 0.0)
        return Eigen::Matrix<double, 6, 6>::Zero();

    Eigen::Matrix<double, 6, 1> scale;
    scale << Eigen::Vector3d::Constant(1.0 / std::sqrt(translation)), Eigen::Vector3d::Constant(1.0 / std::sqrt(rotation));
    return scale.asDiagonal() * hessian * scale.asDiagonal();
}
