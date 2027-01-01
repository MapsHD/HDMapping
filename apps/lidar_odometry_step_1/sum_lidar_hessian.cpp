#include "sum_lidar_hessian.h"

#include <Core/transformations.h>

#include <algorithm>
#include <cmath>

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
