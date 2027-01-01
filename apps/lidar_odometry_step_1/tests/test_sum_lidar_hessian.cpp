#include <doctest.h>

#include "../sum_lidar_hessian.h"

#include <Core/transformations.h>

#include <vector>

TEST_CASE("sum_lidar_hessian: rotations are about the map axes, also near fi = 90 deg")
{
    Eigen::Matrix3d information;
    information << 5.0, 1.0, 0.5, 1.0, 4.0, 0.2, 0.5, 0.2, 3.0;
    const std::vector<Eigen::Vector3d> points = { { 1.0, 2.0, 3.0 }, { -4.0, 0.5, 1.0 }, { 2.0, -3.0, 0.7 } };

    for (const double fi : { 0.2, 1.5 })
    {
        TaitBryanPose pose;
        pose.px = 10.0;
        pose.py = -20.0;
        pose.pz = 3.0;
        pose.om = 0.4;
        pose.fi = fi;
        pose.ka = -1.1;
        const Eigen::Affine3d transform = affine_matrix_from_pose_tait_bryan(pose);
        const PoseTerms pose_terms(pose);

        PointToPointSums sums;
        Eigen::Matrix<double, 6, 6> expected = Eigen::Matrix<double, 6, 6>::Zero();
        for (const Eigen::Vector3d& point : points)
        {
            sums.add(PointToPointSums::of_point(pose_terms, PointTerms(pose_terms, point), Eigen::Vector3d::Zero(), information));

            const Eigen::Vector3d r = transform.linear() * point;
            Eigen::Matrix<double, 3, 6> jacobian;
            jacobian.leftCols<3>().setIdentity();
            for (int axis = 0; axis < 3; ++axis)
                jacobian.col(3 + axis) = Eigen::Vector3d::Unit(axis).cross(r);
            expected += jacobian.transpose() * information * jacobian;
        }
        CHECK((sum_lidar_hessian({ sums }, { transform }) - expected).norm() < 1e-6 * expected.norm());
    }
}
