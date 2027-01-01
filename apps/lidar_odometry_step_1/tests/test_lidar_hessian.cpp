#include <doctest.h>

#include "../lidar_hessian.h"

#include <Core/transformations.h>

#include <cmath>
#include <vector>

TEST_CASE("directional_balance: box, corridor and no data")
{
    LidarHessian corridor; // walls and floor: nothing holds x
    corridor.add_normal(Eigen::Vector3d::UnitY());
    corridor.add_normal(Eigen::Vector3d::UnitZ());
    corridor.add_normal(Eigen::Vector3d::Zero()); // not a normal
    CHECK(corridor.num_normals == 2);
    const DirectionalBalance weak = directional_balance(corridor.normals);
    CHECK(weak.balance == doctest::Approx(0.0));
    CHECK(std::abs(weak.directions(0, 0)) == doctest::Approx(1.0));

    LidarHessian box = corridor;
    box.add_normal(Eigen::Vector3d::UnitX());
    CHECK(directional_balance(box.normals).balance == doctest::Approx(1.0));

    CHECK(directional_balance(Eigen::Matrix3d::Zero()).balance == 0.0);
}

TEST_CASE("directional_balance: eigenvalues are in x, y, z order, not sorted")
{
    const Eigen::Vector3d values(3.0, 1.0, 2.0);
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.3, Eigen::Vector3d(1.0, 2.0, -1.0).normalized()).toRotationMatrix();
    const DirectionalBalance result = directional_balance(rotation * values.asDiagonal() * rotation.transpose());
    CHECK((result.eigenvalues - values).norm() < 1e-9);
    CHECK((result.directions - rotation).norm() < 1e-9);
    CHECK(result.balance == doctest::Approx(0.5));
}

TEST_CASE("inverse_eigenvalue_radii: weaker directions are longer, up to a limit")
{
    const Eigen::Matrix3d information = Eigen::Vector3d(0.0, 50.0, 100.0).asDiagonal();
    const Eigen::Vector3d radii = inverse_eigenvalue_radii(directional_balance(information), 0.3);
    CHECK((radii - Eigen::Vector3d(6.0, 0.6, 0.3)).norm() < 1e-9);
    CHECK(inverse_eigenvalue_radii(DirectionalBalance{}, 0.3).norm() == 0.0);
}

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

TEST_CASE("rotate_lidar_hessian: same constraints in other axes, and back")
{
    LidarHessian node; // y is the weak translation, z the weak rotation
    node.hessian.diagonal() << 3.0, 1.0, 2.0, 6.0, 5.0, 4.0;
    node.hessian(0, 4) = node.hessian(4, 0) = 0.5; // x and rot y
    node.add_normal(Eigen::Vector3d::UnitX());

    // x -> y, y -> -x
    const Eigen::Matrix3d quarter = Eigen::AngleAxisd(std::acos(0.0), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const LidarHessian turned = rotate_lidar_hessian(node, quarter);
    Eigen::Matrix<double, 6, 1> diagonal;
    diagonal << 1.0, 3.0, 2.0, 5.0, 6.0, 4.0;
    CHECK((turned.hessian.diagonal() - diagonal).norm() < 1e-9);
    CHECK(turned.hessian(1, 3) == doctest::Approx(-0.5)); // y and rot -x
    CHECK(turned.normals(1, 1) == doctest::Approx(1.0));
    CHECK(turned.num_normals == 1);

    const LidarHessian back = rotate_lidar_hessian(turned, turned.node_rotation.transpose());
    CHECK((back.hessian - node.hessian).norm() < 1e-9);
    CHECK((back.normals - node.normals).norm() < 1e-9);
}

TEST_CASE("interpret_lidar_hessian: names the weak direction and the coupled parameters")
{
    LidarHessian node;
    node.hessian.diagonal() << 1.0, 100.0, 100.0, 50.0, 50.0, 50.0;
    for (int i = 0; i < 2; ++i)
    {
        node.add_normal(Eigen::Vector3d::UnitY());
        node.add_normal(Eigen::Vector3d::UnitZ());
    }
    std::vector<LidarHessianNote> notes = interpret_lidar_hessian(node);
    REQUIRE(notes.size() == 5);
    CHECK(notes[0].warning);
    CHECK(notes[0].text.find("along x (1.0 %)") != std::string::npos);
    CHECK_FALSE(notes[1].warning);
    CHECK(notes[2].warning);
    CHECK_FALSE(notes[3].warning);
    CHECK(notes[4].warning);

    node.hessian(0, 0) = 100.0;
    node.hessian(1, 5) = node.hessian(5, 1) = -0.9 * std::sqrt(100.0 * 50.0);
    node.add_normal(Eigen::Vector3d::UnitX());
    notes = interpret_lidar_hessian(node);
    CHECK_FALSE(notes[0].warning);
    CHECK_FALSE(notes[2].warning);
    CHECK(notes[3].warning);
    CHECK(notes[3].text.find("y and rot z (90.0 %)") != std::string::npos);

    for (const LidarHessianNote& note : interpret_lidar_hessian(LidarHessian{}))
        CHECK_FALSE(note.text.empty());
}
