#include "hdmapping_profiler.hpp"
#include "lidar_odometry_utils.h"
#include "points_global_spill.h"
#include "run_report.h"
#include <spdlog/spdlog.h>
#include <spdlog/stopwatch.h>
#include <tbb/combinable.h>
#include <tbb/parallel_for.h>
#include <thread>

#include <Core/export_laz.h>
#include <Core/hash_utils.h>
#include <Core/imu_preintegration.h>

const double DEG_TO_RAD = M_PI / 180.0f;
const double RAD_TO_DEG = 180.0f / M_PI;

namespace
{
    //! Structure holds block of Hessian from observations to be sumed
    struct Blocks
    {
        Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPAndtBlocksToSum;
        Eigen::Matrix<double, 6, 1> AtPBndtBlocksToSum;
        int c = 0;
    };

    //! Sumation of blocks
    void SumBlocks(const std::vector<Blocks>& blocks, Eigen::MatrixXd& AtPAndt, Eigen::MatrixXd& AtPBndt)
    {
        for (auto& block : blocks)
        {
            const int c = block.c;
            AtPAndt.block<6, 6>(c, c) += block.AtPAndtBlocksToSum;
            AtPBndt.block<6, 1>(c, 0) -= block.AtPBndtBlocksToSum;
        }
    }
} // namespace

void optimize_sf2(
    std::vector<Point3Di>& intermediate_points,
    std::vector<Point3Di>& intermediate_points_sf,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    const std::vector<Eigen::Affine3d>& intermediate_trajectory_motion_model,
    NDT::GridParameters& rgd_params,
    bool useMultithread,
    double wx,
    double wy,
    double wz,
    double wom,
    double wfi,
    double wka)
{
    auto trj = intermediate_trajectory;
    std::vector<Point3Di> point_cloud_global;
    std::vector<Eigen::Vector3d> point_cloud_global_sc;
    std::vector<int> indexes;

    for (int i = 0; i < intermediate_points.size(); i++)
    {
        Point3Di pg = intermediate_points[i];
        pg.point = intermediate_trajectory[intermediate_points[i].index_pose] * pg.point;
        point_cloud_global.push_back(pg);
        double r_g = pg.point.norm();
        point_cloud_global_sc.emplace_back(r_g, atan2(pg.point.y(), pg.point.x()) * RAD_TO_DEG, acos(pg.point.z() / r_g) * RAD_TO_DEG);
        indexes.push_back(i);
    }

    NDTBucketMapType buckets;
    update_rgd_spherical_coordinates(rgd_params, buckets, point_cloud_global, point_cloud_global_sc);

    Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

    const auto hessian_fun = [&](const int& indexes_i) -> Blocks
    {
        int c = intermediate_points[indexes_i].index_pose * 6;
        auto index_of_bucket = get_rgd_index_3d(point_cloud_global_sc[indexes_i], b);
        auto bucket_it = buckets.find(index_of_bucket);
        // no bucket found
        if (bucket_it == buckets.end())
        {
            return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };
        }
        auto& this_bucket = bucket_it->second;

        const Eigen::Matrix3d& infm = this_bucket.cov.inverse();
        const double threshold = 100000.0;

        if ((infm.array() > threshold).any())
            return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };

        if ((infm.array() < -threshold).any())
            return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };

        const Eigen::Affine3d& m_pose =
            intermediate_trajectory[intermediate_points[indexes_i]
                                        .index_pose]; // intermediate_trajectory[intermediate_points_i.index_pose];
        const Eigen::Vector3d& p_s = intermediate_points[indexes_i].point;
        const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
        //

        Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPA;
        point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified(
            AtPA,
            pose_s.px,
            pose_s.py,
            pose_s.pz,
            pose_s.om,
            pose_s.fi,
            pose_s.ka,
            p_s.x(),
            p_s.y(),
            p_s.z(),
            infm(0, 0),
            infm(0, 1),
            infm(0, 2),
            infm(1, 0),
            infm(1, 1),
            infm(1, 2),
            infm(2, 0),
            infm(2, 1),
            infm(2, 2));

        Eigen::Matrix<double, 6, 1> AtPB;
        point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified(
            AtPB,
            pose_s.px,
            pose_s.py,
            pose_s.pz,
            pose_s.om,
            pose_s.fi,
            pose_s.ka,
            p_s.x(),
            p_s.y(),
            p_s.z(),
            infm(0, 0),
            infm(0, 1),
            infm(0, 2),
            infm(1, 0),
            infm(1, 1),
            infm(1, 2),
            infm(2, 0),
            infm(2, 1),
            infm(2, 2),
            this_bucket.mean.x(),
            this_bucket.mean.y(),
            this_bucket.mean.z());

        // planarity
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(this_bucket.cov, Eigen::ComputeEigenvectors);
        auto eigen_values = eigen_solver.eigenvalues();
        auto eigen_vectors = eigen_solver.eigenvectors();
        double ev1 = eigen_values.x();
        double ev2 = eigen_values.y();
        double ev3 = eigen_values.z();
        double sum_ev = ev1 + ev2 + ev3;
        auto planarity = 1 - ((3 * ev1 / sum_ev) * (3 * ev2 / sum_ev) * (3 * ev3 / sum_ev));

        double w = planarity; // * (ref1 * ref2) / (a * b);

        // Wisdom ahead (mpelka) :
        // The order of execution in summing matters, so using concurrent execution, we will get slightly different output.
        // We should compute every contibution to Hessian in parallel, then add those ouputs sequentially.
        return Blocks{ AtPA * w, AtPB * w, c };
    };

    Eigen::MatrixXd AtPAndt(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    AtPAndt.setZero();
    Eigen::MatrixXd AtPBndt(intermediate_trajectory.size() * 6, 1);
    AtPBndt.setZero();

    std::vector<Blocks> AtPAndtBlocksToSum(intermediate_points.size());

    if (useMultithread)
        std::transform(
#if USE_EXECUTION_PAR_UNSEQ
            std::execution::par_unseq,
#endif
            std::begin(indexes),
            std::end(indexes),
            std::begin(AtPAndtBlocksToSum),
            hessian_fun);
    else
        std::transform(std::begin(indexes), std::end(indexes), std::begin(AtPAndtBlocksToSum), hessian_fun);

    SumBlocks(AtPAndtBlocksToSum, AtPAndt, AtPBndt);

    ///
    std::vector<TaitBryanPose> poses;
    std::vector<TaitBryanPose> poses_desired;

    for (size_t i = 0; i < intermediate_trajectory.size(); i++)
        poses.push_back(pose_tait_bryan_from_affine_matrix(intermediate_trajectory[i]));

    for (size_t i = 0; i < intermediate_trajectory_motion_model.size(); i++)
        poses_desired.push_back(pose_tait_bryan_from_affine_matrix(intermediate_trajectory_motion_model[i]));

    std::vector<std::pair<int, int>> odo_edges;
    for (size_t i = 1; i < intermediate_trajectory.size(); i++)
        odo_edges.emplace_back(i - 1, i);

    for (size_t i = 0; i < odo_edges.size(); i++)
    {
        Eigen::Matrix<double, 12, 12> AtPAodo;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPA_simplified(
            AtPAodo,
            poses[odo_edges[i].first].px,
            poses[odo_edges[i].first].py,
            poses[odo_edges[i].first].pz,
            poses[odo_edges[i].first].om,
            poses[odo_edges[i].first].fi,
            poses[odo_edges[i].first].ka,
            poses[odo_edges[i].second].px,
            poses[odo_edges[i].second].py,
            poses[odo_edges[i].second].pz,
            poses[odo_edges[i].second].om,
            poses[odo_edges[i].second].fi,
            poses[odo_edges[i].second].ka,
            wx,
            wy,
            wz,
            wom,
            wfi,
            wka);
        Eigen::Matrix<double, 12, 1> AtPBodo;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPB_simplified(
            AtPBodo,
            poses[odo_edges[i].first].px,
            poses[odo_edges[i].first].py,
            poses[odo_edges[i].first].pz,
            poses[odo_edges[i].first].om,
            poses[odo_edges[i].first].fi,
            poses[odo_edges[i].first].ka,
            poses[odo_edges[i].second].px,
            poses[odo_edges[i].second].py,
            poses[odo_edges[i].second].pz,
            poses[odo_edges[i].second].om,
            poses[odo_edges[i].second].fi,
            poses[odo_edges[i].second].ka,
            0,
            0,
            0,
            0,
            0,
            0,
            wx,
            wy,
            wz,
            wom,
            wfi,
            wka);
        int ic_1 = odo_edges[i].first * 6;
        int ic_2 = odo_edges[i].second * 6;

        for (int row = 0; row < 6; row++)
        {
            for (int col = 0; col < 6; col++)
            {
                AtPAndt(ic_1 + row, ic_1 + col) += AtPAodo(row, col);
                AtPAndt(ic_1 + row, ic_2 + col) += AtPAodo(row, col + 6);
                AtPAndt(ic_2 + row, ic_1 + col) += AtPAodo(row + 6, col);
                AtPAndt(ic_2 + row, ic_2 + col) += AtPAodo(row + 6, col + 6);
            }
        }

        for (int row = 0; row < 6; row++)
        {
            AtPBndt(ic_1 + row, 0) -= AtPBodo(row, 0);
            AtPBndt(ic_2 + row, 0) -= AtPBodo(row + 6, 0);
        }
    }

    std::vector<Eigen::Triplet<double>> tripletListA;
    std::vector<Eigen::Triplet<double>> tripletListP;
    std::vector<Eigen::Triplet<double>> tripletListB;

    int ic = 0;
    int ir = tripletListB.size();
    tripletListA.emplace_back(ir, ic * 6 + 0, 1);
    tripletListA.emplace_back(ir + 1, ic * 6 + 1, 1);
    tripletListA.emplace_back(ir + 2, ic * 6 + 2, 1);
    tripletListA.emplace_back(ir + 3, ic * 6 + 3, 1);
    tripletListA.emplace_back(ir + 4, ic * 6 + 4, 1);
    tripletListA.emplace_back(ir + 5, ic * 6 + 5, 1);

    tripletListP.emplace_back(ir, ir, 1000000);
    tripletListP.emplace_back(ir + 1, ir + 1, 1000000);
    tripletListP.emplace_back(ir + 2, ir + 2, 1000000);
    tripletListP.emplace_back(ir + 3, ir + 3, 1000000);
    tripletListP.emplace_back(ir + 4, ir + 4, 1000000);
    tripletListP.emplace_back(ir + 5, ir + 5, 1000000);

    tripletListB.emplace_back(ir, 0, 0);
    tripletListB.emplace_back(ir + 1, 0, 0);
    tripletListB.emplace_back(ir + 2, 0, 0);
    tripletListB.emplace_back(ir + 3, 0, 0);
    tripletListB.emplace_back(ir + 4, 0, 0);
    tripletListB.emplace_back(ir + 5, 0, 0);

    Eigen::SparseMatrix<double> matA(tripletListB.size(), intermediate_trajectory.size() * 6);
    Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
    Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

    matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
    matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
    matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

    Eigen::SparseMatrix<double> AtPA(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    Eigen::SparseMatrix<double> AtPB(intermediate_trajectory.size() * 6, 1);

    {
        Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
        AtPA = (AtP)*matA;
        AtPB = (AtP)*matB;
    }

    tripletListA.clear();
    tripletListP.clear();
    tripletListB.clear();

    AtPA += AtPAndt.sparseView();
    AtPB += AtPBndt.sparseView();

    Eigen::SparseMatrix<double> AtPA_I(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    AtPA_I.setIdentity();
    AtPA += AtPA_I;

    Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
    Eigen::SparseMatrix<double> x = solver.solve(AtPB);
    std::vector<double> h_x;
    for (int k = 0; k < x.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            h_x.push_back(it.value());

    if (h_x.size() == 6 * intermediate_trajectory.size())
    {
        int counter = 0;

        for (size_t i = 0; i < intermediate_trajectory.size(); i++)
        {
            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(intermediate_trajectory[i]);
            auto prev_pose = pose;
            pose.px += h_x[counter++] * 0.5;
            pose.py += h_x[counter++] * 0.5;
            pose.pz += h_x[counter++] * 0.5;
            pose.om += h_x[counter++] * 0.5;
            pose.fi += h_x[counter++] * 0.5;
            pose.ka += h_x[counter++] * 0.5;

            intermediate_trajectory[i] = affine_matrix_from_pose_tait_bryan(pose);
        }

        //

        Eigen::Affine3d first = trj[0];
        std::vector<Eigen::Affine3d> out;
        out.push_back(first);

        for (int i = 1; i < intermediate_trajectory.size(); i++)
        {
            auto update = intermediate_trajectory[i - 1].inverse() * intermediate_trajectory[i];

            first = first * update;
            out.push_back(first);
        }

        intermediate_trajectory = out;
        //
    }
    ///
}

void optimize_rigid_sf(
    const std::vector<Point3Di>& intermediate_points,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    std::vector<Eigen::Affine3d>& intermediate_trajectory_motion_model,
    const NDTBucketMapType& buckets,
    double distance_bucket,
    double polar_angle_deg,
    double azimutal_angle_deg,
    int robust_and_accurate_lidar_odometry_sf_rigid_iterations,
    double max_distance_lidar_rigid_sf,
    bool useMultithread,
    double rgd_sf_sigma_x_m,
    double rgd_sf_sigma_y_m,
    double rgd_sf_sigma_z_m,
    double rgd_sf_sigma_om_deg,
    double rgd_sf_sigma_fi_deg,
    double rgd_sf_sigma_ka_deg)
{
    auto shift = intermediate_trajectory[0].translation();

    auto _intermediate_trajectory = intermediate_trajectory;
    auto _intermediate_trajectory_motion_model = intermediate_trajectory_motion_model;

    NDT::GridParameters rgd_params_sc;

    rgd_params_sc.resolution_X = distance_bucket;
    rgd_params_sc.resolution_Y = polar_angle_deg;
    rgd_params_sc.resolution_Z = azimutal_angle_deg;

    for (auto& t : _intermediate_trajectory)
        t.translation() -= shift;

    for (auto& t : _intermediate_trajectory_motion_model)
        t.translation() -= shift;

    std::vector<Eigen::Vector3d> points_rgd;
    std::vector<Point3Di> point_cloud_global;
    std::vector<Eigen::Vector3d> point_cloud_global_sc;

    auto minv = _intermediate_trajectory[0].inverse();

    // only the shifted mean is needed, so read directly from buckets instead of copying the whole map
    for (const auto& b : buckets)
    {
        const Eigen::Vector3d mean_shifted = b.second.mean - shift;
        auto pinv = minv * mean_shifted;

        if (pinv.norm() < max_distance_lidar_rigid_sf)
            points_rgd.push_back(mean_shifted);
    }

    for (int i = 0; i < points_rgd.size(); i++)
    {
        double r_l = points_rgd[i].norm();
        double polar_angle_deg_l = atan2(points_rgd[i].y(), points_rgd[i].x()) * RAD_TO_DEG;
        double azimutal_angle_deg_l = acos(points_rgd[i].z() / r_l) * RAD_TO_DEG;

        point_cloud_global_sc.emplace_back(r_l, polar_angle_deg_l, azimutal_angle_deg_l);

        Point3Di p;
        p.point = points_rgd[i];
        point_cloud_global.push_back(p);
    }

    NDTBucketMapType buckets_sf;
    update_rgd_spherical_coordinates(rgd_params_sc, buckets_sf, point_cloud_global, point_cloud_global_sc);

    std::vector<Eigen::Vector3d> points_local;
    std::vector<int> indexes;

    auto first_pose_inverse = _intermediate_trajectory[0].inverse();
    auto first_pose = _intermediate_trajectory[0];
    for (int i = 0; i < intermediate_points.size(); i++)
    {
        Eigen::Vector3d p = _intermediate_trajectory[intermediate_points[i].index_pose] * intermediate_points[i].point;
        p = first_pose_inverse * p;
        points_local.push_back(p);
        indexes.push_back(i);
    }

    // ICP spherical coordinates

    for (int iter = 0; iter < robust_and_accurate_lidar_odometry_sf_rigid_iterations; iter++)
    {
        [[maybe_unused]] std::atomic<int> number_of_observations = 0;

        const auto hessian_fun = [&](const int& indexes_i) -> Blocks
        {
            int c = 0;
            const auto& point_local = points_local[indexes_i];
            auto point_global = first_pose * point_local;

            double r_l = point_global.norm();
            double polar_angle_deg_l = atan2(point_global.y(), point_global.x()) * RAD_TO_DEG;
            double azimutal_angle_deg_l = acos(point_global.z() / r_l) * RAD_TO_DEG;

            auto index_of_bucket = get_rgd_index_3d(
                { r_l, polar_angle_deg_l, azimutal_angle_deg_l },
                { rgd_params_sc.resolution_X, rgd_params_sc.resolution_Y, rgd_params_sc.resolution_Z });

            auto bucket_it = buckets_sf.find(index_of_bucket);
            // no bucket found
            if (bucket_it == buckets_sf.end())
                return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };

            auto& this_bucket = bucket_it->second;

            const Eigen::Matrix3d& infm = this_bucket.cov.inverse();
            const double threshold = 100000.0;

            if ((infm.array() > threshold).any())
            {
                // spdlog::info("infm.array() {}", infm.array());
                return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };
            }
            if ((infm.array() < -threshold).any())
            {
                // spdlog::info("infm.array() {}", infm.array());
                return { Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero(), Eigen::Matrix<double, 6, 1>::Zero(), c };
            }

            const Eigen::Affine3d& m_pose = first_pose;
            const Eigen::Vector3d& p_s = points_local[indexes_i];
            const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);

            Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPA;
            point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified(
                AtPA,
                pose_s.px,
                pose_s.py,
                pose_s.pz,
                pose_s.om,
                pose_s.fi,
                pose_s.ka,
                p_s.x(),
                p_s.y(),
                p_s.z(),
                infm(0, 0),
                infm(0, 1),
                infm(0, 2),
                infm(1, 0),
                infm(1, 1),
                infm(1, 2),
                infm(2, 0),
                infm(2, 1),
                infm(2, 2));

            Eigen::Matrix<double, 6, 1> AtPB;
            point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified(
                AtPB,
                pose_s.px,
                pose_s.py,
                pose_s.pz,
                pose_s.om,
                pose_s.fi,
                pose_s.ka,
                p_s.x(),
                p_s.y(),
                p_s.z(),
                infm(0, 0),
                infm(0, 1),
                infm(0, 2),
                infm(1, 0),
                infm(1, 1),
                infm(1, 2),
                infm(2, 0),
                infm(2, 1),
                infm(2, 2),
                this_bucket.mean.x(),
                this_bucket.mean.y(),
                this_bucket.mean.z());

            // int c = 0;

            // planarity
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(this_bucket.cov, Eigen::ComputeEigenvectors);
            auto eigen_values = eigen_solver.eigenvalues();
            auto eigen_vectors = eigen_solver.eigenvectors();
            double ev1 = eigen_values.x();
            double ev2 = eigen_values.y();
            double ev3 = eigen_values.z();
            double sum_ev = ev1 + ev2 + ev3;
            auto planarity = 1 - ((3 * ev1 / sum_ev) * (3 * ev2 / sum_ev) * (3 * ev3 / sum_ev));

            double w = planarity; // * (ref1 * ref2) / (a * b);
            AtPA *= w;
            AtPB *= w;

            number_of_observations++;
            return { AtPA, AtPB, c };
        };

        std::vector<Blocks> blocks(indexes.size());

        if (useMultithread) // ToDo fix for this case
            std::transform(
#if USE_EXECUTION_PAR_UNSEQ
                std::execution::par_unseq,
#endif
                std::begin(indexes),
                std::end(indexes),
                std::begin(blocks),
                hessian_fun);
        else
            std::transform(std::begin(indexes), std::end(indexes), std::begin(blocks), hessian_fun);

        Eigen::MatrixXd AtPAndt(6, 6);
        AtPAndt.setZero();
        Eigen::MatrixXd AtPBndt(6, 1);
        AtPBndt.setZero();

        SumBlocks(blocks, AtPAndt, AtPBndt);

        // spdlog::info("number_of_observations {}", number_of_observations);

        std::vector<Eigen::Triplet<double>> tripletListA;
        std::vector<Eigen::Triplet<double>> tripletListP;
        std::vector<Eigen::Triplet<double>> tripletListB;

        int ic = 0;
        int ir = tripletListB.size();
        tripletListA.emplace_back(ir, ic * 6 + 0, 1);
        tripletListA.emplace_back(ir + 1, ic * 6 + 1, 1);
        tripletListA.emplace_back(ir + 2, ic * 6 + 2, 1);
        tripletListA.emplace_back(ir + 3, ic * 6 + 3, 1);
        tripletListA.emplace_back(ir + 4, ic * 6 + 4, 1);
        tripletListA.emplace_back(ir + 5, ic * 6 + 5, 1);

        double wx = 1.0 / (rgd_sf_sigma_x_m * rgd_sf_sigma_x_m);
        double wy = 1.0 / (rgd_sf_sigma_y_m * rgd_sf_sigma_y_m);
        double wz = 1.0 / (rgd_sf_sigma_z_m * rgd_sf_sigma_z_m);

        double a_om = rgd_sf_sigma_om_deg * DEG_TO_RAD;
        double w_om = 1.0 / (a_om * a_om);

        double a_fi = rgd_sf_sigma_fi_deg * DEG_TO_RAD;
        double w_fi = 1.0 / (a_fi * a_fi);

        double a_ka = rgd_sf_sigma_ka_deg * DEG_TO_RAD;
        double w_ka = 1.0 / (a_ka * a_ka);

        tripletListP.emplace_back(ir, ir, wx);
        tripletListP.emplace_back(ir + 1, ir + 1, wy);
        tripletListP.emplace_back(ir + 2, ir + 2, wz);
        tripletListP.emplace_back(ir + 3, ir + 3, w_om);
        tripletListP.emplace_back(ir + 4, ir + 4, w_fi);
        tripletListP.emplace_back(ir + 5, ir + 5, w_ka);

        tripletListB.emplace_back(ir, 0, 0);
        tripletListB.emplace_back(ir + 1, 0, 0);
        tripletListB.emplace_back(ir + 2, 0, 0);
        tripletListB.emplace_back(ir + 3, 0, 0);
        tripletListB.emplace_back(ir + 4, 0, 0);
        tripletListB.emplace_back(ir + 5, 0, 0);

        Eigen::SparseMatrix<double> matA(tripletListB.size(), 6);
        Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
        Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

        matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
        matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
        matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

        Eigen::SparseMatrix<double> AtPA(6, 6);
        Eigen::SparseMatrix<double> AtPB(6, 1);

        {
            Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
            AtPA = (AtP)*matA;
            AtPB = (AtP)*matB;
        }

        tripletListA.clear();
        tripletListP.clear();
        tripletListB.clear();

        AtPA += AtPAndt.sparseView();
        AtPB += AtPBndt.sparseView();

        Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
        Eigen::SparseMatrix<double> x = solver.solve(AtPB);
        std::vector<double> h_x;
        for (int k = 0; k < x.outerSize(); ++k)
        {
            for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            {
                // spdlog::info("it.value() {}", it.value());
                h_x.push_back(it.value());
            }
        }

        if (h_x.size() == 6)
        {
            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(first_pose);

            pose.px += h_x[0];
            pose.py += h_x[1];
            pose.pz += h_x[2];
            pose.om += h_x[3];
            pose.fi += h_x[4];
            pose.ka += h_x[5];

            first_pose = affine_matrix_from_pose_tait_bryan(pose);
        }
    }

    std::vector<Eigen::Affine3d> trj; // = _intermediate_trajectory;
    trj.push_back(first_pose);

    for (int i = 1; i < _intermediate_trajectory.size(); i++)
    {
        auto update = _intermediate_trajectory[i - 1].inverse() * _intermediate_trajectory[i];
        first_pose = first_pose * update;
        trj.push_back(first_pose);
    }
    _intermediate_trajectory = trj;

    ///
    for (int i = 0; i < _intermediate_trajectory.size(); i++)
        _intermediate_trajectory[i].translation() += shift;

    intermediate_trajectory = _intermediate_trajectory;
    intermediate_trajectory_motion_model = _intermediate_trajectory;
}

// Struct to hold pre-computed TaitBryanPose with trigonometric values
struct TaitBryanPoseWithTrig
{
    TaitBryanPose pose;
    double sin_om, cos_om;
    double sin_fi, cos_fi;
    double sin_ka, cos_ka;

    TaitBryanPoseWithTrig(const TaitBryanPose& p)
        : pose(p)
        , sin_om(sin(p.om))
        , cos_om(cos(p.om))
        , sin_fi(sin(p.fi))
        , cos_fi(cos(p.fi))
        , sin_ka(sin(p.ka))
        , cos_ka(cos(p.ka))
    {
    }
};

// Helper to process indoor bucket contribution
static void add_indoor_hessian_contribution(
    const NDT::Bucket& indoor_bucket,
    const Eigen::Vector3d& point_source,
    const TaitBryanPoseWithTrig& pose_trig,
    const Eigen::Vector3d& viewport,
    const bool ablation_study_use_view_point_and_normal_vectors,
    const bool ablation_study_use_planarity,
    const bool ablation_study_use_norm,
    const std::vector<double>& table_buckets_nv,
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor>& out_AtPA,
    Eigen::Matrix<double, 6, 1>& out_AtPB,
    bool ablation_study_use_anisotropic_weighting)
{
    // Use precomputed cov_inverse from update_rgd
    const Eigen::Matrix3d& infm = indoor_bucket.cov_inverse;
    constexpr double threshold = 100000.0;

    if ((infm.array() > threshold).any() || (infm.array() < -threshold).any())
        return;

    // Buckets with < 3 points have normal_vector == Zero (default-initialized),
    // so dot product is 0 and this check passes - they still contribute to the Hessian.
    if (ablation_study_use_view_point_and_normal_vectors)
    {
        if (indoor_bucket.normal_vector.dot(viewport - indoor_bucket.mean) < 0)
            return;
    }

    const TaitBryanPose& pose_s = pose_trig.pose;

    Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPA;
    point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified_precomputed_trig(
        AtPA,
        pose_s.px,
        pose_s.py,
        pose_s.pz,
        pose_trig.sin_om,
        pose_trig.cos_om,
        pose_trig.sin_fi,
        pose_trig.cos_fi,
        pose_trig.sin_ka,
        pose_trig.cos_ka,
        point_source.x(),
        point_source.y(),
        point_source.z(),
        infm(0, 0),
        infm(0, 1),
        infm(0, 2),
        infm(1, 0),
        infm(1, 1),
        infm(1, 2),
        infm(2, 0),
        infm(2, 1),
        infm(2, 2));

    Eigen::Matrix<double, 6, 1> AtPB;
    point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified_precomputed_trig(
        AtPB,
        pose_s.px,
        pose_s.py,
        pose_s.pz,
        pose_trig.sin_om,
        pose_trig.cos_om,
        pose_trig.sin_fi,
        pose_trig.cos_fi,
        pose_trig.sin_ka,
        pose_trig.cos_ka,
        point_source.x(),
        point_source.y(),
        point_source.z(),
        infm(0, 0),
        infm(0, 1),
        infm(0, 2),
        infm(1, 0),
        infm(1, 1),
        infm(1, 2),
        infm(2, 0),
        infm(2, 1),
        infm(2, 2),
        indoor_bucket.mean.x(),
        indoor_bucket.mean.y(),
        indoor_bucket.mean.z());

    // Indoor uses both planarity AND norm weighting
    double planarity = 1.0;
    if (ablation_study_use_planarity)
    {
        // TODO: this can be precalculated during RGD update (and it's better to use closed-form solver)
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(indoor_bucket.cov, Eigen::ComputeEigenvectors);
        const auto eigen_values = eigen_solver.eigenvalues();
        const double ev1 = eigen_values.x();
        const double ev2 = eigen_values.y();
        const double ev3 = eigen_values.z();
        const double sum_ev = ev1 + ev2 + ev3;
        planarity = 1.0 - ((3.0 * ev1 / sum_ev) * (3.0 * ev2 / sum_ev) * (3.0 * ev3 / sum_ev));
    }
    const double norm = ablation_study_use_norm ? point_source.norm() : 1.0;
    const double w = std::min(planarity * norm, 10.0);

    if (ablation_study_use_planarity || ablation_study_use_norm)
    {
        AtPA *= w;
        AtPB *= w;
    }

    /////
    if (ablation_study_use_anisotropic_weighting)
    {
        double x = indoor_bucket.normal_vector.x();
        double y = indoor_bucket.normal_vector.y();
        double z = indoor_bucket.normal_vector.z();

        if (fabs(x) < 1.0 && fabs(y) < 1.0 && fabs(z) < 1.0)
        {
            int index_bucket_indoor = normal_vector_bucket_index(x, y, z);

            double w1 = table_buckets_nv[index_bucket_indoor];
            // std::cout << "w1: " << w1 << std::endl;
            if (w1 > 0.0)
            {
                AtPA /= w1;
                AtPB /= w1;
            }
            // std::cout <<"!";
        }
    }

    // int index_bucket_indoor = (indoor_bucket.normal_vector.x() + 1.0) * 0.5 * 255.0;

    // indoor_bucket.number_of_hits
    // indoor_bucket.numb
    /////

    out_AtPA += AtPA;
    out_AtPB += AtPB;
}

// Helper to process outdoor bucket contribution
static void add_outdoor_hessian_contribution(
    const NDT::Bucket& outdoor_bucket,
    const Eigen::Vector3d& point_source,
    const TaitBryanPoseWithTrig& pose_trig,
    const Eigen::Vector3d& viewport,
    const bool ablation_study_use_view_point_and_normal_vectors,
    const bool ablation_study_use_planarity,
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor>& out_AtPA,
    Eigen::Matrix<double, 6, 1>& out_AtPB,
    const std::vector<double>& table_buckets_nv_outdoor,
    bool ablation_study_use_anisotropic_weighting)
{
    // Use precomputed cov_inverse from update_rgd
    const Eigen::Matrix3d& infm = outdoor_bucket.cov_inverse;
    constexpr double threshold = 100000.0;

    if ((infm.array() > threshold).any() || (infm.array() < -threshold).any())
        return;

    // Buckets with < 3 points have normal_vector == Zero (default-initialized),
    // so dot product is 0 and this check passes - they still contribute to the Hessian.
    if (ablation_study_use_view_point_and_normal_vectors)
    {
        if (outdoor_bucket.normal_vector.dot(viewport - outdoor_bucket.mean) < 0)
            return;
    }

    const TaitBryanPose& pose_s = pose_trig.pose;

    Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPA;
    point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified_precomputed_trig(
        AtPA,
        pose_s.px,
        pose_s.py,
        pose_s.pz,
        pose_trig.sin_om,
        pose_trig.cos_om,
        pose_trig.sin_fi,
        pose_trig.cos_fi,
        pose_trig.sin_ka,
        pose_trig.cos_ka,
        point_source.x(),
        point_source.y(),
        point_source.z(),
        infm(0, 0),
        infm(0, 1),
        infm(0, 2),
        infm(1, 0),
        infm(1, 1),
        infm(1, 2),
        infm(2, 0),
        infm(2, 1),
        infm(2, 2));

    Eigen::Matrix<double, 6, 1> AtPB;
    point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified_precomputed_trig(
        AtPB,
        pose_s.px,
        pose_s.py,
        pose_s.pz,
        pose_trig.sin_om,
        pose_trig.cos_om,
        pose_trig.sin_fi,
        pose_trig.cos_fi,
        pose_trig.sin_ka,
        pose_trig.cos_ka,
        point_source.x(),
        point_source.y(),
        point_source.z(),
        infm(0, 0),
        infm(0, 1),
        infm(0, 2),
        infm(1, 0),
        infm(1, 1),
        infm(1, 2),
        infm(2, 0),
        infm(2, 1),
        infm(2, 2),
        outdoor_bucket.mean.x(),
        outdoor_bucket.mean.y(),
        outdoor_bucket.mean.z());

    // Outdoor uses ONLY planarity weighting (no norm)
    if (ablation_study_use_planarity)
    {
        // TODO: this can be precalculated during RGD update (and it's better to use closed-form solver)
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(outdoor_bucket.cov, Eigen::ComputeEigenvectors);
        const auto eigen_values = eigen_solver.eigenvalues();
        const double ev1 = eigen_values.x();
        const double ev2 = eigen_values.y();
        const double ev3 = eigen_values.z();
        const double sum_ev = ev1 + ev2 + ev3;
        const double planarity = 1.0 - ((3.0 * ev1 / sum_ev) * (3.0 * ev2 / sum_ev) * (3.0 * ev3 / sum_ev));
        AtPA *= planarity;
        AtPB *= planarity;
    }

    if (ablation_study_use_anisotropic_weighting)
    {
        double x = outdoor_bucket.normal_vector.x();
        double y = outdoor_bucket.normal_vector.y();
        double z = outdoor_bucket.normal_vector.z();

        if (fabs(x) < 1.0 && fabs(y) < 1.0 && fabs(z) < 1.0)
        {
            int index_bucket_outdoor = normal_vector_bucket_index(x, y, z);

            double w1 = table_buckets_nv_outdoor[index_bucket_outdoor];
            // std::cout << "w1: " << w1 << std::endl;
            if (w1 > 0.0)
            {
                AtPA /= w1;
                AtPB /= w1;
            }
            // std::cout <<"!";
        }
    }

    out_AtPA += AtPA;
    out_AtPB += AtPB;
}

// Unified hessian function that handles indoor and optionally outdoor contributions. The point's buckets come from
// lookup_point_buckets(): null when out of range, not found, or (outdoor) not used.
static void compute_hessian(
    const Point3Di& point,
    const PointBuckets& buckets,
    const std::vector<Eigen::Affine3d>& trajectory,
    const std::vector<TaitBryanPoseWithTrig>& tait_bryan_poses,
    const bool ablation_study_use_view_point_and_normal_vectors,
    const bool ablation_study_use_planarity,
    const bool ablation_study_use_norm,
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor>& out_AtPA,
    Eigen::Matrix<double, 6, 1>& out_AtPB,
    const bool& ablation_study_use_threshold_outer_rgd,
    const double& convergence_result,
    const double& convergence_delta_threshold_outer_rgd,
    const std::vector<double>& table_buckets_nv_indoor,
    const std::vector<double>& table_buckets_nv_outdoor,
    bool ablation_study_use_anisotropic_weighting)
{
    if (!buckets.indoor && !buckets.outdoor)
        return;

    const Eigen::Vector3d& point_source = point.point;
    const TaitBryanPoseWithTrig& pose_trig = tait_bryan_poses[point.index_pose];
    const Eigen::Vector3d viewport = trajectory[point.index_pose].translation();

    // Indoor contribution
    if (const NDT::Bucket* indoor = buckets.indoor)
    {
        if (indoor->number_of_points != -1 && indoor->number_of_hits < 20)
        {
            add_indoor_hessian_contribution(
                *indoor,
                point_source,
                pose_trig,
                viewport,
                ablation_study_use_view_point_and_normal_vectors,
                ablation_study_use_planarity,
                ablation_study_use_norm,
                table_buckets_nv_indoor,
                out_AtPA,
                out_AtPB,
                ablation_study_use_anisotropic_weighting);
        }
    }

    // Outdoor contribution (only when hierarchical mode and range >= 5.0)

    bool check_threshold_outdoor_rgd = true;
    if (ablation_study_use_threshold_outer_rgd)
    {
        // const bool ablation_study_use_threshold_outer,
        // const double convergence_delta_threshold_outer_rgd,
        // const double convergence_result)

        // janusz

        if (convergence_result > convergence_delta_threshold_outer_rgd)
        {
            check_threshold_outdoor_rgd = false;
        }
    }

    if (const NDT::Bucket* outdoor = buckets.outdoor; outdoor && check_threshold_outdoor_rgd)
    {
        if (outdoor->number_of_points != -1 && outdoor->number_of_hits < 20)
        {
            add_outdoor_hessian_contribution(
                *outdoor,
                point_source,
                pose_trig,
                viewport,
                ablation_study_use_view_point_and_normal_vectors,
                ablation_study_use_planarity,
                out_AtPA,
                out_AtPB,
                table_buckets_nv_outdoor,
                ablation_study_use_anisotropic_weighting);
        }
    }
}

void optimize_lidar_odometry(
    std::vector<Point3Di>& intermediate_points,
    const std::vector<PointBuckets>& point_buckets,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    std::vector<Eigen::Affine3d>& intermediate_trajectory_motion_model,
    bool multithread,
    double& delta,
    double lm_factor,
    TaitBryanPose motion_model_correction,
    double lidar_odometry_motion_model_x_1_sigma_m,
    double lidar_odometry_motion_model_y_1_sigma_m,
    double lidar_odometry_motion_model_z_1_sigma_m,
    double lidar_odometry_motion_model_om_1_sigma_deg,
    double lidar_odometry_motion_model_fi_1_sigma_deg,
    double lidar_odometry_motion_model_ka_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_x_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_y_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_z_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_om_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg,
    bool ablation_study_use_planarity,
    bool ablation_study_use_norm,
    bool ablation_study_use_view_point_and_normal_vectors,
    bool ablation_study_use_anisotropic_weighting,
    const bool& ablation_study_use_threshold_outer_rgd,
    const double& convergence_result,
    const double& convergence_delta_threshold_outer_rgd,
    const std::vector<double>& table_buckets_nv_indoor,
    const std::vector<double>& table_buckets_nv_outdoor,
    LidarOdometryHessianChunks& hessian_chunks)
{
    HDMAP_ZONE_SCOPE("optimize_lidar_odometry");
    HDMAP_ZONE_BEGIN(pre_hessian, "pre_hessian");
    double sigma_motion_model_om = lidar_odometry_motion_model_om_1_sigma_deg * DEG_TO_RAD;
    double sigma_motion_model_fi = lidar_odometry_motion_model_fi_1_sigma_deg * DEG_TO_RAD;
    double sigma_motion_model_ka = lidar_odometry_motion_model_ka_1_sigma_deg * DEG_TO_RAD;

    double w_motion_model_om = 1.0 / (sigma_motion_model_om * sigma_motion_model_om);
    double w_motion_model_fi = 1.0 / (sigma_motion_model_fi * sigma_motion_model_fi);
    double w_motion_model_ka = 1.0 / (sigma_motion_model_ka * sigma_motion_model_ka);

    double w_motion_model_x = 1.0 / (lidar_odometry_motion_model_x_1_sigma_m * lidar_odometry_motion_model_x_1_sigma_m);
    double w_motion_model_y = 1.0 / (lidar_odometry_motion_model_y_1_sigma_m * lidar_odometry_motion_model_y_1_sigma_m);
    double w_motion_model_z = 1.0 / (lidar_odometry_motion_model_z_1_sigma_m * lidar_odometry_motion_model_z_1_sigma_m);

    std::vector<Eigen::Triplet<double>> tripletListA;
    std::vector<Eigen::Triplet<double>> tripletListP;
    std::vector<Eigen::Triplet<double>> tripletListB;

    tripletListA.reserve(6);
    tripletListP.reserve(6);
    tripletListB.reserve(6);

    Eigen::MatrixXd AtPAndt(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    AtPAndt.setZero();
    Eigen::MatrixXd AtPBndt(intermediate_trajectory.size() * 6, 1);
    AtPBndt.setZero();

    // Pre-compute TaitBryanPose conversions with sin/cos for all trajectory poses
    std::vector<TaitBryanPoseWithTrig> tait_bryan_poses;
    tait_bryan_poses.reserve(intermediate_trajectory.size());
    for (const auto& pose : intermediate_trajectory)
        tait_bryan_poses.emplace_back(pose_tait_bryan_from_affine_matrix(pose));

    HDMAP_ZONE_END(pre_hessian);

    HDMAP_ZONE_BEGIN(hessian_compute, "hessian_compute");
    const size_t num_points = intermediate_points.size();
    const size_t num_poses = intermediate_trajectory.size();

    using Mat6x6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
    using Vec6x1 = Eigen::Matrix<double, 6, 1>;

    constexpr size_t NUM_CHUNKS = 64; // must be >= max number of CPU cores
    const size_t num_chunks = std::min(NUM_CHUNKS, num_points);
    const size_t chunk_size = (num_points + num_chunks - 1) / num_chunks;

    // Per-chunk per-pose accumulators: chunk_AtPA[chunk][pose]
    HDMAP_ZONE_BEGIN(hessian_alloc, "hessian_alloc");
    std::vector<std::vector<Mat6x6>>& chunk_AtPA = hessian_chunks.AtPA;
    std::vector<std::vector<Vec6x1>>& chunk_AtPB = hessian_chunks.AtPB;
    chunk_AtPA.resize(num_chunks);
    chunk_AtPB.resize(num_chunks);
    for (size_t c = 0; c < num_chunks; ++c)
    {
        chunk_AtPA[c].resize(num_poses);
        chunk_AtPB[c].resize(num_poses);
    }
    HDMAP_ZONE_END(hessian_alloc);

    // table_buckets_nv.resize(256 * 256 * 256, 0.0);

    /*for(int i = 0; i < buckets_indoor.size(); i++)
    {
        const auto& bucket = buckets_indoor[i];
        //const int idx = static_cast<int>(bucket.x) + static_cast<int>(bucket.y) * 256 + static_cast<int>(bucket.z) * 256 * 256;

        double x = bucket.normal_vector.x();
        double y = bucket.normal_vector.y();
        double z = bucket.normal_vector.z();

        if (fabs(x) < 1.0 && fabs(y) < 1.0 && fabs(z) < 1.0)
        {
            int index_bucket_indoor = (x + 1.0) * 0.5 * 256.0 + (y + 1.0) * 0.5 * 256.0 * 256.0 + (z + 1.0) * 0.5 * 256.0 * 256.0 * 256.0;
            table_buckets_nv[index_bucket_indoor] += 1.0;
        }
    }*/

    // Each chunk processes a fixed range of points and accumulates into its own
    // per-pose matrices. Fixed chunk boundaries guarantee identical accumulation
    // order for both ST and MT paths.
    auto process_chunk = [&](size_t chunk)
    {
        const size_t begin = chunk * chunk_size;
        const size_t end = std::min(begin + chunk_size, num_points);

        for (size_t p = 0; p < num_poses; ++p)
        {
            chunk_AtPA[chunk][p].setZero();
            chunk_AtPB[chunk][p].setZero();
        }

        for (size_t i = begin; i < end; ++i)
        {
            const int pose = intermediate_points[i].index_pose;
            compute_hessian(
                intermediate_points[i],
                point_buckets[i],
                intermediate_trajectory,
                tait_bryan_poses,
                ablation_study_use_view_point_and_normal_vectors,
                ablation_study_use_planarity,
                ablation_study_use_norm,
                chunk_AtPA[chunk][pose],
                chunk_AtPB[chunk][pose],
                ablation_study_use_threshold_outer_rgd,
                convergence_result,
                convergence_delta_threshold_outer_rgd,
                table_buckets_nv_indoor,
                table_buckets_nv_outdoor,
                ablation_study_use_anisotropic_weighting);
        }
    };

    if (multithread)
        tbb::parallel_for(size_t(0), num_chunks, process_chunk);
    else
        for (size_t c = 0; c < num_chunks; ++c)
            process_chunk(c);

    // Reduce chunk accumulators in fixed order
    HDMAP_ZONE_BEGIN(hessian_sum, "hessian_sum");
    for (size_t chunk = 0; chunk < num_chunks; ++chunk)
    {
        for (size_t p = 0; p < num_poses; ++p)
        {
            const int c = p * 6;
            AtPAndt.block<6, 6>(c, c) += chunk_AtPA[chunk][p];
            AtPBndt.block<6, 1>(c, 0) -= chunk_AtPB[chunk][p];
        }
    }
    HDMAP_ZONE_END(hessian_sum);
    HDMAP_ZONE_END(hessian_compute);

    HDMAP_ZONE_BEGIN(post_hessian, "post_hessian");
    std::vector<std::pair<int, int>> odo_edges;
    odo_edges.reserve(intermediate_trajectory.size() > 0 ? intermediate_trajectory.size() - 1 : 0);
    for (size_t i = 1; i < intermediate_trajectory.size(); i++)
        odo_edges.emplace_back(i - 1, i);

    std::vector<TaitBryanPose> poses;
    std::vector<TaitBryanPose> poses_desired;
    poses.reserve(intermediate_trajectory.size());
    poses_desired.reserve(intermediate_trajectory_motion_model.size());

    for (size_t i = 0; i < intermediate_trajectory.size(); i++)
        poses.push_back(pose_tait_bryan_from_affine_matrix(intermediate_trajectory[i]));

    for (size_t i = 0; i < intermediate_trajectory_motion_model.size(); i++)
        poses_desired.push_back(pose_tait_bryan_from_affine_matrix(intermediate_trajectory_motion_model[i]));

    for (size_t i = 0; i < odo_edges.size(); i++)
    {
        Eigen::Matrix<double, 6, 1> relative_pose_measurement_odo;
        relative_pose_tait_bryan_wc_case1_simplified_1(
            relative_pose_measurement_odo,
            poses_desired[odo_edges[i].first].px,
            poses_desired[odo_edges[i].first].py,
            poses_desired[odo_edges[i].first].pz,
            poses_desired[odo_edges[i].first].om,
            poses_desired[odo_edges[i].first].fi,
            poses_desired[odo_edges[i].first].ka,
            poses_desired[odo_edges[i].second].px,
            poses_desired[odo_edges[i].second].py,
            poses_desired[odo_edges[i].second].pz,
            poses_desired[odo_edges[i].second].om,
            poses_desired[odo_edges[i].second].fi,
            poses_desired[odo_edges[i].second].ka);

        // relative_pose_measurement_odo(2, 0) += 0.01;

        // Eigen::Vector3d relative(relative_pose_measurement_odo(0, 0), relative_pose_measurement_odo(1, 0),
        // relative_pose_measurement_odo(2, 0));

        // relative_pose_measurement_odo(2, 0) += relative.norm() * sin(poses_desired[odo_edges[i].first].fi);
        // TaitBryanPose relative_pose_measurement_odo
        // relative_pose_measurement_odo(2, 0) += 0.01;
        relative_pose_measurement_odo(3, 0) += motion_model_correction.om * DEG_TO_RAD;
        relative_pose_measurement_odo(4, 0) += motion_model_correction.fi * DEG_TO_RAD;
        relative_pose_measurement_odo(5, 0) += motion_model_correction.ka * DEG_TO_RAD;

        Eigen::Matrix<double, 12, 12> AtPAodo;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPA_simplified(
            AtPAodo,
            poses[odo_edges[i].first].px,
            poses[odo_edges[i].first].py,
            poses[odo_edges[i].first].pz,
            poses[odo_edges[i].first].om,
            poses[odo_edges[i].first].fi,
            poses[odo_edges[i].first].ka,
            poses[odo_edges[i].second].px,
            poses[odo_edges[i].second].py,
            poses[odo_edges[i].second].pz,
            poses[odo_edges[i].second].om,
            poses[odo_edges[i].second].fi,
            poses[odo_edges[i].second].ka,
            // 1000000,
            //  10000000000,
            //  10000000000,
            w_motion_model_x,
            w_motion_model_y,
            w_motion_model_z,
            w_motion_model_om * cauchy(relative_pose_measurement_odo(3, 0), 1), // 100000000, // ToDo????
            w_motion_model_fi * cauchy(relative_pose_measurement_odo(4, 0), 1), // 100000000, //
            w_motion_model_ka * cauchy(relative_pose_measurement_odo(5, 0), 1)); // 100000000);
        Eigen::Matrix<double, 12, 1> AtPBodo;
        relative_pose_obs_eq_tait_bryan_wc_case1_AtPB_simplified(
            AtPBodo,
            poses[odo_edges[i].first].px,
            poses[odo_edges[i].first].py,
            poses[odo_edges[i].first].pz,
            poses[odo_edges[i].first].om,
            poses[odo_edges[i].first].fi,
            poses[odo_edges[i].first].ka,
            poses[odo_edges[i].second].px,
            poses[odo_edges[i].second].py,
            poses[odo_edges[i].second].pz,
            poses[odo_edges[i].second].om,
            poses[odo_edges[i].second].fi,
            poses[odo_edges[i].second].ka,
            relative_pose_measurement_odo(0, 0),
            relative_pose_measurement_odo(1, 0),
            relative_pose_measurement_odo(2, 0),
            relative_pose_measurement_odo(3, 0),
            relative_pose_measurement_odo(4, 0),
            relative_pose_measurement_odo(5, 0),
            // 1000000,
            //  10000000000,
            //  10000000000,
            w_motion_model_x,
            w_motion_model_y,
            w_motion_model_z,
            w_motion_model_om * cauchy(relative_pose_measurement_odo(3, 0), 1), // 100000000, //
            w_motion_model_fi * cauchy(relative_pose_measurement_odo(4, 0), 1), // 100000000, //
            w_motion_model_ka * cauchy(relative_pose_measurement_odo(5, 0), 1));

        int ic_1 = odo_edges[i].first * 6;
        int ic_2 = odo_edges[i].second * 6;

        for (int row = 0; row < 6; row++)
        {
            for (int col = 0; col < 6; col++)
            {
                AtPAndt(ic_1 + row, ic_1 + col) += AtPAodo(row, col);
                AtPAndt(ic_1 + row, ic_2 + col) += AtPAodo(row, col + 6);
                AtPAndt(ic_2 + row, ic_1 + col) += AtPAodo(row + 6, col);
                AtPAndt(ic_2 + row, ic_2 + col) += AtPAodo(row + 6, col + 6);
            }
        }

        for (int row = 0; row < 6; row++)
        {
            AtPBndt(ic_1 + row, 0) -= AtPBodo(row, 0);
            AtPBndt(ic_2 + row, 0) -= AtPBodo(row + 6, 0);
        }
    }

    int ic = 0;
    int ir = tripletListB.size();
    tripletListA.emplace_back(ir, ic * 6 + 0, 1);
    tripletListA.emplace_back(ir + 1, ic * 6 + 1, 1);
    tripletListA.emplace_back(ir + 2, ic * 6 + 2, 1);
    tripletListA.emplace_back(ir + 3, ic * 6 + 3, 1);
    tripletListA.emplace_back(ir + 4, ic * 6 + 4, 1);
    tripletListA.emplace_back(ir + 5, ic * 6 + 5, 1);

    tripletListP.emplace_back(
        ir, ir, 1.0 / (lidar_odometry_motion_model_fix_origin_x_1_sigma_m * lidar_odometry_motion_model_fix_origin_x_1_sigma_m));
    tripletListP.emplace_back(
        ir + 1, ir + 1, 1.0 / (lidar_odometry_motion_model_fix_origin_y_1_sigma_m * lidar_odometry_motion_model_fix_origin_y_1_sigma_m));
    tripletListP.emplace_back(
        ir + 2, ir + 2, 1.0 / (lidar_odometry_motion_model_fix_origin_z_1_sigma_m * lidar_odometry_motion_model_fix_origin_z_1_sigma_m));
    tripletListP.emplace_back(
        ir + 3,
        ir + 3,
        1.0 / (lidar_odometry_motion_model_fix_origin_om_1_sigma_deg * lidar_odometry_motion_model_fix_origin_om_1_sigma_deg));
    tripletListP.emplace_back(
        ir + 4,
        ir + 4,
        1.0 / (lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg * lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg));
    tripletListP.emplace_back(
        ir + 5,
        ir + 5,
        1.0 / (lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg * lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg));

    tripletListB.emplace_back(ir, 0, 0);
    tripletListB.emplace_back(ir + 1, 0, 0);
    tripletListB.emplace_back(ir + 2, 0, 0);
    tripletListB.emplace_back(ir + 3, 0, 0);
    tripletListB.emplace_back(ir + 4, 0, 0);
    tripletListB.emplace_back(ir + 5, 0, 0);

    Eigen::SparseMatrix<double> matA(tripletListB.size(), intermediate_trajectory.size() * 6);
    Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
    Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

    matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
    matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
    matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

    Eigen::SparseMatrix<double> AtPA(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    Eigen::SparseMatrix<double> AtPB(intermediate_trajectory.size() * 6, 1);

    {
        Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
        AtPA = (AtP)*matA;
        AtPB = (AtP)*matB;
    }

    tripletListA.clear();
    tripletListP.clear();
    tripletListB.clear();

    AtPA += AtPAndt.sparseView();
    AtPB += AtPBndt.sparseView();

    Eigen::SparseMatrix<double> AtPA_I(intermediate_trajectory.size() * 6, intermediate_trajectory.size() * 6);
    AtPA_I.setIdentity();
    AtPA_I *= lm_factor;
    AtPA += (AtPA_I);

    Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
    Eigen::SparseMatrix<double> x = solver.solve(AtPB);
    std::vector<double> h_x;
    h_x.reserve(intermediate_trajectory.size() * 6);

    for (int k = 0; k < x.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            h_x.push_back(it.value());

    delta = 1000000.0;
    if (h_x.size() == 6 * intermediate_trajectory.size())
    {
        int counter = 0;

        for (size_t i = 0; i < intermediate_trajectory.size(); i++)
        {
            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(intermediate_trajectory[i]);
            TaitBryanPose prev_pose = pose_tait_bryan_from_affine_matrix(intermediate_trajectory_motion_model[i]);
            pose.px += h_x[counter++];
            pose.py += h_x[counter++];
            pose.pz += h_x[counter++];
            pose.om += h_x[counter++];
            pose.fi += h_x[counter++];
            pose.ka += h_x[counter++];

            Eigen::Vector3d p1(prev_pose.px, prev_pose.py, prev_pose.pz);
            Eigen::Vector3d p2(pose.px, pose.py, pose.pz);

            // spdlog::info("(p1 - p2).norm() {}", (p1 - p2).norm());

            if ((p1 - p2).norm() < 1.0)
                intermediate_trajectory[i] = affine_matrix_from_pose_tait_bryan(pose);
            else
                spdlog::warn("big jump on trajectory: {}", (p1 - p2).norm());
        }
        delta = 0.0;
        for (int i = 0; i < h_x.size(); i++)
            delta += sqrt(h_x[i] * h_x[i]);
    }
    HDMAP_ZONE_END(post_hessian);
    return;
}

void align_to_reference(
    NDT::GridParameters& rgd_params, std::vector<Point3Di>& initial_points, Eigen::Affine3d& m_g, NDTBucketMapType& reference_buckets)
{
    Eigen::SparseMatrix<double> AtPAndt(6, 6);
    Eigen::SparseMatrix<double> AtPBndt(6, 1);

    Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

    for (int i = 0; i < initial_points.size(); i += 1)
    {
        Eigen::Vector3d point_global = m_g * initial_points[i].point;
        auto index_of_bucket = get_rgd_index_3d(point_global, b);

        if (!reference_buckets.contains(index_of_bucket))
            continue;

        Eigen::Matrix3d infm = reference_buckets[index_of_bucket].cov.inverse();

        constexpr double threshold = 10000.0;

        if ((infm.array() > threshold).any())
            continue;

        if ((infm.array() < -threshold).any())
            continue;

        const Eigen::Affine3d& m_pose = m_g;
        const Eigen::Vector3d& p_s = initial_points[i].point;
        const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);

        Eigen::Matrix<double, 6, 6, Eigen::RowMajor> AtPA;
        point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified(
            AtPA,
            pose_s.px,
            pose_s.py,
            pose_s.pz,
            pose_s.om,
            pose_s.fi,
            pose_s.ka,
            p_s.x(),
            p_s.y(),
            p_s.z(),
            infm(0, 0),
            infm(0, 1),
            infm(0, 2),
            infm(1, 0),
            infm(1, 1),
            infm(1, 2),
            infm(2, 0),
            infm(2, 1),
            infm(2, 2));

        Eigen::Matrix<double, 6, 1> AtPB;
        point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified(
            AtPB,
            pose_s.px,
            pose_s.py,
            pose_s.pz,
            pose_s.om,
            pose_s.fi,
            pose_s.ka,
            p_s.x(),
            p_s.y(),
            p_s.z(),
            infm(0, 0),
            infm(0, 1),
            infm(0, 2),
            infm(1, 0),
            infm(1, 1),
            infm(1, 2),
            infm(2, 0),
            infm(2, 1),
            infm(2, 2),
            reference_buckets[index_of_bucket].mean.x(),
            reference_buckets[index_of_bucket].mean.y(),
            reference_buckets[index_of_bucket].mean.z());

        int c = 0;

        for (int row = 0; row < 6; row++)
            for (int col = 0; col < 6; col++)
                AtPAndt.coeffRef(c + row, c + col) += AtPA(row, col);

        for (int row = 0; row < 6; row++)
            AtPBndt.coeffRef(c + row, 0) -= AtPB(row, 0);
    }

    AtPAndt.coeffRef(0, 0) += 10000.0;
    AtPAndt.coeffRef(1, 1) += 10000.0;
    AtPAndt.coeffRef(2, 2) += 10000.0;
    AtPAndt.coeffRef(3, 3) += 10000.0;
    AtPAndt.coeffRef(4, 4) += 10000.0;
    AtPAndt.coeffRef(5, 5) += 10000.0;

    Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPAndt);
    Eigen::SparseMatrix<double> x = solver.solve(AtPBndt);
    std::vector<double> h_x;
    for (int k = 0; k < x.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            h_x.push_back(it.value());

    if (h_x.size() == 6)
    {
        int counter = 0;
        TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(m_g);
        pose.px += h_x[counter++];
        pose.py += h_x[counter++];
        pose.pz += h_x[counter++];
        pose.om += h_x[counter++];
        pose.fi += h_x[counter++];
        pose.ka += h_x[counter++];
        m_g = affine_matrix_from_pose_tait_bryan(pose);
    }
    else
        spdlog::warn("align_to_reference FAILED");
}

bool initialize_lidar_odometry(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    LookupStats& lookup_stats)
{
    HDMAP_ZONE_SCOPE("initialize_lidar_odometry");

    bool debug = false;
    bool debug2 = true;

    HDMAP_ZONE_SCOPE("compute_step_2");

    if (worker_data.size() != 0)
    {
        Eigen::Affine3d m_last = params.m_g;
        auto tmp = worker_data[0].intermediate_trajectory;

        worker_data[0].intermediate_trajectory[0] = m_last;
        for (int k = 1; k < tmp.size(); k++)
        {
            Eigen::Affine3d m_update = tmp[k - 1].inverse() * tmp[k];
            m_last = m_last * m_update;
            worker_data[0].intermediate_trajectory[k] = m_last;
        }
        worker_data[0].intermediate_trajectory_motion_model = worker_data[0].intermediate_trajectory;

        auto pp = params.initial_points;
        for (int i = 0; i < pp.size(); i++)
            pp[i].point = params.m_g * pp[i].point;

        if (params.reference_points.empty()) // the map of a previous run in this process; a loaded reference map stays
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);
            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            params.buckets_indoor.clear();
            params.buckets_outdoor.clear();
        }
        if (params.ablation_study_use_hierarchical_rgd)
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            update_rgd_hierarchy(
                params.in_out_params_indoor,
                params.buckets_indoor,
                pp,
                params.m_g.translation(),
                params.in_out_params_outdoor,
                params.buckets_outdoor,
                lookup_stats);
        }
        else
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            ++params.buckets_indoor_revision;
            update_rgd(params.in_out_params_indoor, params.buckets_indoor, pp, params.m_g.translation(), &lookup_stats.indoor_lookups);
        }

        if (params.save_preview_point_clouds && !fs::exists(params.working_directory_preview))
        {
            spdlog::info("Creating folder: {}", params.working_directory_preview);
            fs::create_directory(params.working_directory_preview);
        }
    }
    else
    {
        return false;
    }

    return true;
}

bool process_worker_step_1(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure)
{
    HDMAP_ZONE_SCOPE("process_worker_step_1");

    {
        static int last_logged_method = -2;
        int current_state = params.use_imu_preintegration ? params.imu_preintegration_method : -1;
        if (current_state != last_logged_method)
        {
            if (params.use_imu_preintegration)
            {
                auto method = static_cast<PreintegrationMethod>(params.imu_preintegration_method);
                spdlog::info("IMU preintegration enabled with method: {}", to_string(method));
            }
            else
            {
                spdlog::info("IMU preintegration disabled");
            }
            last_logged_method = current_state;
        }
    }

    if (i > 1 && params.lidar_only_odometry)
    {
        // No IMU to follow (e.g. a synthetic stationary one): carry the previous
        // window's motion -- rotation as well as translation, both in its body
        // frame -- forward at constant velocity. The prediction is also the
        // motion-model target, so the optimizer expects the current turn rate to
        // continue rather than no rotation at all. Assumes evenly spaced nodes, as
        // a synthetic IMU stream provides.
        const auto& prev = prev_worker_data.intermediate_trajectory;
        const Eigen::Affine3d delta = prev.front().inverse() * prev.back();
        const Eigen::AngleAxisd rotation(delta.linear());
        const double steps = static_cast<double>(prev.size() - 1);

        Eigen::Affine3d step = Eigen::Affine3d::Identity();
        if (delta.translation().norm() > 1.0 || rotation.angle() > 30.0 * DEG_TO_RAD)
        {
            spdlog::warn(
                "lidar_only_odometry: previous window moved {:.2f} m / {:.1f} deg, predicting no motion instead",
                delta.translation().norm(),
                rotation.angle() * RAD_TO_DEG);
        }
        else if (steps > 0)
        {
            step.linear() = Eigen::AngleAxisd(rotation.angle() / steps, rotation.axis()).toRotationMatrix();
            step.translation() = delta.translation() / steps;
        }

        std::vector<Eigen::Affine3d> new_trajectory;
        new_trajectory.reserve(worker_data.intermediate_trajectory.size());
        Eigen::Affine3d current_node = prev.back();
        for (size_t tr = 0; tr < worker_data.intermediate_trajectory.size(); tr++)
        {
            if (tr > 0)
                current_node = current_node * step;
            new_trajectory.push_back(current_node);
            worker_data.intermediate_trajectory_prediction.push_back(current_node);
        }

        worker_data.imu_prediction_vector = new_trajectory.back().translation() - new_trajectory.front().translation();
        worker_data.intermediate_trajectory = new_trajectory;
        worker_data.intermediate_trajectory_motion_model = new_trajectory;
        return true;
    }

    Eigen::Vector3d mean_shift(0.0, 0.0, 0.0);
    if (i > 1 && params.use_motion_from_previous_step)
    {
        std::vector<Eigen::Affine3d> new_trajectory;
        Eigen::Affine3d current_node = prev_worker_data.intermediate_trajectory[prev_worker_data.intermediate_trajectory.size() - 1];
        new_trajectory.push_back(current_node);

        worker_data.intermediate_trajectory_prediction.push_back(current_node);

        for (int tr = 1; tr < worker_data.intermediate_trajectory.size(); tr++)
        {
            auto update = worker_data.intermediate_trajectory[tr - 1].inverse() * worker_data.intermediate_trajectory[tr];
            current_node = current_node * update;
            // current_node.linear() = //worker_data[i].intermediate_trajectory[tr].linear();
            // current_node.translation() += mean_shift;
            new_trajectory.push_back(current_node);

            worker_data.intermediate_trajectory_prediction.push_back(current_node);
        }

        // preintegration imu
        //  imu preintegration style mean shift computation
        //  mean_shift <- foo(worker_data[i].raw_imu_data)
        //
        /*for (int k = 0; k < worker_data[i].raw_imu_data.size(); k++)
        {
            std::cout << std::setprecision(20);
            std::cout << worker_data[i].raw_imu_data[k].timestamp << " "
                      << worker_data[i].raw_imu_data[k].accelerometers.x() << " "
                      << worker_data[i].raw_imu_data[k].accelerometers.y() << " "
                      << worker_data[i].raw_imu_data[k].accelerometers.z() << " " << worker_data[i].raw_imu_data[k].guroscopes.x()
                      << " " << worker_data[i].raw_imu_data[k].guroscopes.y() << " "
                      << worker_data[i].raw_imu_data[k].guroscopes.z() << std::endl;

            // mean_shift += worker_data[i].raw_imu_data[k].delta_position;
        }*/

        // mean_shift = worker_data[i - 1].intermediate_trajectory[0].translation() - worker_data[i -
        // 2].intermediate_trajectory[worker_data[i - 2].intermediate_trajectory.size() - 1].translation(); mean_shift /=
        // ((worker_data[i - 2].intermediate_trajectory.size()) - 2);

        if (params.use_imu_preintegration)
        {
            IntegrationParams imu_params;
            imu_params.use_vqf = params.use_vqf;
            imu_params.fusion_gain = params.fusion_gain;
            if (params.fusionConventionEnu)
                imu_params.fusion_convention = AhrsConvention::ENU;
            else if (params.fusionConventionNed)
                imu_params.fusion_convention = AhrsConvention::NED;
            else
                imu_params.fusion_convention = AhrsConvention::NWU;
            imu_params.gyro_bias_dps = params.estimated_gyro_bias_dps;
            auto method = static_cast<PreintegrationMethod>(params.imu_preintegration_method);

            // Compute IMU time span for velocity estimation
            double total_imu_time = 0.0;
            if (worker_data.raw_imu_data.size() >= 2)
                total_imu_time = worker_data.raw_imu_data.back().timestamp - worker_data.raw_imu_data.front().timestamp;

            if (total_imu_time > 0.0)
            {
                bool uses_ahrs_velocity =
                    (method == PreintegrationMethod::euler_gravity_ahrs_vel ||
                     method == PreintegrationMethod::trapezoidal_gravity_ahrs_vel ||
                     method == PreintegrationMethod::kalman_gravity_ahrs_vel);

                if (uses_ahrs_velocity)
                {
                    // Methods 5-7: SM-independent velocity
                    // Direction from VQF AHRS, speed from motion model displacement
                    Eigen::Vector3d prev_mm_displacement = prev_worker_data.intermediate_trajectory_motion_model.back().translation() -
                        prev_worker_data.intermediate_trajectory_motion_model.front().translation();
                    double speed = prev_mm_displacement.norm() / total_imu_time;

                    Eigen::Vector3d forward_global = worker_data.intermediate_trajectory[0].linear() * Eigen::Vector3d(1, 0, 0);
                    forward_global.z() = 0;
                    if (forward_global.norm() > 1e-6)
                        imu_params.initial_velocity = forward_global.normalized() * speed;
                    else
                        imu_params.initial_velocity = Eigen::Vector3d::Zero();
                }
                else
                {
                    // Methods 0-4: velocity from previous SM trajectory
                    Eigen::Vector3d prev_displacement = prev_worker_data.intermediate_trajectory.back().translation() -
                        prev_prev_worker_data.intermediate_trajectory.back().translation();
                    imu_params.initial_velocity = prev_displacement / total_imu_time;
                }
            }

            mean_shift = ImuPreintegration::create_and_preintegrate(
                method, worker_data.raw_imu_data, new_trajectory, imu_params, buildVQFParams(params));
        }
        else
        {
            // No preintegration: simple velocity from previous two workers
            mean_shift = (prev_worker_data.intermediate_trajectory.back().translation() -
                          prev_prev_worker_data.intermediate_trajectory.back().translation()) /
                static_cast<double>(prev_worker_data.intermediate_trajectory.size());
        }

        if (mean_shift.norm() > 1.0)
        {
            spdlog::warn("mean_shift.norm() > 1.0, resetting to zero (was: {})", mean_shift.norm());
            mean_shift = Eigen::Vector3d(0.0, 0.0, 0.0);
        }

        // Store prediction vector for visualization (total displacement over worker)
        worker_data.imu_prediction_vector = mean_shift * static_cast<double>(new_trajectory.size());

        for (int tr = 0; tr < new_trajectory.size(); tr++)
        {
            new_trajectory[tr].translation() += mean_shift * tr;
        }

        worker_data.intermediate_trajectory = new_trajectory;
        worker_data.intermediate_trajectory_motion_model = new_trajectory;
    }

    return true;
}

bool process_worker_step_2(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure,
    std::vector<Point3Di>& intermediate_points)
{
    HDMAP_ZONE_SCOPE("process_worker_step_2");

    bool add_pitch_roll_constraint = false;

    if (params.use_robust_and_accurate_lidar_odometry)
    {
        std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

        auto tr = worker_data.intermediate_trajectory;
        auto trmm = worker_data.intermediate_trajectory_motion_model;

        auto firstm = tr[0];

        for (auto& t : tr)
            t.translation() -= firstm.translation();

        for (auto& t : trmm)
            t.translation() -= firstm.translation();

        NDT::GridParameters rgd_params_sc;

        rgd_params_sc.resolution_X = params.distance_bucket;
        rgd_params_sc.resolution_Y = params.polar_angle_deg;
        rgd_params_sc.resolution_Z = params.azimutal_angle_deg;

        std::vector<Point3Di> points_local_sf;
        std::vector<Point3Di> points_local;

        for (int ii = 0; ii < intermediate_points.size(); ii++)
        {
            double r_l = intermediate_points[ii].point.norm();

            if (r_l > 0.5 && intermediate_points[ii].index_pose != -1 && r_l < params.max_distance_lidar_rigid_sf)
            {
                double polar_angle_deg_l = atan2(intermediate_points[ii].point.y(), intermediate_points[ii].point.x()) * RAD_TO_DEG;
                double azimutal_angle_deg_l = acos(intermediate_points[ii].point.z() / r_l) * RAD_TO_DEG;

                points_local.push_back(intermediate_points[ii]);

                Point3Di p_sl = intermediate_points[ii];
                p_sl.point.x() = r_l;
                p_sl.point.y() = polar_angle_deg_l;
                p_sl.point.z() = azimutal_angle_deg_l;

                points_local_sf.push_back(p_sl);
            }
        }
        ///
        spdlog::info("optimize_sf2");

        std::vector<Eigen::Vector3d> pointcloud;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;

        if (debug)
        {
            static int index_fn = 0;

            for (int ii = 0; ii < points_local.size(); ii++)
            {
                Eigen::Vector3d pg = points_local[ii].point;
                pg = tr[points_local[ii].index_pose] * pg;
                pointcloud.push_back(pg);
                intensity.push_back(points_local[ii].intensity);
                timestamps.push_back(0);
            }
        }

        double wx = 1000000;
        double wy = 1000000;
        double wz = 1000000;
        double angle_sigma_rad = 0.1 * DEG_TO_RAD;
        double wom = 1.0 / (angle_sigma_rad * angle_sigma_rad);
        double wfi = 1.0 / (angle_sigma_rad * angle_sigma_rad);
        double wka = 1.0 / (angle_sigma_rad * angle_sigma_rad);

        for (int iter = 0; iter < params.robust_and_accurate_lidar_odometry_iterations; iter++)
            optimize_sf2(points_local, points_local_sf, tr, trmm, rgd_params_sc, params.useMultithread, wx, wy, wz, wom, wfi, wka);

        if (debug)
        {
            static int index_fn = 0;

            for (int i = 0; i < points_local.size(); i++)
            {
                Eigen::Vector3d pg = points_local[i].point;
                pg = tr[points_local[i].index_pose] * pg;
                pointcloud.push_back(pg);
                intensity.push_back(points_local[i].intensity);
                timestamps.push_back(1);
            }

            std::string output_file_name = "optimize_sf2_" + std::to_string(index_fn++) + ".laz";

            if (!exportLaz(output_file_name, pointcloud, intensity, timestamps, 0, 0, 0))
                spdlog::warn("problem with saving file: {}", output_file_name);
        }

        for (auto& t : tr)
            t.translation() += firstm.translation();

        for (auto& t : trmm)
            t.translation() += firstm.translation();

        worker_data.intermediate_trajectory = tr;
        worker_data.intermediate_trajectory_motion_model = tr;

        optimize_rigid_sf(
            intermediate_points,
            worker_data.intermediate_trajectory,
            worker_data.intermediate_trajectory_motion_model,
            params.buckets_indoor,
            params.distance_bucket_rigid_sf,
            params.polar_angle_deg_rigid_sf,
            params.azimutal_angle_deg_rigid_sf,
            params.robust_and_accurate_lidar_odometry_rigid_sf_iterations,
            params.max_distance_lidar_rigid_sf,
            params.useMultithread,
            params.rgd_sf_sigma_x_m,
            params.rgd_sf_sigma_y_m,
            params.rgd_sf_sigma_z_m,
            params.rgd_sf_sigma_om_deg,
            params.rgd_sf_sigma_fi_deg,
            params.rgd_sf_sigma_ka_deg);
    }
    return true;
}

bool process_worker_step_lidar_odometry_core(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure,
    std::vector<Point3Di>& intermediate_points,
    int& iter_end,
    double& delta,
    double& lm_factor,
    LidarOdometryHessianChunks& hessian_chunks)
{
    spdlog::stopwatch stopwatch_realtime;

    HDMAP_ZONE_SCOPE("process_worker_step_lidar_odometry_core");

    std::vector<double> table_buckets_nv_indoor;
    table_buckets_nv_indoor.resize(101 * 101 * 101, 0.0);

    std::vector<double> table_buckets_nv_outdoor;
    table_buckets_nv_outdoor.resize(101 * 101 * 101, 0.0);

    /*for (int i = 0; i < intermediate_points.size(); i++)
    {
        const int pose = intermediate_points[i].index_pose;

        const Eigen::Vector3d point_global = worker_data.intermediate_trajectory[pose] * intermediate_points[i].point;
        const auto indoor_key = get_rgd_index_3d(point_global, {params.in_out_params_indoor.resolution_X,
    params.in_out_params_indoor.resolution_Y, params.in_out_params_indoor.resolution_Z}); const auto indoor_it =
    params.buckets_indoor.find(indoor_key);

        if (indoor_it != params.buckets_indoor.end())
        {
            double x = indoor_it->second.normal_vector.x();
            double y = indoor_it->second.normal_vector.y();
            double z = indoor_it->second.normal_vector.z();

            if (fabs(x) < 1.0 && fabs(y) < 1.0 && fabs(z) < 1.0)
            {
                int index_bucket_indoor =
                    (x + 1.0) * 0.5 * 256.0 + (y + 1.0) * 0.5 * 256.0 * 256.0 + (z + 1.0) * 0.5 * 256.0 * 256.0 * 256.0;
                table_buckets_nv[index_bucket_indoor] += 1.0;
            }
        }
    }*/

    constexpr double min_range_squared = 0.1 * 0.1; // 0.01
    constexpr double outdoor_range_squared = 5.0 * 5.0; // 25.0
    const double max_distance_squared = params.max_distance_lidar * params.max_distance_lidar;
    const Eigen::Vector3d bucket_size_indoor(
        params.in_out_params_indoor.resolution_X, params.in_out_params_indoor.resolution_Y, params.in_out_params_indoor.resolution_Z);
    const Eigen::Vector3d bucket_size_outdoor(
        params.in_out_params_outdoor.resolution_X, params.in_out_params_outdoor.resolution_Y, params.in_out_params_outdoor.resolution_Z);

    const size_t num_points = intermediate_points.size();
    const size_t num_lookup_chunks =
        std::max<size_t>(1, std::min<size_t>(std::max(1u, std::thread::hardware_concurrency()), std::max<size_t>(num_points, 1)));
    const size_t lookup_chunk_size = (num_points + num_lookup_chunks - 1) / num_lookup_chunks;

    const auto nv_bin_of = [](const NDT::Bucket* b)
    {
        if (!b)
            return -1;
        const double x = b->normal_vector.x();
        const double y = b->normal_vector.y();
        const double z = b->normal_vector.z();
        return fabs(x) < 1.0 && fabs(y) < 1.0 && fabs(z) < 1.0 ? normal_vector_bucket_index(x, y, z) : -1;
    };

    // Each point's indoor/outdoor bucket at the current poses, and the normal-vector histograms of those buckets
    // (anisotropic weighting). The buckets were looked up twice per iteration (histogram, then Hessian); now once, and
    // after the first iteration only for points whose bucket key changed - few, as the poses move little - with the
    // histograms adjusted for just those points (exact: integer counts). The result is the same as a full rebuild.
    std::vector<PointBuckets> point_buckets(num_points);
    std::vector<std::vector<std::pair<int, int>>> nv_changes_indoor(num_lookup_chunks), nv_changes_outdoor(num_lookup_chunks);
    std::vector<LookupStats> chunk_lookup_stats(num_lookup_chunks);
    const auto lookup_point_buckets = [&](bool again)
    {
        auto process_chunk = [&](size_t chunk)
        {
            auto& changes_indoor = nv_changes_indoor[chunk];
            auto& changes_outdoor = nv_changes_outdoor[chunk];
            auto& stats = chunk_lookup_stats[chunk];
            changes_indoor.clear();
            changes_outdoor.clear();

            const size_t begin = chunk * lookup_chunk_size;
            const size_t end = std::min(begin + lookup_chunk_size, num_points);
            for (size_t i = begin; i < end; ++i)
            {
                const double range_squared = intermediate_points[i].point.squaredNorm();
                if (range_squared < min_range_squared || range_squared > max_distance_squared)
                    continue;

                const int pose = intermediate_points[i].index_pose;
                const Eigen::Vector3d point_global = worker_data.intermediate_trajectory[pose] * intermediate_points[i].point;
                PointBuckets& pb = point_buckets[i];

                const auto indoor_key = get_rgd_index_3d(point_global, bucket_size_indoor);
                if (!again || indoor_key != pb.key_indoor)
                {
                    const auto indoor_it = params.buckets_indoor.find(indoor_key);
                    ++stats.indoor_lookups;
                    pb.key_indoor = indoor_key;
                    pb.indoor = indoor_it != params.buckets_indoor.end() ? &indoor_it->second : nullptr;
                    const int bin = nv_bin_of(pb.indoor);
                    if (bin != pb.nv_bin_indoor)
                        changes_indoor.emplace_back(pb.nv_bin_indoor, bin);
                    pb.nv_bin_indoor = bin;
                }

                if (params.ablation_study_use_hierarchical_rgd && range_squared >= outdoor_range_squared)
                {
                    const auto outdoor_key = get_rgd_index_3d(point_global, bucket_size_outdoor);
                    if (!again || outdoor_key != pb.key_outdoor)
                    {
                        const auto outdoor_it = params.buckets_outdoor.find(outdoor_key);
                        ++stats.outdoor_lookups;
                        pb.key_outdoor = outdoor_key;
                        pb.outdoor = outdoor_it != params.buckets_outdoor.end() ? &outdoor_it->second : nullptr;
                        const int bin = nv_bin_of(pb.outdoor);
                        if (bin != pb.nv_bin_outdoor)
                            changes_outdoor.emplace_back(pb.nv_bin_outdoor, bin);
                        pb.nv_bin_outdoor = bin;
                    }
                }
            }
        };

        if (params.useMultithread)
        {
            tbb::parallel_for(size_t(0), num_lookup_chunks, process_chunk);
        }
        else
        {
            for (size_t c = 0; c < num_lookup_chunks; ++c)
                process_chunk(c);
        }

        if (!params.ablation_study_use_anisotropic_weighting)
            return;
        // the tables start at zero (this chunk's): the first lookup's changes (-1 -> bin) build them
        for (size_t c = 0; c < num_lookup_chunks; ++c)
        {
            for (const auto& [old_bin, new_bin] : nv_changes_indoor[c])
            {
                if (old_bin >= 0)
                    table_buckets_nv_indoor[old_bin] -= 1.0;
                if (new_bin >= 0)
                    table_buckets_nv_indoor[new_bin] += 1.0;
            }
            for (const auto& [old_bin, new_bin] : nv_changes_outdoor[c])
            {
                if (old_bin >= 0)
                    table_buckets_nv_outdoor[old_bin] -= 1.0;
                if (new_bin >= 0)
                    table_buckets_nv_outdoor[new_bin] += 1.0;
            }
        }
    };

    for (int iter = 0; iter < params.nr_iter; iter++)
    {
        // the bucket maps are only modified between chunks (update_rgd after the optimization, on this thread), so the
        // bucket pointers kept from the previous iteration stay valid
        std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

        lookup_point_buckets(iter > 0);

        iter_end = iter;
        delta = 100000.0;
        optimize_lidar_odometry(
            intermediate_points,
            point_buckets,
            worker_data.intermediate_trajectory,
            worker_data.intermediate_trajectory_motion_model,
            params.useMultithread,
            delta, /*add_pitch_roll_constraint, worker_data[i].imu_roll_pitch,*/
            lm_factor,
            params.motion_model_correction,
            params.lidar_odometry_motion_model_x_1_sigma_m,
            params.lidar_odometry_motion_model_y_1_sigma_m,
            params.lidar_odometry_motion_model_z_1_sigma_m,
            params.lidar_odometry_motion_model_om_1_sigma_deg,
            params.lidar_odometry_motion_model_fi_1_sigma_deg,
            params.lidar_odometry_motion_model_ka_1_sigma_deg,
            params.lidar_odometry_motion_model_fix_origin_x_1_sigma_m,
            params.lidar_odometry_motion_model_fix_origin_y_1_sigma_m,
            params.lidar_odometry_motion_model_fix_origin_z_1_sigma_m,
            params.lidar_odometry_motion_model_fix_origin_om_1_sigma_deg,
            params.lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg,
            params.lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg,
            params.ablation_study_use_planarity,
            params.ablation_study_use_norm,
            params.ablation_study_use_view_point_and_normal_vectors,
            params.ablation_study_use_anisotropic_weighting,
            params.ablation_study_use_threshold_outer_rgd,
            delta,
            params.convergence_delta_threshold_outer_rgd,
            table_buckets_nv_indoor,
            table_buckets_nv_outdoor,
            hessian_chunks);
        if (delta < params.convergence_delta_threshold)
        {
            // spdlog::info("finished at iteration {}/{}", iter + 1, params.nr_iter);
            break;
        }

        if (iter % 10 == 0 && iter > 0)
        {
            if (debugMsg)
                spdlog::info("lm_factor {}, delta {:.10f}", lm_factor, delta);

            lm_factor *= params.lm_factor_damping;
        }

        if (stopwatch_realtime.elapsed().count() > params.real_time_threshold_seconds)
        {
            std::cout << "real-time threshold reached: " << stopwatch_realtime.elapsed().count() << "s" << std::endl;
            std::cout << "params.real_time_threshold_seconds " << params.real_time_threshold_seconds << "s" << std::endl;
            break;
        }
    }

    for (const LookupStats& s : chunk_lookup_stats)
    {
        lookup_stats.indoor_lookups += s.indoor_lookups;
        lookup_stats.outdoor_lookups += s.outdoor_lookups;
    }

    return true;
}

bool process_worker_step_update_rgd_after(
    double& acc_distance,
    LidarOdometryParams& params,
    std::vector<Point3Di>& points_global,
    WorkerData& worker_data,
    LookupStats& lookup_stats,
    std::vector<Point3Di>& intermediate_points,
    std::optional<Eigen::Affine3d>& last_map_update_pose)
{
    if (acc_distance > params.sliding_window_trajectory_length_threshold)
    {
        // spdlog::stopwatch stopwatch_update;

        if (params.reference_points.size() == 0)
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);
            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            params.buckets_indoor.clear();
            params.buckets_outdoor.clear();
        }

        if (PointsGlobalSpill* spill = params.points_global_spill)
        {
            acc_distance = 0;
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);
            // the buffer is not decimated at a reset, in memory or spilled
            const Eigen::Vector3d viewport = worker_data.intermediate_trajectory[0].translation();
            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            spill->reset(
                [&](const std::vector<Point3Di>& chunk, bool ray_cast)
                {
                    if (params.ablation_study_use_hierarchical_rgd)
                        update_rgd_hierarchy_ray(
                            params.in_out_params_indoor,
                            params.buckets_indoor,
                            chunk,
                            viewport,
                            params.in_out_params_outdoor,
                            params.buckets_outdoor,
                            lookup_stats,
                            ray_cast);
                    else
                        update_rgd_ray(
                            params.in_out_params_indoor, params.buckets_indoor, chunk, viewport, &lookup_stats.indoor_lookups, ray_cast);
                });
            return true;
        }
        // keep the second half, in place: no second buffer at the reset, and the capacity kept means refilling up to the
        // previous size does not reallocate
        points_global.erase(points_global.begin(), points_global.begin() + points_global.size() / 2);

        acc_distance = 0;

        if (params.ablation_study_use_hierarchical_rgd)
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            update_rgd_hierarchy(
                params.in_out_params_indoor,
                params.buckets_indoor,
                points_global,
                worker_data.intermediate_trajectory[0].translation(),
                params.in_out_params_outdoor,
                params.buckets_outdoor,
                lookup_stats);
        }
        else
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            ++params.buckets_indoor_revision;
            update_rgd(
                params.in_out_params_indoor,
                params.buckets_indoor,
                points_global,
                worker_data.intermediate_trajectory[0].translation(),
                &lookup_stats.indoor_lookups);
        }
        // elapsed_secondsu previously commented out, now using stopwatch
        // spdlog::info("elapsed time update: {:.0f}s", stopwatch_update);
    }
    else
    {
        std::vector<Point3Di> pg;
        pg.reserve(intermediate_points.size());

        for (int j = 0; j < intermediate_points.size(); j++)
        {
            Point3Di pp = intermediate_points[j];
            pp.point = worker_data.intermediate_trajectory[intermediate_points[j].index_pose] * pp.point;
            pg.push_back(pp);
        }
        if (params.ablation_study_use_hierarchical_rgd)
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            // the run's first update here starts the comparison and, with no change yet, is skipped
            if (!last_map_update_pose)
                last_map_update_pose = worker_data.intermediate_trajectory.back();

            Eigen::Affine3d current_m = worker_data.intermediate_trajectory.back();

            double translation_change = (current_m.translation() - last_map_update_pose->translation()).norm();

            // std::cout << "translation_change: " << translation_change << std::endl;
            if (translation_change < params.in_out_params_indoor.resolution_X * 0.5)
            {
                // std::cout << "skipping update_rgd_hierarchy due to small translation change" << std::endl;
                return true;
            }

            Eigen::Affine3d m_rot = worker_data.intermediate_trajectory[0].inverse() * worker_data.intermediate_trajectory.back();

            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(m_rot);
            // std::cout << "m_rot: " << pose.om * 180.0 / M_PI << ", " << pose.fi * 180.0 / M_PI << ", " << pose.ka * 180.0 / M_PI
            //           << std::endl;

            if (fabs(pose.om * 180.0 / M_PI) > 5.0 || fabs(pose.fi * 180.0 / M_PI) > 5.0 || fabs(pose.ka * 180.0 / M_PI) > 5.0)
            {
                // std::cout << "skipping update_rgd_hierarchy due to large rotation change" << std::endl;
                return true;
            }

            ++params.buckets_indoor_revision;
            ++params.buckets_outdoor_revision;
            update_rgd_hierarchy(
                params.in_out_params_indoor,
                params.buckets_indoor,
                pg,
                worker_data.intermediate_trajectory[0].translation(),
                params.in_out_params_outdoor,
                params.buckets_outdoor,
                lookup_stats);

            last_map_update_pose = worker_data.intermediate_trajectory.back();
        }
        else
        {
            std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

            ++params.buckets_indoor_revision;
            update_rgd(
                params.in_out_params_indoor,
                params.buckets_indoor,
                pg,
                worker_data.intermediate_trajectory[0].translation(),
                &lookup_stats.indoor_lookups);
        }
    }
    return true;
}

static bool compute_step_2_impl(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    std::atomic<bool>& parked);

bool compute_step_2(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    std::atomic<bool>& parked)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Odometry);
    try
    {
        const bool success = compute_step_2_impl(worker_data, params, ts_failure, loProgress, pause, debugMsg, parked);
        if (!success && params.run_report)
            params.run_report->fail("Odometry failed");
        return success;
    } catch (const std::runtime_error& e) // a points_global spill I/O failure; its files are already removed
    {
        if (params.run_report)
            params.run_report->fail(e.what());
        spdlog::error("{}", e.what());
        return false;
    }
}

static bool compute_step_2_impl(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    std::atomic<bool>& parked)
{
    // exit(1);
    bool debug = false;
    bool debug2 = true;

    HDMAP_ZONE_SCOPE("compute_step_2");

    spdlog::stopwatch stopwatch_total;
    double acc_distance = 0.0;
    int64_t total_iterations = 0;
    double total_optimization_time_seconds = 0.0;
    double total_map_update_time_seconds = 0.0;
    int64_t total_map_updates = 0;
    LookupStats lookup_stats;
    std::vector<Point3Di> points_global;
    std::optional<Eigen::Affine3d> last_map_update_pose;
    LidarOdometryHessianChunks hessian_chunks;
    PointsGlobalSpill spill(params); // a spill directory set: points_global lives in this call's file, removed at the end
    params.consecutive_distance = 0.0; // summed over this run only

    spdlog::stopwatch stopwatch_worker;
    if (initialize_lidar_odometry(worker_data, params, ts_failure, loProgress, pause, debugMsg, lookup_stats))
    {
        if (params.publish_processing_head && !worker_data.empty() && !worker_data.front().intermediate_trajectory.empty())
            params.publish_processing_head(worker_data.front().intermediate_trajectory.front().translation());
        if (params.publish_trajectory)
            params.publish_trajectory(worker_data, true);
        for (int i = 0; i < worker_data.size(); i++)
        {
            HDMAP_ZONE_BEGIN(before_iter, "before_iterations");

            std::vector<Point3Di> intermediate_points;
            // = worker_data[i].load_points(worker_data[i].intermediate_points_cache_file_name);

            spdlog::stopwatch stopwatch_worker_load_vector_data;
            if (!load_intermediate_points(worker_data[i], intermediate_points))
            {
                const std::string error = intermediate_points_error(worker_data[i]);
                spdlog::error("{}", error);
                if (params.run_report)
                    params.run_report->fail(error);
                HDMAP_ZONE_END(before_iter);
                return false;
            }
            const double elapsed_seconds_load_vector_data = stopwatch_worker_load_vector_data.elapsed().count();

            if (pause)
            {
                if (params.publish_trajectory)
                    params.publish_trajectory(worker_data, true);
                if (params.run_report)
                    params.run_report->pause(true);
                parked.store(true);
                while (pause)
                {
                    spdlog::info("pause");
                    std::this_thread::sleep_for(std::chrono::seconds(1));
                }
                parked.store(false);
                if (params.run_report)
                    params.run_report->pause(false);
            }

            // a merged stretch at rest keeps its pose: no prediction and no optimization
            const bool optimize = !worker_data[i].stationary;
            if (!optimize)
                spdlog::info("node {} / {} is at rest: pose kept", i + 1, worker_data.size());
            double elapsed_seconds_process_worker_step_1 = 0.0;
            double elapsed_seconds_process_worker_step_2 = 0.0;
            double elapsed_seconds_process_worker_step_lidar_odometry_core = 0.0;
            if (optimize)
            {
                spdlog::stopwatch stopwatch_worker_process_worker_step_1;
                process_worker_step_1(
                    worker_data[i],
                    i > 0 ? worker_data[i - 1] : worker_data[0],
                    i > 1 ? worker_data[i - 2] : worker_data[0],
                    params,
                    pause,
                    i,
                    debug,
                    lookup_stats,
                    debugMsg,
                    total_iterations,
                    total_optimization_time_seconds,
                    acc_distance,
                    worker_data.size(),
                    loProgress,
                    ts_failure);
                elapsed_seconds_process_worker_step_1 = stopwatch_worker_process_worker_step_1.elapsed().count();

                spdlog::stopwatch stopwatch_worker_process_worker_step_2;
                process_worker_step_2(
                    worker_data[i],
                    i > 0 ? worker_data[i - 1] : worker_data[0],
                    i > 1 ? worker_data[i - 2] : worker_data[0],
                    params,
                    pause,
                    i,
                    debug,
                    lookup_stats,
                    debugMsg,
                    total_iterations,
                    total_optimization_time_seconds,
                    acc_distance,
                    worker_data.size(),
                    loProgress,
                    ts_failure,
                    intermediate_points);
                elapsed_seconds_process_worker_step_2 = stopwatch_worker_process_worker_step_2.elapsed().count();
            }

            if (params.publish_trajectory)
                params.publish_trajectory(worker_data, false);

            auto tmp_worker_data = worker_data[i].intermediate_trajectory;

            worker_data[i].intermediate_trajectory_motion_model = worker_data[i].intermediate_trajectory;

            int iter_end = 0;
            double delta = 100000.0;
            double lm_factor = 1.0;

            HDMAP_ZONE_END(before_iter);

            if (optimize)
            {
                spdlog::stopwatch stopwatch_worker_process_worker_step_lidar_odometry_core;
                process_worker_step_lidar_odometry_core(
                    worker_data[i],
                    i > 0 ? worker_data[i - 1] : worker_data[0],
                    i > 1 ? worker_data[i - 2] : worker_data[0],
                    params,
                    pause,
                    i,
                    debug,
                    lookup_stats,
                    debugMsg,
                    total_iterations,
                    total_optimization_time_seconds,
                    acc_distance,
                    worker_data.size(),
                    loProgress,
                    ts_failure,
                    intermediate_points,
                    iter_end,
                    delta,
                    lm_factor,
                    hessian_chunks);
                elapsed_seconds_process_worker_step_lidar_odometry_core =
                    stopwatch_worker_process_worker_step_lidar_odometry_core.elapsed().count();
            }

            HDMAP_ZONE_BEGIN(after_iter, "after_iterations");

            total_iterations += iter_end + 1;
            total_optimization_time_seconds = stopwatch_worker.elapsed().count();

            if (delta > params.convergence_delta_threshold)
                spdlog::info(
                    "finished optimizing (since start : {:.3f} [s]) - {} / {} at iteration {} / {} in (load vector "
                    "{:.3f} [s], step1 {:.3f} [s], step2 {:.3f} [s], odometry {:.3f} [s]) with acc_distance {:.3f}[m], delta {:e}!!!",
                    total_optimization_time_seconds,
                    i + 1,
                    worker_data.size(),
                    iter_end + 1,
                    params.nr_iter,
                    elapsed_seconds_load_vector_data,
                    elapsed_seconds_process_worker_step_1,
                    elapsed_seconds_process_worker_step_2,
                    elapsed_seconds_process_worker_step_lidar_odometry_core,
                    acc_distance,
                    delta);
            else
                spdlog::info(
                    "finished optimizing (since start : {:.3f} [s]) - {} / {} at iteration {} / {} in (load vector "
                    "{:.3f} [s], step1 {:.3f} [s], step2 {:.3f} [s], odometry {:.3f} [s]) with acc_distance {:.3f}[m], delta<{:.1e} "
                    "(converged)",
                    total_optimization_time_seconds,
                    i + 1,
                    worker_data.size(),
                    iter_end + 1,
                    params.nr_iter,
                    elapsed_seconds_load_vector_data,
                    elapsed_seconds_process_worker_step_1,
                    elapsed_seconds_process_worker_step_2,
                    elapsed_seconds_process_worker_step_lidar_odometry_core,
                    acc_distance,
                    params.convergence_delta_threshold);

            loProgress.store((float)(i + 1) / worker_data.size());

            // temp save
            HDMAP_ZONE_BEGIN(temp_save, "temp_save_laz");
            if (params.save_preview_point_clouds && i % 100 == 0)
            {
                std::vector<Eigen::Vector3d> global_pointcloud;
                std::vector<unsigned short> intensity;
                std::vector<double> timestamps;
                points_to_vector(
                    intermediate_points,
                    worker_data[i].intermediate_trajectory,
                    0,
                    nullptr,
                    global_pointcloud,
                    intensity,
                    timestamps,
                    false,
                    params.save_index_pose);
                std::string fn = params.working_directory_preview + "/temp_point_cloud_" + std::to_string(i) + ".laz";
                exportLaz(fn.c_str(), global_pointcloud, intensity, timestamps);
            }
            HDMAP_ZONE_END(temp_save);

            auto acc_distance_tmp = acc_distance;
            acc_distance += ((worker_data[i].intermediate_trajectory[0].inverse()) *
                             worker_data[i].intermediate_trajectory[worker_data[i].intermediate_trajectory.size() - 1])
                                .translation()
                                .norm();

            if (!(acc_distance == acc_distance)) // NaN check
            {
                worker_data[i].intermediate_trajectory = tmp_worker_data;
                spdlog::warn("CHALLENGING DATA OCCURED!!!");
                acc_distance = acc_distance_tmp;
                spdlog::warn("please split data set into subsets");
                ts_failure = worker_data[i].intermediate_trajectory_timestamps[0].first;
                spdlog::warn(
                    "calculations canceled for TIMESTAMP: {}", (int64_t)worker_data[i].intermediate_trajectory_timestamps[0].first);
                HDMAP_ZONE_END(after_iter);
                return false;
            }

            HDMAP_ZONE_BEGIN(propagate_traj, "propagate_trajectory");
            // Each later node is re-anchored: its first pose becomes the last pose of the node before it, and its other
            // poses keep their poses relative to the first. Both branches below compute the same expressions on the same
            // values in the same order, so the result does not depend on useMultithread; keep them that way.
            if (params.useMultithread)
            {
                // The increments poses[k - 1].inverse() * poses[k] depend only on the node's own poses, so they are
                // computed in place, in parallel over the nodes; within a node from the back, so that poses[k - 1] is
                // still a pose when poses[k] is replaced. Until the chain below has run, the later nodes hold
                // increments, not poses.
                const size_t first = static_cast<size_t>(i) + 1;
                const size_t end = worker_data.size();
                auto to_increments = [&worker_data](size_t j)
                {
                    std::vector<Eigen::Affine3d>& poses = worker_data[j].intermediate_trajectory;
                    for (size_t k = poses.size(); k-- > 1;)
                        poses[k] = poses[k - 1].inverse() * poses[k];
                };
                tbb::parallel_for(first, end, to_increments);
                for (size_t j = first; j < end; ++j)
                {
                    Eigen::Affine3d m_last =
                        worker_data[j - 1].intermediate_trajectory[worker_data[j - 1].intermediate_trajectory.size() - 1];
                    std::vector<Eigen::Affine3d>& poses = worker_data[j].intermediate_trajectory;

                    poses[0] = m_last;

                    for (size_t k = 1; k < poses.size(); ++k)
                    {
                        m_last = m_last * poses[k];
                        poses[k] = m_last;
                    }
                }
            }
            else
            {
                // On one thread the original loop is kept: it goes over the later nodes once, the branch above twice,
                // and is faster there.
                for (int j = i + 1; j < worker_data.size(); j++)
                {
                    Eigen::Affine3d m_last =
                        worker_data[j - 1].intermediate_trajectory[worker_data[j - 1].intermediate_trajectory.size() - 1];
                    auto tmp = worker_data[j].intermediate_trajectory;

                    worker_data[j].intermediate_trajectory[0] = m_last;

                    for (int k = 1; k < tmp.size(); k++)
                    {
                        Eigen::Affine3d m_update = tmp[k - 1].inverse() * tmp[k];
                        m_last = m_last * m_update;
                        worker_data[j].intermediate_trajectory[k] = m_last;
                    }
                }
            }
            HDMAP_ZONE_END(propagate_traj);

            if (params.publish_trajectory)
                params.publish_trajectory(worker_data, false);

            // a chunk at rest (stationary_mode "skip_map_update") is kept out of the map and of the buffer it is rebuilt from
            if (!worker_data[i].skip_map_update)
            {
                HDMAP_ZONE_BEGIN(transform_pts, "transform_points_global");
                for (int j = 0; j < intermediate_points.size(); j++)
                {
                    Point3Di pp = intermediate_points[j];
                    pp.point = worker_data[i].intermediate_trajectory[intermediate_points[j].index_pose] * pp.point;
                    if (PointsGlobalSpill* sp = params.points_global_spill)
                        sp->append(pp);
                    else
                        points_global.push_back(pp);
                }
                HDMAP_ZONE_END(transform_pts);

                // if(reference_points.size() == 0){
                HDMAP_ZONE_BEGIN(update_rgd_after, "update_rgd");

                const auto revision_before_update = params.buckets_indoor_revision;
                spdlog::stopwatch stopwatch_map_update;
                process_worker_step_update_rgd_after(
                    acc_distance, params, points_global, worker_data[i], lookup_stats, intermediate_points, last_map_update_pose);
                const double elapsed_seconds_map_update = stopwatch_map_update.elapsed().count();

                HDMAP_ZONE_END(update_rgd_after);

                // the revision stays the same when the update was skipped (small translation or large rotation)
                const bool map_updated = params.buckets_indoor_revision != revision_before_update;
                total_map_update_time_seconds += elapsed_seconds_map_update;
                total_map_updates += map_updated ? 1 : 0;
                spdlog::info(
                    "map update - {} / {} in {:.3f} [ms]{}",
                    i + 1,
                    worker_data.size(),
                    elapsed_seconds_map_update * 1000.0,
                    map_updated ? "" : " (skipped)");
            }

            if (params.publish_processing_head && !worker_data[i].intermediate_trajectory.empty())
                params.publish_processing_head(worker_data[i].intermediate_trajectory.back().translation());

            if (i > 1)
            {
                double translation = (worker_data[i - 1].intermediate_trajectory[0].translation() -
                                      worker_data[i - 2].intermediate_trajectory[0].translation())
                                         .norm();
                params.consecutive_distance += translation;
            }
            HDMAP_ZONE_END(after_iter);
        }

        for (int i = 0; i < worker_data.size(); i++)
            worker_data[i].intermediate_trajectory_motion_model = worker_data[i].intermediate_trajectory;

        spdlog::info("finished computation, elapsed time: {:.2f}s", stopwatch_total);

        params.total_length_of_calculated_trajectory = 0;
        for (int i = 1; i < worker_data.size(); i++)
            params.total_length_of_calculated_trajectory +=
                (worker_data[i].intermediate_trajectory[0].translation() - worker_data[i - 1].intermediate_trajectory[0].translation())
                    .norm();

        spdlog::info("total_length_of_calculated_trajectory: {} [m]", params.total_length_of_calculated_trajectory);
        spdlog::info("total_iterations: {}", total_iterations);
        spdlog::info("total_optimization_time: {:.2f}s", total_optimization_time_seconds);
        const double avg_iteration_ms = (total_iterations > 0) ? (total_optimization_time_seconds * 1000.0 / total_iterations) : 0.0;
        spdlog::info("avg_iteration_time: {:.3f}ms", avg_iteration_ms);
        spdlog::info("total_map_update_time: {:.2f}s in {} updates", total_map_update_time_seconds, total_map_updates);
        spdlog::debug("lookup_stats: indoor={} outdoor_lookups={}", lookup_stats.indoor_lookups, lookup_stats.outdoor_lookups);
        spill.finish();
        return true;
    }
    else
    {
        return false;
    }

    return true;
}

//! Holds the poses of the stretches at rest in place: a strong prior that each of their updates is zero, added to the
//! normal equations of the consistency adjustment (poses in worker_data order, 6 parameters each).
static void fix_stationary_poses(const std::vector<WorkerData>& worker_data, Eigen::SparseMatrix<double>& AtPA)
{
    constexpr double weight = 1e12;
    int pose_index = 0;
    for (const WorkerData& wd : worker_data)
    {
        for (size_t j = 0; j < wd.intermediate_trajectory.size(); j++, pose_index++)
        {
            if (!wd.stationary)
                continue;
            for (int k = 0; k < 6; k++)
                AtPA.coeffRef(pose_index * 6 + k, pose_index * 6 + k) += weight;
        }
    }
}

bool Consistency(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params, std::string& error)
{
    std::vector<Eigen::Affine3d> trajectory;
    std::vector<Eigen::Affine3d> trajectory_motion_model;
    std::vector<std::pair<double, double>> timestamps;
    std::vector<Point3Di> all_points_local;

    std::vector<std::pair<int, int>> indexes;
    bool multithread = false;

    spdlog::info("preparing data START");
    for (int i = 0; i < worker_data.size(); i++)
    {
        for (int j = 0; j < worker_data[i].intermediate_trajectory.size(); j++)
        {
            trajectory.push_back(worker_data[i].intermediate_trajectory[j]);
            trajectory_motion_model.push_back(worker_data[i].intermediate_trajectory_motion_model[j]);
            timestamps.push_back(worker_data[i].intermediate_trajectory_timestamps[j]);
            indexes.emplace_back(i, j);
        }
    }
    spdlog::info("preparing data FINISHED");

    for (int i = 0; i < worker_data.size(); i++)
    {
        std::vector<Point3Di> intermediate_points;
        if (!load_intermediate_points(worker_data[i], intermediate_points))
        {
            error = intermediate_points_error(worker_data[i]);
            return false;
        }

        for (int j = 0; j < intermediate_points.size(); j++)
            all_points_local.push_back(intermediate_points[j]);
    }

    std::vector<Eigen::Triplet<double>> tripletListA;
    std::vector<Eigen::Triplet<double>> tripletListP;
    std::vector<Eigen::Triplet<double>> tripletListB;

    Eigen::Vector3d b(
        params.in_out_params_indoor.resolution_X, params.in_out_params_indoor.resolution_Y, params.in_out_params_indoor.resolution_Z);

    std::vector<std::mutex> my_mutex(1);

    std::vector<std::pair<int, int>> odo_edges;
    for (size_t i = 1; i < trajectory.size(); i++)
        odo_edges.emplace_back(i - 1, i);

    std::vector<TaitBryanPose> poses;

    for (size_t i = 0; i < trajectory.size(); i++)
        poses.push_back(pose_tait_bryan_from_affine_matrix(trajectory[i]));

    double angle = 0.1 * DEG_TO_RAD;
    double wangle = 1.0 / (angle * angle);

    // smoothness

    for (size_t i = 1; i < poses.size() - 1; i++)
    {
        Eigen::Matrix<double, 6, 1> delta;
        smoothness_obs_eq_tait_bryan_wc(
            delta,
            poses[i - 1].px,
            poses[i - 1].py,
            poses[i - 1].pz,
            poses[i - 1].om,
            poses[i - 1].fi,
            poses[i - 1].ka,
            poses[i].px,
            poses[i].py,
            poses[i].pz,
            poses[i].om,
            poses[i].fi,
            poses[i].ka,
            poses[i + 1].px,
            poses[i + 1].py,
            poses[i + 1].pz,
            poses[i + 1].om,
            poses[i + 1].fi,
            poses[i + 1].ka);

        Eigen::Matrix<double, 6, 18, Eigen::RowMajor> jacobian;
        smoothness_obs_eq_tait_bryan_wc_jacobian(
            jacobian,
            poses[i - 1].px,
            poses[i - 1].py,
            poses[i - 1].pz,
            poses[i - 1].om,
            poses[i - 1].fi,
            poses[i - 1].ka,
            poses[i].px,
            poses[i].py,
            poses[i].pz,
            poses[i].om,
            poses[i].fi,
            poses[i].ka,
            poses[i + 1].px,
            poses[i + 1].py,
            poses[i + 1].pz,
            poses[i + 1].om,
            poses[i + 1].fi,
            poses[i + 1].ka);

        const auto ir = tripletListB.size();

        const auto ic_1 = (i - 1) * 6;
        const auto ic_2 = i * 6;
        const auto ic_3 = (i + 1) * 6;

        for (size_t row = 0; row < 6; row++)
        {
            tripletListA.emplace_back(ir + row, ic_1, -jacobian(row, 0));
            tripletListA.emplace_back(ir + row, ic_1 + 1, -jacobian(row, 1));
            tripletListA.emplace_back(ir + row, ic_1 + 2, -jacobian(row, 2));
            tripletListA.emplace_back(ir + row, ic_1 + 3, -jacobian(row, 3));
            tripletListA.emplace_back(ir + row, ic_1 + 4, -jacobian(row, 4));
            tripletListA.emplace_back(ir + row, ic_1 + 5, -jacobian(row, 5));

            tripletListA.emplace_back(ir + row, ic_2, -jacobian(row, 6));
            tripletListA.emplace_back(ir + row, ic_2 + 1, -jacobian(row, 7));
            tripletListA.emplace_back(ir + row, ic_2 + 2, -jacobian(row, 8));
            tripletListA.emplace_back(ir + row, ic_2 + 3, -jacobian(row, 9));
            tripletListA.emplace_back(ir + row, ic_2 + 4, -jacobian(row, 10));
            tripletListA.emplace_back(ir + row, ic_2 + 5, -jacobian(row, 11));

            tripletListA.emplace_back(ir + row, ic_3, -jacobian(row, 12));
            tripletListA.emplace_back(ir + row, ic_3 + 1, -jacobian(row, 13));
            tripletListA.emplace_back(ir + row, ic_3 + 2, -jacobian(row, 14));
            tripletListA.emplace_back(ir + row, ic_3 + 3, -jacobian(row, 15));
            tripletListA.emplace_back(ir + row, ic_3 + 4, -jacobian(row, 16));
            tripletListA.emplace_back(ir + row, ic_3 + 5, -jacobian(row, 17));
        }
        tripletListB.emplace_back(ir, 0, delta(0, 0));
        tripletListB.emplace_back(ir + 1, 0, delta(1, 0));
        tripletListB.emplace_back(ir + 2, 0, delta(2, 0));
        tripletListB.emplace_back(ir + 3, 0, delta(3, 0));
        tripletListB.emplace_back(ir + 4, 0, delta(4, 0));
        tripletListB.emplace_back(ir + 5, 0, delta(5, 0));

        tripletListP.emplace_back(ir, ir, 1000000);
        tripletListP.emplace_back(ir + 1, ir + 1, 100000000);
        tripletListP.emplace_back(ir + 2, ir + 2, 100000000);
        tripletListP.emplace_back(ir + 3, ir + 3, wangle);
        tripletListP.emplace_back(ir + 4, ir + 4, wangle);
        tripletListP.emplace_back(ir + 5, ir + 5, wangle);
    }

    int ir = tripletListB.size();
    tripletListA.emplace_back(ir, 0, 1);
    tripletListA.emplace_back(ir + 1, 1, 1);
    tripletListA.emplace_back(ir + 2, 2, 1);
    tripletListA.emplace_back(ir + 3, 3, 1);
    tripletListA.emplace_back(ir + 4, 4, 1);
    tripletListA.emplace_back(ir + 5, 5, 1);

    tripletListP.emplace_back(ir, ir, 1000000);
    tripletListP.emplace_back(ir + 1, ir + 1, 1000000);
    tripletListP.emplace_back(ir + 2, ir + 2, 1000000);
    tripletListP.emplace_back(ir + 3, ir + 3, 1000000);
    tripletListP.emplace_back(ir + 4, ir + 4, 1000000);
    tripletListP.emplace_back(ir + 5, ir + 5, 1000000);

    tripletListB.emplace_back(ir, 0, 0);
    tripletListB.emplace_back(ir + 1, 0, 0);
    tripletListB.emplace_back(ir + 2, 0, 0);
    tripletListB.emplace_back(ir + 3, 0, 0);
    tripletListB.emplace_back(ir + 4, 0, 0);
    tripletListB.emplace_back(ir + 5, 0, 0);

    Eigen::SparseMatrix<double> matA(tripletListB.size(), trajectory.size() * 6);
    Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
    Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

    matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
    matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
    matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

    Eigen::SparseMatrix<double> AtPA(trajectory.size() * 6, trajectory.size() * 6);
    Eigen::SparseMatrix<double> AtPB(trajectory.size() * 6, 1);

    {
        Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
        AtPA = (AtP)*matA;
        AtPB = (AtP)*matB;
    }

    tripletListA.clear();
    tripletListP.clear();
    tripletListB.clear();

    // ndt

    spdlog::info("NDT observations START");
    for (size_t index_point_begin = 0; index_point_begin < all_points_local.size(); index_point_begin += 1000000)
    {
        NDTBucketMapType buckets;
        std::vector<Point3Di> points_local;
        std::vector<Point3Di> points_global;

        for (int index = index_point_begin; index < index_point_begin + 1000000; index++)
        {
            if (index < all_points_local.size())
            {
                auto lower = std::lower_bound(
                    timestamps.begin(),
                    timestamps.end(),
                    all_points_local[index].timestamp,
                    [](std::pair<double, double> lhs, double rhs) -> bool
                    {
                        return lhs.first < rhs;
                    });
                int index_pose = std::distance(timestamps.begin(), lower) - 1;
                if (index_pose >= 0 && index_pose < trajectory.size())
                {
                    auto pl = all_points_local[index];
                    pl.index_pose = index_pose;

                    points_local.push_back(pl);
                    pl.point = trajectory[pl.index_pose] * pl.point;
                    points_global.push_back(pl);
                }
            }
        }

        if (points_global.size() > 10000)
        {
            update_rgd(params.in_out_params_indoor, buckets, points_global, trajectory[points_global[0].index_pose].translation());

            const auto hessian_fun = [&](const Point3Di& intermediate_points_i)
            {
                if (intermediate_points_i.point.norm() < 1.0)
                    return;

                Eigen::Vector3d point_global = trajectory[intermediate_points_i.index_pose] * intermediate_points_i.point;
                auto index_of_bucket = get_rgd_index_3d(point_global, b);

                auto bucket_it = buckets.find(index_of_bucket);
                // no bucket found
                if (bucket_it == buckets.end())
                    return;

                auto& this_bucket = bucket_it->second;

                const Eigen::Matrix3d& infm = this_bucket.cov.inverse();
                const double threshold = 100000.0;

                if ((infm.array() > threshold).any())
                    return;

                if ((infm.array() < -threshold).any())
                    return;

                const Eigen::Affine3d& m_pose = trajectory[intermediate_points_i.index_pose];
                const Eigen::Vector3d& p_s = intermediate_points_i.point;
                const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
                double delta_x;
                double delta_y;
                double delta_z;

                Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                // TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix((*mposes)[p.index_pose]);

                point_to_point_source_to_target_tait_bryan_wc(
                    delta_x,
                    delta_y,
                    delta_z,
                    pose_s.px,
                    pose_s.py,
                    pose_s.pz,
                    pose_s.om,
                    pose_s.fi,
                    pose_s.ka,
                    p_s.x(),
                    p_s.y(),
                    p_s.z(),
                    this_bucket.mean.x(),
                    this_bucket.mean.y(),
                    this_bucket.mean.z());

                point_to_point_source_to_target_tait_bryan_wc_jacobian(
                    jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                int c = intermediate_points_i.index_pose * 6;

                std::mutex& m = my_mutex[0]; // mutexes[intermediate_points_i.index_pose];
                std::unique_lock lck(m);
                int ir = tripletListB.size();

                for (int row = 0; row < 3; row++)
                    for (int col = 0; col < 6; col++)
                        if (jacobian(row, col) != 0.0)
                            tripletListA.emplace_back(ir + row, c + col, -jacobian(row, col));

                tripletListB.emplace_back(ir, 0, delta_x);
                tripletListB.emplace_back(ir + 1, 0, delta_y);
                tripletListB.emplace_back(ir + 2, 0, delta_z);

                tripletListP.emplace_back(ir, ir, infm(0, 0));
                tripletListP.emplace_back(ir, ir + 1, infm(0, 1));
                tripletListP.emplace_back(ir, ir + 2, infm(0, 2));
                tripletListP.emplace_back(ir + 1, ir, infm(1, 0));
                tripletListP.emplace_back(ir + 1, ir + 1, infm(1, 1));
                tripletListP.emplace_back(ir + 1, ir + 2, infm(1, 2));
                tripletListP.emplace_back(ir + 2, ir, infm(2, 0));
                tripletListP.emplace_back(ir + 2, ir + 1, infm(2, 1));
                tripletListP.emplace_back(ir + 2, ir + 2, infm(2, 2));
            };

            if (multithread)
                std::for_each(
#if USE_EXECUTION_PAR_UNSEQ
                    std::execution::par_unseq,
#endif
                    std::begin(points_local),
                    std::end(points_local),
                    hessian_fun);
            else
                std::for_each(std::begin(points_local), std::end(points_local), hessian_fun);

            Eigen::SparseMatrix<double> matAndt(tripletListB.size(), trajectory.size() * 6);
            Eigen::SparseMatrix<double> matPndt(tripletListB.size(), tripletListB.size());
            Eigen::SparseMatrix<double> matBndt(tripletListB.size(), 1);

            matAndt.setFromTriplets(tripletListA.begin(), tripletListA.end());
            matPndt.setFromTriplets(tripletListP.begin(), tripletListP.end());
            matBndt.setFromTriplets(tripletListB.begin(), tripletListB.end());

            Eigen::SparseMatrix<double> AtPAndt(trajectory.size() * 6, trajectory.size() * 6);
            Eigen::SparseMatrix<double> AtPBndt(trajectory.size() * 6, 1);

            {
                Eigen::SparseMatrix<double> AtPndt = matAndt.transpose() * matPndt;
                AtPAndt = (AtPndt)*matAndt;
                AtPBndt = (AtPndt)*matBndt;
            }

            tripletListA.clear();
            tripletListP.clear();
            tripletListB.clear();
            AtPA += AtPAndt;
            AtPB += AtPBndt;
        }
    }
    spdlog::info("NDT observations FINISHED");

    fix_stationary_poses(worker_data, AtPA);
    Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
    Eigen::SparseMatrix<double> x = solver.solve(AtPB);
    std::vector<double> h_x;
    for (int k = 0; k < x.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            h_x.push_back(it.value());

    if (h_x.size() == 6 * trajectory.size())
    {
        int counter = 0;

        for (size_t i = 0; i < trajectory.size(); i++)
        {
            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(trajectory[i]);
            pose.px += h_x[counter++];
            pose.py += h_x[counter++];
            pose.pz += h_x[counter++];
            pose.om += h_x[counter++];
            pose.fi += h_x[counter++];
            pose.ka += h_x[counter++];
            trajectory[i] = affine_matrix_from_pose_tait_bryan(pose);
        }
    }

    for (int i = 0; i < indexes.size(); i++)
        if (!worker_data[indexes[i].first].stationary) // a stretch at rest keeps its pose
            worker_data[indexes[i].first].intermediate_trajectory[indexes[i].second] = trajectory[i];
    return true;
}

bool Consistency2(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params, std::string& error)
{
    // global_tmp.clear();

    std::vector<Eigen::Affine3d> trajectory;
    std::vector<Eigen::Affine3d> trajectory_motion_model;
    std::vector<std::pair<double, double>> timestamps;
    std::vector<Point3Di> all_points_local;

    std::vector<std::pair<int, int>> indexes;
    bool multithread = true;

    spdlog::info("preparing data START");
    for (int i = 0; i < worker_data.size(); i++)
    {
        for (int j = 0; j < worker_data[i].intermediate_trajectory.size(); j++)
        {
            trajectory.push_back(worker_data[i].intermediate_trajectory[j]);
            trajectory_motion_model.push_back(worker_data[i].intermediate_trajectory_motion_model[j]);
            timestamps.push_back(worker_data[i].intermediate_trajectory_timestamps[j]);
            indexes.emplace_back(i, j);
        }
    }
    spdlog::info("preparing data FINISHED");

    for (int i = 0; i < worker_data.size(); i++)
    {
        std::vector<Point3Di> intermediate_points;
        if (!load_intermediate_points(worker_data[i], intermediate_points))
        {
            error = intermediate_points_error(worker_data[i]);
            return false;
        }

        for (int j = 0; j < intermediate_points.size(); j++)
            all_points_local.push_back(intermediate_points[j]);
    }

    std::vector<Eigen::Triplet<double>> tripletListA;
    std::vector<Eigen::Triplet<double>> tripletListP;
    std::vector<Eigen::Triplet<double>> tripletListB;

    Eigen::Vector3d b(
        params.in_out_params_indoor.resolution_X, params.in_out_params_indoor.resolution_Y, params.in_out_params_indoor.resolution_Z);

    std::vector<std::mutex> my_mutex(1);

    std::vector<std::pair<int, int>> odo_edges;
    for (size_t i = 1; i < trajectory.size(); i++)
        odo_edges.emplace_back(i - 1, i);

    std::vector<TaitBryanPose> poses;

    for (size_t i = 0; i < trajectory.size(); i++)
        poses.push_back(pose_tait_bryan_from_affine_matrix(trajectory[i]));

    double angle = 0.01 * DEG_TO_RAD;
    double wangle = 1.0 / (angle * angle);

    // smoothness
    for (size_t i = 1; i < poses.size() - 1; i++)
    {
        Eigen::Matrix<double, 6, 1> delta;
        smoothness_obs_eq_tait_bryan_wc(
            delta,
            poses[i - 1].px,
            poses[i - 1].py,
            poses[i - 1].pz,
            poses[i - 1].om,
            poses[i - 1].fi,
            poses[i - 1].ka,
            poses[i].px,
            poses[i].py,
            poses[i].pz,
            poses[i].om,
            poses[i].fi,
            poses[i].ka,
            poses[i + 1].px,
            poses[i + 1].py,
            poses[i + 1].pz,
            poses[i + 1].om,
            poses[i + 1].fi,
            poses[i + 1].ka);

        Eigen::Matrix<double, 6, 18, Eigen::RowMajor> jacobian;
        smoothness_obs_eq_tait_bryan_wc_jacobian(
            jacobian,
            poses[i - 1].px,
            poses[i - 1].py,
            poses[i - 1].pz,
            poses[i - 1].om,
            poses[i - 1].fi,
            poses[i - 1].ka,
            poses[i].px,
            poses[i].py,
            poses[i].pz,
            poses[i].om,
            poses[i].fi,
            poses[i].ka,
            poses[i + 1].px,
            poses[i + 1].py,
            poses[i + 1].pz,
            poses[i + 1].om,
            poses[i + 1].fi,
            poses[i + 1].ka);

        int ir = tripletListB.size();

        int ic_1 = (i - 1) * 6;
        int ic_2 = i * 6;
        int ic_3 = (i + 1) * 6;

        for (size_t row = 0; row < 6; row++)
        {
            tripletListA.emplace_back(ir + row, ic_1, -jacobian(row, 0));
            tripletListA.emplace_back(ir + row, ic_1 + 1, -jacobian(row, 1));
            tripletListA.emplace_back(ir + row, ic_1 + 2, -jacobian(row, 2));
            tripletListA.emplace_back(ir + row, ic_1 + 3, -jacobian(row, 3));
            tripletListA.emplace_back(ir + row, ic_1 + 4, -jacobian(row, 4));
            tripletListA.emplace_back(ir + row, ic_1 + 5, -jacobian(row, 5));

            tripletListA.emplace_back(ir + row, ic_2, -jacobian(row, 6));
            tripletListA.emplace_back(ir + row, ic_2 + 1, -jacobian(row, 7));
            tripletListA.emplace_back(ir + row, ic_2 + 2, -jacobian(row, 8));
            tripletListA.emplace_back(ir + row, ic_2 + 3, -jacobian(row, 9));
            tripletListA.emplace_back(ir + row, ic_2 + 4, -jacobian(row, 10));
            tripletListA.emplace_back(ir + row, ic_2 + 5, -jacobian(row, 11));

            tripletListA.emplace_back(ir + row, ic_3, -jacobian(row, 12));
            tripletListA.emplace_back(ir + row, ic_3 + 1, -jacobian(row, 13));
            tripletListA.emplace_back(ir + row, ic_3 + 2, -jacobian(row, 14));
            tripletListA.emplace_back(ir + row, ic_3 + 3, -jacobian(row, 15));
            tripletListA.emplace_back(ir + row, ic_3 + 4, -jacobian(row, 16));
            tripletListA.emplace_back(ir + row, ic_3 + 5, -jacobian(row, 17));
        }
        tripletListB.emplace_back(ir, 0, delta(0, 0));
        tripletListB.emplace_back(ir + 1, 0, delta(1, 0));
        tripletListB.emplace_back(ir + 2, 0, delta(2, 0));
        tripletListB.emplace_back(ir + 3, 0, delta(3, 0));
        tripletListB.emplace_back(ir + 4, 0, delta(4, 0));
        tripletListB.emplace_back(ir + 5, 0, delta(5, 0));

        tripletListP.emplace_back(ir, ir, 100000000);
        tripletListP.emplace_back(ir + 1, ir + 1, 100000000);
        tripletListP.emplace_back(ir + 2, ir + 2, 100000000);
        tripletListP.emplace_back(ir + 3, ir + 3, wangle);
        tripletListP.emplace_back(ir + 4, ir + 4, wangle);
        tripletListP.emplace_back(ir + 5, ir + 5, wangle);
    }

    int ir = tripletListB.size();
    tripletListA.emplace_back(ir, 0, 1);
    tripletListA.emplace_back(ir + 1, 1, 1);
    tripletListA.emplace_back(ir + 2, 2, 1);
    tripletListA.emplace_back(ir + 3, 3, 1);
    tripletListA.emplace_back(ir + 4, 4, 1);
    tripletListA.emplace_back(ir + 5, 5, 1);

    tripletListP.emplace_back(ir, ir, 1000000);
    tripletListP.emplace_back(ir + 1, ir + 1, 1000000);
    tripletListP.emplace_back(ir + 2, ir + 2, 1000000);
    tripletListP.emplace_back(ir + 3, ir + 3, 1000000);
    tripletListP.emplace_back(ir + 4, ir + 4, 1000000);
    tripletListP.emplace_back(ir + 5, ir + 5, 1000000);

    tripletListB.emplace_back(ir, 0, 0);
    tripletListB.emplace_back(ir + 1, 0, 0);
    tripletListB.emplace_back(ir + 2, 0, 0);
    tripletListB.emplace_back(ir + 3, 0, 0);
    tripletListB.emplace_back(ir + 4, 0, 0);
    tripletListB.emplace_back(ir + 5, 0, 0);

    Eigen::SparseMatrix<double> matA(tripletListB.size(), trajectory.size() * 6);
    Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
    Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

    matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
    matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
    matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

    Eigen::SparseMatrix<double> AtPA(trajectory.size() * 6, trajectory.size() * 6);
    Eigen::SparseMatrix<double> AtPB(trajectory.size() * 6, 1);

    {
        Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
        AtPA = (AtP)*matA;
        AtPB = (AtP)*matB;
    }

    tripletListA.clear();
    tripletListP.clear();
    tripletListB.clear();

    spdlog::info("reindex data START");

    std::vector<Point3Di> points_local;
    std::vector<Point3Di> points_global;

    points_local.reserve(all_points_local.size());
    points_global.reserve(all_points_local.size());

    for (int index = 0; index < all_points_local.size(); index++)
    {
        if (index < all_points_local.size())
        {
            auto lower = std::lower_bound(
                timestamps.begin(),
                timestamps.end(),
                all_points_local[index].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });
            int index_pose = std::distance(timestamps.begin(), lower) - 1;
            if (index_pose >= 0 && index_pose < trajectory.size())
            {
                auto pl = all_points_local[index];
                pl.index_pose = index_pose;

                points_local.emplace_back(pl);
                pl.point = trajectory[pl.index_pose] * pl.point;
                points_global.emplace_back(pl);
            }
        }
    }

    int counter_index = 0;
    int counter = 0;
    for (int i = 0; i < points_global.size(); i++)
    {
        points_global[i].index_point = counter_index;

        if (counter > 1000000)
        {
            counter = 0;
            counter_index++;
        }
        counter++;
    }

    spdlog::info("reindex data FINISHED");

    spdlog::info("build regular grid decomposition START");

    // update_rgd2(params.in_out_params, buckets, points_global, trajectory[points_global[0].index_pose].translation());

    std::vector<std::pair<uint64_t, uint32_t>> index_pairs;
    for (int i = 0; i < points_global.size(); i++)
    {
        auto index_of_bucket = get_rgd_index_3d(points_global[i].point, b);
        index_pairs.emplace_back(index_of_bucket, i);
    }
    std::sort(
        index_pairs.begin(),
        index_pairs.end(),
        [](const std::pair<uint64_t, uint32_t>& a, const std::pair<uint64_t, uint32_t>& b)
        {
            return a.first < b.first;
        });

    NDTBucketMapType2 buckets;

    for (uint32_t i = 0; i < index_pairs.size(); i++)
    {
        uint64_t index_of_bucket = index_pairs[i].first;
        if (buckets.contains(index_of_bucket))
            buckets[index_of_bucket].index_end_exclusive = i;
        else
        {
            buckets[index_of_bucket].index_begin_inclusive = i;
            buckets[index_of_bucket].index_end_exclusive = i;
        }
    }

    for (auto& b : buckets)
    {
        for (int i = b.second.index_begin_inclusive; i < b.second.index_end_exclusive; i++)
        {
            uint64_t index_point_segment = points_global[index_pairs[i].second].index_point;

            if (b.second.buckets.contains(index_point_segment))
                b.second.buckets[index_point_segment].point_indexes.push_back(index_pairs[i].second);
            else
            {
                NDT::BucketCoef bc;
                bc.point_indexes.push_back(index_pairs[i].second);
                b.second.buckets[index_point_segment] = bc;
            }
        }

        for (auto& bb : b.second.buckets)
        {
            if (bb.second.point_indexes.size() >= 5)
            {
                bb.second.valid = true;

                bb.second.mean = Eigen::Vector3d(0, 0, 0);
                for (const auto& p : bb.second.point_indexes)
                    bb.second.mean += points_global[p].point;

                bb.second.mean /= bb.second.point_indexes.size();

                bb.second.cov.setZero();
                for (const auto& p : bb.second.point_indexes)
                {
                    bb.second.cov(0, 0) +=
                        (bb.second.mean.x() - points_global[p].point.x()) * (bb.second.mean.x() - points_global[p].point.x());
                    bb.second.cov(0, 1) +=
                        (bb.second.mean.x() - points_global[p].point.x()) * (bb.second.mean.y() - points_global[p].point.y());
                    bb.second.cov(0, 2) +=
                        (bb.second.mean.x() - points_global[p].point.x()) * (bb.second.mean.z() - points_global[p].point.z());
                    bb.second.cov(1, 0) +=
                        (bb.second.mean.y() - points_global[p].point.y()) * (bb.second.mean.x() - points_global[p].point.x());
                    bb.second.cov(1, 1) +=
                        (bb.second.mean.y() - points_global[p].point.y()) * (bb.second.mean.y() - points_global[p].point.y());
                    bb.second.cov(1, 2) +=
                        (bb.second.mean.y() - points_global[p].point.y()) * (bb.second.mean.z() - points_global[p].point.z());
                    bb.second.cov(2, 0) +=
                        (bb.second.mean.z() - points_global[p].point.z()) * (bb.second.mean.x() - points_global[p].point.x());
                    bb.second.cov(2, 1) +=
                        (bb.second.mean.z() - points_global[p].point.z()) * (bb.second.mean.y() - points_global[p].point.y());
                    bb.second.cov(2, 2) +=
                        (bb.second.mean.z() - points_global[p].point.z()) * (bb.second.mean.z() - points_global[p].point.z());
                }
                bb.second.cov /= bb.second.point_indexes.size();

                //
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(bb.second.cov, Eigen::ComputeEigenvectors);

                Eigen::Matrix3d eigenVectorsPCA = eigen_solver.eigenvectors();
                Eigen::Vector3d nv = eigenVectorsPCA.col(1).cross(eigenVectorsPCA.col(2));
                nv.normalize();

                //  flip towards viewport
                const auto& m = trajectory[points_global[bb.second.point_indexes[0]].index_pose];

                if (nv.dot(m.translation() - bb.second.mean) < 0.0)
                    nv *= -1.0;

                bb.second.normal_vector = nv;

                bb.second.point_indexes.clear();
            }
            else
                bb.second.valid = false;
        }
    }
    spdlog::info("build regular grid decomposition FINISHED");

    spdlog::info("NDT observations start START");

    counter = 0;

    for (int i = 0; i < points_global.size(); i++)
    {
        if (i % 10000 == 0)
            spdlog::info("computing {} of {}", i, points_global.size());

        if (points_local[i].point.norm() < 1.0)
            continue;

        auto index_of_bucket = get_rgd_index_3d(points_global[i].point, b);
        auto bucket_it = buckets.find(index_of_bucket);
        // no bucket found
        if (bucket_it == buckets.end())
            continue;

        for (auto& bb : bucket_it->second.buckets)
        {
            if (bb.second.valid)
            {
                auto& this_bucket = bb.second;

                const Eigen::Matrix3d& infm = this_bucket.cov.inverse();
                const double threshold = 100000.0;

                if ((infm.array() > threshold).any())
                    continue;

                if ((infm.array() < -threshold).any())
                    continue;

                // check nv
                Eigen::Vector3d& nv = this_bucket.normal_vector;
                Eigen::Vector3d viewport = trajectory[points_global[i].index_pose].translation();
                if (nv.dot(viewport - this_bucket.mean) < 0)
                {
                    // spdlog::warning("nv!");
                    continue;
                }

                const Eigen::Affine3d& m_pose = trajectory[points_global[i].index_pose];
                const Eigen::Vector3d& p_s = points_local[i].point;
                const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
                double delta_x;
                double delta_y;
                double delta_z;

                Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                // TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix((*mposes)[p.index_pose]);

                point_to_point_source_to_target_tait_bryan_wc(
                    delta_x,
                    delta_y,
                    delta_z,
                    pose_s.px,
                    pose_s.py,
                    pose_s.pz,
                    pose_s.om,
                    pose_s.fi,
                    pose_s.ka,
                    p_s.x(),
                    p_s.y(),
                    p_s.z(),
                    this_bucket.mean.x(),
                    this_bucket.mean.y(),
                    this_bucket.mean.z());

                point_to_point_source_to_target_tait_bryan_wc_jacobian(
                    jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                int c = points_global[i].index_pose * 6;

                std::mutex& m = my_mutex[0];
                std::unique_lock lck(m);
                int ir = tripletListB.size();

                for (int row = 0; row < 3; row++)
                    for (int col = 0; col < 6; col++)
                        if (jacobian(row, col) != 0.0)
                            tripletListA.emplace_back(ir + row, c + col, -jacobian(row, col));

                tripletListB.emplace_back(ir, 0, delta_x);
                tripletListB.emplace_back(ir + 1, 0, delta_y);
                tripletListB.emplace_back(ir + 2, 0, delta_z);

                tripletListP.emplace_back(ir, ir, infm(0, 0));
                tripletListP.emplace_back(ir, ir + 1, infm(0, 1));
                tripletListP.emplace_back(ir, ir + 2, infm(0, 2));
                tripletListP.emplace_back(ir + 1, ir, infm(1, 0));
                tripletListP.emplace_back(ir + 1, ir + 1, infm(1, 1));
                tripletListP.emplace_back(ir + 1, ir + 2, infm(1, 2));
                tripletListP.emplace_back(ir + 2, ir, infm(2, 0));
                tripletListP.emplace_back(ir + 2, ir + 1, infm(2, 1));
                tripletListP.emplace_back(ir + 2, ir + 2, infm(2, 2));

                counter++;
                if (counter > 10000000)
                {
                    counter = 0;
                    Eigen::SparseMatrix<double> matAndt(tripletListB.size(), trajectory.size() * 6);
                    Eigen::SparseMatrix<double> matPndt(tripletListB.size(), tripletListB.size());
                    Eigen::SparseMatrix<double> matBndt(tripletListB.size(), 1);

                    matAndt.setFromTriplets(tripletListA.begin(), tripletListA.end());
                    matPndt.setFromTriplets(tripletListP.begin(), tripletListP.end());
                    matBndt.setFromTriplets(tripletListB.begin(), tripletListB.end());

                    Eigen::SparseMatrix<double> AtPAndt(trajectory.size() * 6, trajectory.size() * 6);
                    Eigen::SparseMatrix<double> AtPBndt(trajectory.size() * 6, 1);

                    {
                        Eigen::SparseMatrix<double> AtPndt = matAndt.transpose() * matPndt;
                        AtPAndt = (AtPndt)*matAndt;
                        AtPBndt = (AtPndt)*matBndt;
                    }

                    tripletListA.clear();
                    tripletListP.clear();
                    tripletListB.clear();

                    AtPA += AtPAndt;
                    AtPB += AtPBndt;
                }
            }
        }
    }

    if (counter > 0)
    {
        Eigen::SparseMatrix<double> matAndt(tripletListB.size(), trajectory.size() * 6);
        Eigen::SparseMatrix<double> matPndt(tripletListB.size(), tripletListB.size());
        Eigen::SparseMatrix<double> matBndt(tripletListB.size(), 1);

        matAndt.setFromTriplets(tripletListA.begin(), tripletListA.end());
        matPndt.setFromTriplets(tripletListP.begin(), tripletListP.end());
        matBndt.setFromTriplets(tripletListB.begin(), tripletListB.end());

        Eigen::SparseMatrix<double> AtPAndt(trajectory.size() * 6, trajectory.size() * 6);
        Eigen::SparseMatrix<double> AtPBndt(trajectory.size() * 6, 1);

        {
            Eigen::SparseMatrix<double> AtPndt = matAndt.transpose() * matPndt;
            AtPAndt = (AtPndt)*matAndt;
            AtPBndt = (AtPndt)*matBndt;
        }

        tripletListA.clear();
        tripletListP.clear();
        tripletListB.clear();
        AtPA += AtPAndt;
        AtPB += AtPBndt;
    }

    spdlog::info("NDT observations start FINISHED");

    fix_stationary_poses(worker_data, AtPA);
    Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);
    Eigen::SparseMatrix<double> x = solver.solve(AtPB);
    std::vector<double> h_x;
    for (int k = 0; k < x.outerSize(); ++k)
        for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            h_x.push_back(it.value());

    if (h_x.size() == 6 * trajectory.size())
    {
        int counter = 0;

        for (size_t i = 0; i < trajectory.size(); i++)
        {
            TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(trajectory[i]);
            pose.px += h_x[counter++];
            pose.py += h_x[counter++];
            pose.pz += h_x[counter++];
            pose.om += h_x[counter++];
            pose.fi += h_x[counter++];
            pose.ka += h_x[counter++];
            trajectory[i] = affine_matrix_from_pose_tait_bryan(pose);
        }
    }

    for (int i = 0; i < indexes.size(); i++)
        if (!worker_data[indexes[i].first].stationary) // a stretch at rest keeps its pose
            worker_data[indexes[i].first].intermediate_trajectory[indexes[i].second] = trajectory[i];
    return true;
}
