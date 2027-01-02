#include <pch/pch.h>

#include <common/include/cauchy.h>

#include <Core/control_points.h>
#include <Core/ground_control_points.h>
#include <Core/icp.h>
#include <Core/m_estimators.h>
#include <Core/pair_wise_iterative_closest_point.h>
#include <Core/pose_graph_loop_closure.h>
#include <Core/transformations.h>

#include <python-scripts/constraints/relative_pose_tait_bryan_cw_jacobian.h>
#include <python-scripts/constraints/relative_pose_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-feature-metrics/point_to_line_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-feature-metrics/point_to_plane_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-point-metrics/point_to_point_source_to_target_tait_bryan_wc_jacobian.h>

namespace
{
    // Logs how many GNSS measurements pass gnss.filter; returns that count.
    size_t log_accepted_gnss(const GNSS& gnss)
    {
        const auto counts = gnss.count_filtered();
        std::cout << "GNSS filter accepts " << counts.accepted << " of " << gnss.gnss_poses.size() << " measurements" << std::endl;
        if (gnss.filter.needs_dop() && counts.invalid_dop > 0)
            std::cout << "warning: " << counts.invalid_dop << " GNSS measurement(s) removed: no valid HDOP/VDOP" << std::endl;
        return counts.accepted;
    }
} // namespace

void PoseGraphLoopClosure::add_edge(PointClouds& point_clouds_container, int index_loop_closure_source, int index_loop_closure_target)
{
    Edge edge;
    edge.index_from = index_loop_closure_source;
    edge.index_to = index_loop_closure_target;
    //

    edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(
        point_clouds_container.point_clouds[index_loop_closure_source].m_pose.inverse() *
        point_clouds_container.point_clouds[index_loop_closure_target].m_pose);

    edge.relative_pose_tb_weights.px = 1000000.0;
    edge.relative_pose_tb_weights.py = 1000000.0;
    edge.relative_pose_tb_weights.pz = 1000000.0;
    edge.relative_pose_tb_weights.om = 1000000.0;
    edge.relative_pose_tb_weights.fi = 1000000.0;
    edge.relative_pose_tb_weights.ka = 1000000.0;

    edges.push_back(edge);
}

void PoseGraphLoopClosure::set_initial_poses_as_motion_model(PointClouds& point_clouds_container)
{
    poses_motion_model.clear();
    for (auto& pc : point_clouds_container.point_clouds)
    {
        poses_motion_model.push_back(pc.m_initial_pose);
    }
    std::cout << "Set initial poses as motion model DONE" << std::endl;
}

void PoseGraphLoopClosure::set_current_poses_as_motion_model(PointClouds& point_clouds_container)
{
    poses_motion_model.clear();
    for (auto& pc : point_clouds_container.point_clouds)
    {
        poses_motion_model.push_back(pc.m_pose);
    }
    std::cout << "Set current result as motion model DONE" << std::endl;
}

void PoseGraphLoopClosure::graph_slam(PointClouds& point_clouds_container, GNSS& gnss, GroundControlPoints& gcps, ControlPoints& cps)
{
    std::cout << "Compute Pose Graph SLAM" << std::endl;

    ///////////////////////////////////////////////////////////////////
    // graph slam
    bool is_ok = true;
    std::vector<Eigen::Affine3d> m_poses;
    for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
    {
        m_poses.push_back(point_clouds_container.point_clouds[i].m_pose);
    }

    std::vector<TaitBryanPose> poses;

    bool is_wc = true;
    bool is_cw = false;
    int iterations = 10;
    bool is_fix_first_node = true;
    if (log_accepted_gnss(gnss) > 0)
    {
        is_fix_first_node = false;
    }

    for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
    {
        if (is_wc)
        {
            poses.push_back(pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose));
        }
        else if (is_cw)
        {
            poses.push_back(pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose.inverse()));
        }
    }

    std::vector<Edge> all_edges;

    // motion model;
    for (int i = 1; i < poses_motion_model.size(); i++)
    {
        Eigen::Affine3d m_rel = poses_motion_model[i - 1].inverse() * poses_motion_model[i];
        Edge edge;
        edge.index_from = i - 1;
        edge.index_to = i;
        edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_rel);
        double wom = motion_model_w_om_1_sigma_deg / 180.0 * M_PI;
        double wfi = motion_model_w_fi_1_sigma_deg / 180.0 * M_PI;
        double wka = motion_model_w_ka_1_sigma_deg / 180.0 * M_PI;

        edge.relative_pose_tb_weights.om = 1.0 / (wom * wom);
        edge.relative_pose_tb_weights.fi = 1.0 / (wfi * wfi);
        edge.relative_pose_tb_weights.ka = 1.0 / (wka * wka);
        edge.relative_pose_tb_weights.px = 1.0 / (motion_model_w_px_1_sigma_m * motion_model_w_px_1_sigma_m);
        edge.relative_pose_tb_weights.py = 1.0 / (motion_model_w_py_1_sigma_m * motion_model_w_py_1_sigma_m);
        edge.relative_pose_tb_weights.pz = 1.0 / (motion_model_w_pz_1_sigma_m * motion_model_w_pz_1_sigma_m);
        all_edges.push_back(edge);
    }

    for (int i = 0; i < edges.size(); i++)
    {
        all_edges.push_back(edges[i]);
    }

    for (int iter = 0; iter < iterations; iter++)
    {
        std::cout << "iteration " << iter + 1 << " of " << iterations << std::endl;
        std::vector<Eigen::Triplet<double>> tripletListA;
        std::vector<Eigen::Triplet<double>> tripletListP;
        std::vector<Eigen::Triplet<double>> tripletListB;

        for (size_t i = 0; i < all_edges.size(); i++)
        {
            Eigen::Matrix<double, 6, 1> delta;
            Eigen::Matrix<double, 6, 12, Eigen::RowMajor> jacobian;
            // auto relative_pose = pose_tait_bryan_from_affine_matrix(all_edges[i].relative_pose_tb);
            if (is_wc)
            {
                relative_pose_obs_eq_tait_bryan_wc_case1(
                    delta,
                    poses[all_edges[i].index_from].px,
                    poses[all_edges[i].index_from].py,
                    poses[all_edges[i].index_from].pz,
                    normalize_angle(poses[all_edges[i].index_from].om),
                    normalize_angle(poses[all_edges[i].index_from].fi),
                    normalize_angle(poses[all_edges[i].index_from].ka),
                    poses[all_edges[i].index_to].px,
                    poses[all_edges[i].index_to].py,
                    poses[all_edges[i].index_to].pz,
                    normalize_angle(poses[all_edges[i].index_to].om),
                    normalize_angle(poses[all_edges[i].index_to].fi),
                    normalize_angle(poses[all_edges[i].index_to].ka),
                    all_edges[i].relative_pose_tb.px,
                    all_edges[i].relative_pose_tb.py,
                    all_edges[i].relative_pose_tb.pz,
                    normalize_angle(all_edges[i].relative_pose_tb.om),
                    normalize_angle(all_edges[i].relative_pose_tb.fi),
                    normalize_angle(all_edges[i].relative_pose_tb.ka));
                relative_pose_obs_eq_tait_bryan_wc_case1_jacobian(
                    jacobian,
                    poses[all_edges[i].index_from].px,
                    poses[all_edges[i].index_from].py,
                    poses[all_edges[i].index_from].pz,
                    normalize_angle(poses[all_edges[i].index_from].om),
                    normalize_angle(poses[all_edges[i].index_from].fi),
                    normalize_angle(poses[all_edges[i].index_from].ka),
                    poses[all_edges[i].index_to].px,
                    poses[all_edges[i].index_to].py,
                    poses[all_edges[i].index_to].pz,
                    normalize_angle(poses[all_edges[i].index_to].om),
                    normalize_angle(poses[all_edges[i].index_to].fi),
                    normalize_angle(poses[all_edges[i].index_to].ka));
            }
            else if (is_cw)
            {
                relative_pose_obs_eq_tait_bryan_cw_case1(
                    delta,
                    poses[all_edges[i].index_from].px,
                    poses[all_edges[i].index_from].py,
                    poses[all_edges[i].index_from].pz,
                    normalize_angle(poses[all_edges[i].index_from].om),
                    normalize_angle(poses[all_edges[i].index_from].fi),
                    normalize_angle(poses[all_edges[i].index_from].ka),
                    poses[all_edges[i].index_to].px,
                    poses[all_edges[i].index_to].py,
                    poses[all_edges[i].index_to].pz,
                    normalize_angle(poses[all_edges[i].index_to].om),
                    normalize_angle(poses[all_edges[i].index_to].fi),
                    normalize_angle(poses[all_edges[i].index_to].ka),
                    all_edges[i].relative_pose_tb.px,
                    all_edges[i].relative_pose_tb.py,
                    all_edges[i].relative_pose_tb.pz,
                    normalize_angle(all_edges[i].relative_pose_tb.om),
                    normalize_angle(all_edges[i].relative_pose_tb.fi),
                    normalize_angle(all_edges[i].relative_pose_tb.ka));
                relative_pose_obs_eq_tait_bryan_cw_case1_jacobian(
                    jacobian,
                    poses[all_edges[i].index_from].px,
                    poses[all_edges[i].index_from].py,
                    poses[all_edges[i].index_from].pz,
                    normalize_angle(poses[all_edges[i].index_from].om),
                    normalize_angle(poses[all_edges[i].index_from].fi),
                    normalize_angle(poses[all_edges[i].index_from].ka),
                    poses[all_edges[i].index_to].px,
                    poses[all_edges[i].index_to].py,
                    poses[all_edges[i].index_to].pz,
                    normalize_angle(poses[all_edges[i].index_to].om),
                    normalize_angle(poses[all_edges[i].index_to].fi),
                    normalize_angle(poses[all_edges[i].index_to].ka));
            }

            int ir = tripletListB.size();

            int ic_1 = all_edges[i].index_from * 6;
            int ic_2 = all_edges[i].index_to * 6;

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
            }

            tripletListB.emplace_back(ir, 0, delta(0, 0));
            tripletListB.emplace_back(ir + 1, 0, delta(1, 0));
            tripletListB.emplace_back(ir + 2, 0, delta(2, 0));
            tripletListB.emplace_back(ir + 3, 0, normalize_angle(delta(3, 0)));
            tripletListB.emplace_back(ir + 4, 0, normalize_angle(delta(4, 0)));
            tripletListB.emplace_back(ir + 5, 0, normalize_angle(delta(5, 0)));

            tripletListP.emplace_back(ir, ir, all_edges[i].relative_pose_tb_weights.px * cauchy((delta(0, 0)), 1));
            tripletListP.emplace_back(ir + 1, ir + 1, all_edges[i].relative_pose_tb_weights.py * cauchy((delta(1, 0)), 1));
            tripletListP.emplace_back(ir + 2, ir + 2, all_edges[i].relative_pose_tb_weights.pz * cauchy((delta(2, 0)), 1));
            tripletListP.emplace_back(ir + 3, ir + 3, all_edges[i].relative_pose_tb_weights.om * cauchy(normalize_angle(delta(3, 0)), 1));
            tripletListP.emplace_back(ir + 4, ir + 4, all_edges[i].relative_pose_tb_weights.fi * cauchy(normalize_angle(delta(4, 0)), 1));
            tripletListP.emplace_back(ir + 5, ir + 5, all_edges[i].relative_pose_tb_weights.ka * cauchy(normalize_angle(delta(5, 0)), 1));
        }

        if (gcps.gpcs.size() == 0)
        {
            if (is_fix_first_node)
            {
                int ir = tripletListB.size();
                tripletListA.emplace_back(ir, 0, 1);
                tripletListA.emplace_back(ir + 1, 1, 1);
                tripletListA.emplace_back(ir + 2, 2, 1);
                tripletListA.emplace_back(ir + 3, 3, 1);
                tripletListA.emplace_back(ir + 4, 4, 1);
                tripletListA.emplace_back(ir + 5, 5, 1);

                tripletListP.emplace_back(ir, ir, 1);
                tripletListP.emplace_back(ir + 1, ir + 1, 1);
                tripletListP.emplace_back(ir + 2, ir + 2, 1);
                tripletListP.emplace_back(ir + 3, ir + 3, 1);
                tripletListP.emplace_back(ir + 4, ir + 4, 1);
                tripletListP.emplace_back(ir + 5, ir + 5, 1);

                tripletListB.emplace_back(ir, 0, 0);
                tripletListB.emplace_back(ir + 1, 0, 0);
                tripletListB.emplace_back(ir + 2, 0, 0);
                tripletListB.emplace_back(ir + 3, 0, 0);
                tripletListB.emplace_back(ir + 4, 0, 0);
                tripletListB.emplace_back(ir + 5, 0, 0);
            }
        }

        // gnss
        // for (const auto &pc : point_clouds_container.point_clouds)
        for (int index_pose = 0; use_gnss_correspondences && index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {
            const auto& pc = point_clouds_container.point_clouds[index_pose];
            for (int i = 0; i < gnss.gnss_poses.size(); i++)
            {
                if (const auto index = gnss.matching_trajectory_node(pc, i))
                {
                    Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                    TaitBryanPose pose_s;
                    pose_s = pose_tait_bryan_from_affine_matrix(m_poses[index_pose]);
                    Eigen::Vector3d p_s = pc.local_trajectory[*index].m_pose.translation();
                    point_to_point_source_to_target_tait_bryan_wc_jacobian(
                        jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                    double delta_x;
                    double delta_y;
                    double delta_z;
                    // Eigen::Vector3d p_t(gnss.gnss_poses[i].x - gnss.offset_x, gnss.gnss_poses[i].y - gnss.offset_y,
                    // gnss.gnss_poses[i].alt - gnss.offset_alt);
                    Eigen::Vector3d p_t(
                        gnss.gnss_poses[i].enu_x - point_clouds_container.offset.x(),
                        gnss.gnss_poses[i].enu_y - point_clouds_container.offset.y(),
                        gnss.gnss_poses[i].enu_z - point_clouds_container.offset.z());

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
                        p_t.x(),
                        p_t.y(),
                        p_t.z());

                    int ir = tripletListB.size();
                    int ic = index_pose * 6;
                    for (int row = 0; row < 3; row++)
                    {
                        for (int col = 0; col < 6; col++)
                        {
                            if (jacobian(row, col) != 0.0)
                            {
                                tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                            }
                        }
                    }
                    const auto w = gnss.filter.weights(gnss.gnss_poses[i].hdop, gnss.gnss_poses[i].vdop, 0.01);
                    tripletListP.emplace_back(ir, ir, get_cauchy_w(delta_x, 1) * w.horizontal);
                    tripletListP.emplace_back(ir + 1, ir + 1, get_cauchy_w(delta_y, 1) * w.horizontal);
                    tripletListP.emplace_back(ir + 2, ir + 2, get_cauchy_w(delta_z, 1) * w.vertical);

                    tripletListB.emplace_back(ir, 0, delta_x);
                    tripletListB.emplace_back(ir + 1, 0, delta_y);
                    tripletListB.emplace_back(ir + 2, 0, delta_z);
                }
            }
        }
        //

        // GCPs
        for (int i = 0; i < gcps.gpcs.size(); i++)
        {
            if (!is_linked(gcps.gpcs[i], point_clouds_container))
                continue;
            Eigen::Vector3d p_s = point_clouds_container.point_clouds[gcps.gpcs[i].index_to_node_inner]
                                      .local_trajectory[gcps.gpcs[i].index_to_node_outer]
                                      .m_pose.translation();

            Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
            TaitBryanPose pose_s;
            pose_s = pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[gcps.gpcs[i].index_to_node_inner].m_pose);

            point_to_point_source_to_target_tait_bryan_wc_jacobian(
                jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

            double delta_x;
            double delta_y;
            double delta_z;
            Eigen::Vector3d p_t(gcps.gpcs[i].x, gcps.gpcs[i].y, gcps.gpcs[i].z + gcps.gpcs[i].lidar_height_above_ground);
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
                p_t.x(),
                p_t.y(),
                p_t.z());

            int ir = tripletListB.size();
            int ic = gcps.gpcs[i].index_to_node_inner * 6;

            for (int row = 0; row < 3; row++)
            {
                for (int col = 0; col < 6; col++)
                {
                    if (jacobian(row, col) != 0.0)
                    {
                        tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                    }
                }
            }
            tripletListP.emplace_back(ir + 0, ir + 0, (1.0 / (gcps.gpcs[i].sigma_x * gcps.gpcs[i].sigma_x)) * get_cauchy_w(delta_x, 1));
            tripletListP.emplace_back(ir + 1, ir + 1, (1.0 / (gcps.gpcs[i].sigma_y * gcps.gpcs[i].sigma_y)) * get_cauchy_w(delta_y, 1));
            tripletListP.emplace_back(ir + 2, ir + 2, (1.0 / (gcps.gpcs[i].sigma_z * gcps.gpcs[i].sigma_z)) * get_cauchy_w(delta_z, 1));

            tripletListB.emplace_back(ir, 0, delta_x);
            tripletListB.emplace_back(ir + 1, 0, delta_y);
            tripletListB.emplace_back(ir + 2, 0, delta_z);

            std::cout << "gcp: delta_x " << delta_x << " delta_y " << delta_y << " delta_z " << delta_z << std::endl;
        }

        // CPs
        for (int i = 0; i < cps.cps.size(); i++)
        {
            if (!is_linked(cps.cps[i], point_clouds_container))
                continue;
            if (!cps.cps[i].is_z_0)
            {
                Eigen::Vector3d p_s(cps.cps[i].x_source_local, cps.cps[i].y_source_local, cps.cps[i].z_source_local);

                Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                TaitBryanPose pose_s;
                pose_s = pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[cps.cps[i].index_to_pose].m_pose);

                point_to_point_source_to_target_tait_bryan_wc_jacobian(
                    jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                double delta_x;
                double delta_y;
                double delta_z;
                Eigen::Vector3d p_t(cps.cps[i].x_target_global, cps.cps[i].y_target_global, cps.cps[i].z_target_global);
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
                    p_t.x(),
                    p_t.y(),
                    p_t.z());

                int ir = tripletListB.size();
                int ic = cps.cps[i].index_to_pose * 6;

                for (int row = 0; row < 3; row++)
                {
                    for (int col = 0; col < 6; col++)
                    {
                        if (jacobian(row, col) != 0.0)
                        {
                            tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                        }
                    }
                }
                tripletListP.emplace_back(ir + 0, ir + 0, (1.0 / (cps.cps[i].sigma_x * cps.cps[i].sigma_x)) * get_cauchy_w(delta_x, 1));
                tripletListP.emplace_back(ir + 1, ir + 1, (1.0 / (cps.cps[i].sigma_y * cps.cps[i].sigma_y)) * get_cauchy_w(delta_y, 1));
                tripletListP.emplace_back(ir + 2, ir + 2, (1.0 / (cps.cps[i].sigma_z * cps.cps[i].sigma_z)) * get_cauchy_w(delta_z, 1));

                tripletListB.emplace_back(ir, 0, delta_x);
                tripletListB.emplace_back(ir + 1, 0, delta_y);
                tripletListB.emplace_back(ir + 2, 0, delta_z);

                std::cout << "cp [not z == 0]: delta_x " << delta_x << " delta_y " << delta_y << " delta_z " << delta_z << std::endl;
            }
            else
            {
                Eigen::Vector3d p_s(cps.cps[i].x_source_local, cps.cps[i].y_source_local, cps.cps[i].z_source_local);

                Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                TaitBryanPose pose_s;
                pose_s = pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[cps.cps[i].index_to_pose].m_pose);

                point_to_point_source_to_target_tait_bryan_wc_jacobian(
                    jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                double delta_x;
                double delta_y;
                double delta_z;
                Eigen::Vector3d p_t(cps.cps[i].x_target_global, cps.cps[i].y_target_global, 0.0 /*cps.cps[i].z_target_global*/);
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
                    p_t.x(),
                    p_t.y(),
                    p_t.z());

                int ir = tripletListB.size();
                int ic = cps.cps[i].index_to_pose * 6;

                for (int row = 2; row < 3; row++)
                {
                    for (int col = 0; col < 6; col++)
                    {
                        if (jacobian(row, col) != 0.0)
                        {
                            tripletListA.emplace_back(ir, ic + col, -jacobian(row, col));
                        }
                    }
                }
                // tripletListP.emplace_back(ir + 0, ir + 0, (1.0 / (cps.cps[i].sigma_x * cps.cps[i].sigma_x)) * get_cauchy_w(delta_x, 1));
                // tripletListP.emplace_back(ir + 1, ir + 1, (1.0 / (cps.cps[i].sigma_y * cps.cps[i].sigma_y)) * get_cauchy_w(delta_y, 1));
                tripletListP.emplace_back(ir, ir, (1.0 / (cps.cps[i].sigma_z * cps.cps[i].sigma_z)));

                // tripletListB.emplace_back(ir, 0, delta_x);
                // tripletListB.emplace_back(ir + 1, 0, delta_y);
                tripletListB.emplace_back(ir, 0, delta_z);

                std::cout << "cp [not z == 0]: delta_z " << delta_z << std::endl;
            }
        }

        // fuse_inclination_from_imu

        double error_imu = 0;
        double error_imu_sum = 0;

        for (int index_pose = 0; index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {
            const auto& pc = point_clouds_container.point_clouds[index_pose];
            if (!pc.fuse_inclination_from_IMU)
            {
                continue;
            }
            if (pc.local_trajectory.size() == 0)
            {
                continue;
            }

            TaitBryanPose target_pose;
            target_pose.om = pc.local_trajectory[0].imu_om_fi_ka.x();
            target_pose.fi = pc.local_trajectory[0].imu_om_fi_ka.y();
            target_pose.ka = pc.local_trajectory[0].imu_om_fi_ka.z();
            target_pose.px = pc.m_pose(0, 3);
            target_pose.py = pc.m_pose(1, 3);
            target_pose.pz = pc.m_pose(2, 3);

            Eigen::Affine3d target_mpose = affine_matrix_from_pose_tait_bryan(target_pose);

            double xtg = target_mpose(0, 3);
            double ytg = target_mpose(1, 3);
            double ztg = target_mpose(2, 3);
            double vzx = target_mpose(0, 2);
            double vzy = target_mpose(1, 2);
            double vzz = target_mpose(2, 2);

            TaitBryanPose current_pose = pose_tait_bryan_from_affine_matrix(pc.m_pose);

            Eigen::Matrix<double, 1, 1> delta;
            point_to_plane_tait_bryan_wc(
                delta,
                current_pose.px,
                current_pose.py,
                current_pose.pz,
                current_pose.om,
                current_pose.fi,
                current_pose.ka,
                1,
                0,
                0, // add 0,1,0
                xtg,
                ytg,
                ztg,
                vzx,
                vzy,
                vzz);

            Eigen::Matrix<double, 1, 6> delta_jacobian;
            point_to_plane_tait_bryan_wc_jacobian(
                delta_jacobian,
                current_pose.px,
                current_pose.py,
                current_pose.pz,
                current_pose.om,
                current_pose.fi,
                current_pose.ka,
                1,
                0,
                0,
                xtg,
                ytg,
                ztg,
                vzx,
                vzy,
                vzz);

            int ir = tripletListB.size();
            int ic = index_pose * 6;
            tripletListA.emplace_back(ir + 0, ic + 3, -delta_jacobian(0, 3));
            tripletListA.emplace_back(ir + 0, ic + 4, -delta_jacobian(0, 4));

            tripletListP.emplace_back(ir, ir, /*get_cauchy_w(delta(0, 0), 1) * 10000*/ 1);

            tripletListB.emplace_back(ir, 0, delta(0, 0));

            ///////////////////////////////
            point_to_plane_tait_bryan_wc(
                delta,
                current_pose.px,
                current_pose.py,
                current_pose.pz,
                current_pose.om,
                current_pose.fi,
                current_pose.ka,
                0,
                1,
                0,
                xtg,
                ytg,
                ztg,
                vzx,
                vzy,
                vzz);

            point_to_plane_tait_bryan_wc_jacobian(
                delta_jacobian,
                current_pose.px,
                current_pose.py,
                current_pose.pz,
                current_pose.om,
                current_pose.fi,
                current_pose.ka,
                0,
                1,
                0,
                xtg,
                ytg,
                ztg,
                vzx,
                vzy,
                vzz);

            ir = tripletListB.size();
            ic = index_pose * 6;
            tripletListA.emplace_back(ir + 0, ic + 3, -delta_jacobian(0, 3));
            tripletListA.emplace_back(ir + 0, ic + 4, -delta_jacobian(0, 4));

            tripletListP.emplace_back(ir, ir, /*get_cauchy_w(delta(0, 0), 1) * 10000*/ 1);

            tripletListB.emplace_back(ir, 0, delta(0, 0));
        }
        /*for (int index_pose = 0; index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {

            const auto &pc = point_clouds_container.point_clouds[index_pose];
            if (!pc.fuse_inclination_from_IMU)
            {
                continue;
            }
            if (pc.local_trajectory.size() == 0)
            {
                continue;
            }

            TaitBryanPose current_pose = pose_tait_bryan_from_affine_matrix(pc.m_pose);
            TaitBryanPose desired_pose = current_pose;
            desired_pose.om = pc.local_trajectory[0].imu_om_fi_ka.x();
            desired_pose.fi = pc.local_trajectory[0].imu_om_fi_ka.y();

            Eigen::Affine3d desired_mpose = affine_matrix_from_pose_tait_bryan(desired_pose);
            Eigen::Vector3d vx(desired_mpose(0, 0), desired_mpose(1, 0), desired_mpose(2, 0));
            Eigen::Vector3d vy(desired_mpose(0, 1), desired_mpose(1, 1), desired_mpose(2, 1));
            Eigen::Vector3d point_on_target_line(desired_mpose(0, 3), desired_mpose(1, 3), desired_mpose(2, 3));

            Eigen::Vector3d point_source_local(0, 0, 1);

            Eigen::Matrix<double, 2, 1> delta;
            point_to_line_tait_bryan_wc(delta,
                                        current_pose.px, current_pose.py, current_pose.pz, current_pose.om, current_pose.fi,
        current_pose.ka, point_source_local.x(), point_source_local.y(), point_source_local.z(), point_on_target_line.x(),
        point_on_target_line.y(), point_on_target_line.z(), vx.x(), vx.y(), vx.z(), vy.x(), vy.y(), vy.z());

            Eigen::Matrix<double, 2, 6> delta_jacobian;
            point_to_line_tait_bryan_wc_jacobian(delta_jacobian,
                                                 current_pose.px, current_pose.py, current_pose.pz, current_pose.om, current_pose.fi,
        current_pose.ka, point_source_local.x(), point_source_local.y(), point_source_local.z(), point_on_target_line.x(),
        point_on_target_line.y(), point_on_target_line.z(), vx.x(), vx.y(), vx.z(), vy.x(), vy.y(), vy.z());

            int ir = tripletListB.size();
            int ic = index_pose * 6;
            tripletListA.emplace_back(ir + 0, ic + 3, -delta_jacobian(0, 3));
            tripletListA.emplace_back(ir + 0, ic + 4, -delta_jacobian(0, 4));

            tripletListA.emplace_back(ir + 1, ic + 3, -delta_jacobian(1, 3));
            tripletListA.emplace_back(ir + 1, ic + 4, -delta_jacobian(1, 4));

            //tripletListP.emplace_back(ir, ir, get_cauchy_w(delta(0, 0), 1));
            //tripletListP.emplace_back(ir + 1, ir + 1, get_cauchy_w(delta(1, 0), 1));

            tripletListP.emplace_back(ir, ir, 10000);
            tripletListP.emplace_back(ir + 1, ir + 1, 10000);

            tripletListB.emplace_back(ir, 0, delta(0, 0));
            tripletListB.emplace_back(ir + 1, 0, delta(1, 0));

            std::cout << "delta(0, 0) " << delta(0, 0) << " delta(1, 0) " << delta(1, 0) << std::endl;

            error_imu += sqrt(delta(0, 0) * delta(0, 0) + delta(1, 0) * delta(1, 0));
            error_imu_sum++;
        }*/

        if (error_imu_sum > 0)
        {
            std::cout << "------------------------------" << std::endl;
            std::cout << "error imu: " << error_imu / error_imu_sum << std::endl;
        }

        for (int index_pose = 0; index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {
            if (point_clouds_container.point_clouds[index_pose].fixed_x)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }

            if (point_clouds_container.point_clouds[index_pose].fixed_y)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6 + 1;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }

            if (point_clouds_container.point_clouds[index_pose].fixed_z)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6 + 2;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }

            if (point_clouds_container.point_clouds[index_pose].fixed_om)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6 + 3;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }

            if (point_clouds_container.point_clouds[index_pose].fixed_fi)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6 + 4;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }

            if (point_clouds_container.point_clouds[index_pose].fixed_ka)
            {
                int ir = tripletListB.size();
                int ic = index_pose * 6 + 5;
                tripletListA.emplace_back(ir + 0, ic, 1000000000000);
                tripletListP.emplace_back(ir, ir, 1);
                tripletListB.emplace_back(ir, 0, 0);
            }
        }

        Eigen::SparseMatrix<double> matA(tripletListB.size(), point_clouds_container.point_clouds.size() * 6);
        Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
        Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

        matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
        matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
        matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

        Eigen::SparseMatrix<double> AtPA(point_clouds_container.point_clouds.size() * 6, point_clouds_container.point_clouds.size() * 6);
        Eigen::SparseMatrix<double> AtPB(point_clouds_container.point_clouds.size() * 6, 1);

        {
            Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
            AtPA = (AtP)*matA;
            AtPB = (AtP)*matB;
        }

        tripletListA.clear();
        tripletListP.clear();
        tripletListB.clear();

        std::cout << "AtPA.size: " << AtPA.size() << std::endl;
        std::cout << "AtPB.size: " << AtPB.size() << std::endl;

        std::cout << "start solving AtPA=AtPB" << std::endl;
        Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);

        std::cout << "x = solver.solve(AtPB)" << std::endl;
        Eigen::SparseMatrix<double> x = solver.solve(AtPB);

        std::vector<double> h_x;

        for (int k = 0; k < x.outerSize(); ++k)
        {
            for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            {
                h_x.push_back(it.value());
            }
        }

        std::cout << "h_x.size(): " << h_x.size() << std::endl;

        std::cout << "AtPA=AtPB SOLVED" << std::endl;

        if (h_x.size() == 6 * point_clouds_container.point_clouds.size())
        {
            int counter = 0;

            for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
            {
                TaitBryanPose pose = poses[i];
                pose.px += h_x[counter++];
                pose.py += h_x[counter++];
                pose.pz += h_x[counter++];
                pose.om += h_x[counter++];
                pose.fi += h_x[counter++];
                pose.ka += h_x[counter++];

                if (!point_clouds_container.point_clouds[i].fixed_x)
                {
                    poses[i].px = pose.px;
                }
                if (!point_clouds_container.point_clouds[i].fixed_y)
                {
                    poses[i].py = pose.py;
                }
                if (!point_clouds_container.point_clouds[i].fixed_z)
                {
                    poses[i].pz = pose.pz;
                }
                if (!point_clouds_container.point_clouds[i].fixed_om)
                {
                    poses[i].om = pose.om;
                }
                if (!point_clouds_container.point_clouds[i].fixed_fi)
                {
                    poses[i].fi = pose.fi;
                }
                if (!point_clouds_container.point_clouds[i].fixed_ka)
                {
                    poses[i].ka = pose.ka;
                }
            }
            std::cout << "optimizing with tait bryan finished" << std::endl;
        }
        else
        {
            std::cout << "optimizing with tait bryan FAILED" << std::endl;
            std::cout << "h_x.size(): " << h_x.size() << " should be: " << 6 * point_clouds_container.point_clouds.size() << std::endl;
            is_ok = false;
            break;
        }

        if (is_ok)
        {
            for (size_t i = 0; i < m_poses.size(); i++)
            {
                if (is_wc)
                {
                    m_poses[i] = affine_matrix_from_pose_tait_bryan(poses[i]);
                }
                else if (is_cw)
                {
                    m_poses[i] = affine_matrix_from_pose_tait_bryan(poses[i]).inverse();
                }
            }
        }

        if (is_ok)
        {
            for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
            {
                point_clouds_container.point_clouds[i].m_pose = m_poses[i];
                point_clouds_container.point_clouds[i].pose =
                    pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose);
                point_clouds_container.point_clouds[i].gui_translation[0] = point_clouds_container.point_clouds[i].pose.px;
                point_clouds_container.point_clouds[i].gui_translation[1] = point_clouds_container.point_clouds[i].pose.py;
                point_clouds_container.point_clouds[i].gui_translation[2] = point_clouds_container.point_clouds[i].pose.pz;
                point_clouds_container.point_clouds[i].gui_rotation[0] = rad2deg(point_clouds_container.point_clouds[i].pose.om);
                point_clouds_container.point_clouds[i].gui_rotation[1] = rad2deg(point_clouds_container.point_clouds[i].pose.fi);
                point_clouds_container.point_clouds[i].gui_rotation[2] = rad2deg(point_clouds_container.point_clouds[i].pose.ka);
            }
        }
    }

    ///////////////////////////////////////////////////////////////////
    // GCP report
    std::cout << "----------------------------" << std::endl;
    std::cout << "Ground control points report" << std::endl;
    for (int i = 0; i < gcps.gpcs.size(); i++)
    {
        if (!is_linked(gcps.gpcs[i], point_clouds_container))
        {
            std::cout << "--" << std::endl << "GCP[" << i << "] name: '" << gcps.gpcs[i].name << "' unlinked, skipped" << std::endl;
            continue;
        }
        std::cout << "--" << std::endl;

        Eigen::Vector3d p_s = point_clouds_container.point_clouds[gcps.gpcs[i].index_to_node_inner]
                                  .local_trajectory[gcps.gpcs[i].index_to_node_outer]
                                  .m_pose.translation();
        TaitBryanPose pose_s;
        pose_s = pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[gcps.gpcs[i].index_to_node_inner].m_pose);

        double delta_x;
        double delta_y;
        double delta_z;
        Eigen::Vector3d p_t(gcps.gpcs[i].x, gcps.gpcs[i].y, gcps.gpcs[i].z + gcps.gpcs[i].lidar_height_above_ground);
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
            p_t.x(),
            p_t.y(),
            p_t.z());

        std::cout << "GCP[" << i << "] name: '" << gcps.gpcs[i].name << "'" << std::endl;
        std::cout << "lidar_height_above_ground: " << gcps.gpcs[i].lidar_height_above_ground << " " << std::endl;

        std::cout << "delta_x: " << delta_x << " [m], delta_y: " << delta_y << " [m], delta_z: " << delta_z << " [m]" << std::endl;
        std::cout << "GCP->                              x:" << gcps.gpcs[i].x << " [m], y:" << gcps.gpcs[i].y
                  << " [m], z:" << gcps.gpcs[i].z << " [m]" << std::endl;

        Eigen::Vector3d pp = point_clouds_container.point_clouds[gcps.gpcs[i].index_to_node_inner].m_pose * p_s;
        std::cout << "TrajectoryNode (center of LiDAR)-> x:" << pp.x() << " [m], y:" << pp.y() << " [m], z:" << pp.z() << " [m]"
                  << std::endl;
        std::cout << "--" << std::endl;
    }
    std::cout << "Compute Pose Graph SLAM FINISHED" << std::endl;
}

void PoseGraphLoopClosure::compute_pose_graph_slam(
    PointClouds& point_clouds_container, GNSS& gnss, GroundControlPoints& gcps, ControlPoints& cps)
{
    if (keep_initial_trajectory_curvature)
        set_initial_poses_as_motion_model(point_clouds_container);
    else
        set_current_poses_as_motion_model(point_clouds_container);
    graph_slam(point_clouds_container, gnss, gcps, cps);
}

void PoseGraphLoopClosure::FuseTrajectoryWithGNSS(PointClouds& point_clouds_container, GNSS& gnss)
{
    log_accepted_gnss(gnss);
    for (int iter = 0; iter < 30; iter++)
    {
        std::vector<Eigen::Triplet<double>> tripletListA;
        std::vector<Eigen::Triplet<double>> tripletListP;
        std::vector<Eigen::Triplet<double>> tripletListB;
        Eigen::Affine3d m_pose = Eigen::Affine3d::Identity();
        bool is_ok = true;

        for (int index_pose = 0; index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {
            const auto& pc = point_clouds_container.point_clouds[index_pose];

            double time_stamp = pc.timestamps[0];

            auto it = std::lower_bound(
                gnss.gnss_poses.begin(),
                gnss.gnss_poses.end(),
                time_stamp,
                [](const GNSS::GlobalPose& lhs, const double& time) -> bool
                {
                    return lhs.timestamp < time;
                });

            int index = it - gnss.gnss_poses.begin() - 1;

            if (index > 0 && index < gnss.gnss_poses.size() && gnss.accepts(gnss.gnss_poses[index]))
            {
                if (fabs(time_stamp - gnss.gnss_poses[index].timestamp) < GNSS::max_time_difference_ns)
                {
                    Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                    TaitBryanPose pose_s;
                    pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
                    Eigen::Vector3d p_s = pc.m_pose.translation();
                    point_to_point_source_to_target_tait_bryan_wc_jacobian(
                        jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                    double delta_x;
                    double delta_y;
                    double delta_z;
                    Eigen::Vector3d p_t(
                        gnss.gnss_poses[index].enu_x - point_clouds_container.offset.x(),
                        gnss.gnss_poses[index].enu_y - point_clouds_container.offset.y(),
                        gnss.gnss_poses[index].enu_z - point_clouds_container.offset.z());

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
                        p_t.x(),
                        p_t.y(),
                        p_t.z());

                    int ir = tripletListB.size();
                    int ic = 0;
                    for (int row = 0; row < 3; row++)
                    {
                        for (int col = 0; col < 6; col++)
                        {
                            if (jacobian(row, col) != 0.0)
                            {
                                tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                            }
                        }
                    }

                    const auto w = gnss.filter.weights(gnss.gnss_poses[index].hdop, gnss.gnss_poses[index].vdop, 1.0);
                    tripletListP.emplace_back(ir, ir, w.horizontal);
                    tripletListP.emplace_back(ir + 1, ir + 1, w.horizontal);
                    tripletListP.emplace_back(ir + 2, ir + 2, w.vertical);

                    tripletListB.emplace_back(ir, 0, delta_x);
                    tripletListB.emplace_back(ir + 1, 0, delta_y);
                    tripletListB.emplace_back(ir + 2, 0, delta_z);
                }
            }
        }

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

        std::cout << "AtPA.size: " << AtPA.size() << std::endl;
        std::cout << "AtPB.size: " << AtPB.size() << std::endl;

        std::cout << "start solving AtPA=AtPB" << std::endl;
        Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);

        std::cout << "x = solver.solve(AtPB)" << std::endl;
        Eigen::SparseMatrix<double> x = solver.solve(AtPB);

        std::vector<double> h_x;

        for (int k = 0; k < x.outerSize(); ++k)
        {
            for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            {
                std::cout << it.value() << std::endl;
                h_x.push_back(it.value());
            }
        }

        std::cout << "h_x.size(): " << h_x.size() << std::endl;

        std::cout << "AtPA=AtPB SOLVED" << std::endl;
        TaitBryanPose pose;

        if (h_x.size() == 6)
        {
            int counter = 0;
            pose.px = h_x[counter++];
            pose.py = h_x[counter++];
            pose.pz = h_x[counter++];
            pose.om = h_x[counter++];
            pose.fi = h_x[counter++];
            pose.ka = h_x[counter++];
            is_ok = true;
            std::cout << "optimizing with tait bryan finished" << std::endl;
        }
        else
        {
            std::cout << "optimizing with tait bryan FAILED" << std::endl;
            std::cout << "h_x.size(): " << h_x.size() << " should be: " << 6 * point_clouds_container.point_clouds.size() << std::endl;
            is_ok = false;
        }

        if (is_ok)
        {
            m_pose = affine_matrix_from_pose_tait_bryan(pose);

            for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
            {
                point_clouds_container.point_clouds[i].m_pose = m_pose * point_clouds_container.point_clouds[i].m_pose;
                point_clouds_container.point_clouds[i].pose =
                    pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose);
                point_clouds_container.point_clouds[i].gui_translation[0] = point_clouds_container.point_clouds[i].pose.px;
                point_clouds_container.point_clouds[i].gui_translation[1] = point_clouds_container.point_clouds[i].pose.py;
                point_clouds_container.point_clouds[i].gui_translation[2] = point_clouds_container.point_clouds[i].pose.pz;
                point_clouds_container.point_clouds[i].gui_rotation[0] = rad2deg(point_clouds_container.point_clouds[i].pose.om);
                point_clouds_container.point_clouds[i].gui_rotation[1] = rad2deg(point_clouds_container.point_clouds[i].pose.fi);
                point_clouds_container.point_clouds[i].gui_rotation[2] = rad2deg(point_clouds_container.point_clouds[i].pose.ka);
            }
        }
    }
}

// Mirrors FuseTrajectoryWithGNSS() above -- same single-rigid-6DOF-transform
// least-squares fit, applied to every point cloud pose in one shot, just
// matched against a TUM trajectory instead of a GNSS one. The one real
// difference is the timestamp comparison: pc.timestamps[0] is Unix-epoch
// nanoseconds (as GNSS's own .timestamp happens to share, hence
// FuseTrajectoryWithGNSS's direct comparison), while TUM's timestamp field
// is Unix-epoch seconds -- scaled up by 1e9 here before comparing, same fix
// as renderTUM()'s correspondence lines in multi_view_tls_registration_gui.cpp.
//
// Unlike FuseTrajectoryWithGNSS, the normal equations here are accumulated
// as dense 6x6/6x1 blocks (one rank-3 Ai^T*Ai / Ai^T*bi update per
// observation) rather than via triplet lists into a sparse matA/matP/matB --
// there are always exactly 6 unknowns (one shared rigid delta-pose) and the
// observation weight P is always identity, so the sparse machinery buys
// nothing here.
void PoseGraphLoopClosure::FuseTrajectoryWithTUM(PointClouds& point_clouds_container, TUM& tum)
{
    for (int iter = 0; iter < 30; iter++)
    {
        Eigen::Matrix<double, 6, 6> AtPA = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> AtPB = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Affine3d m_pose = Eigen::Affine3d::Identity();
        int num_observations = 0;

        for (int index_pose = 0; index_pose < point_clouds_container.point_clouds.size(); index_pose++)
        {
            const auto& pc = point_clouds_container.point_clouds[index_pose];

            double time_stamp_ns = pc.timestamps[0];

            auto it = std::lower_bound(
                tum.tum_poses.begin(),
                tum.tum_poses.end(),
                time_stamp_ns,
                [](const TUM::TumPose& lhs, const double& time) -> bool
                {
                    return lhs.timestamp * 1.0e9 < time;
                });

            int index = it - tum.tum_poses.begin() - 1;

            if (index > 0 && index < tum.tum_poses.size())
            {
                if (fabs(time_stamp_ns - tum.tum_poses[index].timestamp * 1.0e9) < 5.0e8) // 0.5s, in ns
                {
                    Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
                    TaitBryanPose pose_s;
                    pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
                    Eigen::Vector3d p_s = pc.m_pose.translation();
                    point_to_point_source_to_target_tait_bryan_wc_jacobian(
                        jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                    double delta_x;
                    double delta_y;
                    double delta_z;
                    Eigen::Vector3d p_t(
                        tum.tum_poses[index].x - point_clouds_container.offset.x(),
                        tum.tum_poses[index].y - point_clouds_container.offset.y(),
                        tum.tum_poses[index].z - point_clouds_container.offset.z());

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
                        p_t.x(),
                        p_t.y(),
                        p_t.z());

                    Eigen::Matrix<double, 3, 6> Ai = -jacobian;
                    Eigen::Vector3d bi(delta_x, delta_y, delta_z);

                    AtPA += Ai.transpose() * Ai;
                    AtPB += Ai.transpose() * bi;
                    ++num_observations;
                }
            }
        }

        bool is_ok = false;
        TaitBryanPose pose;

        if (num_observations > 0)
        {
            Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(AtPA);
            if (solver.info() == Eigen::Success)
            {
                Eigen::Matrix<double, 6, 1> x = solver.solve(AtPB);
                pose.px = x(0);
                pose.py = x(1);
                pose.pz = x(2);
                pose.om = x(3);
                pose.fi = x(4);
                pose.ka = x(5);
                is_ok = true;
            }
            else
            {
                std::cout << "FuseTrajectoryWithTUM: solving AtPA=AtPB FAILED" << std::endl;
            }
        }

        if (is_ok)
        {
            m_pose = affine_matrix_from_pose_tait_bryan(pose);

            for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
            {
                point_clouds_container.point_clouds[i].m_pose = m_pose * point_clouds_container.point_clouds[i].m_pose;
                point_clouds_container.point_clouds[i].pose =
                    pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose);
                point_clouds_container.point_clouds[i].gui_translation[0] = point_clouds_container.point_clouds[i].pose.px;
                point_clouds_container.point_clouds[i].gui_translation[1] = point_clouds_container.point_clouds[i].pose.py;
                point_clouds_container.point_clouds[i].gui_translation[2] = point_clouds_container.point_clouds[i].pose.pz;
                point_clouds_container.point_clouds[i].gui_rotation[0] = rad2deg(point_clouds_container.point_clouds[i].pose.om);
                point_clouds_container.point_clouds[i].gui_rotation[1] = rad2deg(point_clouds_container.point_clouds[i].pose.fi);
                point_clouds_container.point_clouds[i].gui_rotation[2] = rad2deg(point_clouds_container.point_clouds[i].pose.ka);
            }
        }
    }
}

namespace
{
    //! Points of the edge's two scans, each extended by its neighbouring scans: source in the local frame of scan
    //! e.index_to, target in the local frame of scan e.index_from.
    void edge_source_target(
        const PointClouds& point_clouds_container,
        const PoseGraphLoopClosure::Edge& e,
        int num_edge_extended_before,
        int num_edge_extended_after,
        std::vector<Eigen::Vector3d>& source,
        std::vector<Eigen::Vector3d>& target)
    {
        const auto& point_clouds = point_clouds_container.point_clouds;
        const auto gather = [&](int index_center, std::vector<Eigen::Vector3d>& points)
        {
            const Eigen::Affine3d m_center_inv = point_clouds[index_center].m_pose.inverse();
            for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
            {
                const int index = index_center + i;
                if (index >= 0 && index < static_cast<int>(point_clouds.size()))
                {
                    // Through the global frame, in two steps, so run_icp() gets exactly the points it always did.
                    const Eigen::Affine3d& m = point_clouds[index].m_pose;
                    for (const auto& p : point_clouds[index].points_local)
                    {
                        points.push_back(m_center_inv * (m * p));
                    }
                }
            }
        };
        gather(e.index_to, source);
        gather(e.index_from, target);
    }
} // namespace

bool PoseGraphLoopClosure::run_icp(
    PointClouds& point_clouds_container,
    int index_active_edge,
    float search_radius,
    int number_of_iterations,
    int num_edge_extended_before,
    int num_edge_extended_after)
{
    PairWiseICP icp;
    auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);
    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;
    edge_source_target(point_clouds_container, edges[index_active_edge], num_edge_extended_before, num_edge_extended_after, source, target);

    if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
    {
        edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
        return true;
    }
    return false;
}

std::pair<TaitBryanPose, IcpResidualStatistics> PoseGraphLoopClosure::compute_icp_uncertainty(
    const PointClouds& point_clouds_container,
    int index_active_edge,
    double search_radius,
    int num_edge_extended_before,
    int num_edge_extended_after,
    bool point_to_plane)
{
    const auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);
    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;
    edge_source_target(point_clouds_container, edges[index_active_edge], num_edge_extended_before, num_edge_extended_after, source, target);

    PairWiseICP icp;
    return point_to_plane ? icp.compute_icp_uncertainty_point_to_plane(source, target, m_pose, search_radius)
                          : icp.compute_icp_uncertainty(source, target, m_pose, search_radius);
}

IcpSpread PoseGraphLoopClosure::compute_icp_montecarlo(
    const PointClouds& point_clouds_container,
    int index_active_edge,
    double search_radius,
    int number_of_iterations,
    int num_edge_extended_before,
    int num_edge_extended_after,
    int number_of_runs,
    double start_offset_m,
    double start_offset_rad) const
{
    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;
    edge_source_target(point_clouds_container, edges[index_active_edge], num_edge_extended_before, num_edge_extended_after, source, target);

    PairWiseICP icp;
    return icp.compute_icp_montecarlo(
        source,
        target,
        affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb),
        search_radius,
        number_of_iterations,
        number_of_runs,
        start_offset_m,
        start_offset_rad);
}

std::vector<float> PoseGraphLoopClosure::icp_search_radii(float start_radius)
{
    std::vector<float> radii{ start_radius };
    for (const float radius : { 2.0f, 1.0f, 0.5f, 0.25f, 0.1f })
    {
        if (radius < start_radius * 0.999f)
        {
            radii.push_back(radius);
        }
    }
    return radii;
}