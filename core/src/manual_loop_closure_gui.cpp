#include <pch/pch.h>

#include <Core/core_gui.h>
#include <Core/export_laz.h>
#include <Core/gui_constants.h>
#include <Core/pfd_wrapper.hpp>
#include <Core/transformations.h>
#include <HDMapping/Assert.h>

#include <imgui.h>

namespace
{
    constexpr const char* pose_parameter_names[] = { "px", "py", "pz", "om", "fi", "ka" };

    //! Factors from px, py, pz [m] and om, fi, ka [rad] to mm and degrees.
    Eigen::Matrix<double, 6, 1> to_mm_deg()
    {
        return (Eigen::Matrix<double, 6, 1>() << 1000.0, 1000.0, 1000.0, rad2deg(1.0), rad2deg(1.0), rad2deg(1.0)).finished();
    }

    //! Pose covariance (px, py, pz [m], om, fi, ka [rad]) as a table in mm and degrees, diagonal highlighted.
    void covariance_table(const char* id, const Eigen::Matrix<double, 6, 6>& covariance_m_rad)
    {
        const Eigen::Matrix<double, 6, 1> scale = to_mm_deg();
        const Eigen::Matrix<double, 6, 6> covariance = scale.asDiagonal() * covariance_m_rad * scale.asDiagonal();
        if (ImGui::BeginTable(id, 7, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit))
        {
            ImGui::TableSetupColumn("");
            for (const char* name : pose_parameter_names)
                ImGui::TableSetupColumn(name);
            ImGui::TableHeadersRow();
            for (int row = 0; row < 6; row++)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(pose_parameter_names[row]);
                for (int col = 0; col < 6; col++)
                {
                    ImGui::TableNextColumn();
                    if (row == col)
                        ImGui::TableSetBgColor(ImGuiTableBgTarget_CellBg, ImGui::GetColorU32(ImGuiCol_TextSelectedBg));
                    ImGui::Text("% .9f", covariance(row, col));
                }
            }
            ImGui::EndTable();
        }
    }

    //! Runs the next "ICP all edges" step; finishes the run after the last one.
    void icp_all_edges_step(
        ManualPoseGraphLoopClosure& loop_closure,
        PointClouds& point_clouds_container,
        int num_edge_extended_before,
        int num_edge_extended_after)
    {
        const auto& edges = loop_closure.edges;
        auto& run = loop_closure.icp_all_edges_run;
        // The first step waits for a frame that shows the progress bar, since each step blocks the window.
        if (!run.progress_drawn)
        {
            return;
        }
        if (run.edge < static_cast<int>(edges.size()))
        {
            const float radius = run.radii[run.step];
            std::cout << "ICP all edges: edge " << run.edge + 1 << " of " << edges.size() << ", search radius " << radius << " m"
                      << std::endl;
            if (loop_closure.run_icp(point_clouds_container, run.edge, radius, 30, num_edge_extended_before, num_edge_extended_after))
            {
                run.step++;
            }
            else
            {
                std::cout << "ICP all edges: edge " << run.edge << " failed at search radius " << radius << " m" << std::endl;
                run.failed.push_back(run.edge);
                run.step = run.radii.size(); // an edge stops at its first failed step
            }
            if (run.step >= run.radii.size())
            {
                run.edge++;
                run.step = 0;
            }
        }
        if (run.edge >= static_cast<int>(edges.size()))
        {
            run.running = false;
            loop_closure.icp_failed_edges = run.failed;
            loop_closure.icp_all_edges_count = edges.size();
            std::cout << "ICP all edges: " << edges.size() - run.failed.size() << " of " << edges.size() << " edges refined" << std::endl;
        }
    }

    //! The "ICP all edges" button, start radius and progress.
    void icp_all_edges_gui(ManualPoseGraphLoopClosure& loop_closure)
    {
        const auto& edges = loop_closure.edges;
        auto& run = loop_closure.icp_all_edges_run;
        const auto format_duration = [](double seconds)
        {
            const int s = static_cast<int>(seconds + 0.5);
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%d:%02d", s / 60, s % 60);
            return std::string(buf);
        };

        if (run.running)
        {
            const size_t steps_per_edge = run.radii.size();
            const double done = static_cast<double>(run.edge * steps_per_edge + run.step);
            const double total = static_cast<double>(edges.size() * steps_per_edge);
            const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - run.start).count();
            char overlay[96];
            std::snprintf(
                overlay,
                sizeof(overlay),
                "edge %d of %zu, radius %.2f m",
                std::min(run.edge + 1, static_cast<int>(edges.size())),
                edges.size(),
                run.radii[std::min(run.step, steps_per_edge - 1)]);
            ImGui::ProgressBar(total > 0.0 ? static_cast<float>(done / total) : 1.0f, ImVec2(350, 0), overlay);
            ImGui::SameLine();
            if (ImGui::Button("Cancel"))
            {
                run.running = false;
                std::cout << "ICP all edges: cancelled after " << run.edge << " of " << edges.size() << " edges" << std::endl;
            }
            ImGui::SameLine();
            if (done > 0.0)
                ImGui::Text(
                    "%s elapsed, about %s left",
                    format_duration(elapsed).c_str(),
                    format_duration(elapsed * (total - done) / done).c_str());
            else
                ImGui::Text("%s elapsed", format_duration(elapsed).c_str());
            run.progress_drawn = true;
            return;
        }

        ImGui::BeginDisabled(edges.empty());
        if (ImGui::Button("ICP all edges"))
        {
            run = ManualPoseGraphLoopClosure::IcpAllEdgesRun{};
            run.running = true;
            run.radii = PoseGraphLoopClosure::icp_search_radii(static_cast<float>(loop_closure.icp_all_edges_start_radius));
            run.start = std::chrono::steady_clock::now();
            loop_closure.icp_all_edges_count = 0;
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip(
                "Refine every edge with ICP, coarse to fine from the start radius.\n"
                "Run before 'Compute Pose Graph SLAM': an edge added without ICP holds the current misalignment.");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGuiNumberWidth);
        ImGui::InputDouble("Start radius [m]", &loop_closure.icp_all_edges_start_radius, 0.0, 0.0, "%.2f");
        if (loop_closure.icp_all_edges_start_radius < 0.01)
            loop_closure.icp_all_edges_start_radius = 0.01;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "First ICP search radius; the run continues through 2.0, 1.0, 0.5, 0.25, 0.1 m below it.\n"
                "Start above how far the edges are off: a larger radius converges from farther but takes longer.");

        // Edge indexes shift when edges are added or removed elsewhere (e.g. the BoW window), so the result is only
        // shown while the edge count still matches.
        if (loop_closure.icp_all_edges_count > 0 && loop_closure.icp_all_edges_count == edges.size())
        {
            ImGui::SameLine();
            if (loop_closure.icp_failed_edges.empty())
            {
                ImGui::Text("all %zu edges refined", edges.size());
            }
            else
            {
                std::string failed;
                for (const int e : loop_closure.icp_failed_edges)
                    failed += (failed.empty() ? "" : ", ") + std::to_string(e);
                ImGui::TextColored(orangeBorder, "ICP failed on edges: %s", failed.c_str());
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Check these edges: farther off than the start radius, or too little overlap");
            }
        }
    }

    //! Collapsible "GNSS gating": solution-type checkboxes, and the HDOP/VDOP gates and DOP scaling when the measurements have
    //! those values, for gnss.filter, which Pose Graph SLAM and "Fuse trajectory with GNSS" share.
    void gnss_filter_gui(GNSS& gnss)
    {
        const auto counts = gnss.count_filtered();
        const size_t total = gnss.gnss_poses.size();
        const std::string title =
            "GNSS gating (accepted " + std::to_string(counts.accepted) + " / " + std::to_string(total) + ")###gnss_gating";
        if (!ImGui::TreeNode(title.c_str()))
            return;

        ImGui::Text("Solution types:");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("GGA fix quality of the measurements used for GNSS fusion; the others are left out");
        constexpr std::pair<int, const char*> fix_types[] = {
            { 4, "RTK fixed" }, { 5, "RTK float" }, { 2, "DGPS" }, { 1, "single" }, { 6, "dead reckoning" }
        };
        for (const auto& [code, name] : fix_types)
        {
            ImGui::SameLine();
            bool is_accepted = gnss.filter.accepted_fix_quality.contains(code);
            if (ImGui::Checkbox(name, &is_accepted))
            {
                if (is_accepted)
                    gnss.filter.accepted_fix_quality.insert(code);
                else
                    gnss.filter.accepted_fix_quality.erase(code);
            }
        }

        const auto gate = [](const char* label, std::optional<double>& max_dop, const char* tooltip)
        {
            bool enabled = max_dop.has_value();
            if (ImGui::Checkbox(label, &enabled))
                max_dop = enabled ? std::optional<double>(2.0) : std::nullopt;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", tooltip);
            if (max_dop)
            {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble((std::string("##") + label).c_str(), &*max_dop, 0.0, 0.0, "%.2f");
            }
        };
        // The DOP gates and DOP scaling need HDOP and VDOP; while any of them is on, measurements without both are removed.
        // So they are shown only if the measurements have both values (VDOP comes from NMEA GSA).
        if (counts.with_hdop > 0 && counts.without_vdop < total)
        {
            gate(
                "Max HDOP",
                gnss.filter.max_hdop,
                "Leave out GNSS measurements with a larger HDOP.\n"
                "DOP is unitless: horizontal position error ~ HDOP x receiver range error");
            ImGui::SameLine();
            gate(
                "Max VDOP",
                gnss.filter.max_vdop,
                "Leave out GNSS measurements with a larger VDOP.\n"
                "DOP is unitless: vertical position error ~ VDOP x receiver range error");

            bool scaling = gnss.filter.dop_scaling.has_value();
            if (ImGui::Checkbox("Scale covariance by DOP", &scaling))
                gnss.filter.dop_scaling = scaling ? std::optional<GnssFilter::DopScaling>(GnssFilter::DopScaling{}) : std::nullopt;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Observation sigma = range error x DOP: sigma_xy = horizontal x HDOP, sigma_z = vertical x VDOP.\n"
                    "Off: every measurement has sigma 10 m in Pose Graph SLAM (weight 1 in 'Fuse trajectory with GNSS')");
            if (gnss.filter.dop_scaling)
            {
                constexpr double min_range_error_m = 0.001;
                ImGui::PushItemWidth(ImGuiNumberWidth);
                ImGui::SameLine();
                ImGui::InputDouble("horizontal [m]", &gnss.filter.dop_scaling->horizontal_m, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Range error for x and y: sigma_xy = this x HDOP. 10 m gives the unscaled weight at HDOP 1");
                ImGui::SameLine();
                ImGui::InputDouble("vertical [m]", &gnss.filter.dop_scaling->vertical_m, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Range error for z: sigma_z = this x VDOP. 10 m gives the unscaled weight at VDOP 1");
                ImGui::PopItemWidth();
                gnss.filter.dop_scaling->horizontal_m = std::max(gnss.filter.dop_scaling->horizontal_m, min_range_error_m);
                gnss.filter.dop_scaling->vertical_m = std::max(gnss.filter.dop_scaling->vertical_m, min_range_error_m);
            }
        }

        if (gnss.filter.needs_dop() && counts.invalid_dop > 0)
            ImGui::TextColored(
                ImVec4(1.0f, 0.7f, 0.0f, 1.0f), "%zu of %zu measurements removed: no valid HDOP/VDOP", counts.invalid_dop, total);
        ImGui::TreePop();
    }

} // namespace

void manual_loop_closure_gui(
    ManualPoseGraphLoopClosure& loop_closure,
    PointClouds& point_clouds_container,
    int& index_loop_closure_source,
    int& index_loop_closure_target,
    float* m_gizmo,
    GNSS& gnss,
    TUM& tum,
    GroundControlPoints& gcps,
    ControlPoints& cps,
    int num_edge_extended_before,
    int num_edge_extended_after)
{
    auto& edges = loop_closure.edges;
    int& index_active_edge = loop_closure.index_active_edge;
    auto& icp_uncertainty = loop_closure.icp_uncertainty;

    if (point_clouds_container.point_clouds.size() > 0)
    {
        if (loop_closure.icp_all_edges_run.running)
        {
            icp_all_edges_step(loop_closure, point_clouds_container, num_edge_extended_before, num_edge_extended_after);
        }

        if (!loop_closure.manipulate_active_edge)
        {
            // suboptimal as distance is computed each frame!
            double distance = (point_clouds_container.point_clouds[index_loop_closure_target].m_pose.translation() -
                               point_clouds_container.point_clouds[index_loop_closure_source].m_pose.translation())
                                  .norm();
            ImGui::Text("Loop closure indexes: (Length of selected edge: %.3f [m])", distance);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Select indexes from going/returning trips to same point that should overlap");

            ImGui::Text("Source: ");
            ImGui::SameLine();
            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::SliderInt("##lcss", &index_loop_closure_source, 0, point_clouds_container.point_clouds.size() - 1);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
            ImGui::SameLine();
            ImGui::InputInt("##lcsi", &index_loop_closure_source, 1, 5);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
            if (index_loop_closure_source < 0)
                index_loop_closure_source = 0;
            if (index_loop_closure_source >= point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_source = point_clouds_container.point_clouds.size() - 1;

            ImGui::SameLine();
            ImGui::Text("press shift + middle button ");

            ImGui::Text("Target: ");
            ImGui::SameLine();

            ImGui::SliderInt("##lcts", &index_loop_closure_target, 0, point_clouds_container.point_clouds.size() - 1);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
            ImGui::SameLine();
            ImGui::InputInt("##lcti", &index_loop_closure_target, 1, 5);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
            if (index_loop_closure_target < 0)
                index_loop_closure_target = 0;
            if (index_loop_closure_target >= point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_target = point_clouds_container.point_clouds.size() - 1;
            ImGui::PopItemWidth();

            ImGui::SameLine();
            ImGui::Text("press ctrl + middle button ");

            if (ImGui::Button("Add edge"))
            {
                loop_closure.add_edge(point_clouds_container, index_loop_closure_source, index_loop_closure_target);
                index_active_edge = edges.size() - 1;
                loop_closure.icp_all_edges_count = 0;
                loop_closure.icp_all_edges_run.running = false;
            }
            ImGui::SameLine();
            ImGui::Text("(number of active edges: %zu)", edges.size());

            if (!loop_closure.manipulate_active_edge)
            {
                icp_all_edges_gui(loop_closure);

                ImGui::BeginDisabled(loop_closure.icp_all_edges_run.running);
                if (ImGui::Button("Compute Pose Graph SLAM"))
                    loop_closure.compute_pose_graph_slam(point_clouds_container, gnss, gcps, cps);
                ImGui::EndDisabled();

                ImGui::SameLine();
                ImGui::Checkbox("Keep initial trajectory curvature", &loop_closure.keep_initial_trajectory_curvature);

                if (gnss.gnss_poses.size() > 0)
                {
                    ImGui::Checkbox("Use GNSS correspondences in Pose Graph SLAM", &loop_closure.use_gnss_correspondences);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "When off, loaded GNSS poses are still shown but do not contribute any observations "
                            "to 'Compute Pose Graph SLAM'");
                    gnss_filter_gui(gnss);
                }

                ImGui::Separator();

                ImGui::Text("Motion model sigmas [m] / [deg]:");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("position/rotational uncertainties");

                ImGui::PushItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("px_1", &loop_closure.motion_model_w_px_1_sigma_m, 0.0, 0.0, "%.4f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(xText);
                ImGui::SameLine();
                ImGui::InputDouble("om_1", &loop_closure.motion_model_w_om_1_sigma_deg, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(omText);

                ImGui::InputDouble("py_1", &loop_closure.motion_model_w_py_1_sigma_m, 0.0, 0.0, "%.4f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(yText);
                ImGui::SameLine();
                ImGui::InputDouble("fi_1", &loop_closure.motion_model_w_fi_1_sigma_deg, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(fiText);

                ImGui::InputDouble("pz_1", &loop_closure.motion_model_w_pz_1_sigma_m, 0.0, 0.0, "%.4f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(zText);
                ImGui::SameLine();
                ImGui::InputDouble("ka_1", &loop_closure.motion_model_w_ka_1_sigma_deg, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(kaText);

                ImGui::PopItemWidth();
                ImGui::Separator();

                if (ImGui::Button("Fuse trajectory with GNSS (trajectory is rigid)"))
                {
                    loop_closure.FuseTrajectoryWithGNSS(point_clouds_container, gnss);
                }

                if (ImGui::Button("Fuse trajectory with TUM (trajectory is rigid)"))
                {
                    loop_closure.FuseTrajectoryWithTUM(point_clouds_container, tum);
                }
            }
        }

        if (edges.size() > 0)
            ImGui::Checkbox("Manipulate active edge", &loop_closure.manipulate_active_edge);

        if (edges.size() > 0 && loop_closure.manipulate_active_edge)
        {
            ImGui::SameLine();
            bool prev_gizmo = loop_closure.gizmo;
            ImGui::Checkbox("Gizmo", &loop_closure.gizmo);

            if (!loop_closure.gizmo)
            {
                if (ImGui::Button("ICP"))
                    loop_closure.run_icp(
                        point_clouds_container,
                        index_active_edge,
                        loop_closure.search_radious,
                        10,
                        num_edge_extended_before,
                        num_edge_extended_after);
                ImGui::SameLine();
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("Search_radius [m]", &loop_closure.search_radious);
                if (loop_closure.search_radious < 0.01)
                    loop_closure.search_radious = 0.01;

                if (ImGui::Button("ICP (2.0)"))
                    loop_closure.run_icp(
                        point_clouds_container, index_active_edge, 2.0, 30, num_edge_extended_before, num_edge_extended_after);
                ImGui::SameLine();
                if (ImGui::Button("ICP (1.0)"))
                    loop_closure.run_icp(
                        point_clouds_container, index_active_edge, 1.0, 30, num_edge_extended_before, num_edge_extended_after);
                ImGui::SameLine();
                if (ImGui::Button("ICP (0.5)"))
                    loop_closure.run_icp(
                        point_clouds_container, index_active_edge, 0.5, 30, num_edge_extended_before, num_edge_extended_after);
                ImGui::SameLine();
                if (ImGui::Button("ICP (0.25)"))
                    loop_closure.run_icp(
                        point_clouds_container, index_active_edge, 0.25, 30, num_edge_extended_before, num_edge_extended_after);
                ImGui::SameLine();
                if (ImGui::Button("ICP (0.1)"))
                    loop_closure.run_icp(
                        point_clouds_container, index_active_edge, 0.1, 30, num_edge_extended_before, num_edge_extended_after);
                const char* const icp_uncertainty_methods[] = { "point-to-point", "point-to-plane", "ICP Monte Carlo" };
                int method = static_cast<int>(icp_uncertainty.method);
                ImGui::PushItemWidth(ImGuiNumberWidth * 2);
                ImGui::Combo("uncertainty method", &method, icp_uncertainty_methods, IM_ARRAYSIZE(icp_uncertainty_methods));
                ImGui::PopItemWidth();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "point-to-point, point-to-plane: covariance sigma0^2 * (J^T J)^-1 from the ICP normal matrix at the current\n"
                        "pose. Formal values: neighbouring LiDAR points are correlated, so they are optimistic. Use them to compare\n"
                        "edges, not as absolute accuracy.\n"
                        "ICP Monte Carlo: covariance of the results of the edge's ICP (30 iterations) run 'runs' times, each from\n"
                        "the current relative pose plus a random offset up to the start offsets. Takes time.");
                icp_uncertainty.method = static_cast<ManualPoseGraphLoopClosure::IcpUncertaintyMethod>(method);
                const bool monte_carlo = icp_uncertainty.method == ManualPoseGraphLoopClosure::IcpUncertaintyMethod::MonteCarlo;

                ImGui::PushItemWidth(ImGuiNumberWidth);
                if (monte_carlo)
                {
                    ImGui::InputInt("runs", &icp_uncertainty.number_of_runs);
                    ImGui::SameLine();
                    ImGui::InputDouble("start offset [m]", &icp_uncertainty.start_offset_m, 0.0, 0.0, "%.3f");
                    ImGui::SameLine();
                    ImGui::InputDouble("start offset [deg]", &icp_uncertainty.start_offset_deg, 0.0, 0.0, "%.2f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Each run starts from the current relative pose plus a random offset, uniform in +- these offsets.");
                    ImGui::SameLine();
                }
                ImGui::InputDouble("ellipsoid size [sigma]", &icp_uncertainty.ellipsoid_sigma, 0.0, 0.0, "%.1f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "px, py, pz ellipsoid of the active edge, +- this many standard deviations along its axes, around the\n"
                        "edge's 'index_to' scan origin (Monte Carlo: at the mean result).");
                ImGui::PopItemWidth();
                icp_uncertainty.number_of_runs = std::max(icp_uncertainty.number_of_runs, 2);
                icp_uncertainty.start_offset_m = std::max(icp_uncertainty.start_offset_m, 0.0);
                icp_uncertainty.start_offset_deg = std::max(icp_uncertainty.start_offset_deg, 0.0);
                icp_uncertainty.ellipsoid_sigma = std::max(icp_uncertainty.ellipsoid_sigma, 0.0);

                char icp_uncertainty_label[128];
                std::snprintf(
                    icp_uncertainty_label,
                    sizeof(icp_uncertainty_label),
                    "Calculate ICP uncertainty for search radius %.3f m###icp_uncertainty",
                    loop_closure.search_radious);
                if (ImGui::Button(icp_uncertainty_label))
                {
                    icp_uncertainty.computed_method = icp_uncertainty.method;
                    icp_uncertainty.edge = index_active_edge;
                    icp_uncertainty.relative_pose = edges[index_active_edge].relative_pose_tb;
                    if (monte_carlo)
                    {
                        icp_uncertainty.spread = loop_closure.compute_icp_montecarlo(
                            point_clouds_container,
                            index_active_edge,
                            loop_closure.search_radious,
                            30,
                            num_edge_extended_before,
                            num_edge_extended_after,
                            icp_uncertainty.number_of_runs,
                            icp_uncertainty.start_offset_m,
                            deg2rad(icp_uncertainty.start_offset_deg));
                    }
                    else
                    {
                        icp_uncertainty.residuals =
                            loop_closure
                                .compute_icp_uncertainty(
                                    point_clouds_container,
                                    index_active_edge,
                                    loop_closure.search_radious,
                                    num_edge_extended_before,
                                    num_edge_extended_after,
                                    icp_uncertainty.method == ManualPoseGraphLoopClosure::IcpUncertaintyMethod::PointToPlane)
                                .second;
                    }
                }

                if (loop_closure.icp_uncertainty_is_current() && !monte_carlo)
                {
                    const IcpResidualStatistics& r = icp_uncertainty.residuals;
                    if (ImGui::BeginTable("residuals", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit))
                    {
                        ImGui::TableSetupColumn("sum of squared residuals [m^2]");
                        ImGui::TableSetupColumn("correspondences");
                        ImGui::TableSetupColumn("observations");
                        ImGui::TableSetupColumn("sigma0 (RMS) [m]");
                        ImGui::TableHeadersRow();
                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();
                        ImGui::Text("%.6f", r.sum_squared_residuals);
                        ImGui::TableNextColumn();
                        ImGui::Text("%d", r.number_of_correspondences);
                        ImGui::TableNextColumn();
                        ImGui::Text("%d", r.number_of_observations);
                        ImGui::TableNextColumn();
                        ImGui::Text("%.4f", r.sigma0);
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "sigma0 = sqrt(sum of squared residuals / (observations - 6)): RMS residual per observation.");
                        ImGui::EndTable();
                    }
                    ImGui::Text("    covariance [mm^2, mm*deg, deg^2]:");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "covariance = sigma0^2 * (J^T J)^-1 of px, py, pz [mm] and om, fi, ka [deg].\n"
                            "The highlighted diagonal holds the variances (sigma^2).\n"
                            "nan = not computed (too few correspondences or degenerate geometry).");
                    covariance_table("covariance", r.covariance);
                }

                if (loop_closure.icp_uncertainty_is_current() && monte_carlo)
                {
                    const IcpSpread& spread = icp_uncertainty.spread;
                    ImGui::Text("%d of %d runs converged", spread.number_of_converged_runs, spread.number_of_runs);
                    const Eigen::Matrix<double, 6, 1> scale = to_mm_deg();
                    if (ImGui::BeginTable("icp_spread", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit))
                    {
                        ImGui::TableSetupColumn("[mm, deg]");
                        ImGui::TableSetupColumn("start sigma");
                        ImGui::TableSetupColumn("result sigma");
                        ImGui::TableSetupColumn("result / start");
                        ImGui::TableSetupColumn("mean result - current");
                        ImGui::TableHeadersRow();
                        for (int i = 0; i < 6; i++)
                        {
                            const double result_sigma = std::sqrt(spread.covariance(i, i));
                            ImGui::TableNextRow();
                            ImGui::TableNextColumn();
                            ImGui::TextUnformatted(pose_parameter_names[i]);
                            ImGui::TableNextColumn();
                            ImGui::Text("%.4f", spread.start_sigma(i) * scale(i));
                            ImGui::TableNextColumn();
                            ImGui::Text("%.4f", result_sigma * scale(i));
                            ImGui::TableNextColumn();
                            ImGui::Text("%.2f", result_sigma / spread.start_sigma(i));
                            if (ImGui::IsItemHovered())
                                ImGui::SetTooltip(
                                    "near 1: ICP does not pull that parameter back, the geometry does not constrain it.\n"
                                    "near 0: ICP returns to the same value; result sigma is its repeatability.");
                            ImGui::TableNextColumn();
                            ImGui::Text("% .4f", spread.mean_offset(i) * scale(i));
                        }
                        ImGui::EndTable();
                    }
                    ImGui::Text("    covariance of the results [mm^2, mm*deg, deg^2]:");
                    covariance_table("icp_spread_covariance", spread.covariance);
                }

                if (ImGui::Button("Save source (local)"))
                {
                    const auto output_file_name = mandeye::fd::SaveFileDialog("Output file name", mandeye::fd::LAS_LAZ_filter, ".laz");
                    std::cout << "laz file to save: '" << output_file_name << "'" << std::endl;

                    if (output_file_name.size() > 0)
                    {
                        std::vector<Eigen::Vector3d> source;
                        auto& e = edges[index_active_edge];
                        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                        {
                            int index_src = e.index_to + i;
                            if (index_src >= 0 && index_src < point_clouds_container.point_clouds.size())
                            {
                                Eigen::Affine3d m_src = point_clouds_container.point_clouds.at(index_src).m_pose;
                                for (int k = 0; k < point_clouds_container.point_clouds[index_src].points_local.size(); k++)
                                {
                                    Eigen::Vector3d p_g = m_src * point_clouds_container.point_clouds[index_src].points_local[k];
                                    source.push_back(p_g);
                                }
                                // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
                            }
                        }

                        Eigen::Affine3d m_src_inv = point_clouds_container.point_clouds[e.index_to].m_pose.inverse();
                        for (auto& p : source)
                        {
                            p = m_src_inv * p;
                        }

                        std::vector<unsigned short> intensity;
                        std::vector<double> timestamps;

                        for (int i = 0; i < source.size(); i++)
                        {
                            intensity.push_back(0);
                            timestamps.push_back(0.0);
                        }
                        exportLaz(output_file_name, source, intensity, timestamps);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Save target (local)"))
                {
                    const auto output_file_name = mandeye::fd::SaveFileDialog("Output file name", mandeye::fd::LAS_LAZ_filter, ".laz");
                    std::cout << "laz file to save: '" << output_file_name << "'" << std::endl;

                    if (output_file_name.size() > 0)
                    {
                        std::vector<Eigen::Vector3d> target;
                        auto& e = edges[index_active_edge];
                        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                        {
                            int index_trg = e.index_from + i;
                            if (index_trg >= 0 && index_trg < point_clouds_container.point_clouds.size())
                            {
                                Eigen::Affine3d m_trg = point_clouds_container.point_clouds.at(index_trg).m_pose;
                                for (int k = 0; k < point_clouds_container.point_clouds[index_trg].points_local.size(); k++)
                                {
                                    Eigen::Vector3d p_g = m_trg * point_clouds_container.point_clouds[index_trg].points_local[k];
                                    target.push_back(p_g);
                                }
                            }
                        }

                        Eigen::Affine3d m_trg_inv = point_clouds_container.point_clouds[e.index_from].m_pose.inverse();

                        for (auto& p : target)
                        {
                            p = m_trg_inv * p;
                        }

                        std::vector<unsigned short> intensity;
                        std::vector<double> timestamps;

                        for (int i = 0; i < target.size(); i++)
                        {
                            intensity.push_back(150);
                            timestamps.push_back(0.0);
                        }

                        exportLaz(output_file_name, target, intensity, timestamps);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Print relative pose in console"))
                {
                    auto& e = edges[index_active_edge];
                    Eigen::Affine3d m = affine_matrix_from_pose_tait_bryan(e.relative_pose_tb);
                    std::cout << m.matrix() << std::endl;
                }
                ImGui::SameLine();
                if (ImGui::Button("Print all relative pose in console"))
                {
                    for (const auto& e : edges)
                    {
                        std::cout << "source: " << point_clouds_container.point_clouds[e.index_to].file_name << std::endl;
                        std::cout << "target: " << point_clouds_container.point_clouds[e.index_from].file_name << std::endl;
                        std::cout << "realtive pose: " << std::endl;
                        Eigen::Affine3d m = affine_matrix_from_pose_tait_bryan(e.relative_pose_tb);
                        std::cout << m.matrix() << std::endl;

                        std::cout << std::endl;
                    }
                }

                //-------
                if (ImGui::Button("Save source (global)"))
                {
                    const auto output_file_name = mandeye::fd::SaveFileDialog("Output file name", mandeye::fd::LAS_LAZ_filter, ".laz");
                    std::cout << "laz file to save: '" << output_file_name << "'" << std::endl;

                    if (output_file_name.size() > 0)
                    {
                        std::vector<Eigen::Vector3d> source;
                        auto& e = edges[index_active_edge];
                        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                        {
                            int index_src = e.index_to + i;
                            if (index_src >= 0 && index_src < point_clouds_container.point_clouds.size())
                            {
                                Eigen::Affine3d m_src = point_clouds_container.point_clouds.at(index_src).m_pose;
                                for (int k = 0; k < point_clouds_container.point_clouds[index_src].points_local.size(); k++)
                                {
                                    Eigen::Vector3d p_g = m_src * point_clouds_container.point_clouds[index_src].points_local[k];
                                    source.push_back(p_g);
                                }
                                // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
                            }
                        }

                        // Eigen::Affine3d m_src_inv = point_clouds_container.point_clouds[e.index_to].m_pose.inverse();
                        // for (auto& p : source)
                        //{
                        //     p = m_src_inv * p;
                        // }

                        std::vector<unsigned short> intensity;
                        std::vector<double> timestamps;

                        for (int i = 0; i < source.size(); i++)
                        {
                            intensity.push_back(0);
                            timestamps.push_back(0.0);
                        }
                        exportLaz(output_file_name, source, intensity, timestamps);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Save target (global)"))
                {
                    const auto output_file_name = mandeye::fd::SaveFileDialog("Output file name", mandeye::fd::LAS_LAZ_filter, ".laz");
                    std::cout << "laz file to save: '" << output_file_name << "'" << std::endl;

                    if (output_file_name.size() > 0)
                    {
                        std::vector<Eigen::Vector3d> target;
                        auto& e = edges[index_active_edge];
                        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                        {
                            int index_trg = e.index_from + i;
                            if (index_trg >= 0 && index_trg < point_clouds_container.point_clouds.size())
                            {
                                Eigen::Affine3d m_trg = point_clouds_container.point_clouds.at(index_trg).m_pose;
                                for (int k = 0; k < point_clouds_container.point_clouds[index_trg].points_local.size(); k++)
                                {
                                    Eigen::Vector3d p_g = m_trg * point_clouds_container.point_clouds[index_trg].points_local[k];
                                    target.push_back(p_g);
                                }
                            }
                        }

                        ////Eigen::Affine3d m_trg_inv = point_clouds_container.point_clouds[e.index_from].m_pose.inverse();

                        // for (auto& p : target)
                        //{
                        //     p = m_trg_inv * p;
                        // }

                        std::vector<unsigned short> intensity;
                        std::vector<double> timestamps;

                        for (int i = 0; i < target.size(); i++)
                        {
                            intensity.push_back(150);
                            timestamps.push_back(0.0);
                        }

                        exportLaz(output_file_name, target, intensity, timestamps);
                    }
                }
            }

            ImGui::Separator();

            int prev_index_active_edge = index_active_edge;

            // N / P: next / previous active edge, unless a text field is being edited.
            const ImGuiIO& io = ImGui::GetIO();
            if (loop_closure.edge_hotkeys && !io.WantTextInput && !io.KeyCtrl && !io.KeyAlt && !io.KeyShift)
            {
                if (ImGui::IsKeyPressed(ImGuiKey_N) && index_active_edge + 1 < static_cast<int>(edges.size()))
                    index_active_edge++;
                if (ImGui::IsKeyPressed(ImGuiKey_P) && index_active_edge > 0)
                    index_active_edge--;
            }
            const bool scroll_to_active_edge = (prev_index_active_edge != index_active_edge);
            ImGui::TextDisabled("N / P: next / previous edge");

            ImGui::BeginChild("Edges", ImVec2(0, 0), true);
            {
                for (size_t i = 0; i < edges.size(); i++)
                {
                    if (i > 0)
                    {
                        ImGui::Separator();
                    }
                    ImGui::SetWindowFontScale(1.25f);
                    ImGui::RadioButton(("Active edge " + std::to_string(i)).c_str(), &index_active_edge, i);
                    ImGui::SetWindowFontScale(1.0f);
                    if (scroll_to_active_edge && index_active_edge == static_cast<int>(i))
                        ImGui::SetScrollHereY(0.5f);

                    // suboptimal as distance is computed each frame!
                    double distance = (point_clouds_container.point_clouds[edges[i].index_to].m_pose.translation() -
                                       point_clouds_container.point_clouds[edges[i].index_from].m_pose.translation())
                                          .norm();

                    ImGui::SameLine();
                    ImGui::Text("(length [m]: %.3f)", distance);
                    ImGui::SameLine();

                    if (ImGui::Button(("Remove##" + std::to_string(i)).c_str()))
                    {
                        loop_closure.gizmo = false;

                        std::vector<ManualPoseGraphLoopClosure::Edge> new_edges;
                        for (int ni = 0; ni < edges.size(); ni++)
                        {
                            if (i != ni)
                                new_edges.push_back(edges[ni]);
                        }
                        edges = new_edges;
                        loop_closure.icp_all_edges_count = 0;
                        loop_closure.icp_all_edges_run.running = false;

                        index_active_edge = edges.empty() ? 0 : std::min(index_active_edge, static_cast<int>(edges.size()) - 1);
                        loop_closure.manipulate_active_edge = !edges.empty();
                        if (i == edges.size())
                            break;
                    }

                    if (index_active_edge == i)
                    {
                        ImGui::SameLine();

                        // if(session.)

                        static double downsampling_voxel_size = 0.1;

                        if (ImGui::Button(("Reload cache##" + std::to_string(i)).c_str()))
                        {
                            std::cout << point_clouds_container.point_clouds[edges[index_active_edge].index_from].file_name << std::endl;
                            std::cout << point_clouds_container.point_clouds[edges[index_active_edge].index_to].file_name << std::endl;

                            point_clouds_container.point_clouds[edges[index_active_edge].index_from].load_pc(
                                point_clouds_container.point_clouds[edges[index_active_edge].index_from].file_name, true);
                            point_clouds_container.point_clouds[edges[index_active_edge].index_from].decimate(
                                downsampling_voxel_size, downsampling_voxel_size, downsampling_voxel_size);

                            point_clouds_container.point_clouds[edges[index_active_edge].index_to].load_pc(
                                point_clouds_container.point_clouds[edges[index_active_edge].index_to].file_name, true);
                            point_clouds_container.point_clouds[edges[index_active_edge].index_to].decimate(
                                downsampling_voxel_size, downsampling_voxel_size, downsampling_voxel_size);
                        }

                        ImGui::SameLine();
                        ImGui::InputDouble("downsampling_voxel_size ", &downsampling_voxel_size);
                    }

                    HDMAPPING_ASSERT(i < edges.size());
                    ImGui::BeginDisabled(true);
                    ImGui::PushItemWidth(ImGuiNumberWidth);
                    ImGui::InputInt(("Source##" + std::to_string(i)).c_str(), &edges[i].index_from);
                    ImGui::SameLine();
                    ImGui::InputInt(("Target##" + std::to_string(i)).c_str(), &edges[i].index_to);
                    ImGui::PopItemWidth();
                    ImGui::EndDisabled();
                }
            }
            ImGui::EndChild();

            if (!edges.empty() && (prev_gizmo != loop_closure.gizmo || prev_index_active_edge != index_active_edge))
            {
                HDMAPPING_ASSERT(index_active_edge >= 0 && index_active_edge < static_cast<int>(edges.size()));
                auto m_to = point_clouds_container.point_clouds[edges[index_active_edge].index_from].m_pose *
                    affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                m_gizmo[0] = (float)m_to(0, 0);
                m_gizmo[1] = (float)m_to(1, 0);
                m_gizmo[2] = (float)m_to(2, 0);
                m_gizmo[3] = (float)m_to(3, 0);
                m_gizmo[4] = (float)m_to(0, 1);
                m_gizmo[5] = (float)m_to(1, 1);
                m_gizmo[6] = (float)m_to(2, 1);
                m_gizmo[7] = (float)m_to(3, 1);
                m_gizmo[8] = (float)m_to(0, 2);
                m_gizmo[9] = (float)m_to(1, 2);
                m_gizmo[10] = (float)m_to(2, 2);
                m_gizmo[11] = (float)m_to(3, 2);
                m_gizmo[12] = (float)m_to(0, 3);
                m_gizmo[13] = (float)m_to(1, 3);
                m_gizmo[14] = (float)m_to(2, 3);
                m_gizmo[15] = (float)m_to(3, 3);
            }
        }
    }
}
