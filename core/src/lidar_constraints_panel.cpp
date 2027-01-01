#include <Core/lidar_constraints_panel.h>

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace
{
    constexpr double plot_min = 0.1; // [%], lower values are drawn here, as the scale is logarithmic
    constexpr double plot_max = 100.0;
} // namespace

void LidarConstraintsPanel::update(const std::vector<PointCloud>& scans, int generation)
{
    if (!open)
        return;
    std::vector<double> key{ double(generation),
                             static_cast<double>(reinterpret_cast<std::uintptr_t>(scans.data())),
                             double(scans.size()) };
    if (key == key_)
        return;
    key_ = std::move(key);

    const size_t old_size = nodes_.size();
    const std::optional<double> selected_timestamp = selected_ ? std::optional(nodes_[*selected_].timestamp) : std::nullopt;
    nodes_.clear();
    x_.clear();
    for (std::vector<double>& ratios : ratios_)
        ratios.clear();
    selected_.reset();

    for (size_t scan = 0; scan < scans.size(); ++scan)
    {
        const TrajectoryMetadata& metadata = scans[scan].trajectory_metadata;
        const size_t poses = std::min(metadata.node_of_pose.size(), scans[scan].local_trajectory.size());
        for (size_t pose = 0; pose < poses; ++pose)
        {
            const size_t index = metadata.node_of_pose[pose];
            if (pose > 0 && metadata.node_of_pose[pose - 1] == index)
                continue;
            const double timestamp = scans[scan].local_trajectory[pose].timestamps.first;
            if (selected_timestamp == timestamp) // scans may have been added or removed before it
                selected_ = nodes_.size();
            x_.push_back(static_cast<double>(nodes_.size()));
            nodes_.push_back({ scan, pose, index, timestamp });

            const LidarHessian& node = metadata.nodes[index];
            for (int table = 0; table < num_lidar_hessian_tables; ++table)
            {
                double ratio = std::numeric_limits<double>::quiet_NaN();
                if (!node.at_rest)
                    ratio = 100.0 * weakest_to_strongest(directional_balance(lidar_hessian_table(node, table)));
                ratios_[table].push_back(ratio);
            }
        }
    }
    fit_plot_ = fit_plot_ || nodes_.size() != old_size;
}

const LidarConstraintsPanel::Node* LidarConstraintsPanel::selected(const std::vector<PointCloud>& scans) const
{
    if (!selected_)
        return nullptr;
    const Node& node = nodes_[*selected_];
    if (node.scan >= scans.size())
        return nullptr;
    const PointCloud& scan = scans[node.scan];
    if (node.index >= scan.trajectory_metadata.nodes.size() || node.pose >= scan.local_trajectory.size() ||
        scan.local_trajectory[node.pose].timestamps.first != node.timestamp)
        return nullptr;
    return &node;
}

void LidarConstraintsPanel::select(size_t scan, size_t pose)
{
    if (!open)
        return;
    for (size_t i = 0; i < nodes_.size(); ++i)
        if (nodes_[i].scan == scan && nodes_[i].pose <= pose)
            selected_ = i; // the last one that starts at or before the pose
}

std::optional<Eigen::Vector3d> LidarConstraintsPanel::selectedPosition(
    const std::vector<PointCloud>& scans, const PoseOfScan& pose_of_scan) const
{
    const Node* node = open ? selected(scans) : nullptr;
    if (!node)
        return std::nullopt;
    return pose_of_scan(node->scan) * scans[node->scan].local_trajectory[node->pose].m_pose.translation();
}

void LidarConstraintsPanel::plot()
{
    if (!ImPlot::BeginPlot("##constraints", ImVec2(-1.0f, 14.0f * ImGui::GetFontSize())))
        return;

    const double last = static_cast<double>(nodes_.size()) - 1.0;
    ImPlot::SetupAxis(ImAxis_X1, "Node, in the order of the scans");
    ImPlot::SetupAxis(ImAxis_Y1, "Weakest / strongest direction", ImPlotAxisFlags_Lock);
    ImPlot::SetupAxisScale(ImAxis_Y1, ImPlotScale_Log10);
    ImPlot::SetupAxisFormat(ImAxis_Y1, "%g %%");
    ImPlot::SetupAxisLimits(ImAxis_X1, 0.0, std::max(last, 1.0), fit_plot_ ? ImPlotCond_Always : ImPlotCond_Once);
    ImPlot::SetupAxisLimits(ImAxis_Y1, plot_min, plot_max, ImPlotCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_North, ImPlotLegendFlags_Outside | ImPlotLegendFlags_Horizontal);
    fit_plot_ = false;

    for (int table = 0; table < num_lidar_hessian_tables; ++table)
    {
        const Color& c = lidar_hessian_tables[table].color;
        ImPlot::SetNextLineStyle(ImVec4(c.r / 255.0f, c.g / 255.0f, c.b / 255.0f, 1.0f), 1.5f);
        ImPlot::PlotLineG(
            lidar_hessian_tables[table].name,
            [](int i, void* data)
            {
                const double ratio = (*static_cast<const std::vector<double>*>(data))[i];
                return ImPlotPoint(i, ratio < plot_min ? plot_min : ratio); // keeps NaN, which leaves a gap
            },
            &ratios_[table],
            static_cast<int>(ratios_[table].size()));
    }
    const double weak = 100.0 * weak_eigenvalue_ratio;
    ImPlot::SetNextLineStyle(ImVec4(1.0f, 0.3f, 0.2f, 0.8f));
    ImPlot::PlotInfLines("##weak", &weak, 1, ImPlotInfLinesFlags_Horizontal);
    if (selected_)
    {
        ImPlot::SetNextLineStyle(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), 2.0f);
        ImPlot::PlotInfLines("##selected", &x_[*selected_], 1);
    }

    if (ImPlot::IsPlotHovered())
    {
        const size_t i = static_cast<size_t>(std::lround(std::clamp(ImPlot::GetPlotMousePos().x, 0.0, last)));
        ImGui::BeginTooltip();
        ImGui::Text("Scan %zu", nodes_[i].scan);
        if (std::isnan(ratios_[0][i]))
            ImGui::TextUnformatted("Not optimized by step 1");
        else
            for (int table = 0; table < num_lidar_hessian_tables; ++table)
                ImGui::Text("%s: %.1f %%", lidar_hessian_tables[table].name, ratios_[table][i]);
        ImGui::EndTooltip();

        // a click, not the end of a drag that moved the plot
        const ImVec2 drag = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
        if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) && drag.x == 0.0f && drag.y == 0.0f)
            selected_ = i;
    }
    ImPlot::EndPlot();
}

bool LidarConstraintsPanel::gui(const std::vector<PointCloud>& scans, const PoseOfScan& pose_of_scan, const std::function<void()>& header)
{
    if (!open)
        return false;

    bool move_camera = false;
    const ImVec2 available = ImGui::GetMainViewport()->WorkSize;
    ImGui::SetNextWindowSize(ImVec2(std::min(620.0f, available.x), std::min(900.0f, 0.9f * available.y)), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("LiDAR constraint details", &open))
    {
        if (header)
            header();
        if (nodes_.empty())
            ImGui::TextDisabled("No scan has metadata from step 1");
        else
        {
            plot();
            ImGui::TextDisabled("Red line: %.0f %%, weak below it. Gaps: not optimized by step 1.", 100.0 * weak_eigenvalue_ratio);
            ImGui::TextDisabled("Select a node: click the plot, or Ctrl + right click the trajectory.");

            ImGui::BeginDisabled(!selected_ || *selected_ == 0);
            if (ImGui::ArrowButton("##previous", ImGuiDir_Left))
                --*selected_;
            ImGui::EndDisabled();
            ImGui::SameLine();
            ImGui::BeginDisabled(!selected_ || *selected_ + 1 >= nodes_.size());
            if (ImGui::ArrowButton("##next", ImGuiDir_Right))
                ++*selected_;
            ImGui::EndDisabled();

            if (const Node* node = selected(scans))
            {
                ImGui::SameLine();
                move_camera = ImGui::Button("Move camera here");
                ImGui::SameLine();
                ImGui::Text("Scan %zu", node->scan);
                ImGui::Separator();
                // saved in the axes of the scan
                lidar_hessian_details(
                    rotate_lidar_hessian(scans[node->scan].trajectory_metadata.nodes[node->index], pose_of_scan(node->scan).linear()));
            }
        }
    }
    ImGui::End();
    return move_camera;
}
