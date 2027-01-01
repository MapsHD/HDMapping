#include <Core/lidar_constraints_view.h>

#include <Core/lidar_hessian.h>

#include <imgui.h>

#include "rlgl.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>

namespace
{
    struct Table
    {
        const char* name;
        const char* hint;
        Color color; //!< of the ellipsoids, as in step 1
    };
    const Table tables[] = {
        { "Translation", "How well the LiDAR points hold the position", Color{ 255, 153, 26, 255 } },
        { "Rotation", "How well the LiDAR points hold the orientation", Color{ 230, 77, 230, 255 } },
        { "Normals", "How many matched surfaces face each direction; describes the scene, not the optimizer", Color{ 51, 204, 255, 255 } },
    };

    constexpr double balance_min = 0.01;
    constexpr Color no_constraints_color{ 130, 130, 130, 255 };
    constexpr Color scale_colors[] = { { 225, 45, 35, 255 }, { 255, 225, 130, 255 }, { 65, 130, 230, 255 } }; // weak, middle, strong

    Eigen::Matrix3d information_of(const LidarHessian& node, int table)
    {
        if (table == 0)
            return node.hessian.topLeftCorner<3, 3>();
        if (table == 1)
            return node.hessian.bottomRightCorner<3, 3>();
        return node.normals;
    }

    //! Position of value on the logarithmic scale, in [0, 1].
    double scale_position(double value, double min, double max)
    {
        if (value <= min)
            return 0.0;
        return std::min(std::log(value / min) / std::log(max / min), 1.0);
    }

    Color scale_color(double position)
    {
        const int first = position < 0.5 ? 0 : 1;
        const double t = 2.0 * position - first;
        const auto mix = [t](unsigned char a, unsigned char b)
        {
            return static_cast<unsigned char>(std::lround(a + t * (b - a)));
        };
        const Color& a = scale_colors[first];
        const Color& b = scale_colors[first + 1];
        return Color{ mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), 255 };
    }

    //! Three great circles of the unit sphere, mapped by x -> transform * x.
    void draw_ellipsoid(const Eigen::Affine3d& transform, Color color)
    {
        constexpr int segments = 32;
        rlBegin(RL_LINES);
        rlColor4ub(color.r, color.g, color.b, color.a);
        for (int axis = 0; axis < 3; ++axis)
        {
            const auto vertex = [&](int i)
            {
                const double angle = 2.0 * 3.14159265358979323846 * i / segments;
                Eigen::Vector3d point = Eigen::Vector3d::Zero();
                point[(axis + 1) % 3] = std::cos(angle);
                point[(axis + 2) % 3] = std::sin(angle);
                const Eigen::Vector3f p = (transform * point).cast<float>();
                rlVertex3f(p.x(), p.y(), p.z());
            };
            for (int i = 0; i < segments; ++i)
            {
                vertex(i);
                vertex(i + 1);
            }
        }
        rlEnd();
    }
} // namespace

void LidarConstraintsView::update(const std::vector<const std::vector<PointCloud>*>& sessions, int generation)
{
    available_ = false;
    std::vector<double> key{ double(generation), double(metric_), double(table_) };
    for (const auto* scans : sessions)
    {
        for (const PointCloud& scan : *scans)
            available_ = available_ || !scan.trajectory_metadata.empty();
        key.push_back(static_cast<double>(reinterpret_cast<std::uintptr_t>(scans)));
        key.push_back(static_cast<double>(scans->size()));
    }
    if (key == key_)
        return;
    key_ = std::move(key);
    colors_.clear();
    if (!available_ || metric_ == Metric::Off)
        return;

    // the value of a node, or -1 for one that step 1 did not optimize
    const auto value_of = [this](const LidarHessian& node)
    {
        if (node.at_rest)
            return -1.0;
        const Eigen::Vector3d eigenvalues = directional_balance(information_of(node, table_)).eigenvalues;
        const double weakest = std::max(eigenvalues.minCoeff(), 0.0);
        if (metric_ == Metric::Strength)
            return weakest;
        const double strongest = eigenvalues.maxCoeff();
        return strongest > 0.0 ? weakest / strongest : 0.0;
    };

    if (metric_ == Metric::Balance)
    {
        scale_min_ = balance_min;
        scale_max_ = 1.0;
    }
    else
    {
        // from the data without its outliers, but at least a factor of 10, so that even constraints look even
        std::vector<double> values;
        for (const auto* scans : sessions)
            for (const PointCloud& scan : *scans)
                for (const LidarHessian& node : scan.trajectory_metadata.nodes)
                    if (const double value = value_of(node); value > 0.0)
                        values.push_back(value);
        std::sort(values.begin(), values.end());
        scale_min_ = values.empty() ? 1.0 : values[values.size() * 2 / 100];
        scale_max_ = values.empty() ? 10.0 : values[(values.size() - 1) * 98 / 100];
        if (scale_max_ < 10.0 * scale_min_)
        {
            const double middle = std::sqrt(scale_min_) * std::sqrt(scale_max_);
            scale_min_ = middle / std::sqrt(10.0);
            scale_max_ = middle * std::sqrt(10.0);
        }
    }

    ++version_;
    for (const auto* scans : sessions)
    {
        ScanRenderer::TrajectoryColors& colors = colors_[scans];
        colors.version = version_;
        colors.scans.resize(scans->size());
        for (size_t i = 0; i < scans->size(); ++i)
        {
            const TrajectoryMetadata& metadata = (*scans)[i].trajectory_metadata;
            std::vector<Color> node_colors;
            node_colors.reserve(metadata.nodes.size());
            for (const LidarHessian& node : metadata.nodes)
            {
                const double value = value_of(node);
                node_colors.push_back(value < 0.0 ? no_constraints_color : scale_color(scale_position(value, scale_min_, scale_max_)));
            }
            colors.scans[i].reserve(metadata.node_of_pose.size());
            for (const size_t node : metadata.node_of_pose)
                colors.scans[i].push_back(node_colors[node]);
        }
    }
}

const ScanRenderer::TrajectoryColors* LidarConstraintsView::trajectoryColors(const std::vector<PointCloud>& scans) const
{
    const auto it = colors_.find(&scans);
    return it == colors_.end() ? nullptr : &it->second;
}

void LidarConstraintsView::drawEllipsoids(const PointCloud& scan, const Eigen::Affine3d& pose) const
{
    if (std::none_of(
            std::begin(show_ellipsoids_),
            std::end(show_ellipsoids_),
            [](bool show)
            {
                return show;
            }))
        return;

    const TrajectoryMetadata& metadata = scan.trajectory_metadata;
    const size_t poses = std::min(metadata.node_of_pose.size(), scan.local_trajectory.size());
    for (size_t i = 0; i < poses; ++i)
    {
        const size_t index = metadata.node_of_pose[i];
        if (i > 0 && metadata.node_of_pose[i - 1] == index)
            continue; // at the first pose of each node
        const LidarHessian& node = metadata.nodes[index];
        if (node.at_rest || node.node % static_cast<size_t>(ellipsoid_spacing_) != 0)
            continue;
        for (int table = 0; table < num_tables; ++table)
        {
            if (!show_ellipsoids_[table])
                continue;
            const DirectionalBalance balance = directional_balance(information_of(node, table));
            const Eigen::Vector3d radii = inverse_eigenvalue_radii(balance, ellipsoid_size_);
            if (radii.isZero())
                continue;
            Eigen::Affine3d transform = Eigen::Affine3d::Identity(); // the matrices are in the axes of the scan
            transform.linear() = pose.linear() * balance.directions * radii.asDiagonal();
            transform.translation() = pose * scan.local_trajectory[i].m_pose.translation();
            draw_ellipsoid(transform, tables[table].color);
        }
    }
}

void LidarConstraintsView::menu()
{
    if (!available_ || !ImGui::BeginMenu("LiDAR constraints"))
        return;

    ImGui::TextDisabled("Trajectory color");
    const struct
    {
        Metric metric;
        const char* name;
        const char* hint;
    } metrics[] = {
        { Metric::Off, "> Off", "Trajectories keep their own color" },
        { Metric::Balance,
          "> Balance",
          "Weakest / strongest direction. Low: LiDAR holds one direction much weaker than the others, e.g. along a corridor" },
        { Metric::Strength,
          "> Strength",
          "The weakest direction alone. Low: LiDAR holds the pose weakly, also when all directions are equally weak" },
    };
    for (const auto& metric : metrics)
    {
        if (ImGui::MenuItem(metric.name, nullptr, metric_ == metric.metric))
            metric_ = metric.metric;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", metric.hint);
    }
    ImGui::BeginDisabled(metric_ == Metric::Off);
    for (int table = 0; table < num_tables; ++table)
    {
        if (table > 0)
            ImGui::SameLine();
        ImGui::RadioButton(tables[table].name, &table_, table);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", tables[table].hint);
    }
    ImGui::EndDisabled();

    ImGui::Separator();
    ImGui::TextDisabled("Ellipsoids");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Longer = weaker LiDAR constraint in that direction; round = all directions are held equally.\n"
            "Each one is scaled to its own strongest direction, so compare shapes, not sizes.\n"
            "The length is limited to 20 times the strongest direction.");
    for (int table = 0; table < num_tables; ++table)
    {
        if (table > 0)
            ImGui::SameLine();
        ImGui::PushID(table);
        ImGui::Checkbox("##ellipsoid", &show_ellipsoids_[table]);
        ImGui::SameLine();
        const Color& c = tables[table].color;
        ImGui::TextColored(ImVec4(c.r / 255.0f, c.g / 255.0f, c.b / 255.0f, 1.0f), "%s", tables[table].name);
        ImGui::PopID();
    }
    ImGui::SliderInt("Every n-th node", &ellipsoid_spacing_, 1, 100, "%d", ImGuiSliderFlags_AlwaysClamp);
    ImGui::SliderFloat("Size", &ellipsoid_size_, 0.05f, 2.0f, "%.2f m", ImGuiSliderFlags_AlwaysClamp);

    ImGui::Separator();
    ImGui::TextDisabled("The motion model is not included: weak is not an error,\nbut step 1 relied more on the motion prediction there.");
    ImGui::EndMenu();
}

void LidarConstraintsView::legend()
{
    if (!available_ || metric_ == Metric::Off)
        return;

    bool open = true;
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(
        ImVec2(viewport->WorkPos.x + viewport->WorkSize.x - 20.0f, viewport->WorkPos.y + viewport->WorkSize.y - 20.0f),
        ImGuiCond_FirstUseEver,
        ImVec2(1.0f, 1.0f));
    if (ImGui::Begin("LiDAR constraints", &open, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing))
    {
        const bool balance = metric_ == Metric::Balance;
        ImGui::Text("%s: %s", tables[table_].name, balance ? "weakest / strongest direction" : "weakest direction");

        const ImVec2 size(18.0f * ImGui::GetFontSize(), ImGui::GetFontSize());
        const ImVec2 corner = ImGui::GetCursorScreenPos();
        ImDrawList* draw_list = ImGui::GetWindowDrawList();
        const auto color = [](const Color& c)
        {
            return IM_COL32(c.r, c.g, c.b, 255);
        };
        for (int half = 0; half < 2; ++half)
            draw_list->AddRectFilledMultiColor(
                ImVec2(corner.x + 0.5f * half * size.x, corner.y),
                ImVec2(corner.x + 0.5f * (half + 1) * size.x, corner.y + size.y),
                color(scale_colors[half]),
                color(scale_colors[half + 1]),
                color(scale_colors[half + 1]),
                color(scale_colors[half]));
        if (balance)
        {
            const float x = corner.x + size.x * static_cast<float>(scale_position(weak_eigenvalue_ratio, scale_min_, scale_max_));
            draw_list->AddLine(ImVec2(x, corner.y), ImVec2(x, corner.y + size.y), IM_COL32_BLACK, 2.0f);
        }
        ImGui::Dummy(size);

        std::array<char, 32> min_text{};
        std::array<char, 32> max_text{};
        std::snprintf(min_text.data(), min_text.size(), balance ? "%.0f %%" : "%.1e", balance ? 100.0 * scale_min_ : scale_min_);
        std::snprintf(max_text.data(), max_text.size(), balance ? "%.0f %%" : "%.1e", balance ? 100.0 * scale_max_ : scale_max_);
        ImGui::Text("%s weak", min_text.data());
        ImGui::SameLine(
            size.x + ImGui::GetStyle().WindowPadding.x - ImGui::CalcTextSize("strong ").x - ImGui::CalcTextSize(max_text.data()).x);
        ImGui::Text("strong %s", max_text.data());
        if (balance)
            ImGui::TextDisabled("Black line: %.0f %%, weak below it", 100.0 * weak_eigenvalue_ratio);
        ImGui::TextDisabled("Grey: not optimized by step 1");
    }
    ImGui::End();
    if (!open)
        metric_ = Metric::Off;
}
