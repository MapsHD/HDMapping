#include <Core/lidar_hessian_gui.h>

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace
{
    //! Balance of a matrix: red when a direction is not constrained, green when all are constrained equally. Below it, the
    //! three eigenvalues in x, y, z order, each as a bar relative to the largest one.
    void balance_bars(const char* label, const Eigen::Matrix3d& information)
    {
        constexpr float width = 400.0f;
        const DirectionalBalance result = directional_balance(information);
        const auto bar = [](float value, float bar_width, const char* text)
        {
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(ImColor::HSV(value / 3.0f, 0.8f, 0.7f)));
            ImGui::ProgressBar(value, ImVec2(bar_width, 0.0f), text);
            ImGui::PopStyleColor();
        };

        char text[64];
        const float balance = static_cast<float>(result.balance);
        std::snprintf(text, sizeof(text), "%s %.3f", label, balance);
        bar(balance, width, text);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "3 * smallest eigenvalue / trace\n"
                "0: a direction is not constrained, 1: all directions are constrained equally");

        const float spacing = ImGui::GetStyle().ItemSpacing.x;
        const double largest = result.eigenvalues.maxCoeff();
        for (int k = 0; k < 3; ++k)
        {
            if (k > 0)
                ImGui::SameLine();
            const double eigenvalue = result.eigenvalues[k];
            std::snprintf(text, sizeof(text), "%c %.3e", "xyz"[k], eigenvalue);
            bar(largest > 0.0 ? static_cast<float>(std::clamp(eigenvalue / largest, 0.0, 1.0)) : 0.0f,
                (width - 2.0f * spacing) / 3.0f,
                text);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Eigenvalue whose direction is closest to %c; the bar is relative to the largest\nIts direction (map axes): %.2f, "
                    "%.2f, "
                    "%.2f",
                    "xyz"[k],
                    result.directions(0, k),
                    result.directions(1, k),
                    result.directions(2, k));
        }
    }

    //! Table of a matrix. colors holds the entries scaled to [-1, 1]: red is positive, blue negative, no colour is zero.
    void matrix_table(
        const char* id,
        const Eigen::MatrixXd& matrix,
        const Eigen::MatrixXd& colors,
        const std::vector<const char*>& names,
        const char* format)
    {
        const int size = static_cast<int>(matrix.rows());
        if (!ImGui::BeginTable(id, size + 1, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoHostExtendX))
            return;
        const float width = ImGui::CalcTextSize("-0.0e+00").x;
        ImGui::TableSetupColumn("");
        for (int col = 0; col < size; ++col)
            ImGui::TableSetupColumn(names[col], ImGuiTableColumnFlags_WidthFixed, width);
        ImGui::TableHeadersRow();
        for (int row = 0; row < size; ++row)
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(names[row]);
            for (int col = 0; col < size; ++col)
            {
                ImGui::TableNextColumn();
                const float value = static_cast<float>(colors(row, col));
                const float alpha = 0.75f * std::min(std::abs(value), 1.0f);
                const ImVec4 color = value > 0.0f ? ImVec4(0.85f, 0.2f, 0.15f, alpha) : ImVec4(0.15f, 0.4f, 0.9f, alpha);
                ImGui::TableSetBgColor(ImGuiTableBgTarget_CellBg, ImGui::GetColorU32(color));
                ImGui::Text(format, matrix(row, col));
            }
        }
        ImGui::EndTable();
    }
} // namespace

Eigen::Matrix3d lidar_hessian_table(const LidarHessian& lidar_hessian, int table)
{
    if (table == 0)
        return lidar_hessian.hessian.topLeftCorner<3, 3>();
    if (table == 1)
        return lidar_hessian.hessian.bottomRightCorner<3, 3>();
    return lidar_hessian.normals;
}

void lidar_hessian_details(const LidarHessian& lidar_hessian)
{
    if (lidar_hessian.at_rest)
    {
        ImGui::TextDisabled("Node %zu is at rest: not optimized", lidar_hessian.node + 1);
        return;
    }

    ImGui::Text("Node %zu, LiDAR only (without motion model)", lidar_hessian.node + 1);
    balance_bars("Translation", lidar_hessian.hessian.topLeftCorner<3, 3>());
    balance_bars("Rotation", lidar_hessian.hessian.bottomRightCorner<3, 3>());
    const Eigen::Matrix3d mean_normals = lidar_hessian.normals / static_cast<double>(std::max<size_t>(lidar_hessian.num_normals, 1));
    balance_bars("Normals", mean_normals);

    if (ImGui::TreeNodeEx("Interpretation", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 400.0f);
        for (const LidarHessianNote& note : interpret_lidar_hessian(lidar_hessian))
        {
            ImGui::PushStyleColor(ImGuiCol_Text, note.warning ? ImVec4(1.0f, 0.6f, 0.2f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Text));
            ImGui::TextUnformatted(note.text.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::TextDisabled("Rules of thumb, not calibrated limits.");
        ImGui::PopTextWrapPos();
        ImGui::TreePop();
    }

    if (ImGui::TreeNodeEx("Hessian", ImGuiTreeNodeFlags_DefaultOpen))
    {
        matrix_table(
            "hessian",
            lidar_hessian.hessian,
            scale_hessian_for_colors(lidar_hessian.hessian),
            { "x", "y", "z", "rot x", "rot y", "rot z" },
            "%.1e");
        ImGui::TextDisabled("Map axes [m, rad]. Red: positive, blue: negative.");
        ImGui::TreePop();
    }
    if (ImGui::TreeNodeEx("Normals", ImGuiTreeNodeFlags_DefaultOpen))
    {
        matrix_table("normals", mean_normals, mean_normals, { "x", "y", "z" }, "%.3f");
        ImGui::TextDisabled("Mean of n * n^T over %zu matched normals, unweighted", lidar_hessian.num_normals);
        ImGui::TreePop();
    }
}
