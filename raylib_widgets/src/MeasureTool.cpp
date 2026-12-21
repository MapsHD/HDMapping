#include "RaylibWidgets/MeasureTool.h"

#include <imgui.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace raylib_widgets
{
    namespace
    {
        constexpr float kNumberWidth = 120.0f;
        const ImVec4 kNoteColor(1.0f, 0.5f, 0.0f, 1.0f);
        constexpr float kSphereRadius = 0.05f;

        Vector3 toV3(const Eigen::Vector3d& v)
        {
            return Vector3{ static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()) };
        }
    } // namespace

    RayPointPicker::RayPointPicker(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction, double radius, bool ortho)
        : origin_(origin)
        , direction_(direction.normalized())
        , radius_sq_(radius * radius)
        , ortho_(ortho)
        , best_depth_(std::numeric_limits<double>::max())
    {
    }

    bool RayPointPicker::test(const Eigen::Vector3d& p)
    {
        const Eigen::Vector3d to_p = p - origin_;
        const double depth = to_p.dot(direction_);

        if ((!ortho_ && depth <= 0.0) || depth >= best_depth_)
        {
            return false;
        }

        if ((to_p - depth * direction_).squaredNorm() > radius_sq_)
        {
            return false;
        }

        best_depth_ = depth;
        point_ = p;
        found_ = true;
        return true;
    }

    void MeasureTool::stopPicking()
    {
        if (picking_)
            SetMouseCursor(MOUSE_CURSOR_DEFAULT);
        picking_ = false;
        press_pending_ = false;
    }

    void MeasureTool::clear()
    {
        measurements_.clear();
        has_pending_ = false;
        selected_ = -1;
    }

    void MeasureTool::gui(std::string_view note)
    {
        if (!open)
        {
            stopPicking();
            return;
        }

        ImGui::Begin("Measure distance", &open);

        if (ImGui::Checkbox("Pick points", &picking_))
        {
            press_pending_ = false;
            SetMouseCursor(picking_ ? MOUSE_CURSOR_CROSSHAIR : MOUSE_CURSOR_DEFAULT);
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Left click (without dragging) on the point cloud to place a point;\n"
                "every 2 points add a new measurement;\n"
                "Esc discards an unfinished first point");
        ImGui::SameLine();
        if (ImGui::Button("Clear all"))
            clear();

        ImGui::PushItemWidth(kNumberWidth);
        ImGui::SliderFloat("Pick radius [m]", &pick_radius_m, 0.01f, 0.1f, "%.3f", ImGuiSliderFlags_AlwaysClamp);
        ImGui::PopItemWidth();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Max distance between the click ray and the snapped point");

        if (!note.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, kNoteColor);
            ImGui::TextUnformatted(note.data(), note.data() + note.size());
            ImGui::PopStyleColor();
        }

        ImGui::Separator();

        // Esc drops an unfinished first point, unless it is meant for a text field.
        if (has_pending_ && !ImGui::GetIO().WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            has_pending_ = false;

        if (has_pending_)
        {
            // Button first: after the long coordinate line it would be clipped in a narrow window.
            const bool clear = ImGui::SmallButton("Clear point");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Discard the first point (Esc)");
            ImGui::SameLine();
            ImGui::Text("First point: %.3f %.3f %.3f - pick the second one", pending_.x(), pending_.y(), pending_.z());
            if (clear)
                has_pending_ = false;
        }

        int to_delete = -1;
        if (ImGui::BeginTable("measurements", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
        {
            ImGui::TableSetupColumn("#");
            ImGui::TableSetupColumn("3D [m]");
            ImGui::TableSetupColumn("XY [m]");
            ImGui::TableSetupColumn("dZ [m]");
            ImGui::TableSetupColumn("");
            ImGui::TableHeadersRow();

            for (int i = 0; i < static_cast<int>(measurements_.size()); i++)
            {
                const Eigen::Vector3d d = measurements_[i].b - measurements_[i].a;
                ImGui::PushID(i);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                // AllowOverlap: the row-wide selectable would otherwise take the click meant for the "X" button.
                if (ImGui::Selectable(
                        std::to_string(i + 1).c_str(),
                        selected_ == i,
                        ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap))
                    selected_ = (selected_ == i) ? -1 : i;
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%.3f", d.norm());
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.3f", d.head<2>().norm());
                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%.3f", d.z());
                ImGui::TableSetColumnIndex(4);
                if (ImGui::SmallButton("X"))
                    to_delete = i;
                ImGui::PopID();
            }
            ImGui::EndTable();
        }

        if (to_delete >= 0)
        {
            measurements_.erase(measurements_.begin() + to_delete);
            if (selected_ == to_delete)
                selected_ = -1;
            else if (selected_ > to_delete)
                selected_--;
        }

        if (selected_ >= 0)
        {
            const Measurement& m = measurements_[selected_];
            ImGui::Separator();
            ImGui::Text("#%d P1: %.3f %.3f %.3f", selected_ + 1, m.a.x(), m.a.y(), m.a.z());
            ImGui::Text("#%d P2: %.3f %.3f %.3f", selected_ + 1, m.b.x(), m.b.y(), m.b.z());
        }

        ImGui::End();

        if (!open)
            stopPicking();
    }

    void MeasureTool::onLeftButton(bool down, int x, int y, const PickFn& pick)
    {
        if (!isPicking())
            return;

        if (down)
        {
            press_pending_ = true;
            press_x_ = x;
            press_y_ = y;
            return;
        }

        if (!press_pending_)
            return;
        press_pending_ = false;
        if (std::abs(x - press_x_) > max_click_drag_px_ || std::abs(y - press_y_) > max_click_drag_px_)
            return;

        Eigen::Vector3d p;
        if (!pick(x, y, p))
            return;

        if (!has_pending_)
        {
            pending_ = p;
            has_pending_ = true;
        }
        else
        {
            measurements_.push_back({ pending_, p });
            has_pending_ = false;
            selected_ = static_cast<int>(measurements_.size()) - 1;
        }
    }

    void MeasureTool::draw3D() const
    {
        if (!open)
            return;

        for (int i = 0; i < static_cast<int>(measurements_.size()); i++)
        {
            const Measurement& m = measurements_[i];
            const Color col = (i == selected_) ? YELLOW : MAGENTA;
            DrawSphere(toV3(m.a), kSphereRadius, col);
            DrawSphere(toV3(m.b), kSphereRadius, col);
            DrawLine3D(toV3(m.a), toV3(m.b), col);
        }

        if (has_pending_)
            DrawSphere(toV3(pending_), kSphereRadius, MAGENTA);
    }

    std::vector<MeasureTool::Label> MeasureTool::labels() const
    {
        std::vector<Label> out;
        if (!open)
            return out;

        out.reserve(measurements_.size());
        for (int i = 0; i < static_cast<int>(measurements_.size()); i++)
        {
            const Measurement& m = measurements_[i];
            char text[64];
            std::snprintf(text, sizeof(text), "#%d: %.3f m", i + 1, (m.b - m.a).norm());
            out.push_back({ 0.5 * (m.a + m.b), text, (i == selected_) ? YELLOW : MAGENTA });
        }
        return out;
    }
} // namespace raylib_widgets
