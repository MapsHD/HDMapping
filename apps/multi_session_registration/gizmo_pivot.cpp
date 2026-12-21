#include "gizmo_pivot.h"

#include "raylib.h"

#include <imgui.h>

#include <cstdlib>

namespace
{
    constexpr int kMaxClickDragPx = 3;
    constexpr float kNumberWidth = 120.0f;
    const ImVec4 kNoteColor(1.0f, 0.5f, 0.0f, 1.0f);
} // namespace

Eigen::Vector3d GizmoPivot::world(const std::vector<Session>& sessions, int gizmo_session) const
{
    const ScanPoint p = picked_.value_or(ScanPoint{ gizmo_session, 0, Eigen::Vector3d::Zero() });

    if (p.session < 0 || p.session >= static_cast<int>(sessions.size()))
    {
        return Eigen::Vector3d::Zero();
    }

    const auto& point_clouds = sessions[p.session].point_clouds_container.point_clouds;

    if (p.scan < 0 || p.scan >= static_cast<int>(point_clouds.size()))
    {
        return Eigen::Vector3d::Zero();
    }

    return point_clouds[p.scan].m_pose * p.local;
}

void GizmoPivot::validate(const std::vector<Session>& sessions, int gizmo_session, bool all_sessions)
{
    if (gizmo_session < 0 || gizmo_session >= static_cast<int>(sessions.size()))
    {
        picked_.reset();
        stopPicking();
        return;
    }
    if (!picked_)
    {
        return;
    }

    const bool exists = picked_->session < static_cast<int>(sessions.size()) &&
        picked_->scan < static_cast<int>(sessions[picked_->session].point_clouds_container.point_clouds.size());

    if (!exists || (!all_sessions && picked_->session != gizmo_session))
    {
        picked_.reset();
    }
}

bool GizmoPivot::gui(const Eigen::Vector3d& pivot, bool& section_view_open, bool section_view_active, bool gizmo_hidden)
{
    ImGui::PushID("gizmo_pivot");

    bool turned_on = false;
    if (ImGui::Checkbox("Pick gizmo point", &picking_))
    {
        press_pending_ = false;
        SetMouseCursor(picking_ ? MOUSE_CURSOR_CROSSHAIR : MOUSE_CURSOR_DEFAULT);
        turned_on = picking_;
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip(
            "Left click (without dragging) to move the gizmo to a point;\n"
            "points of the gizmo session, or of any visible session with 'Gizmo all sessions';\n"
            "the session and section gizmos are disabled (grey) while picking");
    }

    ImGui::SameLine();
    if (ImGui::RadioButton("Point cloud", !trajectory_))
    {
        trajectory_ = false;
    }

    ImGui::SameLine();
    if (ImGui::RadioButton("Trajectory", trajectory_))
    {
        trajectory_ = true;
    }

    ImGui::Checkbox("Section view", &section_view_open);

    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("Show the Section view window; point cloud picking is limited to the section, trajectories stay pickable");
    }
    ImGui::SameLine();

    ImGui::BeginDisabled(!picked_);
    if (ImGui::Button("Reset"))
    {
        picked_.reset();
    }
    ImGui::EndDisabled();

    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    {
        ImGui::SetTooltip("Move the gizmo back to the origin of the gizmo session's first scan");
    }

    ImGui::SameLine();
    ImGui::PushItemWidth(kNumberWidth);
    ImGui::SliderFloat("Pick radius [m]", &pick_radius_m, 0.01f, 1.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
    ImGui::PopItemWidth();

    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("Max distance between the click ray and the picked point (point cloud or trajectory line)");
    }

    ImGui::Text("Gizmo point: %.3f %.3f %.3f%s", pivot.x(), pivot.y(), pivot.z(), picked_ ? "" : " (session origin)");

    if (section_view_active && !trajectory_)
    {
        ImGui::TextColored(kNoteColor, "Section view active: only points inside the section are picked");
    }

    if (gizmo_hidden)
    {
        ImGui::TextColored(kNoteColor, "Session gizmo hidden while the section view has a gizmo");
    }

    ImGui::PopID();
    return turned_on;
}

void GizmoPivot::stopPicking()
{
    if (picking_)
    {
        SetMouseCursor(MOUSE_CURSOR_DEFAULT);
    }
    picking_ = false;
    press_pending_ = false;
}

void GizmoPivot::onLeftButton(bool down, int x, int y, const PickFn& pick)
{
    if (!picking_)
    {
        return;
    }

    if (down)
    {
        press_pending_ = true;
        press_x_ = x;
        press_y_ = y;
        return;
    }

    if (!press_pending_)
    {
        return;
    }

    press_pending_ = false;
    if (std::abs(x - press_x_) > kMaxClickDragPx || std::abs(y - press_y_) > kMaxClickDragPx)
    {
        return;
    }

    ScanPoint hit;
    if (pick(x, y, trajectory_, hit))
    {
        picked_ = hit;
    }
}
