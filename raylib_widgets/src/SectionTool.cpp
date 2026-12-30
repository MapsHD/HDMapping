#include "RaylibWidgets/SectionTool.h"

#include "RaylibWidgets/OrbitCamera.h"
#include "RaylibWidgets/OrthoGizmo.h"

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include <imgui.h>

#include <ImGuizmo.h>

#include <algorithm>

namespace raylib_widgets
{
    namespace
    {
        constexpr float kNumberWidth = 120.0f;

        Vector3 toV3(const Eigen::Vector3d& v)
        {
            return Vector3{ static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()) };
        }
    } // namespace

    void SectionTool::gui(const Eigen::Vector3d& center)
    {
        if (!open)
            return;

        if (!initialized_)
        {
            initialized_ = true;
            slab_pose_.translation() = center;
            for (int i = 0; i < kPlaneCount; i++)
            {
                Plane& plane = planes_[i];
                plane.flip = (i == 1);
                plane.local_pose.translation() = Eigen::Vector3d(0.0, 0.0, i == 0 ? -0.25 : 0.25);
            }
        }

        ImGui::Begin("Section view", &open);

        ImGui::Checkbox("Enabled", &enabled_);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Hide points outside the section (also ignored when measuring)");
        ImGui::SameLine();
        ImGui::RadioButton("No gizmo", &gizmo_plane_, kGizmoNone);
        ImGui::SameLine();
        ImGui::RadioButton("Slab", &gizmo_plane_, kGizmoSlab);
        ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY); // the wheel moves the slab instead of scrolling the window
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip(
                "Move/rotate both planes together\n"
                "Mouse wheel here: move the slab along its Z by 0.1 m, with Ctrl by 0.01 m");
            const ImGuiIO& io = ImGui::GetIO();
            if (io.MouseWheel != 0.0f)
                slab_pose_.translation() += slab_pose_.linear().col(2).normalized() * (io.MouseWheel * (io.KeyCtrl ? 0.01 : 0.1));
        }

        ImGui::Separator();
        for (int i = 0; i < kPlaneCount; i++)
        {
            Plane& plane = planes_[i];
            ImGui::PushID(i);

            ImGui::Checkbox("", &plane.used);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Cut the points with this plane");
            ImGui::SameLine();
            ImGui::Text("Plane %d", i + 1);
            ImGui::SameLine();
            ImGui::Checkbox("Show", &plane.show);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Draw the plane; a hidden plane still cuts the points. 'No gizmo' hides the gizmo");
            ImGui::SameLine();
            ImGui::RadioButton("Gizmo", &gizmo_plane_, i);
            ImGui::SameLine();
            ImGui::Checkbox("Flip", &plane.flip);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Swap which side of the plane is kept");
            ImGui::SameLine();
            if (ImGui::Button("Level"))
                plane.local_pose.linear() = slab_pose_.linear().transpose();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Make the plane horizontal again (keeps its position)");

            const Eigen::Affine3d world_pose = planeWorldPose(i);
            Eigen::Vector3d origin = world_pose.translation();
            if (ImGui::InputScalarN("Origin [m]", ImGuiDataType_Double, origin.data(), 3, nullptr, nullptr, "%.3f"))
                plane.local_pose.translation() = slab_pose_.inverse() * origin;

            const Eigen::Vector3d n = world_pose.linear().col(2).normalized() * (plane.flip ? -1.0 : 1.0);
            ImGui::Text("Kept side normal: %.3f %.3f %.3f", n.x(), n.y(), n.z());

            ImGui::PopID();
        }

        ImGui::PushItemWidth(kNumberWidth);
        ImGui::InputFloat("Plane display size [m]", &display_half_size_);
        ImGui::PopItemWidth();
        if (display_half_size_ < 0.1f)
            display_half_size_ = 0.1f;

        ImGui::End();
    }

    void SectionTool::draw3D(const OrbitCamera& camera, bool gizmo_enabled)
    {
        if (!open)
            return;

        const Color plane_colors[kPlaneCount] = { ORANGE, SKYBLUE };
        const double s = display_half_size_;

        for (int i = 0; i < kPlaneCount; i++)
        {
            const Plane& plane = planes_[i];
            if (!plane.used || !plane.show)
                continue;

            const Eigen::Affine3d pose = planeWorldPose(i);
            const Eigen::Vector3d o = pose.translation();
            const Eigen::Vector3d ex = pose.linear().col(0).normalized() * s;
            const Eigen::Vector3d ey = pose.linear().col(1).normalized() * s;
            const Eigen::Vector3d n = pose.linear().col(2).normalized() * (plane.flip ? -1.0 : 1.0);
            const Vector3 c[4] = { toV3(o - ex - ey), toV3(o + ex - ey), toV3(o + ex + ey), toV3(o - ex + ey) };
            const Color col = plane_colors[i];

            rlDrawRenderBatchActive();
            rlDisableBackfaceCulling();
            rlDisableDepthMask();
            rlBegin(RL_QUADS);
            rlColor4ub(col.r, col.g, col.b, 40);
            for (const auto& v : c)
                rlVertex3f(v.x, v.y, v.z);
            rlEnd();
            rlDrawRenderBatchActive();
            rlEnableDepthMask();
            rlEnableBackfaceCulling();

            for (int k = 0; k < 4; k++)
                DrawLine3D(c[k], c[(k + 1) % 4], col);
            DrawLine3D(toV3(o), toV3(o + n * (0.1 * s)), col);
        }

        const int gi = gizmo_plane_;
        const bool slab = gi == kGizmoSlab;
        if (!slab && (gi < 0 || gi >= kPlaneCount || !planes_[gi].used))
            return;

        const Eigen::Affine3d pose = slab ? slab_pose_ : planeWorldPose(gi);
        float m[16];
        const Eigen::Matrix4f mf = pose.matrix().cast<float>();
        std::copy(mf.data(), mf.data() + 16, m);

        const ImGuiIO& io = ImGui::GetIO();
        ImGuizmo::BeginFrame();
        ImGuizmo::Enable(gizmo_enabled);
        ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);
        ImGuizmo::PushID("section_plane");

        bool changed;
        if (!camera.isOrtho)
        {
            const float16 projection = MatrixToFloatV(rlGetMatrixProjection());
            const float16 modelview = MatrixToFloatV(rlGetMatrixModelview());
            changed = ImGuizmo::Manipulate(modelview.v, projection.v, ImGuizmo::TRANSLATE | ImGuizmo::ROTATE, ImGuizmo::LOCAL, m, nullptr);
        }
        else
        {
            changed = ImGuizmo::Manipulate(
                camera.orthoGizmoView, camera.orthoProjection, orthoGizmoOperation(camera), ImGuizmo::WORLD, m, nullptr);
        }

        ImGuizmo::PopID();

        if (changed)
        {
            const Eigen::Affine3d new_pose(Eigen::Map<const Eigen::Matrix4f>(m).cast<double>());
            if (slab)
                slab_pose_ = new_pose;
            else
                planes_[gi].local_pose = slab_pose_.inverse() * new_pose;
        }
    }

    int SectionTool::clipPlanes(Eigen::Vector4d out[kPlaneCount]) const
    {
        if (!open || !enabled_ || !initialized_)
            return 0;

        int count = 0;
        for (int i = 0; i < kPlaneCount; i++)
        {
            const Plane& plane = planes_[i];
            if (!plane.used)
                continue;
            const Eigen::Affine3d pose = planeWorldPose(i);
            const Eigen::Vector3d n = pose.linear().col(2).normalized() * (plane.flip ? -1.0 : 1.0);
            out[count++] = Eigen::Vector4d(n.x(), n.y(), n.z(), -n.dot(pose.translation()));
        }
        return count;
    }

    bool SectionTool::keeps(const Eigen::Vector4d* planes, int count, const Eigen::Vector3d& p)
    {
        for (int i = 0; i < count; i++)
        {
            if (planes[i].head<3>().dot(p) + planes[i].w() < 0.0)
                return false;
        }
        return true;
    }

    bool SectionTool::gizmoActive() const
    {
        if (!open)
        {
            return false;
        }
        return gizmo_plane_ == kGizmoSlab || (gizmo_plane_ >= 0 && gizmo_plane_ < kPlaneCount && planes_[gizmo_plane_].used);
    }
} // namespace raylib_widgets
