#include <RaylibWidgets/AdditiveRendering.h>

#include <imgui.h>

namespace raylib_widgets
{
    namespace
    {
        constexpr float kNumberWidth = 120.0f;

        void enabledTooltip()
        {
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Draws large point clouds over several frames, adding points until all are shown.\n"
                    "Keeps the view smooth; the cloud is sparser while the view changes.\n"
                    "Off: draws all points in every frame (needs a powerful GPU)");
        }
    } // namespace

    void additiveRenderingMenuItem(bool& enabled)
    {
        ImGui::MenuItem("Additive rendering", nullptr, &enabled);
        enabledTooltip();
    }

    void additiveRenderingSettings(bool& enabled, int& frames, int max_frames, int& first_frame_percent, int max_first_frame_percent)
    {
        if (!ImGui::CollapsingHeader("Additive rendering", ImGuiTreeNodeFlags_DefaultOpen))
            return;

        ImGui::PushID("additive_rendering");
        ImGui::Checkbox("Enabled", &enabled);
        enabledTooltip();

        if (enabled)
        {
            ImGui::SetNextItemWidth(kNumberWidth);
            ImGui::SliderInt("Frames to full density", &frames, 1, max_frames, "%d", ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Number of frames until all points are shown.\n"
                    "More: smoother, but sparser while the view changes. 1: all points in one frame.\n"
                    "Small clouds and high 'Points render downsampling' finish in fewer frames");

            ImGui::BeginDisabled(frames == 1);
            ImGui::SetNextItemWidth(kNumberWidth);
            ImGui::SliderInt("First frame density", &first_frame_percent, 1, max_first_frame_percent, "%d%%", ImGuiSliderFlags_AlwaysClamp);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Share of the points drawn in the first frame; the other frames add the rest.\n"
                    "This is what you see while the view keeps changing.\n"
                    "More: denser while moving, but slower");
        }
        ImGui::PopID();
    }
} // namespace raylib_widgets
