#pragma once

#include "OrbitCamera.h"

#include <imgui.h>

#include <ImGuizmo.h>

namespace raylib_widgets
{
    //! ImGuizmo operations for a gizmo drawn in the ortho view of OrbitCamera::updateOrtho(): move along the two world
    //! axes across the screen and rotate about the one the view looks along.
    inline ImGuizmo::OPERATION orthoGizmoOperation(const OrbitCamera& camera)
    {
        switch (camera.orthoViewAxis())
        {
        case 0:
            return ImGuizmo::TRANSLATE_Y | ImGuizmo::TRANSLATE_Z | ImGuizmo::ROTATE_X;
        case 1:
            return ImGuizmo::TRANSLATE_X | ImGuizmo::TRANSLATE_Z | ImGuizmo::ROTATE_Y;
        default:
            return ImGuizmo::TRANSLATE_X | ImGuizmo::TRANSLATE_Y | ImGuizmo::ROTATE_Z;
        }
    }
} // namespace raylib_widgets
