#pragma once

#include <Core/control_points.h>
#include <Core/ground_control_points.h>
#include <Core/manual_pose_graph_loop_closure.h>

//! ImGui windows that edit core data. They are in the core_gui library, so that core doesn't depend on ImGui.

//! The "Control Point" window. `rotation_center` is the target position of a CP added from a picked point.
void control_points_gui(ControlPoints& control_points, PointClouds& point_clouds_container, const Eigen::Vector3f& rotation_center);

//! The "Ground Control Point" window.
void ground_control_points_gui(GroundControlPoints& ground_control_points, PointClouds& point_clouds_container);

//! Contents of the "Manual Loop Closure" window; the caller opens the window.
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
    int num_edge_extended_after);
