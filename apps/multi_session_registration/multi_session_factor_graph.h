#pragma once

#include "project_control_points.h"
#include "session_store.h"

#include <array>
#include <unordered_set>

//! What is known about an edge: where it came from and how it was judged. An edge can carry several.
enum class EdgeLabel
{
    ManualLoopClosure = 0x01, //!< added by hand in the loop closure window
    AutoNaiveLoopClosure = 0x02, //!< accepted candidate of an automatic loop closure detector
    OutlierLoopClosure = 0x04, //!< "ICP all edges" failed on it
};

//! A label's name in the project file, and its title and color where it is shown.
struct EdgeLabelInfo
{
    EdgeLabel label;
    const char* name;
    const char* title;
    float color[3];
};

inline constexpr std::array<EdgeLabelInfo, 3> kEdgeLabels{ {
    { EdgeLabel::ManualLoopClosure, "manual", "manual", { 0.11f, 0.46f, 0.86f } },
    { EdgeLabel::AutoNaiveLoopClosure, "auto_naive", "auto", { 0.10f, 0.55f, 0.35f } },
    { EdgeLabel::OutlierLoopClosure, "outlier", "outlier", { 0.82f, 0.20f, 0.18f } },
} };

//! Loop closure edge from scan `index_from` of session `session_id_from` to scan `index_to` of session `session_id_to`.
struct Edge
{
    TaitBryanPose relative_pose_tb;
    TaitBryanPose relative_pose_tb_weights;
    SessionID session_id_from = InvalidSessionID;
    SessionID session_id_to = InvalidSessionID;
    int index_from;
    int index_to;
    bool is_fixed_px = false;
    bool is_fixed_py = false;
    bool is_fixed_pz = false;
    bool is_fixed_om = false;
    bool is_fixed_fi = false;
    bool is_fixed_ka = false;
    //! False once a session it connects was removed: the edge is skipped and not saved.
    bool is_valid = true;
    std::unordered_set<EdgeLabel> labels;
};

//! One iteration of the pose graph over the loaded sessions, in project order. Each link of the project's GCPs and CPs
//! is an observation, like the GCPs and CPs of the sessions.
bool optimize(
    SessionStore& sessions, const std::vector<Edge>& edges, const ProjectControlPoints& control_points, TaitBryanPose motion_model_weights);
