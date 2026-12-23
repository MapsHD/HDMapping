#pragma once

#include "project_control_points.h"
#include "session_store.h"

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
};

//! One iteration of the pose graph over the loaded sessions, in project order. Each link of the project's GCPs and CPs
//! is an observation, like the GCPs and CPs of the sessions.
bool optimize(
    SessionStore& sessions, const std::vector<Edge>& edges, const ProjectControlPoints& control_points, TaitBryanPose motion_model_weights);
