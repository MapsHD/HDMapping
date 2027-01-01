#pragma once

#include <Core/lidar_constraints_panel.h>

#include "raylib_utils.h"
#include "session_store.h"

#include <Eigen/Dense>

#include <map>
#include <vector>

//! Step 3's "LiDAR constraint details" window: LidarConstraintsPanel for one session at a time.
class LidarConstraintsWindow
{
public:
    //! For ImGui::MenuItem().
    bool* open()
    {
        return &panel_.open;
    }

    //! Selects the node at a picked trajectory point and switches to its session. Ignored while the window is closed or if
    //! the scan has no metadata.
    void select(const SessionStore& sessions, const TrajectoryPick& pick);

    //! Draws the window, moves the camera when asked to and queues the marker of the selected node.
    //! @param preview_poses poses of the sessions that a gizmo drags, one per scan
    //! @param loop_closure the loop closure view is active, which draws scans at their m_pose
    void gui(const SessionStore& sessions, const std::map<SessionID, std::vector<Eigen::Affine3d>>& preview_poses, bool loop_closure);

private:
    LidarConstraintsPanel panel_;
    SessionID session_ = InvalidSessionID;
};
