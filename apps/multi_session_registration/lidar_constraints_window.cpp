#include "lidar_constraints_window.h"

#include <imgui.h>

#include <algorithm>

void LidarConstraintsWindow::select(const SessionStore& sessions, const TrajectoryPick& pick)
{
    if (!panel_.open)
        return;
    const std::vector<PointCloud>& scans = sessions.at(pick.session).point_clouds_container.point_clouds;
    if (scans[pick.scan].trajectory_metadata.empty())
        return;
    session_ = pick.session;
    panel_.update(scans, sessionRenderersGeneration());
    panel_.select(pick.scan, pick.pose);
}

void LidarConstraintsWindow::gui(
    const SessionStore& sessions, const std::map<SessionID, std::vector<Eigen::Affine3d>>& preview_poses, bool loop_closure)
{
    if (!panel_.open)
        return;

    std::vector<SessionID> ids; // with metadata
    for (const SessionID id : sessions.loadedIds())
    {
        const std::vector<PointCloud>& scans = sessions.at(id).point_clouds_container.point_clouds;
        if (std::any_of(
                scans.begin(),
                scans.end(),
                [](const PointCloud& scan)
                {
                    return !scan.trajectory_metadata.empty();
                }))
            ids.push_back(id);
    }
    if (std::find(ids.begin(), ids.end(), session_) == ids.end())
        session_ = ids.empty() ? InvalidSessionID : ids.front();

    static const Session no_session{};
    const Session& session = session_ == InvalidSessionID ? no_session : sessions.at(session_);
    const PointClouds& container = session.point_clouds_container;
    const auto pose_of_scan = [&](size_t scan) -> Eigen::Affine3d
    {
        if (!loop_closure)
        {
            const auto preview = preview_poses.find(session_);
            if (preview != preview_poses.end() && scan < preview->second.size())
                return preview->second[scan];
            if (container.show_with_initial_pose)
                return container.point_clouds[scan].m_initial_pose;
        }
        return container.point_clouds[scan].m_pose;
    };

    SessionID chosen = session_; // applied in the next frame
    const auto session_combo = [&]
    {
        if (ids.empty() || !ImGui::BeginCombo("Session", sessionName(sessions, session_).c_str()))
            return;
        for (const SessionID id : ids)
            if (ImGui::Selectable(sessionName(sessions, id).c_str(), id == session_))
                chosen = id;
        ImGui::EndCombo();
    };

    panel_.update(container.point_clouds, sessionRenderersGeneration());
    const bool move_camera = panel_.gui(container.point_clouds, pose_of_scan, session_combo);
    if (const auto position = panel_.selectedPosition(container.point_clouds, pose_of_scan))
    {
        if (move_camera)
            setNewRotationCenter(*position);
        if (session.visible)
        {
            const Eigen::Vector3f p = position->cast<float>();
            addScreenMarker(Vector3{ p.x(), p.y(), p.z() }, YELLOW);
        }
    }
    session_ = chosen;
}
