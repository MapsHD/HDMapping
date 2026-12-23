#include "undo_stack.h"

#include <Core/transformations.h>

#include <numbers>
#include <utility>

namespace
{
    constexpr float kRadToDeg = static_cast<float>(180.0 / std::numbers::pi);
} // namespace

size_t Step3Memento::bytes() const
{
    size_t total = sizeof(Step3Memento) + edges.capacity() * sizeof(Edge) + gizmo_attached_sessions.size() * sizeof(SessionID);
    for (const auto& [id, session_poses] : poses)
        total += sizeof(id) + session_poses.capacity() * sizeof(Eigen::Affine3d);
    for (const auto& gcp : control_points.gcps)
        total += sizeof(gcp) + gcp.name.capacity() + gcp.links.capacity() * sizeof(NodeLink);
    for (const auto& cp : control_points.cps)
        total += sizeof(cp) + cp.name.capacity() + cp.links.capacity() * sizeof(PointLink);
    return total;
}

UndoStack::UndoStack(size_t budget_bytes)
    : budget_bytes_(budget_bytes)
{
}

void UndoStack::push(Step3Memento before, std::string label)
{
    redo_.clear();
    undo_.push_back({ std::move(before), std::move(label) });
    trim();
}

std::optional<Step3Memento> UndoStack::undo(Step3Memento current)
{
    if (undo_.empty())
        return std::nullopt;

    Step step = std::move(undo_.back());
    undo_.pop_back();
    redo_.push_back({ std::move(current), step.label });
    return std::move(step.state);
}

std::optional<Step3Memento> UndoStack::redo(Step3Memento current)
{
    if (redo_.empty())
        return std::nullopt;

    Step step = std::move(redo_.back());
    redo_.pop_back();
    undo_.push_back({ std::move(current), step.label });
    return std::move(step.state);
}

std::string UndoStack::undoLabel() const
{
    return undo_.empty() ? std::string() : undo_.back().label;
}

std::string UndoStack::redoLabel() const
{
    return redo_.empty() ? std::string() : redo_.back().label;
}

void UndoStack::clear()
{
    undo_.clear();
    redo_.clear();
}

size_t UndoStack::bytes() const
{
    size_t total = 0;
    for (const Step& step : undo_)
        total += step.state.bytes();
    for (const Step& step : redo_)
        total += step.state.bytes();
    return total;
}

void UndoStack::trim()
{
    // The newest step stays even when it alone is over the budget, so the last action can always be undone.
    while (undo_.size() > 1 && bytes() > budget_bytes_)
        undo_.pop_front();
}

bool setScanPoses(Session& session, const std::vector<Eigen::Affine3d>& poses)
{
    auto& point_clouds = session.point_clouds_container.point_clouds;
    if (poses.size() != point_clouds.size())
        return false;

    for (size_t i = 0; i < poses.size(); i++)
    {
        auto& pc = point_clouds[i];
        pc.m_pose = poses[i];
        pc.pose = pose_tait_bryan_from_affine_matrix(pc.m_pose);
        pc.gui_translation[0] = static_cast<float>(pc.pose.px);
        pc.gui_translation[1] = static_cast<float>(pc.pose.py);
        pc.gui_translation[2] = static_cast<float>(pc.pose.pz);
        pc.gui_rotation[0] = static_cast<float>(pc.pose.om * kRadToDeg);
        pc.gui_rotation[1] = static_cast<float>(pc.pose.fi * kRadToDeg);
        pc.gui_rotation[2] = static_cast<float>(pc.pose.ka * kRadToDeg);
    }
    return true;
}

Step3Memento captureMemento(const SessionStore& sessions, const std::vector<Edge>& edges)
{
    Step3Memento memento;
    for (const SessionID id : sessions.loadedIds())
    {
        const auto& point_clouds = sessions.at(id).point_clouds_container.point_clouds;
        std::vector<Eigen::Affine3d>& session_poses = memento.poses[id];
        session_poses.reserve(point_clouds.size());
        for (const auto& pc : point_clouds)
            session_poses.push_back(pc.m_pose);
    }
    memento.edges = edges;
    return memento;
}

void restoreMemento(const Step3Memento& memento, SessionStore& sessions, std::vector<Edge>& edges)
{
    for (const auto& [id, session_poses] : memento.poses)
    {
        if (sessions.isLoaded(id))
            setScanPoses(sessions.at(id), session_poses);
    }

    edges = memento.edges;
    for (Edge& edge : edges)
        edge.is_valid = edge.is_valid && sessions.contains(edge.session_id_from) && sessions.contains(edge.session_id_to);
}
