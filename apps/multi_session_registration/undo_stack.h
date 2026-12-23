#pragma once

#include "gizmo_pivot.h"
#include "multi_session_factor_graph.h"
#include "project_control_points.h"
#include "session_store.h"

#include <Eigen/Geometry>

#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

//! Snapshot of what the user edits in step 3: every scan pose of every loaded session, all edges, the project's GCPs and
//! CPs and the gizmo state. Point clouds are not part of it.
struct Step3Memento
{
    std::map<SessionID, std::vector<Eigen::Affine3d>> poses; //!< m_pose of each scan, per loaded session
    std::vector<Edge> edges;

    //! The session gizmo the three fields below were recorded for; they are restored for this gizmo only.
    SessionID gizmo_session = InvalidSessionID;
    std::unordered_set<SessionID> gizmo_attached_sessions;
    bool gizmo_all_sessions = false;
    std::optional<ScanPoint> gizmo_pivot; //!< picked pivot; none for the default one

    int index_active_edge = -1;

    ProjectControlPoints control_points; //!< georeference, GCPs and CPs; restored by the caller

    //! Approximate memory use.
    size_t bytes() const;
};

//! Undo and redo steps of step 3, each a whole Step3Memento. Limited by memory: the oldest undo steps are dropped
//! once the steps together take more than the budget.
class UndoStack
{
public:
    explicit UndoStack(size_t budget_bytes = 20 * 1024 * 1024);

    //! Records `before`, the state just before the action named `label`. Drops the redo steps.
    void push(Step3Memento before, std::string label);
    //! Takes back the last action: returns the state to restore and keeps `current` for redo. None if empty.
    std::optional<Step3Memento> undo(Step3Memento current);
    //! Repeats the last undone action: returns the state to restore and keeps `current` for undo. None if empty.
    std::optional<Step3Memento> redo(Step3Memento current);

    bool canUndo() const
    {
        return !undo_.empty();
    }
    bool canRedo() const
    {
        return !redo_.empty();
    }
    //! Name of the action undo() would take back; empty if none.
    std::string undoLabel() const;
    //! Name of the action redo() would repeat; empty if none.
    std::string redoLabel() const;
    void clear();
    //! Approximate memory use of all steps.
    size_t bytes() const;

private:
    struct Step
    {
        Step3Memento state;
        std::string label;
    };

    void trim();

    size_t budget_bytes_;
    std::deque<Step> undo_; //!< oldest first; `state` is the state before the action
    std::deque<Step> redo_; //!< `state` is the state after the action
};

//! Writes `poses` into the session's scans: m_pose, pose and the gui_translation/gui_rotation mirrors. False (nothing
//! changes) if the number of poses differs from the number of scans.
bool setScanPoses(Session& session, const std::vector<Eigen::Affine3d>& poses);

//! The scan poses of the loaded sessions and the edges. The gizmo fields are left at their defaults for the caller.
Step3Memento captureMemento(const SessionStore& sessions, const std::vector<Edge>& edges);

//! Puts the scan poses and the edges back. A session that is gone, not loaded or has another number of scans is
//! skipped; an edge to a session that is gone is marked invalid. The gizmo fields are left to the caller.
void restoreMemento(const Step3Memento& memento, SessionStore& sessions, std::vector<Edge>& edges);
