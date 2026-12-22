#pragma once

#include "session_store.h"

#include <Eigen/Geometry>

#include <functional>
#include <optional>
#include <vector>

//! A point in the local frame of scan `scan` of session `session`.
struct ScanPoint
{
    SessionID session = InvalidSessionID;
    int scan = -1;
    Eigen::Vector3d local = Eigen::Vector3d::Zero();
};

//! Pivot of step 3's session gizmo: the point the gizmo sits on and moves the sessions around. By default the origin
//! of the gizmo session's first scan; the user can pick a point cloud point or any point of a trajectory line instead.
//! The picked point is kept in its scan's local frame, so it follows the scan when the scan's pose changes.
class GizmoPivot
{
public:
    //! Picks a point under (x, y) from the point clouds, or from the trajectories if `trajectory`; false if none.
    using PickFn = std::function<bool(int x, int y, bool trajectory, ScanPoint& hit)>;

    //! Max distance between the click ray and a picked point (point cloud or trajectory line).
    float pick_radius_m = 0.05f;

    //! World position of the pivot; the origin of `gizmo_session`'s first scan while nothing is picked.
    Eigen::Vector3d world(const SessionStore& sessions, SessionID gizmo_session) const;
    //! Call each frame. Drops the picked point when it no longer fits (in single-session mode, a point of another
    //! session) and turns picking off while there is no gizmo session.
    void validate(const SessionStore& sessions, SessionID gizmo_session, bool all_sessions);
    //! Back to the default pivot.
    void reset()
    {
        picked_.reset();
    }
    //! Settings window rows. `section_view_open` is bound to the "Section view" checkbox; `section_view_active` (shown
    //! for point cloud picking only) and `gizmo_hidden` show notes. Returns true when picking was just turned on.
    bool gui(const Eigen::Vector3d& pivot, bool& section_view_open, bool section_view_active, bool gizmo_hidden);
    //! The picked point; none while the pivot is the default one.
    const std::optional<ScanPoint>& picked() const
    {
        return picked_;
    }
    //! Sets the picked point, or the default pivot with none (e.g. to restore an earlier state).
    void setPicked(const std::optional<ScanPoint>& picked)
    {
        picked_ = picked;
    }
    bool isPicking() const
    {
        return picking_;
    }
    //! Turns picking off (e.g. when another tool takes the left click); resets the cursor if it was on.
    void stopPicking();
    //! Left button press (down) or release in the 3D view. A release close to the press picks the pivot.
    void onLeftButton(bool down, int x, int y, const PickFn& pick);

private:
    std::optional<ScanPoint> picked_;
    bool picking_ = false;
    bool trajectory_ = false;
    bool press_pending_ = false;
    int press_x_ = 0;
    int press_y_ = 0;
};
