#pragma once

#include "gizmo_pivot.h"
#include "project_control_points.h"

#include <functional>
#include <optional>
#include <string>

//! Step 3's "Ground control points" window: the project's georeference and its GCPs and CPs. Imports them from KMZ/KML
//! or adds them by hand, links them to trajectory nodes (GCPs) or scan points (CPs) picked with a left click, and
//! exports them. Each GCP or CP can have any number of links, in any sessions.
class ControlPointsWindow
{
public:
    //! Picks a point under (x, y) from the point clouds, or from the trajectories if `trajectory`; false if none.
    using PickFn = GizmoPivot::PickFn;
    //! Records the state before an edit for undo, with the edit's name.
    using PushUndoFn = std::function<void(const char* label)>;

    bool open = false;
    float pick_radius_m = 0.1f;

    //! Draws the window. Every edit of `points` calls `push_undo` first.
    void gui(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo);

    //! True while a left click in the 3D view picks a node (GCP tab) or a point (CP tab).
    bool isPicking() const
    {
        return open && picking_;
    }
    //! Turns picking off (e.g. when another tool takes the left click); resets the cursor if it was on.
    void stopPicking();
    //! Left button press (down) or release in the 3D view. A release close to the press picks.
    void onLeftButton(bool down, int x, int y, const PickFn& pick, const SessionStore& sessions);
    //! True if the CP tab is shown, so a dropped KMZ/KML file is imported as CPs.
    bool cpTabActive() const
    {
        return cp_tab_;
    }
    //! Forgets the picked node and point, e.g. when the project changes.
    void clearPicked();
    //! Imports a KMZ/KML file as GCPs or, with the CP tab shown, CPs, with the window's import settings.
    void importKml(ProjectControlPoints& points, const std::string& file_name, const PushUndoFn& push_undo);
    //! Asks for a file and writes the CSV of ProjectControlPoints::exportCsv().
    static void exportCsv(const ProjectControlPoints& points, const SessionStore& sessions);

    //! World position of the picked node or point (shown in the 3D view); none if nothing is picked.
    std::optional<Eigen::Vector3d> pickedWorld(const SessionStore& sessions) const;

private:
    void georeferenceGui(ProjectControlPoints& points, const PushUndoFn& push_undo);
    void pickingGui(const SessionStore& sessions);
    void gcpTab(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo);
    void cpTab(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo);

    bool picking_ = false;
    bool press_pending_ = false;
    int press_x_ = 0;
    int press_y_ = 0;
    bool cp_tab_ = false;

    std::optional<NodeLink> picked_node_;
    std::optional<PointLink> picked_point_;

    double import_sigma_xy_ = 2.0;
    double lidar_height_above_ground_ = 0.15;
};
