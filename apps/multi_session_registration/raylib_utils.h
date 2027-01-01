#pragma once

// Step 3's session-rendering helpers, on top of the shared raylib replacement for <Core/utils.hpp>
// (<Core/raylib_utils.hpp>: camera globals, input loop, line strips, labels, picking rays).

#include <Core/cloud_accumulator.hpp>
#include <Core/lidar_constraints_view.h>
#include <Core/raylib_render.hpp>
#include <Core/raylib_utils.hpp>
#include <Core/session.h>

#include "multi_session_factor_graph.h"
#include "project_control_points.h"
#include "session_store.h"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

//! Draws the active Intersections-menu grid overlays (10m/1m/0.1m, per xz/yz/xy plane).
void drawIntersectionGrids(const SessionStore& sessions);
//! Loop closure picking: sets the target scan if pick_target, else the source scan (and time_stamp_offset), from
//! the trajectory point closest to the mouse ray.
void getClosestTrajectoriesPoint(
    const SessionStore& sessions,
    int x,
    int y,
    const SessionID first_session_id,
    const SessionID second_session_id,
    const int number_visible_sessions,
    int& index_loop_closure_source,
    int& index_loop_closure_target,
    bool pick_target,
    double& time_stamp_offset);
//! A pose of a scan's local trajectory.
struct TrajectoryPick
{
    SessionID session;
    size_t scan;
    size_t pose;
};
//! Ctrl + middle/right click outside loop closure picking (like Step 2): moves the rotation center to the
//! trajectory point of a visible session closest to the mouse ray, or to the z = 0 plane if there is none.
//! Returns that trajectory point.
std::optional<TrajectoryPick> setNewRotationCenterToClosestTrajectoryPoint(const SessionStore& sessions, int x, int y);
//! Per-session GPU buffers (ScanRenderer) of the loaded sessions. syncSessionRenderers() runs once per frame; it
//! re-uploads after invalidateSessionRenderers() or when the loaded sessions change, else only scans whose pose changed.
void syncSessionRenderers(const SessionStore& sessions);
void invalidateSessionRenderers();
//! Changes whenever syncSessionRenderers() re-uploads, so whenever sessions were loaded or removed.
int sessionRenderersGeneration();
//! "<ID>: <session folder>/<file name>"
std::string sessionName(const SessionStore& sessions, SessionID id);
//! Turns the RGB colors of the points on or off and re-uploads. When on, the RGB mode is selected if a loaded session
//! has colors; sessions without colors keep the look of the "Session color" mode.
void setRgbColors(const SessionStore& sessions, bool enabled);
//! Releases the per-session GPU buffers; call before shutdownGL(), while the GL context exists.
void releaseSessionRenderers();
//! Section view: sets the clip planes of every session's ScanRenderer (see ScanRenderer::setClipPlanes()). Call
//! each frame after syncSessionRenderers(), which can recreate the renderers.
void setSessionClipPlanes(const Eigen::Vector4d* planes, int count);
//! Draws the points of all visible sessions progressively (see CloudAccumulator). Sessions in `preview_poses` are drawn
//! at these poses, one per scan (gizmo drag). Call once per frame, after setSessionClipPlanes().
void renderSessionClouds(const std::map<SessionID, std::vector<Eigen::Affine3d>>& preview_poses, int decimate);
//! LiDAR constraints saved by step 1, for all loaded sessions; updated by syncSessionRenderers().
LidarConstraintsView& lidarConstraintsView();
//! Ellipsoids of lidarConstraintsView() for a session, at preview_poses (one per scan) when given. An intersection hides
//! them, as it does the trajectories.
void renderSessionConstraintEllipsoids(const Session& session, const std::vector<Eigen::Affine3d>* preview_poses);
//! Trajectories of a session; session.visible is checked by the caller.
void renderSessionTrajectories(SessionID session_id, int reduce_trajectory);
//! A scan drawn at a pose of its own instead of its m_pose.
struct PosedScan
{
    SessionID session;
    int index;
    Eigen::Affine3d pose;
    std::optional<std::array<float, 3>> color; //!< drawn in this color instead of the scan's render_color
};
//! Loop closure view: draws only these scans, progressively like renderSessionClouds() but at full density, in their
//! render_color or PosedScan::color. Trajectories are drawn at the scans' m_pose.
void renderScansAtPoses(const std::vector<PosedScan>& scans, int reduce_trajectory);
//! Trajectory of one scan at its m_pose, as lines.
void renderScanTrajectory(SessionID session_id, int index, int reduce_trajectory, const float color[3]);
//! Replace GroundControlPoints::render() / ControlPoints::render(pcs, false), the former legacy GL methods.
void renderGroundControlPoints(const GroundControlPoints& ground_control_points, const PointClouds& point_clouds_container);
void renderControlPoints(const ControlPoints& control_points, const PointClouds& point_clouds_container);
//! The project's GCPs (cross, lidar height, name) and CPs (cross, name), each with a line to every linked node or
//! point of a loaded session.
void renderProjectControlPoints(const ProjectControlPoints& points, const SessionStore& sessions);

//! View > Points color: ScanRenderer's shader color modes (default: session color shaded by intensity).
void pointsColorMenu();
//! Draws renderSessionClouds() and renderScansAtPoses(); holds the "Additive rendering" settings.
CloudAccumulator& cloudAccumulator();
//! After loading: red, blue, orange, ... for the first 8 loaded sessions, then a random vivid hue (seeded by position).
void assignDistinctSessionColors(SessionStore& sessions);
//! ImGui text of the session's ID in the session's color (Settings window); default text color if it is not loaded.
void textSessionId(const SessionStore& sessions, SessionID id);
//! The edge's labels on one line, each as a rounded chip in the label's color.
void edgeLabelChips(const Edge& edge);
