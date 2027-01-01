#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <sstream>
#include <string_view>
#include <unordered_set>

#include <imgui.h>
#include <imgui_internal.h>
#include <rlImGui.h>

#include <ImGuizmo.h>
#include <implot.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#include <Eigen/Eigen>

#include <Core/control_point_importer.h>
#include <Core/export_laz.h>
#include <Core/gnss.h>
#include <Core/icp.h>
#include <Core/instrument_offset.h>
#include <Core/ndt.h>
#include <Core/observation_picking.h>
#include <Core/pair_wise_iterative_closest_point.h>
#include <Core/pfd_wrapper.hpp>
#include <Core/processing_activity.h>
#include <Core/registration_plane_feature.h>
#include <Core/session.h>

#ifdef _WIN32
// windows.h (pulled in by portable-file-dialogs.h) declares CloseWindow/ShowCursor like raylib.h does.
#define CloseWindow CloseWindow_win32
#define ShowCursor ShowCursor_win32
#endif
#include <portable-file-dialogs.h>
#ifdef _WIN32
#undef CloseWindow
#undef ShowCursor
#endif

#include <HDMapping/Assert.h>
#include <HDMapping/BuildInfo.h>
#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>
#include <HDMapping/SessionPaths.h>

#include <RaylibWidgets/AdditiveRendering.h>
#include <RaylibWidgets/MeasureTool.h>
#include <RaylibWidgets/OrthoGizmo.h>
#include <RaylibWidgets/PlatformKeys.h>
#include <RaylibWidgets/SectionTool.h>

#ifdef _WIN32
#include "resource.h"

#endif

#include "control_points_window.h"
#include "edge_explorer_window.h"
#include "gizmo_pivot.h"
#include "ground_truth_spacing_detector.h"
#include "lidar_constraints_window.h"
#include "multi_session_factor_graph.h"
#include "project_control_points.h"
#include "project_file.h"
#include "qgis_export.h"
#include "raylib_utils.h"
#include "session_store.h"
#include "trajectory_revisit_detector.h"
#include "undo_stack.h"

std::string winTitle = std::string("Step 3 (Multi session registration) ") + HDMAPPING_CONFIGURE_PROJECT_VERSION;

std::vector<std::string> infoLines = {
    "This program is third/final step in MANDEYE process",
    "",
    "First step: create project by adding sessions (result of 'multi_view_tls_registration_step_2' program)",
    "Last step: save project",
    "To produce map use 'multi_view_tls_registration_step_2' export functionality"
};

// App specific shortcuts (Type and Shortcut are just for easy reference)
static const std::vector<ShortcutEntry> appShortcuts = { { "Normal keys", "A", "" },
                                                         { "", SHORTCUT_CTRL "+A", "Add session(s)" },
                                                         { "", "B", "" },
                                                         { "", SHORTCUT_CTRL "+B", "" },
                                                         { "", "C", "" },
                                                         { "", SHORTCUT_CTRL "+C", "" },
                                                         { "", "D", "Dismiss the shown loop closure candidate" },
                                                         { "", SHORTCUT_CTRL "+D", "Remove session(s)" },
                                                         { "", "E", "" },
                                                         { "", SHORTCUT_CTRL "+M", "Measure distance" },
                                                         { "", "F", "" },
                                                         { "", SHORTCUT_CTRL "+F", "" },
                                                         { "", "G", "" },
                                                         { "", SHORTCUT_CTRL "+G", "Move center of rotation to gizmo" },
                                                         { "", "H", "" },
                                                         { "", SHORTCUT_CTRL "+H", "" },
                                                         { "", "I", "" },
                                                         { "", SHORTCUT_CTRL "+I", "" },
                                                         { "", "J", "" },
                                                         { "", SHORTCUT_CTRL "+K", "" },
                                                         { "", "K", "" },
                                                         { "", SHORTCUT_CTRL "+K", "" },
                                                         { "", "L", "" },
                                                         { "", SHORTCUT_CTRL "+Shift+L", "Load sessions" },
                                                         { "", "M", "" },
                                                         { "", SHORTCUT_CTRL "+L", "Manual loop closure" },
                                                         { "", "N", "Next loop closure candidate" },
                                                         { "", SHORTCUT_CTRL "+N", "" },
                                                         { "", "O", "" },
                                                         { "", SHORTCUT_CTRL "+O", "Open project" },
                                                         { "", "P", "Previous loop closure candidate" },
                                                         { "", SHORTCUT_CTRL "+P", "" },
                                                         { "", "Q", "" },
                                                         { "", SHORTCUT_CTRL "+Q", "" },
                                                         { "", "R", "" },
                                                         { "", SHORTCUT_CTRL "+R", "Random colors (loop closure: target cloud)" },
                                                         { "", "Shift+R", "" },
                                                         { "", "S", "" },
                                                         { "", SHORTCUT_CTRL "+S", "Save project" },
                                                         { "", SHORTCUT_CTRL "+Shift+S", "Save project as" },
                                                         { "", "T", "" },
                                                         { "", SHORTCUT_CTRL "+T", "" },
                                                         { "", "U", "" },
                                                         { "", SHORTCUT_CTRL "+U", "" },
                                                         { "", "V", "" },
                                                         { "", SHORTCUT_CTRL "+V", "" },
                                                         { "", "W", "" },
                                                         { "", SHORTCUT_CTRL "+W", "" },
                                                         { "", "X", "" },
                                                         { "", SHORTCUT_CTRL "+X", "" },
                                                         { "", "Y", "" },
                                                         { "", SHORTCUT_CTRL "+Y", "Redo" },
                                                         { "", "Z", "" },
                                                         { "", SHORTCUT_CTRL "+Z", "Undo" },
                                                         { "", SHORTCUT_CTRL "+Shift+Z", "Redo" },
                                                         { "", "Shift+Z", "" },
                                                         { "", "1-9", "" },
                                                         { "", raylib_widgets::kSettingsShortcut, "Toggle Settings" },
                                                         { "Special keys", "Up arrow", "Rotate gizmo +1 deg (Alt: 0.1) about X" },
                                                         { "", "Shift + up arrow", "" },
                                                         { "", SHORTCUT_CTRL " + up arrow", "" },
                                                         { "", "Down arrow", "Rotate gizmo -1 deg (Alt: 0.1) about X" },
                                                         { "", "Shift + down arrow", "" },
                                                         { "", SHORTCUT_CTRL " + down arrow", "" },
                                                         { "", "Left arrow", "Rotate gizmo -1 deg (Alt: 0.1) about Y" },
                                                         { "", "Shift + left arrow", "" },
                                                         { "", SHORTCUT_CTRL " + left arrow", "" },
                                                         { "", "Right arrow", "Rotate gizmo +1 deg (Alt: 0.1) about Y" },
                                                         { "", "Shift + right arrow", "" },
                                                         { "", SHORTCUT_CTRL " + right arrow", "" },
                                                         { "", "Pg down", "Rotate gizmo -1 deg (Alt: 0.1) about Z" },
                                                         { "", "Pg up", "Rotate gizmo +1 deg (Alt: 0.1) about Z" },
                                                         { "", "- key", "" },
                                                         { "", "+ key", "" },
                                                         { "Mouse related", "Left click + drag", "" },
                                                         { "", "Right click + drag", "n" },
                                                         { "", "Scroll", "" },
                                                         { "", "Shift + scroll", "" },
                                                         { "", "Shift + drag", "" },
                                                         { "", SHORTCUT_CTRL " + left click", "" },
                                                         { "", SHORTCUT_CTRL " + right click", "rotation center / loop closure target" },
                                                         { "", SHORTCUT_CTRL " + middle click", "rotation center / loop closure target" },
                                                         { "", "Shift + middle/right click", "loop closure source" } };

float m_gizmo[] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

bool is_decimate = true;
double bucket_x = 0.1;
double bucket_y = 0.1;
double bucket_z = 0.1;
bool calculate_offset = false;
//! Experimental: show the points' RGB colors and write them to las/laz files
bool rgb_colors = false;
ObservationPicking observation_picking;
int index_loop_closure_source = -1;
int index_loop_closure_target = -1;
//! The two visible sessions a new loop closure edge goes from and to (the same session when only one is visible).
SessionID first_session_id = InvalidSessionID;
SessionID second_session_id = InvalidSessionID;
double search_radius = 0.3;
bool loaded_sessions = false;
bool optimized = false;
bool gizmo_all_sessions = false;
//! The mouse was over an interactive gizmo (session, edge or section) when the last frame was drawn. mouse() runs
//! before display(), and ImGuizmo::IsOver() would answer for the last gizmo drawn, even a disabled one, or with stale
//! state when none was drawn.
bool gizmo_hovered = false;
//!< Stashed Gizmo update when ImGuizmo::IsUsing(), per session.
std::map<SessionID, std::vector<Eigen::Affine3d>> session_drag_preview_poses;
bool is_ndt_gui = false;
bool is_instrument_offset_gui = false;
bool is_loop_closure_candidates_gui = false;
bool is_loop_closure_gui = false;
bool prev_is_loop_closure_gui = false;
//! Loop closure view: color of the second (target) cloud, picked with Ctrl+R; forgotten when the view is closed.
//! Without it the target cloud has its session's color, or a contrasting one if both clouds are of one session.
std::optional<std::array<float, 3>> loop_closure_target_color;
bool remove_gui = false;
NDT ndt;

bool update_rotation_center = false;

bool is_settings_gui = true;

int number_visible_sessions = 0;
std::set<SessionID> visible_sessions;
SessionID gt_session_id = InvalidSessionID;
SessionID old_gt_session_id = InvalidSessionID;
SessionID gizmo_session_id = InvalidSessionID;
SessionID old_gizmo_session_id = InvalidSessionID;
//! Sessions that follow the gizmo session when it is dragged (ground truth never does).
std::unordered_set<SessionID> gizmo_attached_sessions;

double time_stamp_offset = 0.0;

// Project file opened or last saved; empty until then (Save project falls back to Save project as).
std::string project_file_name;

std::vector<Edge> edges;
//! Proposed edges of the last "Find candidates" (loop_closure_gui()); not saved.
std::vector<LoopClosureCandidate> loop_closure_candidates;
TrajectoryRevisitDetector::Params loop_closure_candidate_params;
GroundTruthSpacingDetector::Params loop_closure_to_ground_truth_params;
//! Which detector the candidates window runs: trajectory revisits or (true) ties to the ground truth session.
bool loop_closure_candidates_to_ground_truth = false;
int index_shown_candidate = -1;
int index_active_edge = -1;
//!< Last index_active_edge the edge list was scrolled to (loop_closure_gui()).
int edge_list_scrolled_to = -1;
bool manipulate_active_edge = false;
bool edge_gizmo = false;

//! The project's sessions, added (file name only) or loaded.
SessionStore sessions;

int viewer_reduce_rendered_trajectory = 1;
namespace fs = std::filesystem;

int num_edge_extended_before = 0;
int num_edge_extended_after = 0;

// Cross-section slicing, ported from step 2's per-session "Intersections" menu. Step 3 has no
// single active session, so -- same pattern as View > Points size above -- these are pushed to
// every session's point_clouds_container when changed, instead of being one session's fields.
bool gui_xz_intersection = false;
bool gui_yz_intersection = false;
bool gui_xy_intersection = false;
double gui_intersection_width = 0.1;
bool gui_xz_grid_10x10 = false;
bool gui_xz_grid_1x1 = false;
bool gui_xz_grid_01x01 = false;
bool gui_yz_grid_10x10 = false;
bool gui_yz_grid_1x1 = false;
bool gui_yz_grid_01x01 = false;
bool gui_xy_grid_10x10 = false;
bool gui_xy_grid_1x1 = false;
bool gui_xy_grid_01x01 = false;

raylib_widgets::MeasureTool measure_tool;
raylib_widgets::SectionTool section_tool;
GizmoPivot gizmo_pivot;
UndoStack undo_stack;
ProjectControlPoints project_control_points;
ControlPointsWindow control_points_window;
EdgeExplorerWindow edge_explorer_window;
LidarConstraintsWindow lidar_constraints_window;

TaitBryanPose motion_model_weights = { 0.01, 0.01, 0.01, 0.1, 0.1, 0.1 };
///////////////////////////////////////////////////////////////////////////////////

//! The front-most point within `radius` of the ray through (x, y), among the visible sessions `pickable` accepts: a
//! point cloud point, or if `trajectory` the point of the trajectory line (consecutive nodes joined, also across scans)
//! closest to the ray. Skips points that an active intersection or the section view hides (same tests as
//! ScanRenderer's shader); an intersection hides the trajectories altogether (ScanRenderer::drawTrajectories()), the
//! section view doesn't, so trajectories stay pickable in full. `world` is where the point is drawn.
bool pickSessionPoint(
    int x,
    int y,
    double radius,
    bool trajectory,
    const std::function<bool(SessionID session)>& pickable,
    ScanPoint& hit,
    Eigen::Vector3d& world)
{
    const LaserBeam beam = GetLaserBeam(x, y);
    const Eigen::Vector3d ray_dir = beam.direction.normalized();
    raylib_widgets::RayPointPicker picker(beam.position, ray_dir, radius, is_ortho);

    Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
    const int clip_count = trajectory ? 0 : section_tool.clipPlanes(clip_planes);

    for (const SessionID s : sessions.loadedIds())
    {
        if (!sessions.at(s).visible || !pickable(s))
            continue;

        const PointClouds& pcc = sessions.at(s).point_clouds_container;
        const bool any_intersection = pcc.xz_intersection || pcc.yz_intersection || pcc.xy_intersection;
        if (trajectory && any_intersection)
            continue;

        // True if world point `p` is shown and became the front-most candidate.
        const auto test = [&](const Eigen::Vector3d& p)
        {
            if (any_intersection &&
                !((pcc.xz_intersection && std::abs(p.y()) < pcc.intersection_width) ||
                  (pcc.yz_intersection && std::abs(p.x()) < pcc.intersection_width) ||
                  (pcc.xy_intersection && std::abs(p.z()) < pcc.intersection_width)))
            {
                return false;
            }
            if (clip_count > 0 && !raylib_widgets::SectionTool::keeps(clip_planes, clip_count, p))
            {
                return false;
            }
            return picker.test(p);
        };

        bool has_prev_node = false; // the trajectory line breaks at a hidden scan
        Eigen::Vector3d prev_node = Eigen::Vector3d::Zero();
        for (size_t j = 0; j < pcc.point_clouds.size(); j++)
        {
            const PointCloud& pc = pcc.point_clouds[j];
            if (!pc.visible)
            {
                has_prev_node = false;
                continue;
            }

            const Eigen::Affine3d& pose = pcc.show_with_initial_pose ? pc.m_initial_pose : pc.m_pose;
            if (!trajectory)
            {
                for (const auto& p_local : pc.points_local)
                {
                    if (test(pose * p_local))
                    {
                        hit = { s, static_cast<int>(j), p_local };
                    }
                }
                continue;
            }

            for (const auto& node : pc.local_trajectory)
            {
                const Eigen::Vector3d node_world = pose * node.m_pose.translation();
                // Closest point to the ray on segment prev_node -> node_world (a lone first node: the node itself).
                Eigen::Vector3d q = node_world;
                if (has_prev_node)
                {
                    const Eigen::Vector3d u = node_world - prev_node;
                    const Eigen::Vector3d w = prev_node - beam.position;
                    const double du = ray_dir.dot(u);
                    const double denom = u.squaredNorm() - du * du; // 0 when the segment is parallel to the ray
                    const double t = denom > 1e-12 ? std::clamp((du * ray_dir.dot(w) - u.dot(w)) / denom, 0.0, 1.0) : 0.0;
                    q = prev_node + t * u;
                }

                if (test(q))
                {
                    hit = { s, static_cast<int>(j), pose.inverse() * q };
                }
                prev_node = node_world;
                has_prev_node = true;
            }
        }
    }

    if (!picker.found())
    {
        return false;
    }

    world = picker.point();
    return true;
}

//! Measure tool picking: a point of any visible session.
bool pickMeasurePoint(int x, int y, Eigen::Vector3d& out)
{
    const auto any_session = [](SessionID)
    {
        return true;
    };
    ScanPoint hit;
    if (!pickSessionPoint(x, y, measure_tool.pick_radius_m, false, any_session, hit, out))
    {
        spdlog::info("Measure: no visible point under cursor");
        return false;
    }
    spdlog::info("Measure point: {}, {}, {}", out.x(), out.y(), out.z());
    return true;
}

//! Gizmo pivot picking: a point cloud point or trajectory line point of the gizmo session, or of any visible session with
//! "Gizmo all sessions".
bool pickGizmoPivot(int x, int y, bool trajectory, ScanPoint& hit)
{
    const auto pickable = [](SessionID session)
    {
        return gizmo_all_sessions || session == gizmo_session_id;
    };

    Eigen::Vector3d world;
    if (!pickSessionPoint(x, y, gizmo_pivot.pick_radius_m, trajectory, pickable, hit, world))
    {
        spdlog::info("Gizmo point: nothing within the pick radius under the cursor");
        return false;
    }
    spdlog::info("Gizmo point: {}, {}, {}", world.x(), world.y(), world.z());
    return true;
}

//! Ground control points picking: a trajectory line point (GCPs) or a point cloud point (CPs) of any visible session.
bool pickControlPoint(int x, int y, bool trajectory, ScanPoint& hit)
{
    const auto any_session = [](SessionID)
    {
        return true;
    };
    Eigen::Vector3d world;
    if (!pickSessionPoint(x, y, control_points_window.pick_radius_m, trajectory, any_session, hit, world))
        return false;
    spdlog::info("Ground control points: picked {}, {}, {}", world.x(), world.y(), world.z());
    return true;
}

//! True while a left click in the 3D view picks a point (measure tool, gizmo pivot or ground control points); the
//! session and section gizmos are drawn disabled meanwhile, so a click never both picks and drags.
bool pointPickingActive()
{
    return measure_tool.isPicking() || gizmo_pivot.isPicking() || control_points_window.isPicking();
}

//! Rotates `gizmo` about its origin by 1 degree (0.1 with Alt) per key press or repeat around a world axis: up/down
//! arrow X, right/left arrow Y, page up/down Z. Orthographic view has only the axis it looks along (Z from the top, X or Y
//! from the side), like the mouse gizmo. True while a rotation is in progress, i.e. until the key is released.
bool rotateGizmoWithKeys(Eigen::Map<Eigen::Matrix4f>& gizmo)
{
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantCaptureKeyboard || pointPickingActive())
        return false;

    struct RotationKey
    {
        ImGuiKey key;
        Eigen::Vector3d axis;
    };
    static const RotationKey keys[] = {
        { ImGuiKey_UpArrow, Eigen::Vector3d::UnitX() },    { ImGuiKey_DownArrow, -Eigen::Vector3d::UnitX() },
        { ImGuiKey_RightArrow, Eigen::Vector3d::UnitY() }, { ImGuiKey_LeftArrow, -Eigen::Vector3d::UnitY() },
        { ImGuiKey_PageUp, Eigen::Vector3d::UnitZ() },     { ImGuiKey_PageDown, -Eigen::Vector3d::UnitZ() },
    };

    // Shift/Ctrl + arrows move the camera; a mouse drag owns the gizmo until it ends.
    const bool can_rotate = !io.KeyCtrl && !io.KeyShift && !ImGuizmo::IsUsing();
    const double step_deg = io.KeyAlt ? 0.1 : 1.0;
    const int ortho_view_axis = camera.orthoViewAxis();
    bool key_down = false;
    bool rotated = false;
    for (const auto& [key, axis] : keys)
    {
        if (is_ortho && axis[ortho_view_axis] == 0.0)
            continue;
        key_down |= ImGui::IsKeyDown(key);
        if (can_rotate && ImGui::IsKeyPressed(key, true))
        {
            const Eigen::Matrix3d rotation = Eigen::AngleAxisd(step_deg * DEG_TO_RAD, axis).toRotationMatrix();
            gizmo.topLeftCorner<3, 3>() = (rotation * gizmo.topLeftCorner<3, 3>().cast<double>()).cast<float>();
            rotated = true;
        }
    }
    return rotated || (key_down && !session_drag_preview_poses.empty());
}

//! Gives every session's point clouds the current point_size (View > Points size, keys 1-9).
void applyPointSizeToSessions()
{
    for (const SessionID id : sessions.loadedIds())
        for (auto& point_cloud : sessions.at(id).point_clouds_container.point_clouds)
            point_cloud.point_size = point_size;
}

void pushUndo(const char* label);

void ndt_gui()
{
    static bool compute_mean_and_cov_for_bucket = false;
    if (ImGui::Begin("Normal Distributions Transform", &is_ndt_gui, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::InputFloat3("Bucket size [m] (x, y,z)", ndt.bucket_size);
        if (ndt.bucket_size[0] < 0.01)
            ndt.bucket_size[0] = 0.01f;
        if (ndt.bucket_size[1] < 0.01)
            ndt.bucket_size[1] = 0.01f;
        if (ndt.bucket_size[2] < 0.01)
            ndt.bucket_size[2] = 0.01f;

        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::InputInt("Number of threads", &ndt.number_of_threads);
        if (ndt.number_of_threads < 1)
            ndt.number_of_threads = 1;
        ImGui::SameLine();
        ImGui::InputInt("Number of iterations", &ndt.number_of_iterations);
        if (ndt.number_of_iterations < 1)
            ndt.number_of_iterations = 1;
        ImGui::PopItemWidth();

        if (ImGui::Button("NDT optimization"))
        {
            pushUndo("NDT optimization");
            for (const SessionID id : sessions.loadedIds())
            {
                sessions.at(id).is_gizmo = false;
            }

            double rms_initial = 0.0;
            double rms_final = 0.0;
            double mui = 0.0;

            sessions.withLoadedVector(
                [](std::vector<Session>& loaded)
                {
                    ndt.optimize(loaded, false, compute_mean_and_cov_for_bucket);
                });
        }
        ImGui::End();
    }

#if 0
    ImGui::Checkbox("ndt fix_first_node (add I to first pose in Hessian)", &ndt.is_fix_first_node);

    ImGui::Checkbox("ndt Gauss-Newton", &ndt.is_gauss_newton);
    if (ndt.is_gauss_newton)
    {
        ndt.is_levenberg_marguardt = false;
    }

    ImGui::SameLine();
    ImGui::Checkbox("ndt Levenberg-Marguardt", &ndt.is_levenberg_marguardt);
    if (ndt.is_levenberg_marguardt)
    {
        ndt.is_gauss_newton = false;
    }

    ImGui::Checkbox("ndt poses expressed as camera<-world (cw)", &ndt.is_cw);
    if (ndt.is_cw)
    {
        ndt.is_wc = false;
    }
    ImGui::SameLine();
    ImGui::Checkbox("ndt poses expressed as camera->world (wc)", &ndt.is_wc);
    if (ndt.is_wc)
    {
        ndt.is_cw = false;
    }

    ImGui::Checkbox("ndt Tait-Bryan angles (om fi ka: RxRyRz)", &ndt.is_tait_bryan_angles);
    if (ndt.is_tait_bryan_angles)
    {
        ndt.is_quaternion = false;
        ndt.is_rodrigues = false;
    }

    ImGui::SameLine();
    ImGui::Checkbox("ndt Quaternion (q0 q1 q2 q3)", &ndt.is_quaternion);
    if (ndt.is_quaternion)
    {
        ndt.is_tait_bryan_angles = false;
        ndt.is_rodrigues = false;
    }

    ImGui::SameLine();
    ImGui::Checkbox("ndt Rodrigues (sx sy sz)", &ndt.is_rodrigues);
    if (ndt.is_rodrigues)
    {
        ndt.is_tait_bryan_angles = false;
        ndt.is_quaternion = false;
    }

    if (ImGui::Button("compute mean mahalanobis distance"))
    {
        double rms_initial = 0.0;
        double rms_final = 0.0;
        double mui = 0.0;
        ndt.optimize(session.point_clouds_container.point_clouds, true, compute_mean_and_cov_for_bucket);
    }

    ImGui::Text("--------------------------------------------------------------------------------------------------------");

    if (ImGui::Button("ndt_optimization(Lie-algebra left Jacobian)"))
    {
        // icp.optimize_source_to_target_lie_algebra_left_jacobian(point_clouds_container);
        ndt.optimize_lie_algebra_left_jacobian(session.point_clouds_container.point_clouds, compute_mean_and_cov_for_bucket);
    }
    if (ImGui::Button("ndt_optimization(Lie-algebra right Jacobian)"))
    {
        // icp.optimize_source_to_target_lie_algebra_right_jacobian(point_clouds_container);
        ndt.optimize_lie_algebra_right_jacobian(session.point_clouds_container.point_clouds, compute_mean_and_cov_for_bucket);
    }

    ImGui::Text("--------------------------------------------------------------------------------------------------------");

    ImGui::Checkbox("generalized", &ndt.is_generalized);

    if (ndt.is_generalized)
    {
        ImGui::InputDouble("sigma_r", &ndt.sigma_r, 0.01, 0.01);
        ImGui::InputDouble("sigma_polar_angle_rad", &ndt.sigma_polar_angle, 0.0001, 0.0001);
        ImGui::InputDouble("sigma_azimuthal_angle_rad", &ndt.sigma_azimuthal_angle, 0.0001, 0.0001);
        ImGui::InputInt("num_extended_points", &ndt.num_extended_points, 1, 1);

        ImGui::Checkbox("compute_mean_and_cov_for_bucket", &compute_mean_and_cov_for_bucket);
    }

    if (ImGui::Button("Set Zoller+Fröhlich TLS Imager 5006i errors"))
    {
        ndt.sigma_r = 0.0068;
        ndt.sigma_polar_angle = 0.007 * DEG_TO_RAD;
        ndt.sigma_azimuthal_angle = 0.007 * DEG_TO_RAD;
    }

    if (ImGui::Button("Set Zoller+Fröhlich TLS Imager 5010C errors"))
    {
        ndt.sigma_r = 0.01;
        ndt.sigma_polar_angle = 0.007 * DEG_TO_RAD;
        ndt.sigma_azimuthal_angle = 0.007 * DEG_TO_RAD;
    }

    if (ImGui::Button("Set Zoller+Fröhlich TLS Imager 5016 errors"))
    {
        ndt.sigma_r = 0.00025;
        ndt.sigma_polar_angle = 0.004 * DEG_TO_RAD;
        ndt.sigma_azimuthal_angle = 0.004 * DEG_TO_RAD;
    }
    if (ImGui::Button("Set Faro Focus3D errors"))
    {
        ndt.sigma_r = 0.001;
        ndt.sigma_polar_angle = 19.0 * (1.0 / 3600.0) * DEG_TO_RAD;
        ndt.sigma_azimuthal_angle = 19.0 * (1.0 / 3600.0) * DEG_TO_RAD;
    }
    if (ImGui::Button("Set Leica ScanStation C5 C10 errors"))
    {
        ndt.sigma_r = 0.006;
        ndt.sigma_polar_angle = 0.00006;
        ndt.sigma_azimuthal_angle = 0.00006;
    }
    if (ImGui::Button("Set Riegl VZ400 errors"))
    {
        ndt.sigma_r = 0.005;
        ndt.sigma_polar_angle = 0.0005 * DEG_TO_RAD + 0.0003;     // Laser Beam Dicvergence
        ndt.sigma_azimuthal_angle = 0.0005 * DEG_TO_RAD + 0.0003; // Laser Beam Dicvergence
    }
    if (ImGui::Button("Set Leica HDS6100 errors"))
    {
        ndt.sigma_r = 0.009;
        ndt.sigma_polar_angle = 0.000125;
        ndt.sigma_azimuthal_angle = 0.000125;
    }
    if (ImGui::Button("Set Leica P40 errors"))
    {
        ndt.sigma_r = 0.0012;
        ndt.sigma_polar_angle = 8.0 / 3600;
        ndt.sigma_azimuthal_angle = 8.0 / 3600;
    }
#endif
}

//! Tools > Instrument offset: the fixed pose of one instrument (e.g. a camera session) relative to another (e.g. the
//! lidar session) on the same rig, fitted from their paths (instrument_offset::estimate).
void instrument_offset_gui()
{
    static SessionID reference_id = InvalidSessionID;
    static SessionID instrument_id = InvalidSessionID;
    static double time_shift_s = 0.0;
    static instrument_offset::Options options;
    static instrument_offset::Result result;
    static std::string reference_name, instrument_name, status;
    static int camera_session = 1; // 0: the reference is the camera, 1: the instrument is
    static int camera_axes = 0; // instrument_offset::CameraAxes: 0 FLU, 1 optical
    static std::string camera_text; // the cam_<lens>.json "extrinsics" block shown for copying

    if (!ImGui::Begin("Instrument offset", &is_instrument_offset_gui, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::End();
        return;
    }

    const std::vector<SessionID> loaded = sessions.loadedIds();
    const int n = static_cast<int>(loaded.size());
    // By default the first two sessions; a removed session falls back to them.
    if (!sessions.isLoaded(reference_id))
        reference_id = n > 0 ? loaded[0] : InvalidSessionID;
    if (!sessions.isLoaded(instrument_id))
        instrument_id = n > 1 ? loaded[1] : reference_id;
    const auto session_label = [](SessionID id)
    {
        const fs::path p(sessions.at(id).session_file_name);
        return std::to_string(id) + ": " + (p.parent_path().filename() / p.filename()).string();
    };
    const auto session_combo = [&](const char* label, SessionID& selected)
    {
        if (ImGui::BeginCombo(label, n > 0 ? session_label(selected).c_str() : ""))
        {
            for (const SessionID id : loaded)
                if (ImGui::Selectable(session_label(id).c_str(), id == selected))
                    selected = id;
            ImGui::EndCombo();
        }
    };

    ImGui::Text("frame * instrument(t) = reference(t + time shift) * offset");
    session_combo("Reference (e.g. lidar)", reference_id);
    session_combo("Instrument (e.g. camera)", instrument_id);
    ImGui::InputDouble("Instrument time shift [s]", &time_shift_s, 0.001, 0.01, "%.4f");
    ImGui::Checkbox("Estimate time shift", &options.estimate_time_shift);
    ImGui::Checkbox("Estimate frame (sessions not registered)", &options.estimate_frame);
    ImGui::Checkbox("Estimate scale of the instrument path", &options.estimate_scale);

    ImGui::BeginDisabled(n < 2 || reference_id == instrument_id);
    if (ImGui::Button("Compute"))
    {
        result = instrument_offset::estimate(
            instrument_offset::session_trajectory(sessions.at(reference_id)),
            instrument_offset::session_trajectory(sessions.at(instrument_id)),
            time_shift_s,
            options);
        reference_name = session_label(reference_id);
        instrument_name = session_label(instrument_id);
        status = result.valid ? "" : "No result: the instrument path does not overlap the reference path in time";
        if (result.valid)
        {
            time_shift_s = result.time_shift_s;
            const Eigen::Quaterniond q(result.offset.linear());
            spdlog::info(
                "instrument offset {} -> {}: t [{:.4f} {:.4f} {:.4f}] m, q xyzw [{:.6f} {:.6f} {:.6f} {:.6f}], time shift {:.4f} s, "
                "scale {:.6f}, rms {:.2f} mm / {:.3f} deg, {} pairs",
                reference_name,
                instrument_name,
                result.offset.translation().x(),
                result.offset.translation().y(),
                result.offset.translation().z(),
                q.x(),
                q.y(),
                q.z(),
                q.w(),
                result.time_shift_s,
                result.scale,
                result.rms_translation_m * 1000.0,
                result.rms_rotation_deg,
                result.pairs);
        }
    }
    ImGui::EndDisabled();

    if (!status.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", status.c_str());

    if (result.valid)
    {
        const Eigen::Vector3d t = result.offset.translation();
        const Eigen::Quaterniond q(result.offset.linear());
        const TaitBryanPose tb = pose_tait_bryan_from_affine_matrix(result.offset);
        const TaitBryanPose fr = pose_tait_bryan_from_affine_matrix(result.frame);
        const Eigen::Matrix4d m = result.offset.matrix();

        ImGui::Separator();
        ImGui::Text("%s -> %s", reference_name.c_str(), instrument_name.c_str());
        ImGui::Text("translation [m]      %.4f %.4f %.4f", t.x(), t.y(), t.z());
        ImGui::Text("quaternion x y z w   %.6f %.6f %.6f %.6f", q.x(), q.y(), q.z(), q.w());
        ImGui::Text("om fi ka [deg]       %.3f %.3f %.3f", rad2deg(tb.om), rad2deg(tb.fi), rad2deg(tb.ka));
        for (int r = 0; r < 4; r++)
            ImGui::Text("%10.6f %10.6f %10.6f %10.6f", m(r, 0), m(r, 1), m(r, 2), m(r, 3));
        ImGui::Text("time shift [s] %.4f, scale %.6f", result.time_shift_s, result.scale);
        ImGui::Text(
            "frame: t [m] %.4f %.4f %.4f, om fi ka [deg] %.3f %.3f %.3f",
            fr.px,
            fr.py,
            fr.pz,
            rad2deg(fr.om),
            rad2deg(fr.fi),
            rad2deg(fr.ka));
        ImGui::Text("pairs %d, residual rms %.2f mm / %.3f deg", result.pairs, result.rms_translation_m * 1000.0, result.rms_rotation_deg);

        // the offset as a camera calibration: cam_<lens>.json extrinsics (camera_lidar_calibration,
        // camera_lidar_trajectory_viewer), the camera optical frame in the lidar frame
        ImGui::Separator();
        ImGui::Text("Camera calibration (cam_<lens>.json extrinsics, camera optical frame in the lidar frame)");
        ImGui::RadioButton(("Camera = reference " + reference_name).c_str(), &camera_session, 0);
        ImGui::RadioButton(("Camera = instrument " + instrument_name).c_str(), &camera_session, 1);
        ImGui::Combo(
            "Camera session axes",
            &camera_axes,
            "FLU: x = optical axis, y left, z up (charuco_trajectory)\0Optical: x right, y down, z forward\0");
        const instrument_offset::CameraExtrinsics ce = instrument_offset::camera_extrinsics(
            result, camera_session == 0, camera_axes == 0 ? instrument_offset::CameraAxes::Flu : instrument_offset::CameraAxes::Optical);
        const Eigen::Matrix3d cam_r = ce.camera_in_lidar.linear();
        const Eigen::Vector3d cam_c = ce.camera_in_lidar.translation();
        const Eigen::Matrix4d lidar_to_camera = ce.camera_in_lidar.inverse().matrix();
        {
            std::ostringstream o;
            o << std::setprecision(17);
            const auto row = [&o](std::initializer_list<double> values)
            {
                o << "[";
                const char* sep = "";
                for (double v : values)
                {
                    o << sep << v;
                    sep = ", ";
                }
                o << "]";
            };
            const auto& T = lidar_to_camera;
            o << "\"extrinsics\": {\n    \"T_lidar_to_camera_4x4\": [\n";
            for (int r = 0; r < 4; r++)
            {
                o << "        ";
                row({ T(r, 0), T(r, 1), T(r, 2), T(r, 3) });
                o << (r < 3 ? ",\n" : "\n");
            }
            o << "    ],\n    \"camera_position_in_world_xyz\": ";
            row({ cam_c.x(), cam_c.y(), cam_c.z() });
            o << ",\n    \"camera_rotation_matrix_in_world\": [\n";
            for (int r = 0; r < 3; r++)
            {
                o << "        ";
                row({ cam_r(r, 0), cam_r(r, 1), cam_r(r, 2) });
                o << (r < 2 ? ",\n" : "\n");
            }
            o << "    ]\n}";
            camera_text = o.str();
        }
        ImGui::Text(
            "camera position in the lidar frame [m] %.4f %.4f %.4f, optical axis %.3f %.3f %.3f",
            cam_c.x(),
            cam_c.y(),
            cam_c.z(),
            cam_r(0, 2),
            cam_r(1, 2),
            cam_r(2, 2));
        ImGui::Text("trajectory viewer Time offset (s) %.6f", ce.trajectory_viewer_time_offset_s);
        ImGui::InputTextMultiline(
            "##camera_extrinsics",
            camera_text.data(),
            camera_text.size() + 1,
            ImVec2(ImGui::GetFontSize() * 50.0f, ImGui::GetTextLineHeightWithSpacing() * 15.0f),
            ImGuiInputTextFlags_ReadOnly);
        if (ImGui::Button("Copy extrinsics"))
            ImGui::SetClipboardText(camera_text.c_str());
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Paste over the \"extrinsics\" block of a cam_<lens>.json");
        ImGui::Separator();

        nlohmann::json j;
        j["reference_session"] = sessions.isLoaded(reference_id) ? sessions.at(reference_id).session_file_name : "";
        j["instrument_session"] = sessions.isLoaded(instrument_id) ? sessions.at(instrument_id).session_file_name : "";
        j["model"] = "frame * instrument(t) = reference(t + time_shift) * offset, instrument translation scaled by scale";
        j["time_shift_s"] = result.time_shift_s;
        j["scale"] = result.scale;
        j["pairs"] = result.pairs;
        j["translation_m"] = { t.x(), t.y(), t.z() };
        j["quaternion_xyzw"] = { q.x(), q.y(), q.z(), q.w() };
        j["om_fi_ka_deg"] = { rad2deg(tb.om), rad2deg(tb.fi), rad2deg(tb.ka) };
        j["matrix_row_major"] = nlohmann::json::array();
        j["frame_matrix_row_major"] = nlohmann::json::array();
        for (int r = 0; r < 4; r++)
        {
            j["matrix_row_major"].push_back({ m(r, 0), m(r, 1), m(r, 2), m(r, 3) });
            const Eigen::Matrix4d f = result.frame.matrix();
            j["frame_matrix_row_major"].push_back({ f(r, 0), f(r, 1), f(r, 2), f(r, 3) });
        }
        j["residual"] = { { "rms_translation_m", result.rms_translation_m }, { "rms_rotation_deg", result.rms_rotation_deg } };
        nlohmann::json cam;
        cam["camera_session"] = j[camera_session == 0 ? "reference_session" : "instrument_session"];
        cam["camera_session_axes"] = camera_axes == 0 ? "flu" : "optical";
        cam["trajectory_viewer_time_offset_s"] = ce.trajectory_viewer_time_offset_s;
        cam["extrinsics"]["camera_position_in_world_xyz"] = { cam_c.x(), cam_c.y(), cam_c.z() };
        cam["extrinsics"]["camera_rotation_matrix_in_world"] = nlohmann::json::array();
        cam["extrinsics"]["T_lidar_to_camera_4x4"] = nlohmann::json::array();
        for (int r = 0; r < 4; r++)
        {
            if (r < 3)
                cam["extrinsics"]["camera_rotation_matrix_in_world"].push_back({ cam_r(r, 0), cam_r(r, 1), cam_r(r, 2) });
            cam["extrinsics"]["T_lidar_to_camera_4x4"].push_back(
                { lidar_to_camera(r, 0), lidar_to_camera(r, 1), lidar_to_camera(r, 2), lidar_to_camera(r, 3) });
        }
        j["camera"] = cam;

        if (ImGui::Button("Copy as JSON"))
            ImGui::SetClipboardText(j.dump(2).c_str());
        ImGui::SameLine();
        if (ImGui::Button("Save as JSON..."))
        {
            const std::string path = mandeye::fd::SaveFileDialog(
                "Save instrument offset", { "JSON file (*.json)", "*.json" }, ".json", "instrument_offset.json");
            if (!path.empty())
            {
                std::ofstream out(fs::path(path), std::ios::binary);
                out << j.dump(2) << "\n";
                if (out)
                    std::cout << "instrument offset saved to '" << path << "'" << std::endl;
                else
                    std::cerr << "could not write '" << path << "'" << std::endl;
            }
        }
    }
    ImGui::End();
}

// Places the edge gizmo at the active edge's target pose.
void setGizmoFromActiveEdge()
{
    HDMAPPING_ASSERT(index_active_edge < edges.size(), "requested edge outside edges");
    const Edge& e = edges[index_active_edge];

    HDMAPPING_ASSERT(sessions.isLoaded(e.session_id_from), "requested session from is not loaded");
    HDMAPPING_ASSERT(
        e.index_from < sessions.at(e.session_id_from).point_clouds_container.point_clouds.size(), "scan index outside session");
    const Eigen::Affine3d m_to = sessions.at(e.session_id_from).point_clouds_container.point_clouds[e.index_from].m_pose *
        affine_matrix_from_pose_tait_bryan(e.relative_pose_tb);
    Eigen::Map<Eigen::Matrix4f> gizmo(m_gizmo);
    gizmo = m_to.matrix().cast<float>();
}

bool canEdgeBeActivated(const int i)
{
    if (i < 0 || i >= (int)edges.size())
    {
        return false;
    }
    const auto& e = edges[i];
    return e.is_valid && visible_sessions.contains(e.session_id_from) && visible_sessions.contains(e.session_id_to);
}

// Makes edge `i` active. The manipulate-edge view draws the scans picked by first/second_session_id and
// index_loop_closure_source/target, so these follow the edge; a gizmo that is on is moved to the new edge,
// otherwise it would write the previous edge's pose into this one.
void setActiveEdge(const int i)
{
    HDMAPPING_ASSERT(i >= 0 && i < (int)edges.size(), "Edge outside bounds");

    if (i < 0 || i >= (int)edges.size())
        return;

    // HDMAPPING_ASSERT only logs in release: an edge of a removed or hidden session must not get here.
    HDMAPPING_ASSERT(canEdgeBeActivated(i), "Edge cannot be activated");
    if (!canEdgeBeActivated(i))
        return;

    const Edge& e = edges[i];

    HDMAPPING_ASSERT(sessions.isLoaded(e.session_id_from), "First session not loaded");
    HDMAPPING_ASSERT(sessions.isLoaded(e.session_id_to), "Second session not loaded");

    HDMAPPING_ASSERT(visible_sessions.contains(e.session_id_from), "Cannot edit edge in hidden session");
    HDMAPPING_ASSERT(visible_sessions.contains(e.session_id_to), "Cannot edit edge in hidden session");

    index_active_edge = i;
    first_session_id = e.session_id_from;
    second_session_id = e.session_id_to;
    index_loop_closure_source = e.index_from;
    index_loop_closure_target = e.index_to;

    HDMAPPING_ASSERT(
        e.index_from < (int)sessions.at(e.session_id_from).point_clouds_container.point_clouds.size(),
        "Edge index_from outside its session's point clouds");
    HDMAPPING_ASSERT(
        e.index_to < (int)sessions.at(e.session_id_to).point_clouds_container.point_clouds.size(),
        "Edge index_to outside its session's point clouds");

    if (edge_gizmo)
        setGizmoFromActiveEdge();
}

//! The current state for the undo stack: scan poses, edges and gizmo state.
Step3Memento captureState()
{
    Step3Memento memento = captureMemento(sessions, edges);
    memento.gizmo_session = gizmo_session_id;
    memento.gizmo_attached_sessions = gizmo_attached_sessions;
    memento.gizmo_all_sessions = gizmo_all_sessions;
    memento.gizmo_pivot = gizmo_pivot.picked();
    memento.index_active_edge = index_active_edge;
    memento.control_points = project_control_points;
    return memento;
}

//! Records the current state as the one before the action `label`. Call just before the action changes anything.
void pushUndo(const char* label)
{
    undo_stack.push(captureState(), label);
}

//! Puts back a state from the undo stack. Which gizmo is active stays as it is now; the gizmo state of the step
//! (attached sessions, "Gizmo all sessions", pivot) is used only if it was recorded for the same gizmo session.
void restoreState(const Step3Memento& memento)
{
    const size_t edge_count_before = edges.size();
    restoreMemento(memento, sessions, edges);
    project_control_points = memento.control_points;
    session_drag_preview_poses.clear();
    measure_tool.clear();

    if (gizmo_session_id != InvalidSessionID && memento.gizmo_session == gizmo_session_id)
    {
        gizmo_attached_sessions.clear();
        for (const SessionID id : memento.gizmo_attached_sessions)
            if (sessions.isLoaded(id))
                gizmo_attached_sessions.insert(id);
        gizmo_all_sessions = memento.gizmo_all_sessions;
        // validate() drops a pivot that no longer fits.
        gizmo_pivot.setPicked(memento.gizmo_pivot);
    }

    // Adding and deleting edges renumber them, so with another edge list the active edge is the step's one.
    if (edges.size() != edge_count_before)
        index_active_edge = memento.index_active_edge;
    if (index_active_edge >= (int)edges.size())
        index_active_edge = (int)edges.size() - 1;

    if (is_loop_closure_gui && manipulate_active_edge && canEdgeBeActivated(index_active_edge))
    {
        // Also moves the edge gizmo to the restored edge; left where it was, it would write its pose into that edge.
        setActiveEdge(index_active_edge);
    }
    else
    {
        manipulate_active_edge = false;
        edge_gizmo = false;
    }
}

//! True while a gizmo drag or key rotation is in progress; undo and redo wait for it to end.
bool gizmoDragInProgress()
{
    return ImGuizmo::IsUsing() || !session_drag_preview_poses.empty();
}

void undo()
{
    if (gizmoDragInProgress() || !undo_stack.canUndo())
        return;
    if (const auto state = undo_stack.undo(captureState()))
        restoreState(*state);
}

void redo()
{
    if (gizmoDragInProgress() || !undo_stack.canRedo())
        return;
    if (const auto state = undo_stack.redo(captureState()))
        restoreState(*state);
}

//! "Undo" and "Redo" items placed directly on the main menu bar, each with the name of its action in the tooltip.
void undoRedoMenuBarItems()
{
    const bool busy = gizmoDragInProgress();
    if (ImGui::MenuItem("Undo", nullptr, false, !busy && undo_stack.canUndo()))
        undo();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && undo_stack.canUndo())
        ImGui::SetTooltip("Undo: %s (" SHORTCUT_CTRL "+Z)", undo_stack.undoLabel().c_str());
    if (ImGui::MenuItem("Redo", nullptr, false, !busy && undo_stack.canRedo()))
        redo();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && undo_stack.canRedo())
        ImGui::SetTooltip("Redo: %s (" SHORTCUT_CTRL "+Y)", undo_stack.redoLabel().c_str());
}

//! "Undo" and "Redo" buttons on one line, each with the name of its action in the tooltip.
void undoRedoButtons()
{
    const bool busy = gizmoDragInProgress();
    ImGui::BeginDisabled(busy || !undo_stack.canUndo());
    if (ImGui::Button("Undo"))
        undo();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && undo_stack.canUndo())
        ImGui::SetTooltip("Undo: %s (" SHORTCUT_CTRL "+Z)", undo_stack.undoLabel().c_str());
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(busy || !undo_stack.canRedo());
    if (ImGui::Button("Redo"))
        redo();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && undo_stack.canRedo())
        ImGui::SetTooltip("Redo: %s (" SHORTCUT_CTRL "+Y)", undo_stack.redoLabel().c_str());
    ImGui::EndDisabled();
}

// Shared by icp_active_edge() and loop_closure_gui()'s plain "ICP" button: when either
// endpoint session of the active edge is ground truth, fills source_out/target_out with the
// other scan's points and the ground-truth scan's points trimmed to that scan's bounding box
// (so a large ground-truth cloud doesn't drag in unrelated overlapping geometry), and returns
// true. Returns false if neither/both sessions are ground truth -- caller handles that case.
// swapped_out: the ground truth is the edge's "to" scan, so ICP needs the inverse of the edge's relative pose.
bool ground_truth_icp_source_target(std::vector<Eigen::Vector3d>& source_out, std::vector<Eigen::Vector3d>& target_out, bool& swapped_out)
{
    swapped_out = false;
    bool is_with_ground_truth = sessions.at(edges[index_active_edge].session_id_from).is_ground_truth ||
        sessions.at(edges[index_active_edge].session_id_to).is_ground_truth;

    if (!is_with_ground_truth)
        return false;

    SessionID index_session_from = InvalidSessionID;
    SessionID index_session_to = InvalidSessionID;
    int index_from = -1;
    int index_to = -1;

    if (sessions.at(edges[index_active_edge].session_id_from).is_ground_truth)
    {
        index_session_from = edges[index_active_edge].session_id_from;
        index_session_to = edges[index_active_edge].session_id_to;
        index_from = edges[index_active_edge].index_from;
        index_to = edges[index_active_edge].index_to;
    }
    else
    {
        index_session_from = edges[index_active_edge].session_id_to;
        index_session_to = edges[index_active_edge].session_id_from;
        index_from = edges[index_active_edge].index_to;
        index_to = edges[index_active_edge].index_from;
        swapped_out = true;
    }

    double x_min = 1000000000000.0;
    double y_min = 1000000000000.0;
    double z_min = 1000000000000.0;
    double x_max = -1000000000000.0;
    double y_max = -1000000000000.0;
    double z_max = -1000000000000.0;

    auto& points_to = sessions.at(index_session_to).point_clouds_container.point_clouds[index_to];

    for (const auto& p : points_to.points_local)
    {
        auto pg = points_to.m_pose * p;
        if (pg.x() < x_min)
            x_min = pg.x();
        if (pg.y() < y_min)
            y_min = pg.y();
        if (pg.z() < z_min)
            z_min = pg.z();

        if (pg.x() > x_max)
            x_max = pg.x();
        if (pg.y() > y_max)
            y_max = pg.y();
        if (pg.z() > z_max)
            z_max = pg.z();
    }
    auto& points_from = sessions.at(index_session_from).point_clouds_container.point_clouds[index_from];
    std::vector<Eigen::Vector3d> ground_truth;
    for (const auto& p : points_from.points_local)
    {
        auto pg = points_from.m_pose * p;
        if (pg.x() > x_min && pg.x() < x_max)
        {
            if (pg.y() > y_min && pg.y() < y_max)
            {
                if (pg.z() > z_min && pg.z() < z_max)
                    ground_truth.push_back(p);
            }
        }
    }

    // index_session_to/index_to here (not edges[index_active_edge]'s raw fields): those
    // get swapped above when the *target* (not source) side of the edge is the ground
    // truth session, and source must track that swap too, or it silently ends up
    // aligning the ground-truth scan against a filtered copy of itself.
    source_out = sessions.at(index_session_to).point_clouds_container.point_clouds[index_to].points_local;
    target_out = std::move(ground_truth);
    return true;
}

// Shared body of the fixed-search-radius ICP buttons in loop_closure_gui(): registers the
// active edge's two scans, via ground_truth_icp_source_target() when applicable.
void icp_active_edge(float search_radius, int number_of_iterations = 30)
{
    std::cout << "Iterative Closest Point" << std::endl;
    if (sessions.at(edges[index_active_edge].session_id_from).is_ground_truth &&
        sessions.at(edges[index_active_edge].session_id_to).is_ground_truth)
    {
        std::cout << "Two sessions are ground truth!!! ICP is disabled" << std::endl;
        return;
    }
    pushUndo("ICP");

    PairWiseICP icp;
    auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;

    bool swapped = false;
    if (!ground_truth_icp_source_target(source, target, swapped))
    {
        source = sessions.at(edges[index_active_edge].session_id_to)
                     .point_clouds_container.point_clouds[edges[index_active_edge].index_to]
                     .points_local;
        target = sessions.at(edges[index_active_edge].session_id_from)
                     .point_clouds_container.point_clouds[edges[index_active_edge].index_from]
                     .points_local;
    }
    if (swapped)
        m_pose = m_pose.inverse();

    if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
        edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(swapped ? m_pose.inverse() : m_pose);
}

void on_loop_closure_gui_open()
{
    // Session gizmos are not drawn in this mode and would block the edge gizmo, so drop the selection.
    if (gizmo_session_id != InvalidSessionID)
    {
        gizmo_session_id = InvalidSessionID;
        old_gizmo_session_id = InvalidSessionID;
        gizmo_attached_sessions.clear();
        for (const SessionID id : sessions.loadedIds())
            sessions.at(id).is_gizmo = false;
    }
    manipulate_active_edge = false;
}
void on_loop_closure_gui_close()
{
    // reset
    manipulate_active_edge = false;
    index_loop_closure_target = 0;
    index_loop_closure_source = 0;
}

//! After an optimization: warns about GCP and CP links more than 3 sigma off while a ground truth session is loaded. The
//! ground truth session is fixed, so it has to be in the project's ENU frame already; if not, the links can't fit.
void warnControlPointOutliers()
{
    const std::vector<SessionID> loaded = sessions.loadedIds();
    const bool has_ground_truth = std::any_of(
        loaded.begin(),
        loaded.end(),
        [](SessionID id)
        {
            return sessions.at(id).is_ground_truth;
        });
    if (!has_ground_truth)
        return;
    int outliers = 0;
    for (const auto& r : project_control_points.residuals(sessions))
    {
        if (!r.is_outlier)
            continue;
        outliers++;
        const std::string& name = r.is_gcp ? project_control_points.gcps[r.point].name : project_control_points.cps[r.point].name;
        spdlog::warn(
            "{} '{}' link {}: {:.3f} {:.3f} {:.3f} m off, more than 3 sigma",
            r.is_gcp ? "GCP" : "CP",
            name,
            r.link,
            r.delta.x(),
            r.delta.y(),
            r.delta.z());
    }
    if (outliers > 0)
        pfd::message(
            "Ground control points",
            std::to_string(outliers) +
                " GCP/CP link(s) are more than 3 sigma off after the optimization (see the log and the Ground control points window).\n\n"
                "The ground truth session is fixed: check that it is in the project's ENU frame (georeference).",
            pfd::choice::ok,
            pfd::icon::warning);
}

//! An edge between two scans with their current relative pose, as "Add edge" makes it.
Edge edgeBetweenScans(SessionID session_id_from, int index_from, SessionID session_id_to, int index_to, EdgeLabel label)
{
    Edge edge;
    edge.labels.insert(label);
    edge.index_from = index_from;
    edge.index_to = index_to;
    edge.session_id_from = session_id_from;
    edge.session_id_to = session_id_to;

    edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(
        sessions.at(session_id_from).point_clouds_container.point_clouds[index_from].m_pose.inverse() *
        sessions.at(session_id_to).point_clouds_container.point_clouds[index_to].m_pose);

    edge.relative_pose_tb_weights.px = 1000000.0;
    edge.relative_pose_tb_weights.py = 1000000.0;
    edge.relative_pose_tb_weights.pz = 1000000.0;
    edge.relative_pose_tb_weights.om = 1000000.0;
    edge.relative_pose_tb_weights.fi = 1000000.0;
    edge.relative_pose_tb_weights.ka = 1000000.0;
    return edge;
}

//! True if both scans of the candidate exist in loaded sessions.
bool isCandidateValid(const LoopClosureCandidate& c)
{
    return sessions.isLoaded(c.session_id_from) && sessions.isLoaded(c.session_id_to) && c.index_from >= 0 && c.index_to >= 0 &&
        c.index_from < (int)sessions.at(c.session_id_from).point_clouds_container.point_clouds.size() &&
        c.index_to < (int)sessions.at(c.session_id_to).point_clouds_container.point_clouds.size();
}

//! True if an edge already connects the candidate's two scans, in either direction.
bool hasEdgeBetween(const LoopClosureCandidate& c)
{
    return std::any_of(
        edges.begin(),
        edges.end(),
        [&](const Edge& e)
        {
            const bool same = e.session_id_from == c.session_id_from && e.index_from == c.index_from &&
                e.session_id_to == c.session_id_to && e.index_to == c.index_to;
            const bool reversed = e.session_id_from == c.session_id_to && e.index_from == c.index_to &&
                e.session_id_to == c.session_id_from && e.index_to == c.index_from;
            return e.is_valid && (same || reversed);
        });
}

//! Moves the camera to the two scans, which must be in loaded sessions.
void showScanPair(SessionID session_id_from, int index_from, SessionID session_id_to, int index_to)
{
    const auto& scans_from = sessions.at(session_id_from).point_clouds_container.point_clouds;
    const auto& scans_to = sessions.at(session_id_to).point_clouds_container.point_clouds;
    const Eigen::Vector3d from = scans_from.at(index_from).m_pose.translation();
    const Eigen::Vector3d to = scans_to.at(index_to).m_pose.translation();
    const Eigen::Vector3f middle = ((from + to) * 0.5).cast<float>();
    const float view_distance = std::max(20.0f, 3.0f * static_cast<float>((to - from).norm()));
    // Perspective view: same camera move as setNewRotationCenter(), but also zooms in on the pair.
    new_rotation_center = middle;
    new_rotate_x = rotate_x;
    new_rotate_y = rotate_y;
    new_translate_x = -middle.x();
    new_translate_y = -middle.y();
    new_translate_z = -view_distance - middle.z();
    camera_transition_active = true;
    // Orthographic view: it looks at (-orthoShiftX, orthoShiftY, orthoZCenterH), orthoZoom is half its width.
    camera.orthoShiftX = -middle.x();
    camera.orthoShiftY = middle.y();
    camera.orthoZCenterH = middle.z();
    camera.orthoZoom = view_distance * 0.5f;
}

//! Marks candidate `i` as the shown one and moves the camera to its two scans.
void showCandidate(int i)
{
    const auto& c = loop_closure_candidates[i];
    index_shown_candidate = i;
    showScanPair(c.session_id_from, c.index_from, c.session_id_to, c.index_to);
}

//! Applies what the user asked for in the edge explorer window.
void applyEdgeExplorerRequest(const EdgeExplorerWindow::Request& request)
{
    if (request.show_edge >= 0)
    {
        const Edge& e = edges[request.show_edge];
        LoopClosureCandidate scans;
        scans.session_id_from = e.session_id_from;
        scans.index_from = e.index_from;
        scans.session_id_to = e.session_id_to;
        scans.index_to = e.index_to;
        if (isCandidateValid(scans))
            showScanPair(e.session_id_from, e.index_from, e.session_id_to, e.index_to);
    }
    if (request.remove_edges.empty())
        return;

    pushUndo(request.remove_edges.size() == 1 ? "Delete edge" : "Remove edges");
    // The active edge keeps pointing at the same edge; removing it leaves manipulate mode.
    const auto& removed = request.remove_edges;
    if (std::binary_search(removed.begin(), removed.end(), index_active_edge))
    {
        edge_gizmo = false;
        manipulate_active_edge = false;
    }
    index_active_edge -= static_cast<int>(std::lower_bound(removed.begin(), removed.end(), index_active_edge) - removed.begin());
    for (auto it = removed.rbegin(); it != removed.rend(); ++it)
        edges.erase(edges.begin() + *it);
    index_active_edge = edges.empty() ? -1 : std::clamp(index_active_edge, 0, static_cast<int>(edges.size()) - 1);
}

//! Parameters of the ground truth detector and its "Find candidates" button.
void loop_closure_to_ground_truth_params_gui()
{
    auto& params = loop_closure_to_ground_truth_params;
    ImGui::PushItemWidth(ImGuiNumberWidth);
    ImGui::InputDouble("distance along trajectory between edges [m]", &params.spacing_m, 5.0, 10.0, "%.1f");
    ImGui::PopItemWidth();
    params.spacing_m = std::max(params.spacing_m, 0.1);

    const bool has_ground_truth = std::any_of(
        visible_sessions.begin(),
        visible_sessions.end(),
        [](SessionID id)
        {
            return sessions.isLoaded(id) && sessions.at(id).is_ground_truth;
        });
    ImGui::BeginDisabled(!has_ground_truth);
    if (ImGui::Button("Find candidates"))
    {
        const GroundTruthSpacingDetector detector(params);
        loop_closure_candidates = detector.detect(sessions, std::vector<SessionID>(visible_sessions.begin(), visible_sessions.end()));
        std::erase_if(loop_closure_candidates, hasEdgeBetween);
        index_shown_candidate = -1;
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(
            has_ground_truth ? "Every visible session gets an edge to the nearest scan of the ground truth session"
                             : "Needs a visible ground truth session (Settings window)");
}

//! Parameters of the trajectory revisit detector and its "Find candidates" button.
void loop_closure_revisit_params_gui()
{
    auto& params = loop_closure_candidate_params;
    ImGui::Checkbox("within a session", &params.within_session);
    ImGui::SameLine();
    ImGui::Checkbox("between sessions", &params.between_sessions);
    ImGui::PushItemWidth(ImGuiNumberWidth);
    ImGui::InputDouble("XY radius [m]", &params.xy_radius_m, 0.5, 1.0, "%.2f");
    ImGui::InputDouble("Z tolerance [m]", &params.z_tolerance_m, 0.5, 1.0, "%.2f");
    ImGui::InputDouble("min revisit distance within a session [m]", &params.min_path_gap_m, 5.0, 10.0, "%.1f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Least path travelled between the two passes of a place");
    ImGui::PopItemWidth();
    params.xy_radius_m = std::max(params.xy_radius_m, 0.1);
    params.z_tolerance_m = std::max(params.z_tolerance_m, 0.0);
    params.min_path_gap_m = std::max(params.min_path_gap_m, 0.0);

    if (ImGui::Button("Find candidates"))
    {
        const TrajectoryRevisitDetector detector(params);
        loop_closure_candidates = detector.detect(sessions, std::vector<SessionID>(visible_sessions.begin(), visible_sessions.end()));
        std::erase_if(loop_closure_candidates, hasEdgeBetween);
        index_shown_candidate = -1;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Searches the visible sessions; ground truth sessions are skipped");
}

//! Runs a loop closure detector on the visible sessions and lists its candidates for review; an accepted one
//! becomes an edge.
void loop_closure_candidates_gui()
{
    // One window (###) for both detectors, so it keeps its place when the other one is chosen.
    const char* title = loop_closure_candidates_to_ground_truth ? "Automatic loop closure to ground truth###LoopClosureCandidates"
                                                                : "Automatic loop closure by distance###LoopClosureCandidates";
    if (!ImGui::Begin(title, &is_loop_closure_candidates_gui, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::End();
        return;
    }

    if (loop_closure_candidates_to_ground_truth)
        loop_closure_to_ground_truth_params_gui();
    else
        loop_closure_revisit_params_gui();
    std::erase_if(
        loop_closure_candidates,
        [](const LoopClosureCandidate& c)
        {
            return !isCandidateValid(c);
        });

    ImGui::SameLine();
    ImGui::BeginDisabled(loop_closure_candidates.empty());
    if (ImGui::Button("Add all"))
    {
        pushUndo("Add loop closure candidates");
        for (const auto& c : loop_closure_candidates)
            edges.push_back(
                edgeBetweenScans(c.session_id_from, c.index_from, c.session_id_to, c.index_to, EdgeLabel::AutoNaiveLoopClosure));
        loop_closure_candidates.clear();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::Text("candidates: %zu, edges: %zu", loop_closure_candidates.size(), edges.size());

    constexpr int kCandidateListMaxRows = 10;
    const int rows = std::clamp((int)loop_closure_candidates.size(), 1, kCandidateListMaxRows);
    const float height = rows * ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().WindowPadding.y * 2.0f;
    int add_index = -1;
    int dismiss_index = -1;

    // N and P step through the candidates, D dismisses the shown one.
    const ImGuiIO& io = ImGui::GetIO();
    if (!io.WantTextInput && !io.KeyCtrl && !io.KeyShift && !io.KeyAlt && !loop_closure_candidates.empty())
    {
        const int last = (int)loop_closure_candidates.size() - 1;
        if (ImGui::IsKeyPressed(ImGuiKey_N, false))
            showCandidate(std::min(index_shown_candidate + 1, last));
        if (ImGui::IsKeyPressed(ImGuiKey_P, false))
            showCandidate(std::max(index_shown_candidate - 1, 0));
        if (ImGui::IsKeyPressed(ImGuiKey_D, false) && index_shown_candidate >= 0)
            dismiss_index = index_shown_candidate;
    }

    static int scrolled_to = -1; // last shown candidate the list was scrolled to
    ImGui::BeginChild("Candidates", ImVec2(0, height), true);
    for (int i = 0; i < (int)loop_closure_candidates.size(); i++)
    {
        const auto& c = loop_closure_candidates[i];
        ImGui::PushID(i);
        // session:scan -> session:scan
        ImGui::BeginGroup();
        ImGui::Text("%s ", i == index_shown_candidate ? ">" : " ");
        ImGui::SameLine(0.0f, 0.0f);
        textSessionId(sessions, c.session_id_from);
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::Text(":%d -> ", c.index_from);
        ImGui::SameLine(0.0f, 0.0f);
        textSessionId(sessions, c.session_id_to);
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::Text(":%d  %.2f m", c.index_to, c.distance_m);
        ImGui::EndGroup();
        if (c.session_id_from == c.session_id_to && ImGui::IsItemHovered())
            ImGui::SetTooltip("%.0f m of path between the two scans", c.path_gap_m);
        ImGui::SameLine();
        if (ImGui::Button("Show"))
            showCandidate(i);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Moves the camera to this pair (N: next, P: previous)");
        if (i == index_shown_candidate && index_shown_candidate != scrolled_to)
        {
            ImGui::SetScrollHereY(0.5f);
            scrolled_to = index_shown_candidate;
        }
        ImGui::SameLine();
        if (ImGui::Button("Add"))
            add_index = i;
        ImGui::SameLine();
        if (ImGui::Button("Dismiss"))
            dismiss_index = i;
        ImGui::PopID();
    }
    ImGui::EndChild();

    if (add_index != -1)
    {
        const auto c = loop_closure_candidates[add_index];
        pushUndo("Add loop closure candidate");
        edges.push_back(edgeBetweenScans(c.session_id_from, c.index_from, c.session_id_to, c.index_to, EdgeLabel::AutoNaiveLoopClosure));
        dismiss_index = add_index;
    }
    if (dismiss_index != -1)
    {
        loop_closure_candidates.erase(loop_closure_candidates.begin() + dismiss_index);
        if (dismiss_index < index_shown_candidate)
            index_shown_candidate--;
        else if (dismiss_index == index_shown_candidate)
        {
            // The next candidate takes its place and is shown, so D and Add can be repeated.
            if (loop_closure_candidates.empty())
                index_shown_candidate = -1;
            else
                showCandidate(std::min(dismiss_index, (int)loop_closure_candidates.size() - 1));
            scrolled_to = -1;
        }
    }

    ImGui::End();
}

void loop_closure_gui()
{
    if (ImGui::Begin("Manual Pose Graph Loop Closure Mode", &is_loop_closure_gui, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::Text("Visible sessions");
        for (const SessionID id : visible_sessions)
        {
            ImGui::SameLine();
            textSessionId(sessions, id);
        }

        if (ImGui::Button("Optimize GRAPH"))
        {
            pushUndo("Optimize graph");
            for (int i = 0; i < 100; i++)
            {
                std::cout << "Iteration [" << i + 1 << "] of: " << 100 << std::endl;
                optimize(sessions, edges, project_control_points, motion_model_weights);
            }
            optimized = true;
            warnControlPointOutliers();
        }

        ImGui::SameLine();
        undoRedoButtons();

        ImGui::Checkbox("update_rotation_center", &update_rotation_center);

        // visible session
        if (!sessions.isLoaded(first_session_id) || !sessions.isLoaded(second_session_id))
        {
            ImGui::End();
            return;
        }
        const auto& firstSessionRef = sessions.at(first_session_id);
        const auto& secondSessionRef = sessions.at(second_session_id);
        HDMAPPING_ASSERT(!firstSessionRef.point_clouds_container.point_clouds.empty(), "First session should have at least one cloud");
        HDMAPPING_ASSERT(!secondSessionRef.point_clouds_container.point_clouds.empty(), "Second session should have at least one cloud");

        const int firstSessionUpper = firstSessionRef.point_clouds_container.point_clouds.size();
        const int secondSessionUpper = secondSessionRef.point_clouds_container.point_clouds.size();

        {
            // Same control and the same push-to-every-session behavior as View > Points
            // size -- was a separate "gui_point_size" that unconditionally overwrote every
            // session's point_size every frame, permanently fighting View > Points size.
            int tmp_point_size = point_size;
            ImGui::InputInt("Points size", &point_size);
            if (point_size < 1)
                point_size = 1;
            if (tmp_point_size != point_size)
                applyPointSizeToSessions();
        }

        ImGui::Text(
            "Manualy adding edges from session %lld to %lld",
            static_cast<long long>(first_session_id),
            static_cast<long long>(second_session_id));
        ImGui::Text("Num edge extended:");

        ImGui::Text("before: ");
        ImGui::SameLine();
        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::SliderInt("##fs", &num_edge_extended_before, 0, firstSessionUpper);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("min 0; max %zu", firstSessionUpper);
        ImGui::SameLine();
        ImGui::InputInt("##fi", &num_edge_extended_before, 1, 5);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("min 0; max %zu", firstSessionUpper);
        if (num_edge_extended_before < 0)
            num_edge_extended_before = 0;
        if (num_edge_extended_before >= firstSessionUpper)
            num_edge_extended_before = firstSessionUpper;

        ImGui::Text(" after: ");
        ImGui::SameLine();

        ImGui::SliderInt("##ts", &num_edge_extended_after, index_loop_closure_target, static_cast<int>(secondSessionUpper));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("min 0; max %zu", secondSessionUpper);
        ImGui::SameLine();
        ImGui::InputInt("##ti", &num_edge_extended_after, 1, 5);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("min 0; max %zu", secondSessionUpper);
        if (num_edge_extended_after < 0)
            num_edge_extended_after = 0;
        if (num_edge_extended_after >= secondSessionUpper)
            num_edge_extended_after = secondSessionUpper;
        ImGui::PopItemWidth();
        //

        if (!manipulate_active_edge)
        {
            ImGui::SliderInt(
                "##index_loop_closure_source_slider",
                &index_loop_closure_source,
                0,
                static_cast<int>(sessions.at(first_session_id).point_clouds_container.point_clouds.size() - 1));
            ImGui::SameLine();
            ImGui::InputInt("index_loop_closure_source", &index_loop_closure_source);
            if (index_loop_closure_source < 0)
                index_loop_closure_source = 0;
            if (index_loop_closure_source >= sessions.at(first_session_id).point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_source = sessions.at(first_session_id).point_clouds_container.point_clouds.size() - 1;
            ImGui::SliderInt(
                "##index_loop_closure_target_slider",
                &index_loop_closure_target,
                0,
                static_cast<int>(sessions.at(second_session_id).point_clouds_container.point_clouds.size() - 1));
            ImGui::SameLine();
            ImGui::InputInt("index_loop_closure_target", &index_loop_closure_target);
            if (index_loop_closure_target < 0)
                index_loop_closure_target = 0;
            if (index_loop_closure_target >= sessions.at(second_session_id).point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_target = sessions.at(second_session_id).point_clouds_container.point_clouds.size() - 1;
        }
        if (ImGui::Button("Add edge"))
        {
            pushUndo("Add edge");
            edges.push_back(edgeBetweenScans(
                first_session_id, index_loop_closure_source, second_session_id, index_loop_closure_target, EdgeLabel::ManualLoopClosure));

            index_active_edge = edges.size() - 1;
        }

        std::string number_active_edges = "number_edges: " + std::to_string(edges.size());
        ImGui::Text(number_active_edges.c_str());

        // Switching edges is blocked while a session gizmo is on, as for the index_active_edge input below.
        bool is_session_gizmo = false;
        for (const SessionID id : sessions.loadedIds())
            is_session_gizmo |= sessions.at(id).is_gizmo;

        ImGui::BeginDisabled(is_session_gizmo);
        int delete_edge_index = -1;
        // Scrollable list, as step 2's "LIO segments" list, so many edges don't grow the
        // window (AlwaysAutoResize) and push the active-edge controls below off screen.
        // Fixed height (up to kEdgeListMaxRows rows) since an auto-resizing window can't
        // give a child "the remaining space".
        constexpr int kEdgeListMaxRows = 10;
        const int edgeListRows = std::clamp((int)edges.size(), 1, kEdgeListMaxRows);
        const float edgeListHeight = edgeListRows * ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().WindowPadding.y * 2.0f;
        ImGui::BeginChild("Edges", ImVec2(0, edgeListHeight), true);
        for (int i = 0; i < (int)edges.size(); i++)
        {
            const auto& e = edges[i];
            // session:scan -> session:scan
            ImGui::Text("%s edge %d: ", (manipulate_active_edge && i == index_active_edge) ? ">" : " ", i);
            ImGui::SameLine(0.0f, 0.0f);
            textSessionId(sessions, e.session_id_from);
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::Text(":%d -> ", e.index_from);
            ImGui::SameLine(0.0f, 0.0f);
            textSessionId(sessions, e.session_id_to);
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::Text(":%d%s", e.index_to, e.is_valid ? "" : " (session removed)");
            ImGui::SameLine();
            edgeLabelChips(e);
            ImGui::SameLine();
            char buttonLabel[128];
            snprintf(buttonLabel, sizeof(buttonLabel), "Set Active##%d", i);

            ImGui::BeginDisabled(!canEdgeBeActivated(i));
            if (ImGui::Button(buttonLabel))
            {
                setActiveEdge(i);
                manipulate_active_edge = true;
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            snprintf(buttonLabel, sizeof(buttonLabel), "Delete##%d", i);
            if (ImGui::Button(buttonLabel))
                delete_edge_index = i;

            // Keep the active edge in view when it changes (slider/input below, Add edge).
            if (i == index_active_edge && index_active_edge != edge_list_scrolled_to)
            {
                ImGui::SetScrollHereY(0.5f);
                edge_list_scrolled_to = index_active_edge;
            }
        }
        ImGui::EndChild();
        ImGui::EndDisabled();

        // Deleted after the loop so the list is not modified while it is drawn. The active edge keeps pointing at
        // the same edge; deleting the active edge itself leaves manipulate mode, as "remove active edge" does.
        if (delete_edge_index != -1)
        {
            pushUndo("Delete edge");
            edges.erase(edges.begin() + delete_edge_index);

            if (delete_edge_index == index_active_edge)
            {
                edge_gizmo = false;
                manipulate_active_edge = false;
                index_active_edge = edges.empty() ? -1 : std::clamp(delete_edge_index - 1, 0, (int)edges.size() - 1);
            }
            else if (delete_edge_index < index_active_edge)
            {
                index_active_edge--;
            }
        }
        if (edges.size() > 0)
        {
            const bool isEdgeOk = canEdgeBeActivated(index_active_edge);
            ImGui::BeginDisabled(!isEdgeOk);
            if (ImGui::Checkbox("manipulate_active_edge", &manipulate_active_edge) && manipulate_active_edge)
                setActiveEdge(std::clamp(index_active_edge, 0, (int)edges.size() - 1));
            if (manipulate_active_edge)
            {
                int prev_index_active_edge = index_active_edge;

                if (!edge_gizmo)
                {
                    bool is_gizmo = false;

                    for (const SessionID id : sessions.loadedIds())
                    {
                        if (sessions.at(id).is_gizmo)
                            is_gizmo = true;
                    }

                    if (!is_gizmo)
                    {
                        ImGui::SliderInt("##index_active_edge_slider", &index_active_edge, 0, (int)edges.size() - 1);
                        ImGui::SameLine();
                        ImGui::InputInt("index_active_edge", &index_active_edge);

                        if (index_active_edge < 0)
                            index_active_edge = 0;
                        if (index_active_edge >= (int)edges.size())
                            index_active_edge = (int)edges.size() - 1;
                        if (index_active_edge != prev_index_active_edge)
                        {
                            if (canEdgeBeActivated(index_active_edge))
                                setActiveEdge(index_active_edge);
                            else
                                index_active_edge = prev_index_active_edge;
                        }
                    }
                }

                ImGui::Text("session_id_from: ");
                ImGui::SameLine(0.0f, 0.0f);
                textSessionId(sessions, edges[index_active_edge].session_id_from);
                ImGui::Text("session_id_to: ");
                ImGui::SameLine(0.0f, 0.0f);
                textSessionId(sessions, edges[index_active_edge].session_id_to);
                std::string txt = "index_from: " + std::to_string(edges[index_active_edge].index_from);
                ImGui::Text(txt.c_str());
                txt = "index_to: " + std::to_string(edges[index_active_edge].index_to);
                ImGui::Text(txt.c_str());

                const bool prev_gizmo = edge_gizmo;
                ImGui::Checkbox("gizmo", &edge_gizmo);

                if (prev_gizmo != edge_gizmo)
                    setGizmoFromActiveEdge();
                if (!edge_gizmo)
                {
                    if (ImGui::Button("ICP"))
                    {
                        pushUndo("ICP");
                        std::cout << "Iterative Closest Point" << std::endl;
                        if (sessions.at(edges[index_active_edge].session_id_from).is_ground_truth &&
                            sessions.at(edges[index_active_edge].session_id_to).is_ground_truth)
                        {
                            std::cout << "Two sessions are ground truth!!! ICP is disabled" << std::endl;
                        }
                        else
                        {
                            std::vector<Eigen::Vector3d> source;
                            std::vector<Eigen::Vector3d> target;

                            bool swapped = false;
                            if (ground_truth_icp_source_target(source, target, swapped))
                            {
                                int number_of_iterations = 10;
                                PairWiseICP icp;
                                auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);
                                if (swapped)
                                    m_pose = m_pose.inverse();

                                if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
                                    edges[index_active_edge].relative_pose_tb =
                                        pose_tait_bryan_from_affine_matrix(swapped ? m_pose.inverse() : m_pose);
                            }
                            else
                            {
                                int number_of_iterations = 10;
                                PairWiseICP icp;
                                auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                                std::vector<Eigen::Vector3d> source;
                                auto& e = edges[index_active_edge];
                                for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                                {
                                    int index_src = e.index_to + i;
                                    if (index_src >= 0 &&
                                        index_src <
                                            sessions.at(edges[index_active_edge].session_id_to).point_clouds_container.point_clouds.size())
                                    {
                                        Eigen::Affine3d m_src = sessions.at(edges[index_active_edge].session_id_to)
                                                                    .point_clouds_container.point_clouds.at(index_src)
                                                                    .m_pose;
                                        for (int k = 0; k < sessions.at(edges[index_active_edge].session_id_to)
                                                                .point_clouds_container.point_clouds[index_src]
                                                                .points_local.size();
                                             k++)
                                        {
                                            Eigen::Vector3d p_g = m_src *
                                                sessions.at(edges[index_active_edge].session_id_to)
                                                    .point_clouds_container.point_clouds[index_src]
                                                    .points_local[k];
                                            source.push_back(p_g);
                                        }
                                        // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
                                    }
                                }
                                std::vector<Eigen::Vector3d> target;

                                for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
                                {
                                    int index_trg = e.index_from + i;
                                    if (index_trg >= 0 &&
                                        index_trg < sessions.at(edges[index_active_edge].session_id_from)
                                                        .point_clouds_container.point_clouds.size())
                                    {
                                        Eigen::Affine3d m_trg = sessions.at(edges[index_active_edge].session_id_from)
                                                                    .point_clouds_container.point_clouds.at(index_trg)
                                                                    .m_pose;
                                        for (int k = 0; k < sessions.at(edges[index_active_edge].session_id_from)
                                                                .point_clouds_container.point_clouds[index_trg]
                                                                .points_local.size();
                                             k++)
                                        {
                                            Eigen::Vector3d p_g = m_trg *
                                                sessions.at(edges[index_active_edge].session_id_from)
                                                    .point_clouds_container.point_clouds[index_trg]
                                                    .points_local[k];
                                            target.push_back(p_g);
                                        }
                                        // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
                                    }
                                }

                                Eigen::Affine3d m_src_inv = sessions.at(edges[index_active_edge].session_id_to)
                                                                .point_clouds_container.point_clouds[e.index_to]
                                                                .m_pose.inverse();

                                for (auto& p : source)
                                {
                                    p = m_src_inv * p;
                                }

                                Eigen::Affine3d m_trg_inv = sessions.at(edges[index_active_edge].session_id_from)
                                                                .point_clouds_container.point_clouds[e.index_from]
                                                                .m_pose.inverse();

                                for (auto& p : target)
                                {
                                    p = m_trg_inv * p;
                                }

                                if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
                                    edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
                            }
                        }
                    }
                    ImGui::SameLine();
                    ImGui::InputDouble("search_radius", &search_radius);
                    if (search_radius < 0.01)
                        search_radius = 0.01;

                    /////////////////////////////////
                    if (ImGui::Button("ICP [search radius 2m]"))
                        icp_active_edge(2.0f);

                    ImGui::SameLine();
                    if (ImGui::Button("ICP [search radius 1m]"))
                        icp_active_edge(1.0f);
                    ImGui::SameLine();
                    if (ImGui::Button("ICP [search radius 0.5m]"))
                        icp_active_edge(0.5f);
                    ImGui::SameLine();
                    if (ImGui::Button("ICP [search radius 0.25m]"))
                        icp_active_edge(0.25f);
                    ImGui::SameLine();
                    if (ImGui::Button("ICP [search radius 0.1m]"))
                        icp_active_edge(0.1f);
#if 0
                    if (ImGui::Button("Save src"))
                    {
                        const auto output_file_name = mandeye::fd::SaveFileDialog("Output file name", mandeye::fd::LAS_LAZ_filter, ".laz");
                        std::cout << "laz file to save: '" << output_file_name << "'" << std::endl;

                        if (output_file_name.size() > 0)
                        {
                            std::vector<Eigen::Vector3d> source = sessions.at(edges[index_active_edge].session_id_to).point_clouds_container.point_clouds[edges[index_active_edge].index_to].points_local;
                            std::vector<Eigen::Vector3d> pointcloud;
                            std::vector<unsigned short> intensity;
                            std::vector<double> timestamps;

                            for (size_t i = 0; i < source.size(); i++)
                            {
                                pointcloud.push_back(source[i]);
                                intensity.push_back(0);
                                timestamps.push_back(0.0);
                            }

                            exportLaz(
                                output_file_name[0],
                                pointcloud,
                                intensity,
                                timestamps);
                        }

                        /*int number_of_iterations = 30;
                        PairWiseICP icp;
                        auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                        std::vector<Eigen::Vector3d> source = sessions.at(edges[index_active_edge].session_id_to).point_clouds_container.point_clouds[edges[index_active_edge].index_to].points_local;
                        std::vector<Eigen::Vector3d> target = sessions.at(edges[index_active_edge].session_id_from).point_clouds_container.point_clouds[edges[index_active_edge].index_from].points_local;

                        if (icp.compute(source, target, sr, number_of_iterations, m_pose))
                        {
                            edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
                        }*/
                        //save
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Save trg (transfromed only by rotation)"))
                    {
                    }
#endif
                    //////////////////////////////////
                }
            }
            ImGui::EndDisabled();
        }

        ImGui::End();
    }
}

void save_trajectories_to_laz(
    const Session& session,
    const std::string& output_file_name,
    float curve_consecutive_distance_meters,
    float not_curve_consecutive_distance_meters,
    bool is_trajectory_export_downsampling)
{
    std::vector<Eigen::Vector3d> pointcloud;
    std::vector<unsigned short> intensity;
    std::vector<double> timestamps;

    float consecutive_distance = 0;
    for (auto& p : session.point_clouds_container.point_clouds)
    {
        if (p.visible)
        {
            for (size_t i = 0; i < p.local_trajectory.size(); i++)
            {
                const auto& pp = p.local_trajectory[i].m_pose.translation();
                Eigen::Vector3d vp;
                vp = p.m_pose * pp; // + session.point_clouds_container.offset;

                if (i > 0)
                {
                    double dist = (p.local_trajectory[i].m_pose.translation() - p.local_trajectory[i - 1].m_pose.translation()).norm();
                    consecutive_distance += dist;
                }

                bool is_curve = false;

                if (i > 100 && i < p.local_trajectory.size() - 100)
                {
                    Eigen::Vector3d position_prev = p.local_trajectory[i - 100].m_pose.translation();
                    Eigen::Vector3d position_curr = p.local_trajectory[i].m_pose.translation();
                    Eigen::Vector3d position_next = p.local_trajectory[i + 100].m_pose.translation();

                    Eigen::Vector3d v1 = position_curr - position_prev;
                    Eigen::Vector3d v2 = position_next - position_curr;

                    if (v1.norm() > 0 && v2.norm() > 0)
                    {
                        double angle_deg = fabs(acos(v1.dot(v2) / (v1.norm() * v2.norm())) * RAD_TO_DEG);

                        if (angle_deg > 10.0)
                        {
                            is_curve = true;
                        }
                    }
                }
                double tol = not_curve_consecutive_distance_meters;

                if (is_curve)
                {
                    tol = curve_consecutive_distance_meters;
                }

                if (!is_trajectory_export_downsampling)
                {
                    pointcloud.push_back(vp);
                    intensity.push_back(0);
                    timestamps.push_back(p.local_trajectory[i].timestamps.first);
                }
                else
                {
                    if (consecutive_distance >= tol)
                    {
                        consecutive_distance = 0;
                        pointcloud.push_back(vp);
                        intensity.push_back(0);
                        timestamps.push_back(p.local_trajectory[i].timestamps.first);
                    }
                }
            }
        }
    }
    // if (!exportLaz(output_file_name, pointcloud, intensity, gnss.offset_x, gnss.offset_y, gnss.offset_alt))
    if (!exportLaz(
            output_file_name,
            pointcloud,
            intensity,
            timestamps,
            session.point_clouds_container.offset.x(),
            session.point_clouds_container.offset.y(),
            session.point_clouds_container.offset.z()))
    {
        std::cout << "problem with saving file: " << output_file_name << std::endl;
    }
}

//! Tooltip of a "Save all marked trajectories" export: the file written for each session and the columns of its lines.
static void trajectoryExportTooltip(const char* file_name_suffix, const char* columns)
{
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Save each session's trajectory as <session folder>%s next to its session file.\n"
            "One line per pose: %s\n"
            "(world frame, visible scans only)",
            file_name_suffix,
            columns);
}

// Step 3 has no single active session (unlike step 2's "Export xz/yz/xy intersection", which
// picks one output file for the one session via a save dialog), so this calls the shared
// save_intersection() (Core/export_laz.h) once per session, auto-named -- same pattern as
// "Save all marked trajectories" above.
void export_intersection_all_sessions(bool xz_intersection, bool yz_intersection, bool xy_intersection, const std::string& suffix)
{
    for (const SessionID id : sessions.ids())
    {
        const auto& session_path = sessions.at(id).session_file_name;

        if (!sessions.isLoaded(id))
        {
            std::cerr << "No loaded session for: " << session_path << std::endl;
            continue;
        }

        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
        std::string folder_name = dir.filename().string();
        std::string laz_path = (dir / (folder_name + suffix)).string();

        std::cout << "Saving intersection to LAZ: " << laz_path << std::endl;
        save_intersection(sessions.at(id), laz_path, xz_intersection, yz_intersection, xy_intersection, gui_intersection_width, rgb_colors);
    }

    std::cout << "Finished saving all intersections to .laz files." << std::endl;
}

void createDXFPolyline(const std::string& filename, const std::vector<Eigen::Vector3d>& points)
{
    std::ofstream dxfFile(filename);
    dxfFile << std::setprecision(20);
    if (!dxfFile.is_open())
    {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    // DXF header
    dxfFile << "0\nSECTION\n2\nHEADER\n0\nENDSEC\n";
    dxfFile << "0\nSECTION\n2\nTABLES\n0\nENDSEC\n";

    // Start the ENTITIES section
    dxfFile << "0\nSECTION\n2\nENTITIES\n";

    // Start the POLYLINE entity
    dxfFile << "0\nPOLYLINE\n";
    dxfFile << "8\n0\n"; // Layer 0
    dxfFile << "66\n1\n"; // Indicates the presence of vertices
    dxfFile << "70\n8\n"; // 1 = Open polyline

    // Write the VERTEX entities
    for (const auto& point : points)
    {
        dxfFile << "0\nVERTEX\n";
        dxfFile << "8\n0\n"; // Layer 0
        dxfFile << "10\n" << point.x() << "\n"; // X coordinate
        dxfFile << "20\n" << point.y() << "\n"; // Y coordinate
        dxfFile << "30\n" << point.z() << "\n"; // Z coordinate
    }

    // End the POLYLINE
    dxfFile << "0\nSEQEND\n";

    // End the ENTITIES section
    dxfFile << "0\nENDSEC\n";

    // End the DXF file
    dxfFile << "0\nEOF\n";

    dxfFile.close();
    std::cout << "DXF file created: " << filename << std::endl;
}

void save_trajectories(
    Session& session,
    const std::string& output_file_name,
    float curve_consecutive_distance_meters,
    float not_curve_consecutive_distance_meters,
    bool is_trajectory_export_downsampling,
    bool write_lidar_timestamp,
    bool write_unix_timestamp,
    bool use_quaternions,
    bool save_to_dxf)
{
    std::ofstream outfile;
    if (!save_to_dxf)
    {
        outfile.open(output_file_name);
    }
    if (save_to_dxf || outfile.good())
    {
        float consecutive_distance = 0;
        std::vector<Eigen::Vector3d> polylinePoints;
        for (auto& p : session.point_clouds_container.point_clouds)
        {
            if (p.visible)
            {
                for (size_t i = 0; i < p.local_trajectory.size(); i++)
                {
                    const auto& m = p.local_trajectory[i].m_pose;
                    Eigen::Affine3d pose = p.m_pose * m;
                    pose.translation() += session.point_clouds_container.offset;

                    if (i > 0)
                    {
                        double dist = (p.local_trajectory[i].m_pose.translation() - p.local_trajectory[i - 1].m_pose.translation()).norm();
                        consecutive_distance += dist;
                    }

                    bool is_curve = false;

                    if (i > 100 && i < p.local_trajectory.size() - 100)
                    {
                        Eigen::Vector3d position_prev = p.local_trajectory[i - 100].m_pose.translation();
                        Eigen::Vector3d position_curr = p.local_trajectory[i].m_pose.translation();
                        Eigen::Vector3d position_next = p.local_trajectory[i + 100].m_pose.translation();

                        Eigen::Vector3d v1 = position_curr - position_prev;
                        Eigen::Vector3d v2 = position_next - position_curr;

                        if (v1.norm() > 0 && v2.norm() > 0)
                        {
                            double angle_deg = fabs(acos(v1.dot(v2) / (v1.norm() * v2.norm())) * RAD_TO_DEG);

                            if (angle_deg > 10.0)
                                is_curve = true;
                        }
                    }
                    double tol = not_curve_consecutive_distance_meters;

                    if (is_curve)
                        tol = curve_consecutive_distance_meters;

                    if (!is_trajectory_export_downsampling || (is_trajectory_export_downsampling && consecutive_distance >= tol))
                    {
                        if (is_trajectory_export_downsampling)
                            consecutive_distance = 0;
                        if (save_to_dxf)
                            polylinePoints.push_back(pose.translation());
                        else
                        {
                            outfile << std::setprecision(20);

                            if (write_lidar_timestamp)
                                outfile << p.local_trajectory[i].timestamps.first << ",";
                            if (write_unix_timestamp)
                                outfile << p.local_trajectory[i].timestamps.second << ",";

                            outfile << pose(0, 3) << "," << pose(1, 3) << "," << pose(2, 3) << ",";
                            if (use_quaternions)
                            {
                                Eigen::Quaterniond q(pose.rotation());
                                outfile << q.x() << "," << q.y() << "," << q.z() << "," << q.w() << std::endl;
                            }
                            else
                                outfile << pose(0, 0) << "," << pose(0, 1) << "," << pose(0, 2) << "," << pose(1, 0) << "," << pose(1, 1)
                                        << "," << pose(1, 2) << "," << pose(2, 0) << "," << pose(2, 1) << "," << pose(2, 2) << std::endl;
                        }
                    }
                }
            }
        }
        if (!save_to_dxf)
            outfile.close();
        else
            createDXFPolyline(output_file_name, polylinePoints);
    }
}

void update_timestamp_offset()
{
    std::cout << "update_timestamp" << std::endl;
    time_stamp_offset = std::numeric_limits<double>::max();

    for (const SessionID id : sessions.loadedIds())
    {
        const Session& s = sessions.at(id);
        if (!s.point_clouds_container.point_clouds.empty() && !s.point_clouds_container.point_clouds[0].local_trajectory.empty())
        {
            double ts = s.point_clouds_container.point_clouds[0].local_trajectory[0].timestamps.first;
            if (ts < time_stamp_offset)
                time_stamp_offset = ts;
        }
    }

    std::cout << "new time_stamp_offset = " << time_stamp_offset << std::endl;
}

bool revert(SessionStore& sessions)
{
    for (const SessionID id : sessions.loadedIds())
    {
        for (auto& pc : sessions.at(id).point_clouds_container.point_clouds)
            pc.m_pose = pc.m_pose_temp;
    }
    return true;
}

bool revert_to_initial(SessionStore& sessions)
{
    for (const SessionID id : sessions.loadedIds())
    {
        for (auto& pc : sessions.at(id).point_clouds_container.point_clouds)
            pc.m_pose = pc.m_initial_pose;
    }
    return true;
}

bool save_results(SessionStore& sessions)
{
    std::string failed;
    for (const SessionID id : sessions.loadedIds())
    {
        Session& session = sessions.at(id);
        if (!session.is_ground_truth)
        {
            // Sessions loaded from a single point cloud live in memory only and have no poses file
            if (Session::is_point_cloud_file(session.session_file_name))
            {
                std::cout << "not saving poses of point cloud session: " << session.session_file_name << std::endl;
                continue;
            }
            std::cout << "saving result to: " << session.point_clouds_container.poses_file_name << std::endl;
            if (!session.point_clouds_container.save_poses(fs::path(session.point_clouds_container.poses_file_name).string(), false))
                failed += "'" + session.point_clouds_container.poses_file_name + "'\n";
        }
    }

    if (!failed.empty())
    {
        pfd::message("Saving poses failed", "Could not write poses file(s):\n" + failed, pfd::choice::ok, pfd::icon::error);
        return false;
    }
    return true;
}

// Writes the world poses of all visible scans (scan pose * local trajectory node) as TUM
// ("t[s] x y z qx qy qz qw"), sorted by time, with repeated timestamps dropped.
bool save_session_trajectory_as_tum(const Session& session, const std::string& file_name)
{
    std::vector<std::pair<double, Eigen::Affine3d>> poses;
    for (const auto& pc : session.point_clouds_container.point_clouds)
    {
        if (!pc.visible)
            continue;
        for (const auto& node : pc.local_trajectory)
            poses.emplace_back(node.timestamps.first, pc.m_pose * node.m_pose);
    }
    std::stable_sort(
        poses.begin(),
        poses.end(),
        [](const auto& a, const auto& b)
        {
            return a.first < b.first;
        });

    std::ofstream outfile(file_name);
    if (!outfile.is_open())
    {
        std::cerr << "Failed to create file: " << file_name << std::endl;
        return false;
    }

    size_t written = 0;
    for (size_t i = 0; i < poses.size(); i++)
    {
        if (i > 0 && poses[i].first == poses[i - 1].first)
            continue;
        const Eigen::Vector3d pos = poses[i].second.translation();
        const Eigen::Quaterniond q(poses[i].second.rotation());
        outfile << std::fixed << std::setprecision(9) << poses[i].first / 1e9 << " " << std::setprecision(10) << pos.x() << " " << pos.y()
                << " " << pos.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
        written++;
    }
    std::cout << "Saved " << written << " poses to TUM: " << file_name << std::endl;
    return outfile.good();
}

Eigen::Vector3d GLWidgetGetOGLPos(int x, int y, const ObservationPicking& observation_picking)
{
    const auto laser_beam = GetLaserBeam(x, y);

    RegistrationPlaneFeature::Plane pl;

    pl.a = 0;
    pl.b = 0;
    pl.c = 1;
    pl.d = -observation_picking.picking_plane_height;

    Eigen::Vector3d pos = rayIntersection(laser_beam, pl);

    std::cout << "intersection: " << pos.x() << " " << pos.y() << " " << pos.z() << std::endl;

    return pos;
}

bool loadProject(const std::string& file_name)
{
    if (!loadProjectFile(file_name, sessions, edges, project_control_points))
        return false;
    control_points_window.clearPicked();
    undo_stack.clear();
    loop_closure_candidates.clear();
    index_shown_candidate = -1;

    // The selection and edge editing state named sessions of the previous project.
    first_session_id = InvalidSessionID;
    second_session_id = InvalidSessionID;
    gt_session_id = InvalidSessionID;
    old_gt_session_id = InvalidSessionID;
    gizmo_session_id = InvalidSessionID;
    old_gizmo_session_id = InvalidSessionID;
    gizmo_attached_sessions.clear();
    visible_sessions.clear();
    number_visible_sessions = 0;
    is_loop_closure_gui = false;
    manipulate_active_edge = false;
    edge_gizmo = false;
    index_active_edge = -1;
    edge_list_scrolled_to = -1;
    session_drag_preview_poses.clear();
    invalidateSessionRenderers();

    project_file_name = file_name;
    std::string newTitle = winTitle + " - " + truncPath(file_name);
    SetWindowTitle(newTitle.c_str());

    loaded_sessions = false;
    time_stamp_offset = 0.0;

    return true;
}

void openProject()
{
    std::string input_file_name = "";
    input_file_name = mandeye::fd::OpenFileDialogOneFile("Open project", mandeye::fd::Project_filter);

    if (input_file_name.size() > 0)
    {
        loadProject(fs::path(input_file_name).string());
    }
}

void saveProjectTo(const std::string& output_file_name)
{
    if (saveProjectFile(fs::path(output_file_name).string(), sessions, edges, project_control_points))
    {
        project_file_name = output_file_name;
        std::string newTitle = winTitle + " - " + truncPath(output_file_name);
        SetWindowTitle(newTitle.c_str());
    }
}

void saveProjectAs()
{
    std::string output_file_name = "";
    output_file_name = mandeye::fd::SaveFileDialog("Save project file", mandeye::fd::Project_filter, ".mjp", "project");

    if (output_file_name.size() > 0)
        saveProjectTo(output_file_name);
}

void saveProject()
{
    if (project_file_name.empty())
        saveProjectAs();
    else
        saveProjectTo(project_file_name);
}

void addSession()
{
    // A single point cloud (*.laz, *.las) is loaded as an in-memory session, see Session::load_from_point_cloud
    static const std::vector<std::string> session_or_point_cloud_filter = {
        "Session or point cloud (*.mjs, *.json, *.laz, *.las)", "*.mjs *.json *.laz *.las", "All files", "*"
    };
    auto input_file_names = mandeye::fd::OpenFileDialog("Add session(s)", session_or_point_cloud_filter, true);

    if (input_file_names.size() > 0)
    {
        for (const auto& input_file_name : input_file_names)
        {
            std::cout << "Adding session file: '" << input_file_name << "'" << std::endl;
            sessions.add(input_file_name);
        }

        loaded_sessions = false;
        time_stamp_offset = 0.0;
    }
}

void appendSession(SessionID id);
void finishLoadingSessions();
void loadSessions();

//! True if a session of the project has this file name.
bool hasSessionFile(const std::string& path)
{
    const auto& ids = sessions.ids();
    return std::any_of(
        ids.begin(),
        ids.end(),
        [&](SessionID id)
        {
            return sessions.at(id).session_file_name == path;
        });
}

// Adds a session file to the project unless it is already there; returns its ID, or InvalidSessionID if not added.
SessionID addSessionFile(const std::string& path)
{
    if (hasSessionFile(path))
    {
        std::cout << "Session file already in project: '" << path << "'" << std::endl;
        return InvalidSessionID;
    }
    std::cout << "Adding session file: '" << path << "'" << std::endl;
    return sessions.add(path);
}

// Next file dialog opens in the folder of a file loaded without one (drag & drop, command line).
void setLocationHintFromFile(const fs::path& file)
{
    std::error_code ec;
    const fs::path absolute = fs::absolute(file, ec);
    mandeye::fd::SetLastLocationHint((ec ? file : absolute).parent_path().string());
}

// Drag & drop: a project (*.mjp) replaces the current one; session files (*.mjs, *.json) and single point clouds
// (*.laz, *.las) are added and loaded right away (appended to already loaded sessions, which keep their in-memory state).
void loadDroppedFiles()
{
    FilePathList dropped_files = LoadDroppedFiles();
    std::vector<fs::path> paths(dropped_files.paths, dropped_files.paths + dropped_files.count);
    UnloadDroppedFiles(dropped_files);

    auto ext_of = [](const fs::path& p)
    {
        std::string ext = p.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        return ext;
    };

    for (const auto& path : paths)
    {
        if (ext_of(path) == ".mjp")
        {
            setLocationHintFromFile(path);
            loadProject(path.string());
            return;
        }
    }

    bool imported_kml = false;
    for (const auto& path : paths)
    {
        if (findControlPointImporter(path))
        {
            control_points_window.importKml(project_control_points, path.string(), pushUndo);
            imported_kml = true;
        }
    }

    std::vector<SessionID> added;
    for (const auto& path : paths)
    {
        const std::string ext = ext_of(path);
        if (findControlPointImporter(path))
            continue;
        if (ext != ".mjs" && ext != ".json" && !Session::is_point_cloud_file(path.string()))
        {
            std::cout << "Ignoring dropped file: '" << path.string() << "'" << std::endl;
            continue;
        }
        const SessionID id = addSessionFile(path.string());
        if (id != InvalidSessionID)
            added.push_back(id);
    }

    if (added.empty())
    {
        if (imported_kml)
            return;
        pfd::message(
            "Unsupported file",
            "Drop a project (*.mjp), session files (*.mjs, *.json), point clouds (*.laz, *.las) or GCPs/CPs (*.kmz, *.kml).",
            pfd::choice::ok,
            pfd::icon::warning);
        return;
    }
    setLocationHintFromFile(sessions.at(added.back()).session_file_name);

    if (loaded_sessions)
    {
        for (const SessionID id : added)
            appendSession(id);
        finishLoadingSessions();
    }
    else
    {
        time_stamp_offset = 0.0;
        loadSessions();
    }
}

//! Loads the point clouds of session `id`. A session that cannot be read stays in the project without them, not loaded.
void appendSession(SessionID id)
{
    {
        const std::string ps = sessions.at(id).session_file_name;
        Session session;
        if (!session.load(fs::path(ps).string(), is_decimate, bucket_x, bucket_y, bucket_z, calculate_offset))
        {
            std::cerr << "Session '" << ps << "' could not be loaded" << std::endl;
            return;
        }
        session.session_file_name = ps;

        // making sure irelevant session specific settings that could affect rendering are off
        session.point_clouds_container.xz_intersection = false;
        session.point_clouds_container.yz_intersection = false;
        session.point_clouds_container.xy_intersection = false;
        session.point_clouds_container.xz_grid_10x10 = false;
        session.point_clouds_container.xz_grid_1x1 = false;
        session.point_clouds_container.xz_grid_01x01 = false;
        session.point_clouds_container.yz_grid_10x10 = false;
        session.point_clouds_container.yz_grid_1x1 = false;
        session.point_clouds_container.yz_grid_01x01 = false;
        session.point_clouds_container.xy_grid_10x10 = false;
        session.point_clouds_container.xy_grid_1x1 = false;
        session.point_clouds_container.xy_grid_01x01 = false;

        for (auto& pc : session.point_clouds_container.point_clouds)
            pc.point_size = point_size;

        const bool is_ground_truth = session.is_ground_truth;
        sessions.at(id) = std::move(session);
        sessions.setLoaded(id, true);
        if (is_ground_truth)
            gt_session_id = id;
    }
}

// Reorders (ground truth first), recolors and re-uploads the loaded sessions. Reports the ones that could not be loaded.
void finishLoadingSessions()
{
    // reorder: ground truth sessions first
    std::vector<SessionID> order;
    for (const SessionID id : sessions.ids())
        if (sessions.at(id).is_ground_truth)
            order.push_back(id);
    for (const SessionID id : sessions.ids())
        if (!sessions.at(id).is_ground_truth)
            order.push_back(id);
    sessions.setOrder(order);

    std::cout << "sessions reordered, ground truth should be in front" << std::endl;
    for (const SessionID id : sessions.loadedIds())
    {
        const Session& s = sessions.at(id);
        std::cout << "session: '" << s.session_file_name << "' ground truth [" << int(s.is_ground_truth) << "]" << std::endl;
    }

    assignDistinctSessionColors(sessions);
    setRgbColors(sessions, rgb_colors);

    for (const SessionID id : sessions.loadedIds())
    {
        const Session& s = sessions.at(id);
        if (!s.ground_control_points.gpcs.empty() || !s.control_points.cps.empty())
            spdlog::warn(
                "Session {} '{}' has {} GCP(s) and {} CP(s) from step 2; they also constrain the optimization, next to the "
                "project's GCPs and CPs",
                id,
                s.session_file_name,
                s.ground_control_points.gpcs.size(),
                s.control_points.cps.size());
    }

    // update time_stamp_offset
    std::cout << "update time_stamp_offset" << std::endl;
    for (const SessionID id : sessions.loadedIds())
    {
        const Session& s = sessions.at(id);
        if (s.point_clouds_container.point_clouds.size() > 0)
        {
            if (s.point_clouds_container.point_clouds[0].local_trajectory.size() > 0)
            {
                if (s.point_clouds_container.point_clouds[0].local_trajectory[0].timestamps.first > time_stamp_offset)
                {
                    time_stamp_offset = s.point_clouds_container.point_clouds[0].local_trajectory[0].timestamps.first;
                }
            }
        }
    }

    // As after "Add session(s)", so that "Load sessions" can try the missing ones again
    loaded_sessions = sessions.allLoaded();

    std::string failed;
    for (const SessionID id : sessions.ids())
        if (!sessions.isLoaded(id))
            failed += "\n" + std::to_string(id) + ": " + sessions.at(id).session_file_name;
    if (!failed.empty())
        pfd::message(
            "Loading sessions failed",
            "Could not load:" + failed + "\n\nRepair or restore the files and press \"Load sessions\" again, or remove these sessions.",
            pfd::choice::ok,
            pfd::icon::error);
}

//! Loads the sessions that are not loaded yet. Loaded ones are not read again, so they keep their unsaved poses.
void loadSessions()
{
    session_drag_preview_poses.clear();
    for (const SessionID id : sessions.ids())
        if (!sessions.isLoaded(id))
            appendSession(id);

    finishLoadingSessions();
}

//! Removes the sessions in `marked`. Edges to a removed session are marked invalid; edge editing is closed.
void removeSessions(const std::set<SessionID>& marked)
{
    undo_stack.clear();
    for (const SessionID id : marked)
    {
        if (!sessions.contains(id))
            continue;
        std::cout << "Removing session: " << sessions.at(id).session_file_name << std::endl;
        sessions.remove(id);
        project_control_points.removeLinksTo(id);
    }

    // Removing the last pending addition restores the current project without reloading unsaved poses.
    if (!loaded_sessions && sessions.allLoaded())
        loaded_sessions = true;

    for (auto& e : edges)
    {
        if (!e.is_valid)
            continue;
        e.is_valid = sessions.contains(e.session_id_from) && sessions.contains(e.session_id_to);
    }

    // IDs of the remaining sessions stay valid; only state that names a removed session is dropped.
    if (index_active_edge >= 0 && (index_active_edge >= (int)edges.size() || !edges[index_active_edge].is_valid))
    {
        manipulate_active_edge = false;
        edge_gizmo = false;
        index_active_edge = -1;
    }
    if (!sessions.contains(first_session_id) || !sessions.contains(second_session_id))
        is_loop_closure_gui = false;

    if (!sessions.contains(gt_session_id))
        gt_session_id = InvalidSessionID;
    if (!sessions.contains(gizmo_session_id))
        gizmo_session_id = InvalidSessionID;
    old_gt_session_id = gt_session_id;
    old_gizmo_session_id = gizmo_session_id;

    for (const SessionID id : marked)
    {
        session_drag_preview_poses.erase(id);
        gizmo_attached_sessions.erase(id);
    }
}

void generate_loop_closures(const SessionStore& sessions, std::vector<Edge>& edges)
{
    edges.clear();

    const std::vector<SessionID> ids = sessions.loadedIds();
    for (size_t i1 = 0; i1 < ids.size(); i1++)
    {
        const auto& point_clouds_1 = sessions.at(ids[i1]).point_clouds_container.point_clouds;
        for (int j1 = 0; j1 < point_clouds_1.size(); j1++)
        {
            Eigen::Affine3d pose_i = point_clouds_1[j1].m_pose;

            for (size_t i2 = i1 + 1; i2 < ids.size(); i2++)
            {
                const auto& point_clouds_2 = sessions.at(ids[i2]).point_clouds_container.point_clouds;
                for (int j2 = 0; j2 < point_clouds_2.size(); j2++)
                {
                    Eigen::Affine3d pose_j = point_clouds_2[j2].m_pose;

                    if ((pose_i.translation() - pose_j.translation()).norm() < 10.0) // Example threshold for proximity
                    {
                        Edge edge;
                        edge.labels.insert(EdgeLabel::AutoNaiveLoopClosure);

                        edge.session_id_from = ids[i1];
                        edge.session_id_to = ids[i2];

                        edge.index_from = j1;
                        edge.index_to = j2;

                        std::cout << "Found loop closure edge between session " << ids[i1] << " (pose " << j1 << ") and session " << ids[i2]
                                  << " (pose " << j2 << ")" << std::endl;

                        edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(
                            point_clouds_1[edge.index_from].m_pose.inverse() * point_clouds_2[edge.index_to].m_pose);

                        edge.relative_pose_tb_weights.px = 1.0;
                        edge.relative_pose_tb_weights.py = 1.0;
                        edge.relative_pose_tb_weights.pz = 1.0;
                        edge.relative_pose_tb_weights.om = 1.0;
                        edge.relative_pose_tb_weights.fi = 1.0;
                        edge.relative_pose_tb_weights.ka = 1.0;

                        edges.push_back(edge);
                    }
                }
            }
        }
    }
}

//! Refines one edge with ICP between the scans at its ends (and their num_edge_extended_before/after neighbours).
//! @return false when ICP failed; the edge is then left as it was.
bool icp_edge(SessionStore& sessions, Edge& e, float sr, int number_of_iterations)
{
    const auto& scans_to = sessions.at(e.session_id_to).point_clouds_container.point_clouds;
    const auto& scans_from = sessions.at(e.session_id_from).point_clouds_container.point_clouds;

    PairWiseICP icp;
    auto m_pose = affine_matrix_from_pose_tait_bryan(e.relative_pose_tb);

    // Points of scan `center` and its neighbours, in the local frame of scan `center`.
    const auto collect = [](const std::vector<PointCloud>& scans, int center)
    {
        std::vector<Eigen::Vector3d> points;
        const Eigen::Affine3d m_inv = scans[center].m_pose.inverse();
        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
        {
            const int index = center + i;
            if (index >= 0 && index < static_cast<int>(scans.size()))
            {
                const Eigen::Affine3d m = scans[index].m_pose;
                for (const auto& p : scans[index].points_local)
                    points.push_back(m_inv * (m * p));
            }
        }
        return points;
    };
    const std::vector<Eigen::Vector3d> source = collect(scans_to, e.index_to);
    const std::vector<Eigen::Vector3d> target = collect(scans_from, e.index_from);

    if (!icp.compute(source, target, sr, number_of_iterations, m_pose))
        return false;
    e.relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
    return true;
}

//! "ICP all edges" in progress: it refines one edge per frame, so its popup keeps drawing the progress.
struct IcpAllEdgesRun
{
    bool running = false;
    size_t edge = 0; //!< next edge to refine
    size_t failed = 0;
    float search_radius = 0.0f;
    std::chrono::steady_clock::time_point start;
    int frames_drawn = 0; //!< frames the progress popup has been shown; each step blocks the window
};
IcpAllEdgesRun icp_all_edges_run;

void start_icp_all_edges(float sr)
{
    icp_all_edges_run = IcpAllEdgesRun{};
    icp_all_edges_run.running = true;
    icp_all_edges_run.search_radius = sr;
    icp_all_edges_run.start = std::chrono::steady_clock::now();
}

//! Progress popup of "ICP all edges" with its Cancel button; runs the next step. Modal, so the edges and sessions
//! can't be edited during the run. Edges refined before a cancel keep their result.
void icp_all_edges_popup()
{
    auto& run = icp_all_edges_run;
    constexpr const char* popup_name = "ICP all edges";
    if (!run.running)
        return;

    if (!ImGui::IsPopupOpen(popup_name))
        ImGui::OpenPopup(popup_name);
    if (ImGui::BeginPopupModal(popup_name, nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    {
        const auto format_duration = [](double seconds)
        {
            const int s = static_cast<int>(seconds + 0.5);
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%d:%02d", s / 60, s % 60);
            return std::string(buf);
        };
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - run.start).count();
        char overlay[64];
        std::snprintf(overlay, sizeof(overlay), "edge %zu of %zu", std::min(run.edge + 1, edges.size()), edges.size());
        ImGui::ProgressBar(edges.empty() ? 1.0f : static_cast<float>(run.edge) / edges.size(), ImVec2(350, 0), overlay);
        if (run.edge > 0)
            ImGui::Text(
                "%s elapsed, about %s left",
                format_duration(elapsed).c_str(),
                format_duration(elapsed * (edges.size() - run.edge) / run.edge).c_str());
        else
            ImGui::Text("%s elapsed", format_duration(elapsed).c_str());
        if (ImGui::Button("Cancel"))
        {
            run.running = false;
            std::cout << "ICP all edges: cancelled after " << run.edge << " of " << edges.size() << " edges" << std::endl;
        }
        run.frames_drawn++;
        if (!run.running)
            ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    // A window shows its content from its second frame on.
    if (!run.running || run.frames_drawn < 3)
        return;

    while (run.edge < edges.size() && !edges[run.edge].is_valid)
        run.edge++;
    if (run.edge < edges.size())
    {
        std::cout << "ICP all edges: edge " << run.edge + 1 << " of " << edges.size() << std::endl;
        // A failed edge is labelled as an outlier; the label goes away when a later run succeeds.
        if (icp_edge(sessions, edges[run.edge], run.search_radius, 10))
            edges[run.edge].labels.erase(EdgeLabel::OutlierLoopClosure);
        else
        {
            edges[run.edge].labels.insert(EdgeLabel::OutlierLoopClosure);
            run.failed++;
        }
        run.edge++;
    }
    if (run.edge >= edges.size())
    {
        run.running = false;
        std::cout << "ICP all edges: finished, " << run.failed << " of " << edges.size() << " edges failed" << std::endl;
    }
}

// Recording numbers often sit at the end of the folder name, e.g. Recording_0394/lio_result_0/session.mjs.
static std::string sessionPathLabel(const std::string& path, float width)
{
    const auto label = truncPath(path);
    if (ImGui::CalcTextSize(label.c_str()).x <= width)
        return label;

    const auto tail = [](const std::string& text, float budget)
    {
        const char* begin = text.c_str();
        const char* suffix = begin + text.size();
        while (suffix > begin)
        {
            const char* prev = ImTextFindPreviousUtf8Codepoint(begin, suffix);
            budget -= ImGui::CalcTextSize(prev, suffix).x;
            if (budget <= 0.0f)
                break;
            suffix = prev;
        }
        return std::string(suffix);
    };

    const fs::path file(path);
    const auto parent = file.parent_path();
    const auto recording = parent.parent_path().filename();
    const auto folder = (recording.empty() ? parent.filename() : recording).string();
    const float available = width - ImGui::CalcTextSize("...").x;
    auto short_folder = tail(folder, available / 3);
    const auto separator = short_folder.find_first_of("_- ");
    if (short_folder.size() < folder.size() && separator != std::string::npos && separator < short_folder.size() / 2)
        short_folder.erase(0, separator + 1);

    // Keep repeated Step 1 runs of the same recording distinguishable in compact labels.
    constexpr std::string_view prefix = "lio_result_";
    const auto result = parent.filename().string();
    if (!recording.empty() && result.starts_with(prefix) && result.size() > prefix.size() &&
        result.find_first_not_of("0123456789", prefix.size()) == std::string::npos)
    {
        const auto run = " #" + result.substr(prefix.size());
        if (ImGui::CalcTextSize(short_folder.c_str()).x + ImGui::CalcTextSize(run.c_str()).x <= available)
            short_folder += run;
    }
    return short_folder + "..." + tail(file.filename().string(), available - ImGui::CalcTextSize(short_folder.c_str()).x);
}

void settings_gui()
{
    if (ImGui::Begin("Settings", &is_settings_gui))
    {
        ImGui::Checkbox("Downsample during load", &is_decimate);
        ImGui::SameLine();
        ImGui::Text("Bucket [m]:");
        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::InputDouble("X##b", &bucket_x, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(xText);
        ImGui::SameLine();
        ImGui::InputDouble("Y##b", &bucket_y, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(yText);
        ImGui::SameLine();
        ImGui::InputDouble("Z##b", &bucket_z, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(zText);
        ImGui::PopItemWidth();

        if (ImGui::Checkbox("RGB colors in las/laz (experimental)", &rgb_colors))
            setRgbColors(sessions, rgb_colors);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Show the RGB colors of sessions that have them, and write them to exported las/laz files.\n"
                "In merged exports, sessions without colors get grey from their intensity.");

        ImGui::NewLine();

        CloudAccumulator& clouds = cloudAccumulator();
        raylib_widgets::additiveRenderingSettings(
            clouds.enabled,
            clouds.frames,
            CloudAccumulator::kMaxFrames,
            clouds.first_frame_percent,
            CloudAccumulator::kMaxFirstFramePercent);

        ImGui::Separator();

        ImGui::Text("Benchmark settings:");

        ImGui::PushItemWidth(ImGuiNumberWidth * 2);

        static double fast_plus = 100000000.0;
        static double fast_plus_plus = 1000000000.0;

        ImGui::InputDouble("Increment", &fast_plus);
        ImGui::InputDouble("Fast increment", &fast_plus_plus);
        ImGui::InputDouble("Timestamp offset", &time_stamp_offset, fast_plus, fast_plus_plus);
        ImGui::PopItemWidth();
        ImGui::SameLine();
        if (ImGui::Button("Set to origin"))
        {
            pushUndo("Set to origin");
            const std::vector<SessionID> loaded = sessions.loadedIds();
            bool is_first_gt = false;

            if (!loaded.empty())
            {
                if (sessions.at(loaded[0]).is_ground_truth)
                    is_first_gt = true;
            }

            Eigen::Affine3d m_gt = Eigen::Affine3d::Identity();
            if (!loaded.empty())
            {
                const Session& first = sessions.at(loaded[0]);
                int index_point_clouds = -1;
                int index_local_trajectory = -1;
                bool found = false;
                for (size_t a = 0; a < first.point_clouds_container.point_clouds.size(); a++)
                {
                    for (size_t b = 0; b < first.point_clouds_container.point_clouds[a].local_trajectory.size(); b++)
                    {
                        if (first.point_clouds_container.point_clouds[a].local_trajectory[b].timestamps.first > time_stamp_offset)
                        {
                            if (!found)
                            {
                                found = true;
                                index_point_clouds = a;
                                index_local_trajectory = b;
                                break;
                            }
                        }
                    }
                }

                if (index_point_clouds != -1 && index_local_trajectory != -1)
                {
                    m_gt = first.point_clouds_container.point_clouds[index_point_clouds].m_pose *
                        first.point_clouds_container.point_clouds[index_point_clouds].local_trajectory[index_local_trajectory].m_pose;
                }
            }

            for (const SessionID id : loaded)
            {
                Session& session = sessions.at(id);
                if (is_first_gt)
                {
                    if (session.is_ground_truth)
                        continue;
                }

                int index_point_clouds = -1;
                int index_local_trajectory = -1;
                bool found = false;
                for (size_t a = 0; a < session.point_clouds_container.point_clouds.size(); a++)
                {
                    for (size_t b = 0; b < session.point_clouds_container.point_clouds[a].local_trajectory.size(); b++)
                    {
                        if (session.point_clouds_container.point_clouds[a].local_trajectory[b].timestamps.first > time_stamp_offset)
                        {
                            if (!found)
                            {
                                found = true;
                                index_point_clouds = a;
                                index_local_trajectory = b;
                                break;
                            }
                        }
                    }
                }

                if (index_point_clouds != -1 && index_local_trajectory != -1)
                {
                    auto m1 = session.point_clouds_container.point_clouds[index_point_clouds].m_pose;
                    auto m2 =
                        session.point_clouds_container.point_clouds[index_point_clouds].local_trajectory[index_local_trajectory].m_pose;

                    auto inv = Eigen::Affine3d::Identity();
                    inv = (m1 * m2).inverse();
                    for (size_t index = 0; index < session.point_clouds_container.point_clouds.size(); index++)
                        session.point_clouds_container.point_clouds[index].m_pose =
                            inv * session.point_clouds_container.point_clouds[index].m_pose;

                    for (size_t index = 0; index < session.point_clouds_container.point_clouds.size(); index++)
                        session.point_clouds_container.point_clouds[index].m_pose =
                            m_gt * session.point_clouds_container.point_clouds[index].m_pose;
                }
            }
        }

        static bool open_import_popup = false;
        static bool show_instruction = false;

        ImGui::Dummy(ImVec2(0, 10));

        if (ImGui::Button("Import Benchmark Output Folders"))
        {
            open_import_popup = true;
            ImGui::OpenPopup("Import Benchmark");
        }

        if (ImGui::BeginPopupModal("Import Benchmark", NULL, ImGuiWindowFlags_AlwaysAutoResize))
        {
            ImGui::Text("Import benchmark sessions");
            ImGui::Separator();
            ImGui::SetNextWindowSize(ImVec2(740, 340), ImGuiCond_Once);
            if (ImGui::Button("Instruction"))
            {
                show_instruction = !show_instruction;
            }

            ImGui::Dummy(ImVec2(0, 10));
            if (ImGui::Button("Select Folder"))
            {
                const std::string algorithms[] = { "ct-icp",    "glim",      "super-lio", "dlio",
                                                   "i2ekf-lo",  "superOdom", "lego-loam", "faster-lio",
                                                   "kiss-icp",  "fast-lio",  "lio-ekf",   "genz-icp",
                                                   "point-lio", "ig-lio",    "dlo",       "lidar_odometry_ros_wrapper" };

                std::vector<fs::path> missing;
                std::unordered_map<std::string, std::string> algo_map;

                for (const auto& algo : algorithms)
                {
                    if (algo == "kiss-icp")
                    {
                        algo_map[algo] = "output_hdmapping-kiss";
                    }
                    else if (algo == "genz-icp")
                    {
                        algo_map[algo] = "output_hdmapping-genz";
                    }
                    else if (algo == "lidar_odometry_ros_wrapper")
                    {
                        algo_map[algo] = "output_hdmapping-lidar-odometry-ros";
                    }
                    else
                    {
                        algo_map[algo] = "output_hdmapping-" + algo;
                    }
                }

                fs::path path = fs::path(mandeye::fd::SelectFolder("Add sessions"));

                for (const auto& algo : algorithms)
                {
                    fs::path output_folder = path / algo / algo_map[algo];
                    fs::path session_file = output_folder / "session.json";

                    if (fs::is_directory(output_folder))
                    {
                        if (!hasSessionFile(session_file.string()))
                        {
                            std::cout << "Adding session file: '" << session_file << "'" << std::endl;
                            sessions.add(session_file.string());
                        }
                    }
                    else
                    {
                        missing.push_back(output_folder);
                    }
                }

                for (const auto& miss : missing)
                {
                    std::cout << miss << " doesn't exist" << std::endl;
                }
            }

            ImGui::SameLine();

            if (ImGui::Button("Close"))
            {
                ImGui::CloseCurrentPopup();
                show_instruction = false;
            }

            if (show_instruction)
            {
                ImGui::BeginChild("InstructionChild", ImVec2(720, 300), true, ImGuiWindowFlags_HorizontalScrollbar);
                ImGui::Separator();

                ImGui::TextWrapped("Required folder structure:");

                ImGui::Spacing();

                ImGui::TextWrapped("Folders must follow the structure generated in benchmark-HDMapping-Orchestration (step 3):");
                ImGui::TextWrapped("https://github.com/MapsHD/benchmark-HDMapping-Orchestration");

                ImGui::Spacing();
                ImGui::Separator();

                ImGui::BulletText("chosen_folder/");
                ImGui::BulletText("  ct-icp/output_hdmapping-ct-icp/session.json");
                ImGui::BulletText("  glim/output_hdmapping-glim/session.json");
                ImGui::BulletText("  kiss-icp/output_hdmapping-kiss/session.json");
                ImGui::BulletText("  fast-lio/output_hdmapping-fast-lio/session.json");
                ImGui::BulletText("  ... (same pattern for other algorithms)");

                ImGui::Spacing();
                ImGui::EndChild();
            }

            ImGui::EndPopup();
        }
        if (!sessions.empty())
        {
            ImGui::Separator();

            const bool sessions_ready = loaded_sessions && sessions.allLoaded();
            const ImGuiTableFlags sessions_table_flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable;
            if (ImGui::BeginTable("Sessions", sessions_ready ? 7 : 1, sessions_table_flags))
            {
                ImGui::TableSetupColumn("Session", ImGuiTableColumnFlags_WidthStretch);
                if (sessions_ready)
                {
                    ImGui::TableSetupColumn("Visible", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Ground truth", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Gizmo", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Attach", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Color", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Edges", ImGuiTableColumnFlags_WidthFixed);
                }
                ImGui::TableHeadersRow();

                for (const SessionID id : sessions.ids())
                {
                    const std::string& path = sessions.at(id).session_file_name;
                    ImGui::PushID(static_cast<int>(id));
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    // The ID prefixes the label: edges and the loop closure window name sessions by it.
                    const std::string prefix = std::to_string(id) + ": ";
                    const float width =
                        ImGui::GetContentRegionAvail().x - ImGui::GetTreeNodeToLabelSpacing() - ImGui::CalcTextSize(prefix.c_str()).x;
                    const auto label = prefix + sessionPathLabel(path, width);
                    const bool details = ImGui::TreeNodeEx(
                        "details",
                        ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_FramePadding,
                        "%s",
                        label.c_str());
                    if (ImGui::IsItemHovered() && ImGui::BeginTooltip())
                    {
                        const float wrap_width = std::min(ImGui::GetFontSize() * 45.0f, ImGui::GetMainViewport()->WorkSize.x * 0.9f);
                        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + wrap_width);
                        ImGui::TextUnformatted(path.c_str());
                        ImGui::PopTextWrapPos();
                        ImGui::EndTooltip();
                    }
                    if (details)
                        ImGui::TextWrapped("%s", path.c_str());

                    if (sessions_ready)
                    {
                        auto& session = sessions.at(id);
                        auto& clouds = session.point_clouds_container.point_clouds;
                        if (details && !clouds.empty() && !clouds.front().local_trajectory.empty() &&
                            !clouds.back().local_trajectory.empty())
                            ImGui::TextWrapped(
                                "Timestamp range: <%.0f, %.0f>",
                                clouds.front().local_trajectory.front().timestamps.first,
                                clouds.back().local_trajectory.back().timestamps.first);

                        ImGui::TableSetColumnIndex(1);
                        ImGui::BeginDisabled(is_loop_closure_gui);
                        ImGui::Checkbox("##visible", &session.visible);
                        ImGui::EndDisabled();

                        ImGui::TableSetColumnIndex(2);
                        if (ImGui::RadioButton("##groundTruth", gt_session_id == id))
                            gt_session_id = old_gt_session_id == id ? InvalidSessionID : id;
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip("Select session as unmovable reference");

                        ImGui::TableSetColumnIndex(3);
                        ImGui::BeginDisabled(!session.visible || session.is_ground_truth || is_loop_closure_gui);
                        if (ImGui::RadioButton("##gizmo", gizmo_session_id == id))
                            gizmo_session_id = old_gizmo_session_id == id ? InvalidSessionID : id;
                        ImGui::EndDisabled();
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Move this session with the gizmo. Keys rotate it by 1 deg, with Alt 0.1 deg (click the 3D view first):\n"
                                "up/down arrow: X, right/left arrow: Y, page up/down: Z\n"
                                "(orthographic view: only the axis it looks along, like the mouse gizmo)");

                        ImGui::TableSetColumnIndex(4);
                        ImGui::BeginDisabled(
                            gizmo_session_id == InvalidSessionID || gizmo_session_id == id || session.is_ground_truth ||
                            gizmo_all_sessions);
                        bool attached = gizmo_attached_sessions.contains(id);
                        if (ImGui::Checkbox("##attach", &attached))
                        {
                            if (attached)
                                gizmo_attached_sessions.insert(id);
                            else
                                gizmo_attached_sessions.erase(id);
                        }
                        ImGui::EndDisabled();
                        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                            ImGui::SetTooltip("Session follows the gizmo session when it is moved");

                        ImGui::TableSetColumnIndex(5);
                        ImGui::BeginDisabled(!session.visible);
                        ImGui::ColorEdit3("##color", session.render_color, ImGuiColorEditFlags_NoInputs);
                        ImGui::EndDisabled();
                        for (auto& pc : clouds)
                        {
                            std::copy_n(session.render_color, 3, pc.traj_color);
                            std::copy_n(session.render_color, 3, pc.render_color);
                        }

                        ImGui::TableSetColumnIndex(6);
                        // Edges of this session by the session at their other end (its own ID: both ends here).
                        std::map<SessionID, int> edges_per_session;
                        int edge_count = 0;
                        for (const Edge& e : edges)
                        {
                            if (e.session_id_from != id && e.session_id_to != id)
                                continue;
                            edges_per_session[e.session_id_from == id ? e.session_id_to : e.session_id_from]++;
                            edge_count++;
                        }
                        ImGui::Text("%d", edge_count);
                        if (ImGui::IsItemHovered() && ImGui::BeginTooltip())
                        {
                            ImGui::TextUnformatted("Edges that start or end in this session");
                            for (const auto& [other_id, count] : edges_per_session)
                            {
                                if (other_id == id)
                                    ImGui::Text("within this session: %d", count);
                                else
                                {
                                    ImGui::TextUnformatted("to session ");
                                    ImGui::SameLine(0.0f, 0.0f);
                                    textSessionId(sessions, other_id);
                                    ImGui::SameLine(0.0f, 0.0f);
                                    ImGui::Text(": %d", count);
                                }
                            }
                            ImGui::EndTooltip();
                        }
                    }
                    ImGui::PopID();
                }
                ImGui::EndTable();
            }

            if (sessions_ready)
            {
                if ((old_gt_session_id != gt_session_id) || (old_gizmo_session_id != gizmo_session_id))
                {
                    for (const SessionID id : sessions.loadedIds())
                    {
                        sessions.at(id).is_ground_truth = (id == gt_session_id);
                        sessions.at(id).is_gizmo = (id == gizmo_session_id);
                    }

                    // set rotation center to gizmo
                    if (sessions.isLoaded(gizmo_session_id) && sessions.at(gizmo_session_id).point_clouds_container.point_clouds.size() > 0)
                    {
                        setNewRotationCenter(sessions.at(gizmo_session_id).point_clouds_container.point_clouds[0].m_pose.translation());
                    }
                    old_gt_session_id = gt_session_id;
                    old_gizmo_session_id = gizmo_session_id;
                }
            }

            ImGui::BeginDisabled((sessions.size() < 2) || (gizmo_session_id == InvalidSessionID));
            {
                ImGui::Checkbox("Gizmo all sessions", &gizmo_all_sessions);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Gizmo will move all sessions except ground truth one");
            }
            ImGui::EndDisabled();

            if (sessions_ready && gizmo_session_id != InvalidSessionID)
            {
                Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
                const bool picking_turned_on = gizmo_pivot.gui(
                    gizmo_pivot.world(sessions, gizmo_session_id),
                    section_tool.open,
                    section_tool.clipPlanes(clip_planes) > 0,
                    section_tool.gizmoActive());
                // One left-click picking tool at a time; stopping the measure tool resets the cursor.
                if (picking_turned_on && measure_tool.isPicking())
                {
                    measure_tool.stopPicking();
                    SetMouseCursor(MOUSE_CURSOR_CROSSHAIR);
                }
            }

            ImGui::Separator();

            ImGui::NewLine();

            if (sessions.allLoaded())
            {
                number_visible_sessions = 0;

                bool first_session_found = false;
                visible_sessions = {};
                for (const SessionID id : sessions.ids())
                {
                    if (sessions.at(id).visible)
                    {
                        visible_sessions.emplace(id);
                        number_visible_sessions++;
                        if (!first_session_found)
                        {
                            first_session_id = id;
                            second_session_id = id;
                            first_session_found = true;
                        }
                        else
                        {
                            second_session_id = id;
                        }
                    }
                }

                if (!is_loop_closure_gui && loaded_sessions)
                {
                    static int nr_iter = 100;
                    ImGui::PushItemWidth(ImGuiNumberWidth);
                    ImGui::InputInt("Number of iterations", &nr_iter);
                    if (nr_iter < 1)
                        nr_iter = 1;

                    ImGui::InputDouble("Motion Model Weight (1 sigma m): position x [px]", &motion_model_weights.px, 0.0, 0.0, "%.3f");
                    ImGui::InputDouble("Motion Model Weight (1 sigma m): position y [py]", &motion_model_weights.py, 0.0, 0.0, "%.3f");
                    ImGui::InputDouble("Motion Model Weight (1 sigma m): position z [pz]", &motion_model_weights.pz, 0.0, 0.0, "%.3f");
                    ImGui::InputDouble(
                        "Motion Model Weight (1 sigma degree): orientation om [om]", &motion_model_weights.om, 0.0, 0.0, "%.3f");
                    ImGui::InputDouble(
                        "Motion Model Weight (1 sigma degree): orientation fi [fi]", &motion_model_weights.fi, 0.0, 0.0, "%.3f");
                    ImGui::InputDouble(
                        "Motion Model Weight (1 sigma degree): orientation ka [ka]", &motion_model_weights.ka, 0.0, 0.0, "%.3f");

                    std::string bn = "Optimize (number of iterations: " + std::to_string(nr_iter) + ")";

                    if (ImGui::Button(bn.c_str()))
                    {
                        pushUndo("Optimize");
                        for (int i = 0; i < nr_iter; i++)
                        {
                            std::cout << "Iteration [" << i + 1 << "] of: " << nr_iter << std::endl;
                            optimize(sessions, edges, project_control_points, motion_model_weights);
                        }
                        optimized = true;
                        warnControlPointOutliers();
                    }

                    // if (optimized)
                    //{
                    ImGui::SameLine();
                    if (ImGui::Button("Revert"))
                    {
                        pushUndo("Revert");
                        revert(sessions);
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Save results"))
                        save_results(sessions);
                    ImGui::SameLine();
                    if (ImGui::Button("Revert to initial"))
                    {
                        pushUndo("Revert to initial");
                        revert_to_initial(sessions);
                    }
                    //}
                    ImGui::SameLine();
                    undoRedoButtons();

                    if (ImGui::Button("Generate loop closures"))
                    {
                        pushUndo("Generate loop closures");
                        generate_loop_closures(sessions, edges);
                    }
                    ImGui::SameLine();
                    ImGui::Text("(number of edges: %zu)", edges.size());

                    if (ImGui::Button("ICP all edges"))
                    {
                        pushUndo("ICP all edges");
                        start_icp_all_edges(search_radius);
                    }
                    ImGui::SameLine();
                    ImGui::InputDouble("search_radius", &search_radius);
                    ImGui::PopItemWidth();
                    if (search_radius < 0.01)
                        search_radius = 0.01;
                }
            }
        }
    }

    ImGui::End();
}

void display()
{
    syncSessionRenderers(sessions);

    {
        Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
        setSessionClipPlanes(clip_planes, section_tool.clipPlanes(clip_planes));
    }

    ImGuiIO& io = ImGui::GetIO();
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());

    ClearBackground(ColorFromNormalized(Vector4{ bg_color.x * bg_color.w, bg_color.y * bg_color.w, bg_color.z * bg_color.w, bg_color.w }));
    rlEnableDepthTest();

    rlMatrixMode(RL_PROJECTION);
    rlLoadIdentity();
    float ratio = float(io.DisplaySize.x) / float(io.DisplaySize.y);

    updateCameraTransition();

    viewLocal = Eigen::Affine3f::Identity();

    if (!is_ortho)
    {
        reshape((int)io.DisplaySize.x, (int)io.DisplaySize.y);

        if (is_loop_closure_gui && sessions.isLoaded(first_session_id))
        {
            // sessions.at(first_session_id).point_clouds_container.point_clouds.at(index_loop_closure_source).render(false,
            // observation_picking, viewer_decmiate_point_cloud, false, false, false, false, false, false, false, false, false, false,
            // false, false, 100000);
            // sessions.at(second_session_id).point_clouds_container.point_clouds.at(index_loop_closure_target).render(false,
            // observation_picking, viewer_decmiate_point_cloud, false, false, false, false, false, false, false, false, false, false,
            // false, false, 100000);

            if (index_loop_closure_source >= 0 &&
                index_loop_closure_source < (int)sessions.at(first_session_id).point_clouds_container.point_clouds.size())
            {
                if (update_rotation_center)
                {
                    rotation_center.x() = sessions.at(first_session_id)
                                              .point_clouds_container.point_clouds[index_loop_closure_source]
                                              .m_pose.translation()
                                              .x();
                    rotation_center.y() = sessions.at(first_session_id)
                                              .point_clouds_container.point_clouds[index_loop_closure_source]
                                              .m_pose.translation()
                                              .y();
                    rotation_center.z() = sessions.at(first_session_id)
                                              .point_clouds_container.point_clouds[index_loop_closure_source]
                                              .m_pose.translation()
                                              .z();
                }
            }

            if (manipulate_active_edge)
            {
                if (edges.size() > 0)
                {
                    int index_src = edges[index_active_edge].index_from;
                    Eigen::Affine3d m_src =
                        sessions.at(edges[index_active_edge].session_id_from).point_clouds_container.point_clouds.at(index_src).m_pose;

                    if (update_rotation_center)
                    {
                        rotation_center.x() = m_src(0, 3);
                        rotation_center.y() = m_src(1, 3);
                        rotation_center.z() = m_src(2, 3);
                    }
                }
            }

            /*if (session.pose_graph_loop_closure.manipulate_active_edge)
            {
                if (session.pose_graph_loop_closure.edges.size() > 0)
                {
                    if (session.pose_graph_loop_closure.index_active_edge < session.pose_graph_loop_closure.edges.size())
                    {
                        rotation_center.x() =
            session.point_clouds_container.point_clouds[session.pose_graph_loop_closure.edges[session.pose_graph_loop_closure.index_active_edge].index_from].m_pose(0,
            3); rotation_center.y() =
            session.point_clouds_container.point_clouds[session.pose_graph_loop_closure.edges[session.pose_graph_loop_closure.index_active_edge].index_from].m_pose(1,
            3); rotation_center.z() =
            session.point_clouds_container.point_clouds[session.pose_graph_loop_closure.edges[session.pose_graph_loop_closure.index_active_edge].index_from].m_pose(2,
            3);
                    }
                }
            }*/
        }

        viewLocal.translate(rotation_center);

        viewLocal.translate(Eigen::Vector3f(translate_x, translate_y, translate_z));
        if (!lock_z)
            viewLocal.rotate(Eigen::AngleAxisf(rotate_x * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
        else
            viewLocal.rotate(Eigen::AngleAxisf(-90.0 * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
        viewLocal.rotate(Eigen::AngleAxisf(rotate_y * DEG_TO_RAD, Eigen::Vector3f::UnitZ()));

        viewLocal.translate(-rotation_center);

        rlMultMatrixf(viewLocal.matrix().data());
    }
    else
        updateOrthoView();
    captureFrameMatrices();

    showAxes();
    drawIntersectionGrids(sessions);

    if (is_loop_closure_candidates_gui && !is_loop_closure_gui)
    {
        // Magenta; the candidate picked with "Show" is white.
        rlBegin(RL_LINES);
        for (int i = 0; i < (int)loop_closure_candidates.size(); i++)
        {
            const auto& c = loop_closure_candidates[i];
            if (!isCandidateValid(c))
                continue;
            if (i == index_shown_candidate)
                color3f(1.0f, 1.0f, 1.0f);
            else
                color3f(1.0f, 0.0f, 1.0f);
            const auto v1 = sessions.at(c.session_id_from).point_clouds_container.point_clouds[c.index_from].m_pose.translation();
            const auto v2 = sessions.at(c.session_id_to).point_clouds_container.point_clouds[c.index_to].m_pose.translation();
            rlVertex3f(v1.x(), v1.y(), v1.z());
            rlVertex3f(v2.x(), v2.y(), v2.z());
        }
        rlEnd();
    }

    if (is_loop_closure_gui && sessions.isLoaded(first_session_id) && sessions.isLoaded(second_session_id))
    {
        std::vector<PosedScan> scans;
        // Scan `center` of the session and its num_edge_extended_before/after neighbours, moved by `motion`.
        const auto add_scans =
            [&](SessionID session, int center, const Eigen::Affine3d& motion, std::optional<std::array<float, 3>> color = std::nullopt)
        {
            const auto& point_clouds = sessions.at(session).point_clouds_container.point_clouds;
            for (int i = center - num_edge_extended_before; i <= center + num_edge_extended_after; i++)
            {
                if (i >= 0 && i < static_cast<int>(point_clouds.size()))
                    scans.push_back({ session, i, motion * point_clouds[i].m_pose, color });
            }
        };
        // Two clouds of one session would have the same color: the target one gets the complement of the session's
        // color, or orange where the complement is too close to it (greys).
        const auto target_color = [&](SessionID session_from, SessionID session_to) -> std::optional<std::array<float, 3>>
        {
            if (loop_closure_target_color || session_from != session_to)
                return loop_closure_target_color;
            const float* c = sessions.at(session_to).render_color;
            const std::array<float, 3> complement{ 1.0f - c[0], 1.0f - c[1], 1.0f - c[2] };
            const float contrast =
                std::max({ std::abs(complement[0] - c[0]), std::abs(complement[1] - c[1]), std::abs(complement[2] - c[2]) });
            return contrast < 0.4f ? std::array<float, 3>{ 1.0f, 0.5f, 0.0f } : complement;
        };

        if (!manipulate_active_edge)
        {
            add_scans(first_session_id, index_loop_closure_source, Eigen::Affine3d::Identity());
            add_scans(
                second_session_id,
                index_loop_closure_target,
                Eigen::Affine3d::Identity(),
                target_color(first_session_id, second_session_id));
        }
        else if (!edges.empty())
        {
            // The active edge's own sessions, not the first/second_session_id globals: those
            // are re-synced every frame by settings_gui()'s visibility loop for the "pick two
            // sessions for a new edge" UI, independent of which edge is active here, so they can
            // (and do) drift from this edge's actual sessions and index into the wrong one.
            const Edge& edge = edges[index_active_edge];
            const auto& scans_from = sessions.at(edge.session_id_from).point_clouds_container.point_clouds;
            const auto& scans_to = sessions.at(edge.session_id_to).point_clouds_container.point_clouds;

            const Eigen::Affine3d m_src = scans_from.at(edge.index_from).m_pose;
            const Eigen::Affine3d m_trg = m_src * affine_matrix_from_pose_tait_bryan(edge.relative_pose_tb);

            add_scans(edge.session_id_from, index_loop_closure_source, m_src * scans_from.at(index_loop_closure_source).m_pose.inverse());
            add_scans(
                edge.session_id_to,
                index_loop_closure_target,
                m_trg * scans_to.at(index_loop_closure_target).m_pose.inverse(),
                target_color(edge.session_id_from, edge.session_id_to));
        }
        renderScansAtPoses(scans, viewer_reduce_rendered_trajectory);

        // sessions.at(first_session_id).point_clouds_container.render();

        beginLineStrip();
        for (auto& pc : sessions.at(first_session_id).point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            lineStripVertex3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3));
        }
        endLineStrip();

        int i = 0;
        for (auto& pc : sessions.at(first_session_id).point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            labelPos3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3) + 0.1);
            labelText(std::to_string(i).c_str());
            i++;
        }

        beginLineStrip();
        for (auto& pc : sessions.at(second_session_id).point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            lineStripVertex3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3));
        }
        endLineStrip();

        i = 0;
        for (auto& pc : sessions.at(second_session_id).point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            labelPos3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3) + 0.1);
            labelText(std::to_string(i).c_str());
            i++;
        }

        for (const SessionID id : sessions.loadedIds())
        {
            const Session& session = sessions.at(id);
            for (size_t j = 0; j < session.pose_graph_loop_closure.edges.size(); j++)
            {
                int index_src = session.pose_graph_loop_closure.edges[j].index_from;
                int index_trg = session.pose_graph_loop_closure.edges[j].index_to;

                color3f(0.0f, 0.0f, 1.0f);
                rlBegin(RL_LINES);
                auto v1 = session.point_clouds_container.point_clouds.at(index_src).m_pose.translation();
                auto v2 = session.point_clouds_container.point_clouds.at(index_trg).m_pose.translation();
                rlVertex3f(v1.x(), v1.y(), v1.z());
                rlVertex3f(v2.x(), v2.y(), v2.z());

                rlVertex3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5);
                rlVertex3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5 + 10);
                rlEnd();

                labelPos3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5 + 10 + 0.1);
                labelText(std::to_string(j).c_str());
            }
        }

        for (size_t i = 0; i < edges.size(); i++)
        {
            if (!edges[i].is_valid || !sessions.isLoaded(edges[i].session_id_from) || !sessions.isLoaded(edges[i].session_id_to))
                continue;
            int index_src = edges[i].index_from;
            int index_trg = edges[i].index_to;

            SessionID index_session_from = edges[i].session_id_from;
            SessionID index_session_to = edges[i].session_id_to;

            if (sessions.at(index_session_from).is_ground_truth || sessions.at(index_session_to).is_ground_truth)
                color3f(0.0f, 1.0f, 1.0f);
            else
                color3f(1.0f, 1.0f, 0.0f);

            rlBegin(RL_LINES);
            auto v1 = sessions.at(index_session_from).point_clouds_container.point_clouds.at(index_src).m_pose.translation();
            auto v2 = sessions.at(index_session_to).point_clouds_container.point_clouds.at(index_trg).m_pose.translation();
            rlVertex3f(v1.x(), v1.y(), v1.z());
            rlVertex3f(v2.x(), v2.y(), v2.z());

            rlVertex3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5);
            rlVertex3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5 + 10);
            rlEnd();

            labelPos3f((v1.x() + v2.x()) * 0.5, (v1.y() + v2.y()) * 0.5, (v1.z() + v2.z()) * 0.5 + 10 + 0.1);
            labelText(std::to_string(i).c_str());
        }
    }
    else
    {
        renderSessionClouds(session_drag_preview_poses, viewer_decimate_point_cloud);

        for (const SessionID session_id : sessions.loadedIds())
        {
            Session& session = sessions.at(session_id);
            if (session.visible)
            {
                if (session_drag_preview_poses.contains(session_id))
                {
                    const auto& point_clouds = session.point_clouds_container.point_clouds;
                    for (size_t j = 0; j < point_clouds.size(); j++)
                        renderScanTrajectory(
                            session_id, static_cast<int>(j), viewer_reduce_rendered_trajectory, point_clouds[j].render_color);
                }
                else
                {
                    renderSessionTrajectories(session_id, viewer_reduce_rendered_trajectory);
                }
                const auto preview = session_drag_preview_poses.find(session_id);
                renderSessionConstraintEllipsoids(session, preview == session_drag_preview_poses.end() ? nullptr : &preview->second);
                renderGroundControlPoints(session.ground_control_points, session.point_clouds_container);
                renderControlPoints(session.control_points, session.point_clouds_container);

                ////
                int index_point_clouds = -1;
                int index_local_trajectory = -1;
                bool found = false;
                for (size_t a = 0; a < session.point_clouds_container.point_clouds.size() && !found; a++)
                {
                    for (size_t b = 0; b < session.point_clouds_container.point_clouds[a].local_trajectory.size(); b++)
                    {
                        if (session.point_clouds_container.point_clouds[a].local_trajectory[b].timestamps.first > time_stamp_offset)
                        {
                            if (!found)
                            {
                                found = true;
                                index_point_clouds = a;
                                index_local_trajectory = b;
                                break;
                            }
                        }
                    }
                }

                if (index_point_clouds != -1 && index_local_trajectory != -1)
                {
                    if (index_local_trajectory < session.point_clouds_container.point_clouds[index_point_clouds].local_trajectory.size())
                    {
                        color3f(
                            session.point_clouds_container.point_clouds[index_point_clouds].render_color[0],
                            session.point_clouds_container.point_clouds[index_point_clouds].render_color[1],
                            session.point_clouds_container.point_clouds[index_point_clouds].render_color[2]);
                        rlBegin(RL_LINES);

                        auto m1 = session.point_clouds_container.point_clouds[index_point_clouds].m_pose;
                        auto m2 =
                            session.point_clouds_container.point_clouds[index_point_clouds].local_trajectory[index_local_trajectory].m_pose;

                        auto v1 = (m1 * m2).translation();

                        rlVertex3f(v1.x() - 5.0, v1.y(), v1.z());
                        rlVertex3f(v1.x() + 5.0, v1.y(), v1.z());

                        rlVertex3f(v1.x(), v1.y() - 5.0, v1.z());
                        rlVertex3f(v1.x(), v1.y() + 5.0, v1.z());

                        rlVertex3f(v1.x(), v1.y(), v1.z() - 5.0);
                        rlVertex3f(v1.x(), v1.y(), v1.z() + 5.0);

                        rlEnd();
                    }
                }
            }
        }
    }

    {
        renderProjectControlPoints(project_control_points, sessions);
        if (const auto picked = control_points_window.pickedWorld(sessions))
            DrawSphere(
                Vector3{ static_cast<float>(picked->x()), static_cast<float>(picked->y()), static_cast<float>(picked->z()) },
                0.05f,
                YELLOW);
        control_points_window.drawHovered(project_control_points, sessions);
    }
    measure_tool.draw3D();

    rlImGuiBegin();

    ShowMainDockSpace();

    // Before the loop closure check: opening loop closure clears the gizmo session, which also stops pivot picking.
    gizmo_pivot.validate(sessions, gizmo_session_id, gizmo_all_sessions);
    gizmo_hovered = false;

    if (!is_loop_closure_gui)
    {
        const bool session_gizmo = sessions.isLoaded(gizmo_session_id) && sessions.at(gizmo_session_id).is_gizmo &&
            !sessions.at(gizmo_session_id).is_ground_truth && !sessions.at(gizmo_session_id).point_clouds_container.point_clouds.empty();

        // While a section plane has its gizmo, the session gizmo is hidden so the two don't compete for the same drag.
        if (session_gizmo && !section_tool.gizmoActive())
        {
            // Gizmo frame: the pivot with world axes, rounded to float as m_gizmo stores it, so an untouched gizmo
            // gives exactly delta = identity below.
            Eigen::Affine3d pivot_frame = Eigen::Affine3d::Identity();
            pivot_frame.translation() = gizmo_pivot.world(sessions, gizmo_session_id).cast<float>().cast<double>();

            // Not while dragging: m_gizmo then holds ImGuizmo's in-progress result, and the sessions' m_pose (so the
            // pivot) stay as they were when the drag started (see session_drag_preview_poses).
            Eigen::Map<Eigen::Matrix4f> gizmo_map(m_gizmo);
            if (session_drag_preview_poses.empty())
                gizmo_map = pivot_frame.matrix().cast<float>();
            const bool key_rotating = rotateGizmoWithKeys(gizmo_map);

            // While a left click picks a point, the gizmo is drawn disabled (grey) and never drags.
            const bool gizmo_enabled = !pointPickingActive();
            ImGuizmo::BeginFrame();
            ImGuizmo::Enable(gizmo_enabled);
            ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);

            if (!is_ortho)
            {
                float projection[16];
                getProjectionMatrix(projection);

                float modelview[16];
                getModelviewMatrix(modelview);

                ImGuizmo::Manipulate(
                    modelview,
                    projection,
                    ImGuizmo::TRANSLATE | ImGuizmo::ROTATE_Z | ImGuizmo::ROTATE_X | ImGuizmo::ROTATE_Y,
                    ImGuizmo::WORLD,
                    m_gizmo,
                    NULL);
            }
            else
                ImGuizmo::Manipulate(
                    m_ortho_gizmo_view, m_ortho_projection, raylib_widgets::orthoGizmoOperation(camera), ImGuizmo::WORLD, m_gizmo, NULL);

            const bool dragging = ImGuizmo::IsUsing() || key_rotating;
            gizmo_hovered = gizmo_enabled && ImGuizmo::IsOver();

            // World-frame motion of the gizmo. Applied on the left of a scan's pose, it moves the scan as if attached
            // to the gizmo, so rotations turn about the pivot.
            const Eigen::Affine3d delta = Eigen::Affine3d(gizmo_map.cast<double>()) * pivot_frame.inverse();

            // One undo step per drag, taken before the first session is committed below.
            if (!dragging && !session_drag_preview_poses.empty() && delta.matrix() != Eigen::Matrix4d::Identity())
                pushUndo("Move sessions");

            // Moves the gizmo session and the ones attached to it, or with "Gizmo all sessions" every session; never
            // ground truth.
            for (const SessionID i : sessions.loadedIds())
            {
                const auto& point_clouds = sessions.at(i).point_clouds_container.point_clouds;
                const bool moved = i == gizmo_session_id ||
                    (!sessions.at(i).is_ground_truth && (gizmo_all_sessions || gizmo_attached_sessions.contains(i)));
                if (!moved || point_clouds.empty())
                    continue;

                // Computed every frame (cheap, CPU-only) but only written into the session data model -- which is
                // what triggers ScanRenderer's GPU re-upload -- once the drag ends.
                std::vector<Eigen::Affine3d> candidate_poses;
                candidate_poses.reserve(point_clouds.size());
                for (const auto& pc : point_clouds)
                    candidate_poses.push_back(delta * pc.m_pose);

                if (dragging)
                {
                    // Actively being dragged: leave the session's pose untouched; the render loop draws this
                    // session's preview from this entry instead.
                    session_drag_preview_poses[i] = std::move(candidate_poses);
                }
                else if (session_drag_preview_poses.erase(i) > 0)
                {
                    // Drag just ended: commit the final pose for real, exactly once -- the only frame this
                    // session's GPU buffers actually get rebuilt.
                    setScanPoses(sessions.at(i), candidate_poses);

                    if (delta.matrix() != Eigen::Matrix4d::Identity())
                    {
                        measure_tool.clear();
                    }
                }
                // else: the gizmo is only shown, not dragged -- no per-frame GPU churn.
            }
        }
        else
        {
            // No session gizmo drawn: drop a drag preview that would otherwise stay on screen.
            session_drag_preview_poses.clear();
        }
    }
    else // if (is_loop_closure_gui)
    {
        // ImGuizmo -----------------------------------------------
        if (edge_gizmo && edges.size() > 0)
        {
            ImGuizmo::BeginFrame();
            ImGuizmo::Enable(true);
            ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);

            if (!is_ortho)
            {
                float projection[16];
                getProjectionMatrix(projection);

                float modelview[16];
                getModelviewMatrix(modelview);

                ImGuizmo::Manipulate(
                    &modelview[0],
                    &projection[0],
                    ImGuizmo::TRANSLATE | ImGuizmo::ROTATE_Z | ImGuizmo::ROTATE_X | ImGuizmo::ROTATE_Y,
                    ImGuizmo::WORLD,
                    m_gizmo,
                    NULL);
            }
            else
                ImGuizmo::Manipulate(
                    m_ortho_gizmo_view, m_ortho_projection, raylib_widgets::orthoGizmoOperation(camera), ImGuizmo::WORLD, m_gizmo, NULL);
            gizmo_hovered = ImGuizmo::IsOver();

            Eigen::Affine3d m_g = Eigen::Affine3d::Identity();

            m_g.matrix() = Eigen::Map<const Eigen::Matrix4f>(m_gizmo).cast<double>();

            // One undo step per drag: the state from when the drag started, kept until the drag ends and dropped if
            // the edge did not move.
            static std::optional<Step3Memento> edge_drag_start;
            if (ImGuizmo::IsUsing() && !edge_drag_start)
                edge_drag_start = captureState();

            const int& index_src = edges[index_active_edge].index_from;

            const Eigen::Affine3d& m_src =
                sessions.at(edges[index_active_edge].session_id_from).point_clouds_container.point_clouds.at(index_src).m_pose;
            edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_src.inverse() * m_g);

            if (!ImGuizmo::IsUsing() && edge_drag_start)
            {
                const bool same_edges = edge_drag_start->edges.size() == edges.size();
                const TaitBryanPose& after = edges[index_active_edge].relative_pose_tb;
                const TaitBryanPose& before = same_edges ? edge_drag_start->edges[index_active_edge].relative_pose_tb : after;
                if (before.px != after.px || before.py != after.py || before.pz != after.pz || before.om != after.om ||
                    before.fi != after.fi || before.ka != after.ka)
                    undo_stack.push(std::move(*edge_drag_start), "Move edge");
                edge_drag_start.reset();
            }
        }
    }

    // Keys 1-9 set point_size, which the sessions' point clouds don't read by themselves
    const int point_size_before_keys = point_size;
    view_kbd_shortcuts();
    if (point_size != point_size_before_keys)
        applyPointSizeToSessions();

    // The shortcuts below edit or replace the edges and sessions that "ICP all edges" is working on.
    if (!icp_all_edges_run.running)
    {
        if (IsFileDropped())
            loadDroppedFiles();

        if (raylib_widgets::isSettingsShortcutPressed())
            is_settings_gui = !is_settings_gui;

        // No synthetic key/modifier release after handling a shortcut here:
        // rlImGui only forwards modifier edges, so a faked Ctrl release is never
        // undone while Ctrl stays held, and the next key press falls through to
        // the plain-key view shortcuts (e.g. Ctrl+R, R -> camera "Right" preset).
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_A, false))
            addSession();

        if (!sessions.empty() && !loaded_sessions)
            if (io.KeyCtrl && io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_L, false))
                loadSessions();

        // Same enable rule as the "Manual Loop Closure" menu item; closing is always allowed.
        if (is_loop_closure_gui || number_visible_sessions == 1 || number_visible_sessions == 2)
            if (io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_L, false))
                is_loop_closure_gui = !is_loop_closure_gui;

        // Same enable rule as the "Measure distance" menu item.
        if (!is_loop_closure_gui && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_M, false))
            measure_tool.open = !measure_tool.open;

        // Ctrl+G: bring the rotation center to the gizmo (session or edge gizmo, both kept in m_gizmo).
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_G, false))
        {
            const std::vector<SessionID> loaded = sessions.loadedIds();
            const bool session_gizmo_visible = std::any_of(
                loaded.begin(),
                loaded.end(),
                [](SessionID id)
                {
                    const Session& s = sessions.at(id);
                    return s.is_gizmo && !s.is_ground_truth && !s.point_clouds_container.point_clouds.empty();
                });
            if (session_gizmo_visible || (edge_gizmo && !edges.empty()))
                setNewRotationCenter(Eigen::Map<const Eigen::Matrix4f>(m_gizmo).block<3, 1>(0, 3).cast<double>());
        }

        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false))
            openProject();

        // A focused text field has its own Ctrl+Z.
        if (io.KeyCtrl && !io.WantTextInput)
        {
            if (ImGui::IsKeyPressed(ImGuiKey_Y, false) || (io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false)))
                redo();
            else if (ImGui::IsKeyPressed(ImGuiKey_Z, false))
                undo();
        }

        if (!sessions.empty())
            if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D, false))
                remove_gui = true;

        // Loop closure view: a random color for the target cloud only; the sessions keep their colors (Settings).
        if (is_loop_closure_gui && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_R, false))
            loop_closure_target_color = { float(rand() % 255) / 255.0f, float(rand() % 255) / 255.0f, float(rand() % 255) / 255.0f };
        else if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_R, false)) // random colors per session
        {
            for (const SessionID id : sessions.loadedIds())
            {
                Session& session = sessions.at(id);
                session.render_color[0] = float(rand() % 255) / 255.0f;
                session.render_color[1] = float(rand() % 255) / 255.0f;
                session.render_color[2] = float(rand() % 255) / 255.0f;

                for (auto& pc : session.point_clouds_container.point_clouds)
                {
                    pc.traj_color[0] = session.render_color[0];
                    pc.traj_color[1] = session.render_color[1];
                    pc.traj_color[2] = session.render_color[2];
                    pc.render_color[0] = session.render_color[0];
                    pc.render_color[1] = session.render_color[1];
                    pc.render_color[2] = session.render_color[2];
                }
            }
        }

        if (sessions.anyLoaded())
            if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
            {
                if (io.KeyShift)
                    saveProjectAs();
                else
                    saveProject();
            }
    }

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("File"))
        {
            if (ImGui::MenuItem("Open project", SHORTCUT_CTRL "+O"))
                openProject();
            if (ImGui::MenuItem("Save project", SHORTCUT_CTRL "+S", nullptr, !sessions.empty()))
                saveProject();
            if (ImGui::MenuItem("Save project as...", SHORTCUT_CTRL "+Shift+S", nullptr, !sessions.empty()))
                saveProjectAs();
            if (ImGui::IsItemHovered() && !project_file_name.empty())
                ImGui::SetTooltip("Current project: %s", project_file_name.c_str());

            ImGui::Separator();

            if (ImGui::MenuItem("Add session(s)", SHORTCUT_CTRL "+A"))
                addSession();
            if (ImGui::MenuItem("Remove session(s)", SHORTCUT_CTRL "+D", nullptr, !sessions.empty()))
                remove_gui = true;

            if (ImGui::MenuItem("Load sessions", SHORTCUT_CTRL "+Shift+L", nullptr, !sessions.empty() && !loaded_sessions))
                loadSessions();

            ImGui::Separator();
            if (ImGui::MenuItem("Save session poses", nullptr, nullptr, loaded_sessions && sessions.anyLoaded()))
                save_results(sessions);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Overwrite the poses file of every session except ground truth");

            if (ImGui::BeginMenu("Export trajectory as TUM", loaded_sessions && sessions.anyLoaded()))
            {
                for (const SessionID id : sessions.loadedIds())
                {
                    const Session& session = sessions.at(id);
                    // A point cloud session has no trajectory, only its scan pose
                    if (Session::is_point_cloud_file(session.session_file_name))
                        continue;

                    const fs::path session_path(session.session_file_name);
                    const std::string folder_name = session_path.parent_path().filename().string();
                    const std::string label = folder_name + "/" + session_path.filename().string() + "##tum" + std::to_string(id);
                    if (ImGui::MenuItem(label.c_str()))
                    {
                        const std::string output_file_name = mandeye::fd::SaveFileDialog(
                            "Export trajectory as TUM", mandeye::fd::Tum_filter, ".txt", folder_name + "_trajectory_tum.txt");
                        if (!output_file_name.empty() && !save_session_trajectory_as_tum(session, output_file_name))
                            pfd::message("Export failed", "Could not write '" + output_file_name + "'", pfd::choice::ok, pfd::icon::error);
                    }
                }
                ImGui::EndMenu();
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Save the current poses of one session as a TUM trajectory (t[s] x y z qx qy qz qw)");

            if (ImGui::MenuItem("Export GCPs and CPs (CSV)", nullptr, nullptr, !project_control_points.empty()))
                ControlPointsWindow::exportCsv(project_control_points, sessions);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("The project's GCPs and CPs in ENU and WGS84, with the RMS residual of their links");

            if (ImGui::MenuItem("Save all point clouds as single LAZ", nullptr, nullptr, loaded_sessions && sessions.anyLoaded()))
            {
                const std::string output_file_name = mandeye::fd::SaveFileDialog(
                    "Save all point clouds as single LAZ", mandeye::fd::LAS_LAZ_filter, ".laz", "all_sessions.laz");
                if (!output_file_name.empty())
                {
                    const bool saved = sessions.withLoadedVector(
                        [&](std::vector<Session>& loaded)
                        {
                            return save_all_sessions_to_las(loaded, output_file_name, rgb_colors);
                        });
                    if (saved)
                        std::cout << "Saved: " << output_file_name << std::endl;
                    else
                        pfd::message("Export failed", "Could not write '" + output_file_name + "'", pfd::choice::ok, pfd::icon::error);
                }
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Merge the visible scans of all visible sessions, with their current poses, into one las/laz file.\n"
                    "point_source_ID = session position in the list. Points are written as loaded: with 'Downsample during load' on,\n"
                    "the file is downsampled too.");

            const bool georeferenced = project_control_points.georeference.is_set;
            if (ImGui::BeginMenu("Save all point clouds as single LAZ in", loaded_sessions && sessions.anyLoaded() && georeferenced))
            {
                // Same CRSs and geoids as step 2's "Save metascan points in".
                // The chosen geoid is part of the georeference, saved in the project.
                static const std::vector<std::string> geoids = GNSS::get_available_geoids();
                std::string& selected_geoid = project_control_points.georeference.geoid;
                for (const auto& geoid : geoids)
                    if (ImGui::MenuItem(("Set geoid to " + geoid).c_str(), nullptr, selected_geoid == geoid) && selected_geoid != geoid)
                    {
                        pushUndo("Set geoid");
                        selected_geoid = geoid;
                    }
                ImGui::Separator();
                for (const auto& crt : CRTs::SupportedCRTs)
                {
                    if (ImGui::MenuItem((crt + " (PROJ)").c_str()))
                    {
                        const std::string output_file_name = mandeye::fd::SaveFileDialog(
                            "Save all point clouds as single LAZ", mandeye::fd::LAS_LAZ_filter, ".laz", "all_sessions_" + crt + ".laz");
                        if (!output_file_name.empty() &&
                            !qgis_export::savePointCloudsInCrs(
                                output_file_name, sessions, project_control_points.georeference, crt, rgb_colors))
                            pfd::message(
                                "Export failed",
                                "Could not write '" + output_file_name + "', see the log.",
                                pfd::choice::ok,
                                pfd::icon::error);
                    }
                }
                ImGui::EndMenu();
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "As 'Save all point clouds as single LAZ', in a projected CRS using the project's georeference (see Tools >\n"
                    "Ground control points). The CRS is written to the file, so QGIS places it. Heights: ellipsoid, or the geoid set here");

            if (ImGui::MenuItem("Export for QGIS (GeoJSON)...", nullptr, nullptr, georeferenced))
            {
                const std::string folder = mandeye::fd::SelectFolder("Export for QGIS");
                if (!folder.empty() && !qgis_export::exportGeoJson(folder, project_control_points, sessions))
                    pfd::message("Export for QGIS", "Could not write to '" + folder + "', see the log.", pfd::choice::ok, pfd::icon::error);
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Writes control_points.geojson (GCPs, CPs, residuals) and trajectories.geojson (loaded sessions) in WGS84 to a\n"
                    "folder: drop them on QGIS. Heights are WGS84 ellipsoid heights. Needs the project's georeference");

            ImGui::Separator();
            if (ImGui::BeginMenu("Save all marked trajectories", sessions.anyLoaded()))
            {
                if (ImGui::MenuItem("Save all as las/laz files"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);

                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string laz_path = (dir / (folder_name + "_trajectory_laz.laz")).string();

                        std::cout << "Saving trajectory to LAZ: " << laz_path << std::endl;

                        save_trajectories_to_laz(session, laz_path, 0.0f, 0.0f, false);
                    }

                    std::cout << "Finished saving all trajectories to .laz files." << std::endl;
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("As one global scan");

                ImGui::Separator();

                ImGui::Text("(x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22)");
                if (ImGui::MenuItem("Save all as csv (timestamp Lidar)##1"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampLidar_r.csv")).string();

                        std::cout << "Saving trajectory to CSV: " << csv_path << std::endl;

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampLidar,x,y,z," << "r00,r01,r02," << "r10,r11,r12," << "r20,r21,r22\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;

                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Matrix3d rot = pose.rotation();

                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.first << "," << std::setprecision(10)
                                            << pos.x() << "," << pos.y() << "," << pos.z() << "," << rot(0, 0) << "," << rot(0, 1) << ","
                                            << rot(0, 2) << "," << rot(1, 0) << "," << rot(1, 1) << "," << rot(1, 2) << "," << rot(2, 0)
                                            << "," << rot(2, 1) << "," << rot(2, 2) << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }

                    std::cout << "Finished saving all trajectories to CSV files." << std::endl;
                }
                trajectoryExportTooltip("_trajectory_timestampLidar_r.csv", "timestampLidar[ns],x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22");
                if (ImGui::MenuItem("Save all as csv (timestamp Unix)##1"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;
                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampUnix_r.csv")).string();

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampUnix,x,y,z," << "r00,r01,r02,r10,r11,r12,r20,r21,r22\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;
                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Matrix3d rot = pose.rotation();
                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.second << "," // Unix timestamp
                                            << std::setprecision(10) << pos.x() << "," << pos.y() << "," << pos.z() << "," << rot(0, 0)
                                            << "," << rot(0, 1) << "," << rot(0, 2) << "," << rot(1, 0) << "," << rot(1, 1) << ","
                                            << rot(1, 2) << "," << rot(2, 0) << "," << rot(2, 1) << "," << rot(2, 2) << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }
                }
                trajectoryExportTooltip("_trajectory_timestampUnix_r.csv", "timestampUnix[ns],x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22");
                if (ImGui::MenuItem("Save all as csv (timestamp Lidar, Unix)##1"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;
                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampLidarUnix_r.csv")).string();

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampLidar,timestampUnix,x,y,z," << "r00,r01,r02,r10,r11,r12,r20,r21,r22\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;
                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Matrix3d rot = pose.rotation();
                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.first << "," // Lidar timestamp
                                            << traj.timestamps.second << "," // Unix timestamp
                                            << std::setprecision(10) << pos.x() << "," << pos.y() << "," << pos.z() << "," << rot(0, 0)
                                            << "," << rot(0, 1) << "," << rot(0, 2) << "," << rot(1, 0) << "," << rot(1, 1) << ","
                                            << rot(1, 2) << "," << rot(2, 0) << "," << rot(2, 1) << "," << rot(2, 2) << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }
                }
                trajectoryExportTooltip(
                    "_trajectory_timestampLidarUnix_r.csv",
                    "timestampLidar[ns],timestampUnix[ns],x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22");

                ImGui::Separator();
                ImGui::Text("(x,y,z,qx,qy,qz,qw)");

                if (ImGui::MenuItem("Save all as csv (timestamp Lidar)##2"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampLidar_q.csv")).string();

                        std::cout << "Saving trajectory to CSV: " << csv_path << std::endl;

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampLidar,x,y,z,qx,qy,qz,qw\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;

                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Quaterniond q(pose.rotation());

                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.first << "," // Lidar timestamp
                                            << std::setprecision(10) << pos.x() << "," << pos.y() << "," << pos.z() << "," << q.x() << ","
                                            << q.y() << "," << q.z() << "," << q.w() << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }

                    std::cout << "Finished saving all trajectories to CSV files." << std::endl;
                }
                trajectoryExportTooltip("_trajectory_timestampLidar_q.csv", "timestampLidar[ns],x,y,z,qx,qy,qz,qw");
                if (ImGui::MenuItem("Save all as csv (timestamp Unix)##2"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampUnix_q.csv")).string();

                        std::cout << "Saving trajectory to CSV: " << csv_path << std::endl;

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampUnix,x,y,z,qx,qy,qz,qw\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;

                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Quaterniond q(pose.rotation());

                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.second << "," // Unix timestamp
                                            << std::setprecision(10) << pos.x() << "," << pos.y() << "," << pos.z() << "," << q.x() << ","
                                            << q.y() << "," << q.z() << "," << q.w() << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }

                    std::cout << "Finished saving all trajectories to CSV files." << std::endl;
                }
                trajectoryExportTooltip("_trajectory_timestampUnix_q.csv", "timestampUnix[ns],x,y,z,qx,qy,qz,qw");
                if (ImGui::MenuItem("Save all as csv (timestamp Lidar, Unix)##2"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string csv_path = (dir / (folder_name + "_trajectory_timestampLidarUnix_q.csv")).string();

                        std::cout << "Saving trajectory to CSV: " << csv_path << std::endl;

                        try
                        {
                            std::ofstream outfile(csv_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << csv_path << std::endl;
                                continue;
                            }

                            outfile << "timestampLidar,timestampUnix,x,y,z,qx,qy,qz,qw\n";

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;

                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Quaterniond q(pose.rotation());

                                    outfile << std::fixed << std::setprecision(0) << traj.timestamps.first << "," // Lidar timestamp
                                            << traj.timestamps.second << "," // Unix timestamp
                                            << std::setprecision(10) << pos.x() << "," << pos.y() << "," << pos.z() << "," << q.x() << ","
                                            << q.y() << "," << q.z() << "," << q.w() << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << csv_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << csv_path << ": " << e.what() << std::endl;
                        }
                    }

                    std::cout << "Finished saving all trajectories to CSV files." << std::endl;
                }
                trajectoryExportTooltip("_trajectory_timestampLidarUnix_q.csv", "timestampLidar[ns],timestampUnix[ns],x,y,z,qx,qy,qz,qw");
                if (ImGui::MenuItem("Save all as TUM TXT"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;
                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }
                        Session& session = sessions.at(id);
                        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
                        std::string folder_name = dir.filename().string();
                        std::string txt_path = (dir / (folder_name + "_trajectory_tum.txt")).string();

                        std::cout << "Saving trajectory to TUM TXT: " << txt_path << std::endl;
                        try
                        {
                            std::ofstream outfile(txt_path);
                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << txt_path << std::endl;
                                continue;
                            }

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;
                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;
                                    Eigen::Vector3d pos = pose.translation();
                                    Eigen::Quaterniond q(pose.rotation());

                                    double t_s = static_cast<double>(traj.timestamps.first) / 1e9;

                                    outfile << std::fixed << std::setprecision(9) << t_s << " " << std::setprecision(10) << pos.x() << " "
                                            << pos.y() << " " << pos.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                                            << "\n";
                                }
                            }

                            outfile.close();
                            std::cout << "Saved: " << txt_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << txt_path << ": " << e.what() << std::endl;
                        }
                    }
                    std::cout << "Finished saving all trajectories to TUM TXT files." << std::endl;
                }
                trajectoryExportTooltip("_trajectory_tum.txt", "t[s] x y z qx qy qz qw (TUM format, LiDAR time)");
                if (ImGui::MenuItem("Save all as TUM TXT (single folder)"))
                {
                    for (const SessionID id : sessions.ids())
                    {
                        const auto& session_path = sessions.at(id).session_file_name;

                        if (!sessions.isLoaded(id))
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions.at(id);

                        std::filesystem::path session_dir = std::filesystem::path(session_path).parent_path();

                        std::filesystem::path base_dir = session_dir.parent_path();

                        std::filesystem::path output_dir = base_dir / "all_tum_files";

                        try
                        {
                            std::filesystem::create_directories(output_dir);
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Failed to create export directory: " << e.what() << std::endl;
                            continue;
                        }

                        std::string folder_name = session_dir.filename().string();

                        std::filesystem::path txt_path = output_dir / (folder_name + "_trajectory_tum.txt");

                        std::cout << "Saving trajectory to TUM TXT: " << txt_path << std::endl;

                        try
                        {
                            std::ofstream outfile(txt_path);

                            if (!outfile.is_open())
                            {
                                std::cerr << "Failed to create file: " << txt_path << std::endl;
                                continue;
                            }

                            for (const auto& pc : session.point_clouds_container.point_clouds)
                            {
                                if (!pc.visible)
                                    continue;

                                for (const auto& traj : pc.local_trajectory)
                                {
                                    Eigen::Affine3d pose = pc.m_pose * traj.m_pose;

                                    Eigen::Vector3d pos = pose.translation();

                                    Eigen::Quaterniond q(pose.rotation());

                                    double t_s = static_cast<double>(traj.timestamps.first) / 1e9;

                                    outfile << std::fixed << std::setprecision(9) << t_s << " " << std::setprecision(10) << pos.x() << " "
                                            << pos.y() << " " << pos.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                                            << "\n";
                                }
                            }

                            outfile.close();

                            std::cout << "Saved: " << txt_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error creating " << txt_path << ": " << e.what() << std::endl;
                        }
                    }
                    std::cout << "Finished saving all trajectories to single folder." << std::endl;
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "As \"Save all as TUM TXT\", but the files go to an all_tum_files folder next to the session folders");

                ImGui::EndMenu();
            }

            ImGui::Separator();

            ImGui::EndMenu();
        }

        undoRedoMenuBarItems();

        if (ImGui::BeginMenu("Tools"))
        {
            ImGui::MenuItem("Normal Distributions Transform", nullptr, &is_ndt_gui, !is_loop_closure_gui && sessions.anyLoaded());
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::Text("Point cloud alignment (registration) algorithm");
                ImGui::Text(
                    "Probabilistic alternative to ICP that models one cloud (the target)\nas a set of Gaussian distributions "
                    "rather than raw points");
                ImGui::Text(
                    "Robust for rough initial poses but can converge to a local optimum\nif the initial misalignment is very large");
                ImGui::Text(
                    "Known for being faster and smoother in optimization because\nit replaces discrete point-point correspondences "
                    "with continuous probability density functions.");
                ImGui::EndTooltip();
            }

            ImGui::MenuItem(
                "Instrument offset", nullptr, &is_instrument_offset_gui, !is_loop_closure_gui && (sessions.loadedIds().size() >= 2));
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Fixed pose of one instrument (e.g. camera session) relative to another (e.g. lidar session)\n"
                    "on the same rig, from their trajectories once both are registered. Needs 2 sessions.");

            // Two detectors share the candidates window; choosing the other one starts with an empty list.
            const auto candidates_menu_item = [](const char* label, bool to_ground_truth, const char* tooltip)
            {
                const bool shown = is_loop_closure_candidates_gui && loop_closure_candidates_to_ground_truth == to_ground_truth;
                if (ImGui::MenuItem(label, nullptr, shown, !is_loop_closure_gui && sessions.allLoaded()))
                {
                    is_loop_closure_candidates_gui = !shown;
                    if (loop_closure_candidates_to_ground_truth != to_ground_truth)
                    {
                        loop_closure_candidates.clear();
                        index_shown_candidate = -1;
                    }
                    loop_closure_candidates_to_ground_truth = to_ground_truth;
                }
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip("%s", tooltip);
            };
            candidates_menu_item(
                "Automatic loop closure by distance",
                false,
                "Find places where the trajectories of the visible sessions come back to each other");
            candidates_menu_item(
                "Automatic loop closure to ground truth",
                true,
                "Tie the visible sessions to the ground truth session every given distance of their trajectory");

            // bool prev_is_loop_closure_gui
            ImGui::MenuItem(
                "Manual Loop Closure",
                SHORTCUT_CTRL "+L",
                &is_loop_closure_gui,
                (number_visible_sessions == 1 || number_visible_sessions == 2));
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Manually connect overlapping scan sections");

            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Removes every loop closure edge of the project; " SHORTCUT_CTRL "+Z brings them back");

            ImGui::Separator();
            ImGui::MenuItem("Measure distance", SHORTCUT_CTRL "+M", &measure_tool.open, !is_loop_closure_gui);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Pick 2 points on the point clouds and measure the distance between them");

            ImGui::MenuItem("Section view", nullptr, &section_tool.open);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Cut the point clouds with 2 planes and keep only the section between them");

            if (lidarConstraintsView().available())
            {
                ImGui::MenuItem("LiDAR constraint details", nullptr, lidar_constraints_window.open());
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("How well LiDAR held each node of step 1: plot along the trajectory, Hessian and normals");
            }

            ImGui::Separator();
            ImGui::MenuItem("Edge explorer", nullptr, &edge_explorer_window.open);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("List the loop closure edges, filtered by label and session");

            ImGui::Separator();
            ImGui::MenuItem("Ground control points", nullptr, &control_points_window.open);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Georeference the project: GCPs linked to trajectory nodes and CPs linked to scan points,\n"
                    "imported from KMZ/KML or added by hand, constrain the optimization");

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Intersections"))
        {
            bool changed = false;

            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            changed |= ImGui::InputDouble("Intersection width [m]", &gui_intersection_width, 0.0, 0.0, "%.2f");
            if (gui_intersection_width < 0.001)
                gui_intersection_width = 0.001;

            ImGui::Separator();
            changed |= ImGui::MenuItem("xz_intersection", nullptr, &gui_xz_intersection);
            changed |= ImGui::MenuItem("10m grid##xz", nullptr, &gui_xz_grid_10x10);
            changed |= ImGui::MenuItem("1m grid##xz", nullptr, &gui_xz_grid_1x1);
            changed |= ImGui::MenuItem("0.1m grid##xz", nullptr, &gui_xz_grid_01x01);
            if (ImGui::MenuItem("Export xz intersection", nullptr, false, gui_xz_intersection))
                export_intersection_all_sessions(true, false, false, "_xz_intersection.laz");

            ImGui::Separator();
            changed |= ImGui::MenuItem("yz_intersection", nullptr, &gui_yz_intersection);
            changed |= ImGui::MenuItem("10m grid##yz", nullptr, &gui_yz_grid_10x10);
            changed |= ImGui::MenuItem("1m grid##yz", nullptr, &gui_yz_grid_1x1);
            changed |= ImGui::MenuItem("0.1m grid##yz", nullptr, &gui_yz_grid_01x01);
            if (ImGui::MenuItem("Export yz intersection", nullptr, false, gui_yz_intersection))
                export_intersection_all_sessions(false, true, false, "_yz_intersection.laz");

            ImGui::Separator();
            changed |= ImGui::MenuItem("xy_intersection", nullptr, &gui_xy_intersection);
            changed |= ImGui::MenuItem("10m grid##xy", nullptr, &gui_xy_grid_10x10);
            changed |= ImGui::MenuItem("1m grid##xy", nullptr, &gui_xy_grid_1x1);
            changed |= ImGui::MenuItem("0.1m grid##xy", nullptr, &gui_xy_grid_01x01);
            if (ImGui::MenuItem("Export xy intersection", nullptr, false, gui_xy_intersection))
                export_intersection_all_sessions(false, false, true, "_xy_intersection.laz");

            if (changed)
            {
                for (const SessionID id : sessions.loadedIds())
                {
                    Session& session = sessions.at(id);
                    session.point_clouds_container.xz_intersection = gui_xz_intersection;
                    session.point_clouds_container.yz_intersection = gui_yz_intersection;
                    session.point_clouds_container.xy_intersection = gui_xy_intersection;
                    session.point_clouds_container.intersection_width = gui_intersection_width;

                    session.point_clouds_container.xz_grid_10x10 = gui_xz_grid_10x10;
                    session.point_clouds_container.xz_grid_1x1 = gui_xz_grid_1x1;
                    session.point_clouds_container.xz_grid_01x01 = gui_xz_grid_01x01;
                    session.point_clouds_container.yz_grid_10x10 = gui_yz_grid_10x10;
                    session.point_clouds_container.yz_grid_1x1 = gui_yz_grid_1x1;
                    session.point_clouds_container.yz_grid_01x01 = gui_yz_grid_01x01;
                    session.point_clouds_container.xy_grid_10x10 = gui_xy_grid_10x10;
                    session.point_clouds_container.xy_grid_1x1 = gui_xy_grid_1x1;
                    session.point_clouds_container.xy_grid_01x01 = gui_xy_grid_01x01;
                }
            }

            ImGui::EndMenu();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Intersection menu");

        if (ImGui::BeginMenu("View"))
        {
            ImGui::BeginDisabled(!sessions.anyLoaded());
            {
                auto tmp = point_size;
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputInt("Points size", &point_size);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("keyboard 1-9 keys");
                if (point_size < 1)
                    point_size = 1;
                else if (point_size > 10)
                    point_size = 10;

                if (tmp != point_size)
                    applyPointSizeToSessions();

                ImGui::Separator();
            }
            ImGui::EndDisabled();

            if (ImGui::MenuItem("Orthographic", "key O", &is_ortho))
            {
                // The top view starts north up; a side view keeps its direction.
                if (is_ortho && !camera.orthoSideView)
                {
                    new_rotation_center = rotation_center;
                    new_rotate_x = 0.0;
                    new_rotate_y = 0.0;
                    new_translate_x = translate_x;
                    new_translate_y = translate_y;
                    new_translate_z = translate_z;
                    camera_transition_active = true;
                }
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Switch between perspective view (3D) and orthographic view (2D/flat)");

            ImGui::MenuItem("Show axes", "key X", &show_axes);
            ImGui::MenuItem("Show compass/ruler", "key C", &compass_ruler);
            raylib_widgets::additiveRenderingMenuItem(cloudAccumulator().enabled);

            ImGui::MenuItem("Lock Z", "Shift + Z", &lock_z, !is_ortho);

            // ImGui::MenuItem("show_covs", nullptr, &show_covs);

            ImGui::Separator();

            ImGui::Text("Colors:");

            ImGui::ColorEdit3("Background", (float*)&bg_color, ImGuiColorEditFlags_NoInputs);
            pointsColorMenu();
            lidarConstraintsView().menu();

            ImGui::Separator();

            ImGui::MenuItem("Settings", raylib_widgets::kSettingsShortcut, &is_settings_gui);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Show power user settings window with more parameters");

            ImGui::EndMenu();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Scene view relevant parameters");

        camMenu();

        ImGui::BeginDisabled(!sessions.anyLoaded());
        {
            ImGui::SameLine();
            ImGui::Dummy(ImVec2(20, 0));
            ImGui::SameLine();

            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            ImGui::InputInt("Points render downsampling", &viewer_decimate_point_cloud, 10, 100);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("increase for better performance, decrease for rendering more points");
            // ImGui::SameLine();

            if (viewer_decimate_point_cloud < 1)
                viewer_decimate_point_cloud = 1;

            ImGui::SameLine();

            ImGui::InputInt("Trajectory reduce render", &viewer_reduce_rendered_trajectory, 10, 100);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("increase for better performance, decrease for rendering more nodes in the trajectory");
            // ImGui::SameLine();

            if (viewer_reduce_rendered_trajectory < 1)
                viewer_reduce_rendered_trajectory = 1;

            ImGui::SameLine();

            ImGui::Text("(%.1f FPS)", ImGui::GetIO().Framerate);
        }
        ImGui::EndDisabled();

        ImGui::SameLine();
        ImGui::Dummy(ImVec2(20, 0));
        ImGui::SameLine();

        ImGui::SameLine(
            ImGui::GetWindowWidth() - ImGui::CalcTextSize("Info").x - ImGui::GetStyle().ItemSpacing.x * 2 -
            ImGui::GetStyle().FramePadding.x * 2);

        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4, 2));
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyleColorVec4(ImGuiCol_HeaderHovered));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImGui::GetStyleColorVec4(ImGuiCol_Header));
        if (ImGui::SmallButton("Info"))
            info_gui = !info_gui;

        ImGui::PopStyleVar(2);
        ImGui::PopStyleColor(3);

        ImGui::EndMainMenuBar();
    }

    if (remove_gui)
    {
        ImGui::OpenPopup("Remove session(s)");
        remove_gui = false;
    }

    if (ImGui::BeginPopupModal("Remove session(s)", NULL, ImGuiWindowFlags_AlwaysAutoResize))
    {
        static std::set<SessionID> session_marked_for_removal;

        ImGui::Text("Select session(s) to remove:");
        ImGui::Separator();

        for (const SessionID id : sessions.ids())
        {
            bool checked = session_marked_for_removal.contains(id);
            ImGui::PushID(static_cast<int>(id));
            const std::string label = std::to_string(id) + ": " + sessions.at(id).session_file_name;
            if (ImGui::Checkbox(label.c_str(), &checked))
            {
                if (checked)
                    session_marked_for_removal.insert(id);
                else
                    session_marked_for_removal.erase(id);
            }
            ImGui::PopID();
        }

        ImGui::Separator();

        if (ImGui::Button("Remove"))
        {
            removeSessions(session_marked_for_removal);
            session_marked_for_removal.clear();

            if (sessions.anyLoaded())
                update_timestamp_offset();
            else
            {
                loaded_sessions = false;
                time_stamp_offset = 0.0;
            }

            ImGui::CloseCurrentPopup();
        }

        ImGui::SameLine();
        if (ImGui::Button("Cancel"))
        {
            session_marked_for_removal.clear();
            ImGui::CloseCurrentPopup();
        }

        ImGui::EndPopup();
    }

    icp_all_edges_popup();

    if (is_ndt_gui)
        ndt_gui();

    if (is_loop_closure_candidates_gui && !is_loop_closure_gui)
        loop_closure_candidates_gui();
    if (is_instrument_offset_gui)
        instrument_offset_gui();

    if (!prev_is_loop_closure_gui && is_loop_closure_gui)
    {
        spdlog::debug("Open loop open gui");
        on_loop_closure_gui_open();
        // Loop closure draws only the edge's two scans; picking would still hit every visible session.
        measure_tool.open = false;
    }

    section_tool.gui(rotation_center.cast<double>());

    {
        Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
        const char* note = "";
        if (section_tool.clipPlanes(clip_planes) > 0)
            note = "Section view active: only points inside the section are picked";
        else if (gui_xz_intersection || gui_yz_intersection || gui_xy_intersection)
            note = "Intersection active: only points inside the intersection are picked";
        measure_tool.gui(note);
        // One left-click picking tool at a time: the one switched on last wins; both use the crosshair cursor.
        if (measure_tool.isPicking() && gizmo_pivot.isPicking())
        {
            gizmo_pivot.stopPicking();
            SetMouseCursor(MOUSE_CURSOR_CROSSHAIR);
        }

        if (edge_explorer_window.open)
            applyEdgeExplorerRequest(edge_explorer_window.gui(sessions, edges));

        const bool was_picking_control_points = control_points_window.isPicking();
        control_points_window.gui(project_control_points, sessions, pushUndo);
        if (control_points_window.isPicking() && !was_picking_control_points)
        {
            measure_tool.stopPicking();
            gizmo_pivot.stopPicking();
            SetMouseCursor(MOUSE_CURSOR_CROSSHAIR);
        }
        else if (control_points_window.isPicking() && (measure_tool.isPicking() || gizmo_pivot.isPicking()))
        {
            control_points_window.stopPicking();
            SetMouseCursor(MOUSE_CURSOR_CROSSHAIR);
        }
    }
    const bool section_gizmo_enabled = !pointPickingActive();
    section_tool.draw3D(camera, section_gizmo_enabled);
    gizmo_hovered = gizmo_hovered || (section_gizmo_enabled && section_tool.gizmoActive() && ImGuizmo::IsOver());
    for (const auto& label : measure_tool.labels())
    {
        const Eigen::Vector3f p = label.position.cast<float>();
        addLabel(Vector3{ p.x(), p.y(), p.z() }, label.text, label.color);
    }
    if (is_loop_closure_gui)
    {
        // loop_closure_gui() passes &is_loop_closure_gui as the window's p_open, so clicking
        // its own close (X) button flips is_loop_closure_gui to false inside this call -- the
        // close check below has to run after, or that transition is never observed.
        loop_closure_gui();
    }
    if (prev_is_loop_closure_gui && !is_loop_closure_gui)
    {
        spdlog::debug("Closed loop closure gui");
        loop_closure_target_color.reset();
        on_loop_closure_gui_close();
    }
    prev_is_loop_closure_gui = is_loop_closure_gui;

    lidar_constraints_window.gui(sessions, session_drag_preview_poses, is_loop_closure_gui);

    cor_window();

    info_window(infoLines, appShortcuts);

    end3DAndDrawLabels();

    lidarConstraintsView().legend();

    if (compass_ruler)
        drawMiniCompassWithRuler();

    // my_display_code();
    /*if (is_ndt_gui)
        ndt_gui();
    if (is_icp_gui)
        icp_gui();
    if (is_pose_graph_slam)
        pose_graph_slam_gui();
    if (is_registration_plane_feature)
        registration_plane_feature_gui();
    if (is_manual_analisys)
        observation_picking_gui();*/
    // if (is_loop_closure_gui)
    //     manual_pose_graph_loop_closure.Gui();

    if (is_settings_gui)
        settings_gui();

    rlImGuiEnd();
}

void mouse(int glut_button, int state, int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();

    if (!io.WantCaptureMouse)
    {
        if ((glut_button == GLUT_MIDDLE_BUTTON || glut_button == GLUT_RIGHT_BUTTON) && state == GLUT_DOWN && (io.KeyCtrl || io.KeyShift) &&
            !manipulate_active_edge)
        {
            // Loop closure picking, keys as in step 2: Shift picks the source scan, Ctrl the target
            if (sessions.anyLoaded() && (number_visible_sessions > 0) && is_loop_closure_gui)
            {
                getClosestTrajectoriesPoint(
                    sessions,
                    x,
                    y,
                    first_session_id,
                    second_session_id,
                    number_visible_sessions,
                    index_loop_closure_source,
                    index_loop_closure_target,
                    io.KeyCtrl,
                    time_stamp_offset);
            }
            else if (io.KeyCtrl)
            {
                if (const auto pick = setNewRotationCenterToClosestTrajectoryPoint(sessions, x, y))
                    lidar_constraints_window.select(sessions, *pick);
            }
        }

        // A press on a gizmo moves the session, it doesn't pick a point.
        const bool pick_click = glut_button == GLUT_LEFT_BUTTON && !io.KeyCtrl && !io.KeyShift && !(state == GLUT_DOWN && gizmo_hovered);
        if (pick_click && measure_tool.isPicking())
            measure_tool.onLeftButton(state == GLUT_DOWN, x, y, pickMeasurePoint);
        if (pick_click && gizmo_pivot.isPicking())
            gizmo_pivot.onLeftButton(state == GLUT_DOWN, x, y, pickGizmoPivot);
        if (pick_click && control_points_window.isPicking())
            control_points_window.onLeftButton(state == GLUT_DOWN, x, y, pickControlPoint, sessions);

        if (state == GLUT_DOWN)
        {
            mouse_buttons |= 1 << glut_button;

            /*if (observation_picking.is_observation_picking_mode)
            {
                Eigen::Vector3d p = GLWidgetGetOGLPos(x, y, observation_picking);
                int number_active_pcs = 0;
                int index_picked = -1;
                for (size_t i = 0; i < session.point_clouds_container.point_clouds.size(); i++)
                {
                    if (session.point_clouds_container.point_clouds[i].visible)
                    {
                        number_active_pcs++;
                        index_picked = i;
                    }
                }
                if (number_active_pcs == 1)
                {
                    observation_picking.add_picked_to_current_observation(index_picked, p);
                }
            }*/
        }
        else if (state == GLUT_UP)
        {
            mouse_buttons = 0;
        }
        mouse_old_x = x;
        mouse_old_y = y;
    }
}

int main(int argc, char* argv[])
{
    try
    {
        if (checkClHelp(argc, argv))
        {
            std::cout << winTitle << "\n\n"
                      << "USAGE:\n"
                      << std::filesystem::path(argv[0]).stem().string()
                      << " [--downsample <m>] [--mjp <project.mjp>] [--mjs <session.mjs> ...] [<input_file> ...] /?\n\n"
                      << "where\n"
                      << "   --downsample <m>     Bucket size [m] for downsampling during load; 0 loads full density\n"
                      << "                        (default: Settings > Downsample during load, " << bucket_x << " m)\n"
                      << "   --mjp <project.mjp>  Mandeye JSON Project file to open\n"
                      << "   --mjs <file> [...]   Session file(s) (*.mjs, *.json) to add to the project and load\n"
                      << "   <input_file>         *.mjp opens a project, *.mjs / *.json adds a session\n"
                      << "   -h, /h, --help, /?   Show this help and exit\n\n";

            return 0;
        }

        [[maybe_unused]] ProcessingActivity activity;
        initGL(&argc, argv, winTitle, display, mouse);
        ImPlot::CreateContext();

        // --mjp / --mjs take the following non-flag arguments; bare arguments are classified by extension.
        std::string project_file;
        std::vector<std::string> session_files;
        std::string current_flag;
        for (int i = 1; i < argc; i++)
        {
            const std::string arg(argv[i]);
            if (arg == "--mjp" || arg == "--mjs")
            {
                current_flag = arg;
                continue;
            }
            if (arg == "--downsample")
            {
                current_flag.clear();
                double bucket = -1.0;
                if (i + 1 < argc)
                {
                    try
                    {
                        size_t used = 0;
                        const std::string value(argv[i + 1]);
                        bucket = std::stod(value, &used);
                        if (used != value.size())
                            bucket = -1.0;
                    } catch (const std::exception&)
                    {
                        bucket = -1.0;
                    }
                }
                if (bucket < 0.0)
                {
                    std::cerr << "--downsample needs a bucket size in metres (0 = no downsampling), keeping the current setting"
                              << std::endl;
                    continue;
                }
                i++;
                is_decimate = bucket > 0.0;
                if (is_decimate)
                    bucket_x = bucket_y = bucket_z = bucket;
                continue;
            }
            if (arg.rfind("--", 0) == 0)
            {
                std::cerr << "Unknown option: '" << arg << "'" << std::endl;
                current_flag.clear();
                continue;
            }

            std::string ext = fs::path(arg).extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

            if (current_flag == "--mjp" || (current_flag.empty() && ext == ".mjp"))
            {
                if (project_file.empty())
                    project_file = arg;
                else
                    std::cerr << "Only one project can be opened, ignoring: '" << arg << "'" << std::endl;
                current_flag.clear();
            }
            else if (current_flag == "--mjs" || ext == ".mjs" || ext == ".json")
                session_files.push_back(arg);
            else
                std::cerr << "Ignoring argument: '" << arg << "'" << std::endl;
        }

        if (!project_file.empty())
        {
            setLocationHintFromFile(project_file);
            loadProject(project_file);
        }
        if (!session_files.empty())
            setLocationHintFromFile(session_files.back());

        if (is_decimate)
            std::cout << "Downsample during load: bucket " << bucket_x << " x " << bucket_y << " x " << bucket_z << " m" << std::endl;
        else
            std::cout << "Downsample during load: off" << std::endl;

        bool added = false;
        for (const auto& session_file : session_files)
            added |= addSessionFile(session_file) != InvalidSessionID;
        if (added)
            loadSessions();

        mainLoop();

        releaseSessionRenderers();
        ImPlot::DestroyContext();
        shutdownGL();
    } catch (const std::bad_alloc& e)
    {
        std::cerr << "System is out of memory : " << e.what() << std::endl;
        mandeye::fd::OutOfMemMessage();
    }

    return 0;
}
