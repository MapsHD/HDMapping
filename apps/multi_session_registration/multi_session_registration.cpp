#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <sstream>
#include <string_view>

#include <imgui.h>
#include <imgui_internal.h>
#include <rlImGui.h>

#include <ImGuizmo.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#include <Eigen/Eigen>

#include <Core/export_laz.h>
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

#include <RaylibWidgets/MeasureTool.h>
#include <RaylibWidgets/PlatformKeys.h>
#include <RaylibWidgets/SectionTool.h>

#ifdef _WIN32
#include "resource.h"

#endif

#include "gizmo_pivot.h"
#include "multi_session_factor_graph.h"
#include "raylib_utils.h"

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
                                                         { "", "D", "" },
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
                                                         { "", "N", "" },
                                                         { "", SHORTCUT_CTRL "+N", "" },
                                                         { "", "O", "" },
                                                         { "", SHORTCUT_CTRL "+O", "Open project" },
                                                         { "", "P", "" },
                                                         { "", SHORTCUT_CTRL "+P", "" },
                                                         { "", "Q", "" },
                                                         { "", SHORTCUT_CTRL "+Q", "" },
                                                         { "", "R", "" },
                                                         { "", SHORTCUT_CTRL "+R", "Random colors per session" },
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
                                                         { "", SHORTCUT_CTRL "+Y", "" },
                                                         { "", "Z", "" },
                                                         { "", SHORTCUT_CTRL "+Z", "" },
                                                         { "", "Shift+Z", "" },
                                                         { "", "1-9", "" },
                                                         { "", raylib_widgets::kSettingsShortcut, "Toggle Settings" },
                                                         { "Special keys", "Up arrow", "" },
                                                         { "", "Shift + up arrow", "" },
                                                         { "", SHORTCUT_CTRL " + up arrow", "" },
                                                         { "", "Down arrow", "" },
                                                         { "", "Shift + down arrow", "" },
                                                         { "", SHORTCUT_CTRL " + down arrow", "" },
                                                         { "", "Left arrow", "" },
                                                         { "", "Shift + left arrow", "" },
                                                         { "", SHORTCUT_CTRL " + left arrow", "" },
                                                         { "", "Right arrow", "" },
                                                         { "", "Shift + right arrow", "" },
                                                         { "", SHORTCUT_CTRL " + right arrow", "" },
                                                         { "", "Pg down", "" },
                                                         { "", "Pg up", "" },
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
ObservationPicking observation_picking;
int index_loop_closure_source = -1;
int index_loop_closure_target = -1;
int first_session_index = -1;
int second_session_index = -1;
double search_radius = 0.3;
bool loaded_sessions = false;
bool adding_to_loaded_sessions = false;
bool optimized = false;
bool gizmo_all_sessions = false;
//! The mouse was over an interactive gizmo (session, edge or section) when the last frame was drawn. mouse() runs
//! before display(), and ImGuizmo::IsOver() would answer for the last gizmo drawn, even a disabled one, or with stale
//! state when none was drawn.
bool gizmo_hovered = false;
//!< Stashed Gizmo update when ImGuizmo::IsUsing(). index is sessionId
std::map<size_t, std::vector<Eigen::Affine3d>> session_drag_preview_poses;
bool is_ndt_gui = false;
bool is_instrument_offset_gui = false;
bool is_loop_closure_gui = false;
bool prev_is_loop_closure_gui = false;
bool remove_gui = false;
NDT ndt;

bool update_rotation_center = false;

bool is_settings_gui = true;

int number_visible_sessions = 0;
std::set<int> visible_sessions;
int index_gt = -1;
int old_index_gt = -1;
int index_gizmo = -1;
int old_index_gizmo = -1;

double time_stamp_offset = 0.0;

struct ProjectSettings
{
    std::vector<std::string> session_file_names;
    // ImGui IDs follow individual entries, including duplicate paths, through reordering.
    std::vector<int> row_ids;
    int next_row_id = 0;

    void ensureRowIds()
    {
        while (row_ids.size() < session_file_names.size())
            row_ids.push_back(next_row_id++);
    }
};

// Project file opened or last saved; empty until then (Save project falls back to Save project as).
std::string project_file_name;

std::vector<Edge> edges;
int index_active_edge = -1;
//!< Last index_active_edge the edge list was scrolled to (loop_closure_gui()).
int edge_list_scrolled_to = -1;
bool manipulate_active_edge = false;
bool edge_gizmo = false;

ProjectSettings project_settings;
std::vector<Session> sessions;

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

TaitBryanPose motion_model_weights = { 0.01, 0.01, 0.01, 0.1, 0.1, 0.1 };
///////////////////////////////////////////////////////////////////////////////////

//! The front-most point within `radius` of the ray through (x, y), among the visible sessions `pickable` accepts: a
//! point cloud point, or if `trajectory` the point of the trajectory line (consecutive nodes joined, also across scans)
//! closest to the ray. Skips points that an active intersection or the section view hides (same tests as
//! ScanRenderer's shader); an intersection hides the trajectories altogether (ScanRenderer::drawTrajectories()), the
//! section view doesn't, so trajectories stay pickable in full. `world` is where the point is drawn.
bool pickSessionPoint(
    int x, int y, double radius, bool trajectory, const std::function<bool(int session)>& pickable, ScanPoint& hit, Eigen::Vector3d& world)
{
    const LaserBeam beam = GetLaserBeam(x, y);
    const Eigen::Vector3d ray_dir = beam.direction.normalized();
    raylib_widgets::RayPointPicker picker(beam.position, ray_dir, radius, is_ortho);

    Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
    const int clip_count = trajectory ? 0 : section_tool.clipPlanes(clip_planes);

    for (size_t s = 0; s < sessions.size(); s++)
    {
        if (!sessions[s].visible || !pickable(static_cast<int>(s)))
            continue;

        const PointClouds& pcc = sessions[s].point_clouds_container;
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
                        hit = { static_cast<int>(s), static_cast<int>(j), p_local };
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
                    hit = { static_cast<int>(s), static_cast<int>(j), pose.inverse() * q };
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
    const auto any_session = [](int)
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
    const auto pickable = [](int session)
    {
        return gizmo_all_sessions || session == index_gizmo;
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

//! True while a left click in the 3D view picks a point (measure tool or gizmo pivot); the session and section gizmos
//! are drawn disabled meanwhile, so a click never both picks and drags.
bool pointPickingActive()
{
    return measure_tool.isPicking() || gizmo_pivot.isPicking();
}

//! Gives every session's point clouds the current point_size (View > Points size, keys 1-9).
void applyPointSizeToSessions()
{
    for (auto& session : sessions)
        for (auto& point_cloud : session.point_clouds_container.point_clouds)
            point_cloud.point_size = point_size;
}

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
            for (auto& s : sessions)
            {
                s.is_gizmo = false;
            }

            double rms_initial = 0.0;
            double rms_final = 0.0;
            double mui = 0.0;

            ndt.optimize(sessions, false, compute_mean_and_cov_for_bucket);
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
    static int reference_index = 0;
    static int instrument_index = 1;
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

    const int n = static_cast<int>(sessions.size());
    reference_index = std::clamp(reference_index, 0, std::max(n - 1, 0));
    instrument_index = std::clamp(instrument_index, 0, std::max(n - 1, 0));
    const auto session_label = [](int i)
    {
        const fs::path p(sessions[i].session_file_name);
        return std::to_string(i) + ": " + (p.parent_path().filename() / p.filename()).string();
    };
    const auto session_combo = [&](const char* label, int& index)
    {
        if (ImGui::BeginCombo(label, n > 0 ? session_label(index).c_str() : ""))
        {
            for (int i = 0; i < n; i++)
                if (ImGui::Selectable(session_label(i).c_str(), i == index))
                    index = i;
            ImGui::EndCombo();
        }
    };

    ImGui::Text("frame * instrument(t) = reference(t + time shift) * offset");
    session_combo("Reference (e.g. lidar)", reference_index);
    session_combo("Instrument (e.g. camera)", instrument_index);
    ImGui::InputDouble("Instrument time shift [s]", &time_shift_s, 0.001, 0.01, "%.4f");
    ImGui::Checkbox("Estimate time shift", &options.estimate_time_shift);
    ImGui::Checkbox("Estimate frame (sessions not registered)", &options.estimate_frame);
    ImGui::Checkbox("Estimate scale of the instrument path", &options.estimate_scale);

    ImGui::BeginDisabled(n < 2 || reference_index == instrument_index);
    if (ImGui::Button("Compute"))
    {
        result = instrument_offset::estimate(
            instrument_offset::session_trajectory(sessions[reference_index]),
            instrument_offset::session_trajectory(sessions[instrument_index]),
            time_shift_s,
            options);
        reference_name = session_label(reference_index);
        instrument_name = session_label(instrument_index);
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
        j["reference_session"] = sessions.size() > static_cast<size_t>(reference_index) ? sessions[reference_index].session_file_name : "";
        j["instrument_session"] =
            sessions.size() > static_cast<size_t>(instrument_index) ? sessions[instrument_index].session_file_name : "";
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

    HDMAPPING_ASSERT(e.index_session_from < sessions.size(), "requested session from outside session vector");
    HDMAPPING_ASSERT(
        e.index_from < sessions[e.index_session_from].point_clouds_container.point_clouds.size(), "scan index outside session");
    const Eigen::Affine3d m_to = sessions[e.index_session_from].point_clouds_container.point_clouds[e.index_from].m_pose *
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
    return e.is_valid && visible_sessions.contains(e.index_session_from) && visible_sessions.contains(e.index_session_to);
}

// Makes edge `i` active. The manipulate-edge view draws the scans picked by first/second_session_index and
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

    HDMAPPING_ASSERT(e.index_session_from < (int)sessions.size(), "First session outside");
    HDMAPPING_ASSERT(e.index_session_to < (int)sessions.size(), "Second session outside");

    HDMAPPING_ASSERT(visible_sessions.contains(e.index_session_from), "Cannot edit edge in hidden session");
    HDMAPPING_ASSERT(visible_sessions.contains(e.index_session_to), "Cannot edit edge in hidden session");

    index_active_edge = i;
    first_session_index = e.index_session_from;
    second_session_index = e.index_session_to;
    index_loop_closure_source = e.index_from;
    index_loop_closure_target = e.index_to;

    HDMAPPING_ASSERT(
        e.index_from < (int)sessions[e.index_session_from].point_clouds_container.point_clouds.size(),
        "Edge index_from outside its session's point clouds");
    HDMAPPING_ASSERT(
        e.index_to < (int)sessions[e.index_session_to].point_clouds_container.point_clouds.size(),
        "Edge index_to outside its session's point clouds");

    if (edge_gizmo)
        setGizmoFromActiveEdge();
}

// Shared by icp_active_edge() and loop_closure_gui()'s plain "ICP" button: when either
// endpoint session of the active edge is ground truth, fills source_out/target_out with the
// other scan's points and the ground-truth scan's points trimmed to that scan's bounding box
// (so a large ground-truth cloud doesn't drag in unrelated overlapping geometry), and returns
// true. Returns false if neither/both sessions are ground truth -- caller handles that case.
bool ground_truth_icp_source_target(std::vector<Eigen::Vector3d>& source_out, std::vector<Eigen::Vector3d>& target_out)
{
    bool is_with_ground_truth = sessions[edges[index_active_edge].index_session_from].is_ground_truth ||
        sessions[edges[index_active_edge].index_session_to].is_ground_truth;

    if (!is_with_ground_truth)
        return false;

    int index_session_from = -1;
    int index_session_to = -1;
    int index_from = -1;
    int index_to = -1;

    if (sessions[edges[index_active_edge].index_session_from].is_ground_truth)
    {
        index_session_from = edges[index_active_edge].index_session_from;
        index_session_to = edges[index_active_edge].index_session_to;
        index_from = edges[index_active_edge].index_from;
        index_to = edges[index_active_edge].index_to;
    }
    else
    {
        index_session_from = edges[index_active_edge].index_session_to;
        index_session_to = edges[index_active_edge].index_session_from;
        index_from = edges[index_active_edge].index_to;
        index_to = edges[index_active_edge].index_from;
    }

    double x_min = 1000000000000.0;
    double y_min = 1000000000000.0;
    double z_min = 1000000000000.0;
    double x_max = -1000000000000.0;
    double y_max = -1000000000000.0;
    double z_max = -1000000000000.0;

    auto& points_to = sessions[index_session_to].point_clouds_container.point_clouds[index_to];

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
    auto& points_from = sessions[index_session_from].point_clouds_container.point_clouds[index_from];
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
    source_out = sessions[index_session_to].point_clouds_container.point_clouds[index_to].points_local;
    target_out = std::move(ground_truth);
    return true;
}

// Shared body of the fixed-search-radius ICP buttons in loop_closure_gui(): registers the
// active edge's two scans, via ground_truth_icp_source_target() when applicable.
void icp_active_edge(float search_radius, int number_of_iterations = 30)
{
    std::cout << "Iterative Closest Point" << std::endl;
    if (sessions[edges[index_active_edge].index_session_from].is_ground_truth &&
        sessions[edges[index_active_edge].index_session_to].is_ground_truth)
    {
        std::cout << "Two sessions are ground truth!!! ICP is disabled" << std::endl;
        return;
    }

    PairWiseICP icp;
    auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;

    if (!ground_truth_icp_source_target(source, target))
    {
        source = sessions[edges[index_active_edge].index_session_to]
                     .point_clouds_container.point_clouds[edges[index_active_edge].index_to]
                     .points_local;
        target = sessions[edges[index_active_edge].index_session_from]
                     .point_clouds_container.point_clouds[edges[index_active_edge].index_from]
                     .points_local;
    }

    if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
        edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
}

void on_loop_closure_gui_open()
{
    // Session gizmos are not drawn in this mode and would block the edge gizmo, so drop the selection.
    if (index_gizmo != -1)
    {
        index_gizmo = -1;
        old_index_gizmo = -1;
        for (auto& s : sessions)
            s.is_gizmo = false;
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

void loop_closure_gui()
{
    if (ImGui::Begin("Manual Pose Graph Loop Closure Mode", &is_loop_closure_gui, ImGuiWindowFlags_AlwaysAutoResize))
    {
        std::stringstream ss;
        for (auto& s : visible_sessions)
        {
            ss << s << " ";
        }
        ImGui::Text("Visible sessions %s", ss.str().c_str());

        if (ImGui::Button("Optimize GRAPH"))
        {
            for (int i = 0; i < 100; i++)
            {
                std::cout << "Iteration [" << i + 1 << "] of: " << 100 << std::endl;
                optimize(sessions, edges, motion_model_weights);
            }
            optimized = true;
        }

        ImGui::Checkbox("update_rotation_center", &update_rotation_center);

        // visible session
        const auto& firstSessionRef = sessions[first_session_index];
        const auto& secondSessionRef = sessions[second_session_index];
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

        ImGui::Text("Manualy adding edges from session %d to %d", first_session_index, second_session_index);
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
                static_cast<int>(sessions[first_session_index].point_clouds_container.point_clouds.size() - 1));
            ImGui::SameLine();
            ImGui::InputInt("index_loop_closure_source", &index_loop_closure_source);
            if (index_loop_closure_source < 0)
                index_loop_closure_source = 0;
            if (index_loop_closure_source >= sessions[first_session_index].point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_source = sessions[first_session_index].point_clouds_container.point_clouds.size() - 1;
            ImGui::SliderInt(
                "##index_loop_closure_target_slider",
                &index_loop_closure_target,
                0,
                static_cast<int>(sessions[second_session_index].point_clouds_container.point_clouds.size() - 1));
            ImGui::SameLine();
            ImGui::InputInt("index_loop_closure_target", &index_loop_closure_target);
            if (index_loop_closure_target < 0)
                index_loop_closure_target = 0;
            if (index_loop_closure_target >= sessions[second_session_index].point_clouds_container.point_clouds.size() - 1)
                index_loop_closure_target = sessions[second_session_index].point_clouds_container.point_clouds.size() - 1;
        }
        if (ImGui::Button("Add edge"))
        {
            Edge edge;
            edge.index_from = index_loop_closure_source;
            edge.index_to = index_loop_closure_target;
            edge.index_session_from = first_session_index;
            edge.index_session_to = second_session_index;

            edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(
                sessions[first_session_index].point_clouds_container.point_clouds[index_loop_closure_source].m_pose.inverse() *
                sessions[second_session_index].point_clouds_container.point_clouds[index_loop_closure_target].m_pose);

            edge.relative_pose_tb_weights.px = 1000000.0;
            edge.relative_pose_tb_weights.py = 1000000.0;
            edge.relative_pose_tb_weights.pz = 1000000.0;
            edge.relative_pose_tb_weights.om = 1000000.0;
            edge.relative_pose_tb_weights.fi = 1000000.0;
            edge.relative_pose_tb_weights.ka = 1000000.0;

            edges.push_back(edge);

            index_active_edge = edges.size() - 1;
        }

        std::string number_active_edges = "number_edges: " + std::to_string(edges.size());
        ImGui::Text(number_active_edges.c_str());

        // Switching edges is blocked while a session gizmo is on, as for the index_active_edge input below.
        bool is_session_gizmo = false;
        for (const auto& s : sessions)
            is_session_gizmo |= s.is_gizmo;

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
            ImGui::Text(
                "%s edge %d: %d:%d -> %d:%d%s",
                (manipulate_active_edge && i == index_active_edge) ? ">" : " ",
                i,
                e.index_session_from,
                e.index_from,
                e.index_session_to,
                e.index_to,
                e.is_valid ? "" : " (session removed)");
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

                    for (const auto& s : sessions)
                    {
                        if (s.is_gizmo)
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

                std::string txt = "index_session_from: " + std::to_string(edges[index_active_edge].index_session_from);
                ImGui::Text(txt.c_str());
                txt = "index_session_to: " + std::to_string(edges[index_active_edge].index_session_to);
                ImGui::Text(txt.c_str());
                txt = "index_from: " + std::to_string(edges[index_active_edge].index_from);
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
                        std::cout << "Iterative Closest Point" << std::endl;
                        if (sessions[edges[index_active_edge].index_session_from].is_ground_truth &&
                            sessions[edges[index_active_edge].index_session_to].is_ground_truth)
                        {
                            std::cout << "Two sessions are ground truth!!! ICP is disabled" << std::endl;
                        }
                        else
                        {
                            std::vector<Eigen::Vector3d> source;
                            std::vector<Eigen::Vector3d> target;

                            if (ground_truth_icp_source_target(source, target))
                            {
                                int number_of_iterations = 10;
                                PairWiseICP icp;
                                auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                                if (icp.compute(source, target, search_radius, number_of_iterations, m_pose))
                                    edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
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
                                            sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds.size())
                                    {
                                        Eigen::Affine3d m_src = sessions[edges[index_active_edge].index_session_to]
                                                                    .point_clouds_container.point_clouds.at(index_src)
                                                                    .m_pose;
                                        for (int k = 0; k < sessions[edges[index_active_edge].index_session_to]
                                                                .point_clouds_container.point_clouds[index_src]
                                                                .points_local.size();
                                             k++)
                                        {
                                            Eigen::Vector3d p_g = m_src *
                                                sessions[edges[index_active_edge].index_session_to]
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
                                        index_trg < sessions[edges[index_active_edge].index_session_from]
                                                        .point_clouds_container.point_clouds.size())
                                    {
                                        Eigen::Affine3d m_trg = sessions[edges[index_active_edge].index_session_from]
                                                                    .point_clouds_container.point_clouds.at(index_trg)
                                                                    .m_pose;
                                        for (int k = 0; k < sessions[edges[index_active_edge].index_session_from]
                                                                .point_clouds_container.point_clouds[index_trg]
                                                                .points_local.size();
                                             k++)
                                        {
                                            Eigen::Vector3d p_g = m_trg *
                                                sessions[edges[index_active_edge].index_session_from]
                                                    .point_clouds_container.point_clouds[index_trg]
                                                    .points_local[k];
                                            target.push_back(p_g);
                                        }
                                        // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
                                    }
                                }

                                Eigen::Affine3d m_src_inv = sessions[edges[index_active_edge].index_session_to]
                                                                .point_clouds_container.point_clouds[e.index_to]
                                                                .m_pose.inverse();

                                for (auto& p : source)
                                {
                                    p = m_src_inv * p;
                                }

                                Eigen::Affine3d m_trg_inv = sessions[edges[index_active_edge].index_session_from]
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
                            std::vector<Eigen::Vector3d> source = sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds[edges[index_active_edge].index_to].points_local;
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

                        std::vector<Eigen::Vector3d> source = sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds[edges[index_active_edge].index_to].points_local;
                        std::vector<Eigen::Vector3d> target = sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds[edges[index_active_edge].index_from].points_local;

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

// Step 3 has no single active session (unlike step 2's "Export xz/yz/xy intersection", which
// picks one output file for the one session via a save dialog), so this calls the shared
// save_intersection() (Core/export_laz.h) once per session, auto-named -- same pattern as
// "Save all marked trajectories" above.
void export_intersection_all_sessions(bool xz_intersection, bool yz_intersection, bool xy_intersection, const std::string& suffix)
{
    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
    {
        const auto& session_path = project_settings.session_file_names[i];

        if (i >= sessions.size())
        {
            std::cerr << "No loaded session for: " << session_path << std::endl;
            continue;
        }

        std::filesystem::path dir = std::filesystem::path(session_path).parent_path();
        std::string folder_name = dir.filename().string();
        std::string laz_path = (dir / (folder_name + suffix)).string();

        std::cout << "Saving intersection to LAZ: " << laz_path << std::endl;
        save_intersection(sessions[i], laz_path, xz_intersection, yz_intersection, xy_intersection, gui_intersection_width);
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

bool save_project_settings(const std::string& file_name, const ProjectSettings& _project_settings)
{
    std::cout << "saving file: '" << file_name << "'" << std::endl;

    nlohmann::json jj;

    nlohmann::json jsession_file_names;
    for (const auto& pc : _project_settings.session_file_names)
    {
        nlohmann::json jfn{ { "session_file_name", toSessionPath(pc, file_name) } };
        jsession_file_names.push_back(jfn);
    }
    jj["session_file_names"] = jsession_file_names;

    nlohmann::json jloop_closure_edges;
    for (const auto& edge : edges)
    {
        if (!edge.is_valid)
            continue;
        nlohmann::json jloop_closure_edge{
            { "px", edge.relative_pose_tb.px },
            { "py", edge.relative_pose_tb.py },
            { "pz", edge.relative_pose_tb.pz },
            { "om", edge.relative_pose_tb.om },
            { "fi", edge.relative_pose_tb.fi },
            { "ka", edge.relative_pose_tb.ka },
            { "w_px", edge.relative_pose_tb_weights.px },
            { "w_py", edge.relative_pose_tb_weights.py },
            { "w_pz", edge.relative_pose_tb_weights.pz },
            { "w_om", edge.relative_pose_tb_weights.om },
            { "w_fi", edge.relative_pose_tb_weights.fi },
            { "w_ka", edge.relative_pose_tb_weights.ka },
            { "index_from", edge.index_from },
            { "index_to", edge.index_to },
            { "is_fixed_px", edge.is_fixed_px },
            { "is_fixed_py", edge.is_fixed_py },
            { "is_fixed_pz", edge.is_fixed_pz },
            { "is_fixed_om", edge.is_fixed_om },
            { "is_fixed_fi", edge.is_fixed_fi },
            { "is_fixed_ka", edge.is_fixed_ka },
            { "index_session_from", edge.index_session_from },
            { "index_session_to", edge.index_session_to },
        };
        jloop_closure_edges.push_back(jloop_closure_edge);
    }
    jj["loop_closure_edges"] = jloop_closure_edges;
    jj["build_info"] = buildInfoJson();

    std::ofstream fs(file_name);
    if (!fs.good())
        return false;
    fs << jj.dump(2);
    fs.close();

    return true;
}

void update_timestamp_offset()
{
    std::cout << "update_timestamp" << std::endl;
    time_stamp_offset = std::numeric_limits<double>::max();

    for (const auto& s : sessions)
    {
        if (!s.point_clouds_container.point_clouds.empty() && !s.point_clouds_container.point_clouds[0].local_trajectory.empty())
        {
            double ts = s.point_clouds_container.point_clouds[0].local_trajectory[0].timestamps.first;
            if (ts < time_stamp_offset)
                time_stamp_offset = ts;
        }
    }

    std::cout << "new time_stamp_offset = " << time_stamp_offset << std::endl;
}

bool revert(std::vector<Session>& sessions)
{
    for (auto& session : sessions)
    {
        for (auto& pc : session.point_clouds_container.point_clouds)
            pc.m_pose = pc.m_pose_temp;
    }
    return true;
}

bool revert_to_initial(std::vector<Session>& sessions)
{
    for (auto& session : sessions)
    {
        for (auto& pc : session.point_clouds_container.point_clouds)
            pc.m_pose = pc.m_initial_pose;
    }
    return true;
}

bool save_results(std::vector<Session>& sessions)
{
    std::string failed;
    for (auto& session : sessions)
    {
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

bool loadProject(const std::string& file_name, ProjectSettings& _project_settings)
{
    std::cout << "Opening project file: '" << file_name << "'\n";

    try
    {
        std::ifstream fs(file_name);
        if (!fs.good())
            return false;
        nlohmann::json data = nlohmann::json::parse(fs);
        fs.close();

        _project_settings.row_ids.clear();
        _project_settings.session_file_names.clear();
        adding_to_loaded_sessions = false;

        std::cout << "Contained sessions:\n";

        for (const auto& fn_json : data["session_file_names"])
        {
            const std::string fn = resolveProjectPath(fn_json["session_file_name"].get<std::string>(), file_name);
            _project_settings.session_file_names.push_back(fn);
            std::cout << "'" << fn << "'";
            if (!fs::exists(fn))
                std::cout << "  (WARNING: session file does not exist! Please manually adapt path)";
            std::cout << "\n";
        }

        edges.clear();
        for (const auto& edge_json : data["loop_closure_edges"])
        {
            Edge edge;
            edge.index_from = edge_json["index_from"];
            edge.index_to = edge_json["index_to"];
            edge.is_fixed_fi = edge_json["is_fixed_fi"];
            edge.is_fixed_ka = edge_json["is_fixed_ka"];
            edge.is_fixed_om = edge_json["is_fixed_om"];
            edge.is_fixed_px = edge_json["is_fixed_px"];
            edge.is_fixed_py = edge_json["is_fixed_py"];
            edge.is_fixed_pz = edge_json["is_fixed_pz"];
            edge.relative_pose_tb.fi = edge_json["fi"];
            edge.relative_pose_tb.ka = edge_json["ka"];
            edge.relative_pose_tb.om = edge_json["om"];
            edge.relative_pose_tb.px = edge_json["px"];
            edge.relative_pose_tb.py = edge_json["py"];
            edge.relative_pose_tb.pz = edge_json["pz"];
            edge.relative_pose_tb_weights.fi = edge_json["w_fi"];
            edge.relative_pose_tb_weights.ka = edge_json["w_ka"];
            edge.relative_pose_tb_weights.om = edge_json["w_om"];
            edge.relative_pose_tb_weights.px = edge_json["w_px"];
            edge.relative_pose_tb_weights.py = edge_json["w_py"];
            edge.relative_pose_tb_weights.pz = edge_json["w_pz"];
            edge.index_session_from = edge_json["index_session_from"];
            edge.index_session_to = edge_json["index_session_to"];
            edges.push_back(edge);
        }

        std::cout << "Found " << edges.size() << "edges\nOpening done\n";
    } catch (std::exception& e)
    {
        std::cout << "can't load project settings: " << e.what() << std::endl;
        return false;
    }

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
        loadProject(fs::path(input_file_name).string(), project_settings);
    }
}

void saveProjectTo(const std::string& output_file_name)
{
    if (save_project_settings(fs::path(output_file_name).string(), project_settings))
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
            project_settings.session_file_names.push_back(input_file_name);
        }

        if (loaded_sessions)
            adding_to_loaded_sessions = true;
        loaded_sessions = false;
        time_stamp_offset = 0.0;
    }
}

void appendSession(const std::string& ps);
void finishLoadingSessions();
void loadSessions();

// Adds a session file to the project unless it is already there; returns whether it was added.
bool addSessionFile(const std::string& path)
{
    const auto& names = project_settings.session_file_names;
    if (std::find(names.begin(), names.end(), path) != names.end())
    {
        std::cout << "Session file already in project: '" << path << "'" << std::endl;
        return false;
    }
    std::cout << "Adding session file: '" << path << "'" << std::endl;
    project_settings.session_file_names.push_back(path);
    return true;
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
            loadProject(path.string(), project_settings);
            return;
        }
    }

    std::vector<std::string> added;
    for (const auto& path : paths)
    {
        const std::string ext = ext_of(path);
        if (ext != ".mjs" && ext != ".json" && !Session::is_point_cloud_file(path.string()))
        {
            std::cout << "Ignoring dropped file: '" << path.string() << "'" << std::endl;
            continue;
        }
        if (addSessionFile(path.string()))
            added.push_back(path.string());
    }

    if (added.empty())
    {
        pfd::message(
            "Unsupported file",
            "Drop a project (*.mjp), session files (*.mjs, *.json) or point clouds (*.laz, *.las).",
            pfd::choice::ok,
            pfd::icon::warning);
        return;
    }
    setLocationHintFromFile(added.back());

    if (loaded_sessions)
    {
        for (const auto& ps : added)
            appendSession(ps);
        finishLoadingSessions();
    }
    else
    {
        time_stamp_offset = 0.0;
        loadSessions();
    }
}

void appendSession(const std::string& ps)
{
    {
        Session session;
        session.load(fs::path(ps).string(), is_decimate, bucket_x, bucket_y, bucket_z, calculate_offset);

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

        sessions.push_back(std::move(session));
        if (sessions.back().is_ground_truth)
            index_gt = sessions.size() - 1;
    }
}

// Reorders (ground truth first), recolors and re-uploads the loaded sessions.
void finishLoadingSessions()
{
    // reorder: ground truth sessions first. The order is decided before any session is moved, and each session is
    // moved, not copied, so the points of all sessions are not held twice.
    std::vector<size_t> order;
    for (size_t i = 0; i < sessions.size(); i++)
        if (sessions[i].is_ground_truth)
            order.push_back(i);
    for (size_t i = 0; i < sessions.size(); i++)
        if (!sessions[i].is_ground_truth)
            order.push_back(i);

    std::vector<Session> sessions_reorder;
    sessions_reorder.reserve(sessions.size());
    std::vector<std::string> session_file_names_reordered;
    project_settings.ensureRowIds();
    std::vector<int> row_ids;
    std::map<int, int> map_reorder;
    for (size_t new_index = 0; new_index < order.size(); new_index++)
    {
        sessions_reorder.push_back(std::move(sessions[order[new_index]]));
        session_file_names_reordered.push_back(project_settings.session_file_names[order[new_index]]);
        row_ids.push_back(project_settings.row_ids[order[new_index]]);
        map_reorder[static_cast<int>(order[new_index])] = static_cast<int>(new_index);
    }
    sessions = std::move(sessions_reorder);
    project_settings.session_file_names = session_file_names_reordered;
    project_settings.row_ids = std::move(row_ids);
    gizmo_pivot.reset(); // holds a session index

    for (auto& e : edges)
    {
        if (!e.is_valid)
            continue;
        e.index_session_from = map_reorder[e.index_session_from];
        e.index_session_to = map_reorder[e.index_session_to];
    }

    std::cout << "sessions reordered, ground truth should be in front" << std::endl;
    for (const auto& s : sessions)
    {
        std::cout << "session: '" << s.session_file_name << "' ground truth [" << int(s.is_ground_truth) << "]" << std::endl;
    }

    assignDistinctSessionColors(sessions);
    invalidateSessionRenderers();

    // update time_stamp_offset
    std::cout << "update time_stamp_offset" << std::endl;
    for (const auto& s : sessions)
    {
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
}

void loadSessions()
{
    sessions.clear();
    session_drag_preview_poses.clear();
    for (const auto& ps : project_settings.session_file_names)
        appendSession(ps);
    loaded_sessions = true;
    adding_to_loaded_sessions = false;

    finishLoadingSessions();
}

//! Removes the sessions marked in `marked` (indexed like project_settings.session_file_names). Edges to a
//! removed session are marked invalid and the others renumbered; state holding a session or edge index is reset.
void removeSessions(const std::vector<bool>& marked)
{
    HDMAPPING_ASSERT(marked.size() == project_settings.session_file_names.size());

    std::vector<int> new_index(marked.size(), -1);
    int next_index = 0;
    for (size_t i = 0; i < marked.size(); i++)
        if (!marked[i])
            new_index[i] = next_index++;

    for (size_t i = marked.size(); i > 0; --i)
    {
        const size_t idx = i - 1;
        if (!marked[idx])
            continue;

        std::cout << "Removing session: " << project_settings.session_file_names[idx] << std::endl;
        project_settings.session_file_names.erase(project_settings.session_file_names.begin() + idx);
        if (idx < project_settings.row_ids.size())
            project_settings.row_ids.erase(project_settings.row_ids.begin() + idx);
        if (idx < sessions.size())
            sessions.erase(sessions.begin() + idx);
    }

    // Removing the last pending addition restores the current project without reloading unsaved poses.
    if (adding_to_loaded_sessions && sessions.size() == project_settings.session_file_names.size())
    {
        loaded_sessions = !sessions.empty();
        adding_to_loaded_sessions = false;
    }

    for (auto& e : edges)
    {
        if (!e.is_valid)
            continue;
        HDMAPPING_ASSERT(e.index_session_from < (int)new_index.size() && e.index_session_to < (int)new_index.size());
        e.index_session_from = new_index[e.index_session_from];
        e.index_session_to = new_index[e.index_session_to];
        e.is_valid = e.index_session_from >= 0 && e.index_session_to >= 0;
    }

    // Edge editing holds edge and session indices; leave it rather than renumber them.
    is_loop_closure_gui = false;
    manipulate_active_edge = false;
    edge_gizmo = false;
    index_active_edge = -1;
    edge_list_scrolled_to = -1;

    // The ground truth and gizmo flags moved with their sessions; take the indices from them.
    index_gt = -1;
    index_gizmo = -1;
    for (size_t i = 0; i < sessions.size(); i++)
    {
        if (sessions[i].is_ground_truth)
            index_gt = static_cast<int>(i);
        if (sessions[i].is_gizmo)
            index_gizmo = static_cast<int>(i);
    }
    old_index_gt = index_gt;
    old_index_gizmo = index_gizmo;

    session_drag_preview_poses.clear();
    gizmo_pivot.reset();
    invalidateSessionRenderers();
}

void generate_loop_closures(const std::vector<Session>& sessions, std::vector<Edge>& edges)
{
    edges.clear();
    // Implementation for generating loop closures

    // bool found_edge = false;

    for (int i1 = 0; i1 < sessions.size(); i1++)
    {
        for (int j1 = 0; j1 < sessions[i1].point_clouds_container.point_clouds.size(); j1++)
        {
            Eigen::Affine3d pose_i = sessions[i1].point_clouds_container.point_clouds[j1].m_pose;

            for (int i2 = i1 + 1; i2 < sessions.size(); i2++)
            {
                for (int j2 = 0; j2 < sessions[i2].point_clouds_container.point_clouds.size(); j2++)
                {
                    Eigen::Affine3d pose_j = sessions[i2].point_clouds_container.point_clouds[j2].m_pose;

                    if ((pose_i.translation() - pose_j.translation()).norm() < 10.0) // Example threshold for proximity
                    {
                        // found_edge = true;
                        //  Create a loop closure edge between pose_i and pose_j
                        /*Edge edge;
                        edge.index_session_from = i1;
                        edge.index_from = j1;
                        edge.index_session_to = i2;
                        edge.index_to = j2;

                            // Initialize other edge parameters as needed
                            edges.push_back(edge);*/

                        Edge edge;

                        edge.index_session_from = i1;
                        edge.index_session_to = i2;

                        edge.index_from = j1;
                        edge.index_to = j2;

                        std::cout << "Found loop closure edge between session " << i1 << " (pose " << j1 << ") and session " << i2
                                  << " (pose " << j2 << ")" << std::endl;

                        edge.relative_pose_tb = pose_tait_bryan_from_affine_matrix(
                            sessions[edge.index_session_from].point_clouds_container.point_clouds[edge.index_from].m_pose.inverse() *
                            sessions[edge.index_session_to].point_clouds_container.point_clouds[edge.index_to].m_pose);

                        edge.relative_pose_tb_weights.px = 1.0;
                        edge.relative_pose_tb_weights.py = 1.0;
                        edge.relative_pose_tb_weights.pz = 1.0;
                        edge.relative_pose_tb_weights.om = 1.0;
                        edge.relative_pose_tb_weights.fi = 1.0;
                        edge.relative_pose_tb_weights.ka = 1.0;

                        edges.push_back(edge);

                        // j1 += 20;
                        // j2 += 20;
                    }
                }
            } // for(int i2 = i1 + 1; i2 < sessions.size(); i2++)
        } // for(int j1 = 0; j1 < sessions[i1].point_clouds_container.point_clouds.size(); j1++)
    } // for(int i1 = 0; i1 < sessions.size(); i1++)
}

void icp_all_edges(std::vector<Session>& sessions, std::vector<Edge>& edges, float sr)
{
    std::cout << "icp_all_edges" << std::endl;

    int number_of_iterations = 10;

    for (size_t index_active_edge = 0; index_active_edge < edges.size(); index_active_edge++)
    {
        if (!edges[index_active_edge].is_valid)
            continue;
        PairWiseICP icp;
        auto m_pose = affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

        std::vector<Eigen::Vector3d> source;
        auto& e = edges[index_active_edge];
        for (int i = -num_edge_extended_before; i <= num_edge_extended_after; i++)
        {
            int index_src = e.index_to + i;
            if (index_src >= 0 &&
                index_src < sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds.size())
            {
                Eigen::Affine3d m_src =
                    sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds.at(index_src).m_pose;
                for (int k = 0; k <
                     sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds[index_src].points_local.size();
                     k++)
                {
                    Eigen::Vector3d p_g = m_src *
                        sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds[index_src].points_local[k];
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
                index_trg < sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.size())
            {
                Eigen::Affine3d m_trg =
                    sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_trg).m_pose;
                for (int k = 0; k < sessions[edges[index_active_edge].index_session_from]
                                        .point_clouds_container.point_clouds[index_trg]
                                        .points_local.size();
                     k++)
                {
                    Eigen::Vector3d p_g = m_trg *
                        sessions[edges[index_active_edge].index_session_from]
                            .point_clouds_container.point_clouds[index_trg]
                            .points_local[k];
                    target.push_back(p_g);
                }
                // point_clouds_container.point_clouds.at(index_src).render(m_src, 1);
            }
        }

        Eigen::Affine3d m_src_inv =
            sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds[e.index_to].m_pose.inverse();

        for (auto& p : source)
        {
            p = m_src_inv * p;
        }

        Eigen::Affine3d m_trg_inv =
            sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds[e.index_from].m_pose.inverse();

        for (auto& p : target)
        {
            p = m_trg_inv * p;
        }

        if (icp.compute(source, target, sr, number_of_iterations, m_pose))
            edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_pose);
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

        ImGui::NewLine();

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
            bool is_first_gt = false;

            if (sessions.size() > 0)
            {
                if (sessions[0].is_ground_truth)
                    is_first_gt = true;
            }

            Eigen::Affine3d m_gt = Eigen::Affine3d::Identity();
            if (sessions.size() > 0)
            {
                int index_point_clouds = -1;
                int index_local_trajectory = -1;
                bool found = false;
                for (size_t a = 0; a < sessions[0].point_clouds_container.point_clouds.size(); a++)
                {
                    for (size_t b = 0; b < sessions[0].point_clouds_container.point_clouds[a].local_trajectory.size(); b++)
                    {
                        if (sessions[0].point_clouds_container.point_clouds[a].local_trajectory[b].timestamps.first > time_stamp_offset)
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
                    m_gt = sessions[0].point_clouds_container.point_clouds[index_point_clouds].m_pose *
                        sessions[0].point_clouds_container.point_clouds[index_point_clouds].local_trajectory[index_local_trajectory].m_pose;
                }
            }

            // for (auto& session : sessions)
            for (auto& session : sessions)
            {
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
                        auto it =
                            std::find(project_settings.session_file_names.begin(), project_settings.session_file_names.end(), session_file);

                        if (it == project_settings.session_file_names.end())
                        {
                            std::cout << "Adding session file: '" << session_file << "'" << std::endl;
                            project_settings.session_file_names.push_back(session_file.string());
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
        if (project_settings.session_file_names.size() > 0)
        {
            ImGui::Separator();

            const bool sessions_ready = loaded_sessions && sessions.size() == project_settings.session_file_names.size();
            if (ImGui::BeginTable("Sessions", sessions_ready ? 5 : 1, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV))
            {
                ImGui::TableSetupColumn("Session", ImGuiTableColumnFlags_WidthStretch);
                if (sessions_ready)
                {
                    ImGui::TableSetupColumn("Visible", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Ground truth", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Gizmo", ImGuiTableColumnFlags_WidthFixed);
                    ImGui::TableSetupColumn("Color", ImGuiTableColumnFlags_WidthFixed);
                }
                ImGui::TableHeadersRow();

                project_settings.ensureRowIds();
                for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                {
                    const auto& path = project_settings.session_file_names[i];
                    ImGui::PushID(project_settings.row_ids[i]);
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    const float width = ImGui::GetContentRegionAvail().x - ImGui::GetTreeNodeToLabelSpacing();
                    const auto label = sessionPathLabel(path, width);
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
                        auto& session = sessions[i];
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
                        if (ImGui::RadioButton("##groundTruth", &index_gt, static_cast<int>(i)) && old_index_gt == i)
                            index_gt = -1;
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip("Select session as unmovable reference");

                        ImGui::TableSetColumnIndex(3);
                        ImGui::BeginDisabled(!session.visible || session.is_ground_truth || is_loop_closure_gui);
                        if (ImGui::RadioButton("##gizmo", &index_gizmo, static_cast<int>(i)) && old_index_gizmo == i)
                            index_gizmo = -1;
                        ImGui::EndDisabled();

                        ImGui::TableSetColumnIndex(4);
                        ImGui::BeginDisabled(!session.visible);
                        ImGui::ColorEdit3("##color", session.render_color, ImGuiColorEditFlags_NoInputs);
                        ImGui::EndDisabled();
                        for (auto& pc : clouds)
                        {
                            std::copy_n(session.render_color, 3, pc.traj_color);
                            std::copy_n(session.render_color, 3, pc.render_color);
                        }
                    }
                    ImGui::PopID();
                }
                ImGui::EndTable();
            }

            if (sessions_ready)
            {
                if ((old_index_gt != index_gt) || (old_index_gizmo != index_gizmo))
                {
                    for (size_t i = 0; i < sessions.size(); i++)
                    {
                        sessions[i].is_ground_truth = (i == index_gt);
                        sessions[i].is_gizmo = (i == index_gizmo);
                    }

                    // set rotation center to gizmo
                    if (index_gizmo >= 0 && index_gizmo < sessions.size() &&
                        sessions[index_gizmo].point_clouds_container.point_clouds.size() > 0)
                    {
                        setNewRotationCenter(sessions[index_gizmo].point_clouds_container.point_clouds[0].m_pose.translation());
                    }
                    old_index_gt = index_gt;
                    old_index_gizmo = index_gizmo;
                }
            }

            ImGui::BeginDisabled((project_settings.session_file_names.size() < 2) || (index_gizmo == -1));
            {
                ImGui::Checkbox("Gizmo all sessions", &gizmo_all_sessions);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Gizmo will move all sessions except ground truth one");
            }
            ImGui::EndDisabled();

            if (sessions_ready && index_gizmo != -1)
            {
                Eigen::Vector4d clip_planes[raylib_widgets::SectionTool::kPlaneCount];
                const bool picking_turned_on = gizmo_pivot.gui(
                    gizmo_pivot.world(sessions, index_gizmo),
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

            if (project_settings.session_file_names.size() == sessions.size())
            {
                number_visible_sessions = 0;

                bool first_session_index_found = false;
                visible_sessions = {};
                for (size_t index = 0; index < sessions.size(); index++)
                {
                    if (sessions[index].visible)
                    {
                        visible_sessions.emplace(static_cast<int>(index));
                        number_visible_sessions++;
                        if (!first_session_index_found)
                        {
                            first_session_index = index;
                            second_session_index = index;
                            first_session_index_found = true;
                        }
                        else
                        {
                            second_session_index = index;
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
                        for (int i = 0; i < nr_iter; i++)
                        {
                            std::cout << "Iteration [" << i + 1 << "] of: " << nr_iter << std::endl;
                            optimize(sessions, edges, motion_model_weights);
                        }
                        optimized = true;
                    }

                    // if (optimized)
                    //{
                    ImGui::SameLine();
                    if (ImGui::Button("Revert"))
                        revert(sessions);
                    ImGui::SameLine();
                    if (ImGui::Button("Save results"))
                        save_results(sessions);
                    ImGui::SameLine();
                    if (ImGui::Button("Revert to initial"))
                        revert_to_initial(sessions);
                    //}

                    if (ImGui::Button("Generate loop closures"))
                    {
                        generate_loop_closures(sessions, edges);
                    }

                    if (ImGui::Button("ICP all edges"))
                    {
                        icp_all_edges(sessions, edges, search_radius);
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

        if (is_loop_closure_gui)
        {
            // sessions[first_session_index].point_clouds_container.point_clouds.at(index_loop_closure_source).render(false,
            // observation_picking, viewer_decmiate_point_cloud, false, false, false, false, false, false, false, false, false, false,
            // false, false, 100000);
            // sessions[second_session_index].point_clouds_container.point_clouds.at(index_loop_closure_target).render(false,
            // observation_picking, viewer_decmiate_point_cloud, false, false, false, false, false, false, false, false, false, false,
            // false, false, 100000);

            if (index_loop_closure_source >= 0 &&
                index_loop_closure_source < (int)sessions[first_session_index].point_clouds_container.point_clouds.size())
            {
                if (update_rotation_center)
                {
                    rotation_center.x() = sessions[first_session_index]
                                              .point_clouds_container.point_clouds[index_loop_closure_source]
                                              .m_pose.translation()
                                              .x();
                    rotation_center.y() = sessions[first_session_index]
                                              .point_clouds_container.point_clouds[index_loop_closure_source]
                                              .m_pose.translation()
                                              .y();
                    rotation_center.z() = sessions[first_session_index]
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
                        sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_src).m_pose;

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

    if (is_loop_closure_gui)
    {
        if (manipulate_active_edge)
        {
            if (edges.size() > 0)
            {
                /*int index_src = edges[index_active_edge].index_from;
                int index_trg = edges[index_active_edge].index_to;

                Eigen::Affine3d m_src =
                    sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_src).m_pose;
                Eigen::Affine3d m_trg = m_src * affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_src).render(
                    m_src,
                    viewer_decimate_point_cloud,
                    viewer_reduce_rendered_trajectory,
                    sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_src).render_color);
                sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds.at(index_trg).render(
                    m_trg,
                    viewer_decimate_point_cloud,
                    viewer_reduce_rendered_trajectory,
                    sessions[edges[index_active_edge].index_session_to].point_clouds_container.point_clouds.at(index_trg).render_color);*/

                int index_src = edges[index_active_edge].index_from;
                int index_trg = edges[index_active_edge].index_to;

                // The active edge's own sessions, not the first/second_session_index globals: those
                // are re-synced every frame by settings_gui()'s visibility loop for the "pick two
                // sessions for a new edge" UI, independent of which edge is active here, so they can
                // (and do) drift from this edge's actual sessions and index into the wrong one.
                const int active_session_from = edges[index_active_edge].index_session_from;
                const int active_session_to = edges[index_active_edge].index_session_to;

                Eigen::Affine3d _m_src = sessions[active_session_from].point_clouds_container.point_clouds.at(index_src).m_pose;
                Eigen::Affine3d _m_trg = _m_src * affine_matrix_from_pose_tait_bryan(edges[index_active_edge].relative_pose_tb);

                Eigen::Affine3d m_src_0 =
                    sessions[active_session_from].point_clouds_container.point_clouds.at(index_loop_closure_source).m_pose;

                for (int i = index_loop_closure_source - num_edge_extended_before; i <= index_loop_closure_source + num_edge_extended_after;
                     i++)
                {
                    if (i >= 0 && i < sessions[active_session_from].point_clouds_container.point_clouds.size() &&
                        sessions[active_session_from].point_clouds_container.point_clouds.size() > 0)
                    {
                        // ObservationPicking observation_picking;
                        // point_clouds_container.point_clouds.at(i).render(false, observation_picking, 1, 1, false, false, false, 10000,
                        // false);

                        Eigen::Affine3d m_src_curr = sessions[active_session_from].point_clouds_container.point_clouds.at(i).m_pose;
                        Eigen::Affine3d m_src = _m_src * (m_src_0.inverse() * m_src_curr);

                        renderScanAtPose(
                            active_session_from,
                            i,
                            m_src,
                            viewer_decimate_point_cloud,
                            viewer_reduce_rendered_trajectory,
                            sessions[active_session_from].point_clouds_container.point_clouds.at(i).render_color,
                            /*useSceneColorMode=*/false,
                            sessions[active_session_from].point_clouds_container.xz_intersection,
                            sessions[active_session_from].point_clouds_container.yz_intersection,
                            sessions[active_session_from].point_clouds_container.xy_intersection,
                            sessions[active_session_from].point_clouds_container.intersection_width);
                    }
                }

                Eigen::Affine3d m_trg_0 =
                    sessions[active_session_to].point_clouds_container.point_clouds.at(index_loop_closure_target).m_pose;

                for (int i = index_loop_closure_target - num_edge_extended_before; i <= index_loop_closure_target + num_edge_extended_after;
                     i++)
                {
                    if (i >= 0 && i < sessions[active_session_to].point_clouds_container.point_clouds.size() &&
                        sessions[active_session_to].point_clouds_container.point_clouds.size() > 0)
                    {
                        // ObservationPicking observation_picking;
                        // point_clouds_container.point_clouds.at(i).render(false, observation_picking, 1, 1, false, false, false, 10000,
                        // false);
                        Eigen::Affine3d m_trg_curr = sessions[active_session_to].point_clouds_container.point_clouds.at(i).m_pose;
                        Eigen::Affine3d m_trg = _m_trg * (m_trg_0.inverse() * m_trg_curr);

                        renderScanAtPose(
                            active_session_to,
                            i,
                            m_trg,
                            viewer_decimate_point_cloud,
                            viewer_reduce_rendered_trajectory,
                            sessions[active_session_to].point_clouds_container.point_clouds.at(i).render_color,
                            /*useSceneColorMode=*/false,
                            sessions[active_session_to].point_clouds_container.xz_intersection,
                            sessions[active_session_to].point_clouds_container.yz_intersection,
                            sessions[active_session_to].point_clouds_container.xy_intersection,
                            sessions[active_session_to].point_clouds_container.intersection_width);
                    }
                }
            }
        }
        else
        {
            ObservationPicking observation_picking;

            /*sessions[first_session_index]
                .point_clouds_container.point_clouds.at(index_loop_closure_source)
                .render(
                    false,
                    observation_picking,
                    viewer_decimate_point_cloud,
                    viewer_reduce_rendered_trajectory,
                    false,
                    false,
                    false,
                    100000,
                    false);*/

            for (int i = index_loop_closure_source - num_edge_extended_before; i <= index_loop_closure_source + num_edge_extended_after;
                 i++)
            {
                if (i >= 0 && i < sessions[first_session_index].point_clouds_container.point_clouds.size() &&
                    sessions[first_session_index].point_clouds_container.point_clouds.size() > 0)
                {
                    // ObservationPicking observation_picking;
                    // point_clouds_container.point_clouds.at(i).render(false, observation_picking, 1, 1, false, false, false, 10000,
                    // false);
                    Eigen::Affine3d m_src = sessions[first_session_index].point_clouds_container.point_clouds.at(i).m_pose;

                    renderScan(
                        first_session_index,
                        i,
                        false,
                        observation_picking,
                        viewer_decimate_point_cloud,
                        viewer_reduce_rendered_trajectory,
                        sessions[first_session_index].point_clouds_container.xz_intersection,
                        sessions[first_session_index].point_clouds_container.yz_intersection,
                        sessions[first_session_index].point_clouds_container.xy_intersection,
                        sessions[first_session_index].point_clouds_container.intersection_width,
                        false);
                }
            }

            /*sessions[second_session_index]
                .point_clouds_container.point_clouds.at(index_loop_closure_target)
                .render(
                    false,
                    observation_picking,
                    viewer_decimate_point_cloud,
                    viewer_reduce_rendered_trajectory,
                    false,
                    false,
                    false,
                    100000,
                    false);*/

            for (int i = index_loop_closure_target - num_edge_extended_before; i <= index_loop_closure_target + num_edge_extended_after;
                 i++)
            {
                if (i >= 0 && i < sessions[second_session_index].point_clouds_container.point_clouds.size() &&
                    sessions[second_session_index].point_clouds_container.point_clouds.size() > 0)
                {
                    // ObservationPicking observation_picking;
                    // point_clouds_container.point_clouds.at(i).render(false, observation_picking, 1, 1, false, false, false, 10000,
                    // false);
                    Eigen::Affine3d m_src = sessions[second_session_index].point_clouds_container.point_clouds.at(i).m_pose;

                    renderScan(
                        second_session_index,
                        i,
                        false,
                        observation_picking,
                        viewer_decimate_point_cloud,
                        viewer_reduce_rendered_trajectory,
                        sessions[second_session_index].point_clouds_container.xz_intersection,
                        sessions[second_session_index].point_clouds_container.yz_intersection,
                        sessions[second_session_index].point_clouds_container.xy_intersection,
                        sessions[second_session_index].point_clouds_container.intersection_width,
                        false);
                }
            }
        }

        // sessions[first_session_index].point_clouds_container.render();

        beginLineStrip();
        for (auto& pc : sessions[first_session_index].point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            lineStripVertex3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3));
        }
        endLineStrip();

        int i = 0;
        for (auto& pc : sessions[first_session_index].point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            labelPos3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3) + 0.1);
            labelText(std::to_string(i).c_str());
            i++;
        }

        beginLineStrip();
        for (auto& pc : sessions[second_session_index].point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            lineStripVertex3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3));
        }
        endLineStrip();

        i = 0;
        for (auto& pc : sessions[second_session_index].point_clouds_container.point_clouds)
        {
            color3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
            labelPos3f(pc.m_pose(0, 3), pc.m_pose(1, 3), pc.m_pose(2, 3) + 0.1);
            labelText(std::to_string(i).c_str());
            i++;
        }

        for (size_t i = 0; i < sessions.size(); i++)
        {
            for (size_t j = 0; j < sessions[i].pose_graph_loop_closure.edges.size(); j++)
            {
                int index_src = sessions[i].pose_graph_loop_closure.edges[j].index_from;
                int index_trg = sessions[i].pose_graph_loop_closure.edges[j].index_to;

                color3f(0.0f, 0.0f, 1.0f);
                rlBegin(RL_LINES);
                auto v1 = sessions[i].point_clouds_container.point_clouds.at(index_src).m_pose.translation();
                auto v2 = sessions[i].point_clouds_container.point_clouds.at(index_trg).m_pose.translation();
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
            if (!edges[i].is_valid)
                continue;
            int index_src = edges[i].index_from;
            int index_trg = edges[i].index_to;

            int index_session_from = edges[i].index_session_from;
            int index_session_to = edges[i].index_session_to;

            if (sessions[index_session_from].is_ground_truth || sessions[index_session_to].is_ground_truth)
                color3f(0.0f, 1.0f, 1.0f);
            else
                color3f(1.0f, 1.0f, 0.0f);

            rlBegin(RL_LINES);
            auto v1 = sessions[index_session_from].point_clouds_container.point_clouds.at(index_src).m_pose.translation();
            auto v2 = sessions[index_session_to].point_clouds_container.point_clouds.at(index_trg).m_pose.translation();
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
        for (auto& session : sessions)
        {
            if (session.visible)
            {
                const size_t session_idx = static_cast<size_t>(&session - sessions.data());
                const auto preview_it = session_drag_preview_poses.find(session_idx);
                if (preview_it != session_drag_preview_poses.end())
                {
                    // This session's gizmo is actively being dragged this frame: draw straight
                    // from its cached GPU buffers with the in-progress pose, no re-upload.
                    const auto& preview_poses = preview_it->second;
                    for (size_t j = 0; j < session.point_clouds_container.point_clouds.size() && j < preview_poses.size(); j++)
                    {
                        renderScanAtPose(
                            static_cast<int>(session_idx),
                            static_cast<int>(j),
                            preview_poses[j],
                            viewer_decimate_point_cloud,
                            viewer_reduce_rendered_trajectory,
                            session.point_clouds_container.point_clouds[j].render_color,
                            /*useSceneColorMode=*/true,
                            session.point_clouds_container.xz_intersection,
                            session.point_clouds_container.yz_intersection,
                            session.point_clouds_container.xy_intersection,
                            session.point_clouds_container.intersection_width);
                    }
                }
                else
                {
                    renderSession(session, observation_picking, viewer_decimate_point_cloud, viewer_reduce_rendered_trajectory);
                }
                renderGroundControlPoints(session.ground_control_points, session.point_clouds_container);
                renderControlPoints(session.control_points, session.point_clouds_container);

                ////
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

    measure_tool.draw3D();

    rlImGuiBegin();

    ShowMainDockSpace();

    // Before the loop closure check: opening loop closure clears the gizmo session, which also stops pivot picking.
    gizmo_pivot.validate(sessions, index_gizmo, gizmo_all_sessions);
    gizmo_hovered = false;

    if (!is_loop_closure_gui)
    {
        // Commits `candidate_poses` into session i's point clouds for real: writes m_pose,
        // pose and the gui_translation/gui_rotation mirrors. This is the only place that
        // mutates the session data model, so it's the only frame syncSessionRenderers()
        // sees a pose change and rebuilds that session's GPU buffers.
        auto commit_session_poses = [](size_t i, const std::vector<Eigen::Affine3d>& candidate_poses)
        {
            for (size_t j = 0; j < candidate_poses.size(); j++)
            {
                auto& pc = sessions[i].point_clouds_container.point_clouds[j];
                pc.m_pose = candidate_poses[j];
                pc.pose = pose_tait_bryan_from_affine_matrix(pc.m_pose);
                pc.gui_translation[0] = (float)pc.pose.px;
                pc.gui_translation[1] = (float)pc.pose.py;
                pc.gui_translation[2] = (float)pc.pose.pz;
                pc.gui_rotation[0] = (float)(pc.pose.om * RAD_TO_DEG);
                pc.gui_rotation[1] = (float)(pc.pose.fi * RAD_TO_DEG);
                pc.gui_rotation[2] = (float)(pc.pose.ka * RAD_TO_DEG);
            }
        };

        const bool session_gizmo = index_gizmo >= 0 && index_gizmo < static_cast<int>(sessions.size()) && sessions[index_gizmo].is_gizmo &&
            !sessions[index_gizmo].is_ground_truth && !sessions[index_gizmo].point_clouds_container.point_clouds.empty();

        // While a section plane has its gizmo, the session gizmo is hidden so the two don't compete for the same drag.
        if (session_gizmo && !section_tool.gizmoActive())
        {
            // Gizmo frame: the pivot with world axes, rounded to float as m_gizmo stores it, so an untouched gizmo
            // gives exactly delta = identity below.
            Eigen::Affine3d pivot_frame = Eigen::Affine3d::Identity();
            pivot_frame.translation() = gizmo_pivot.world(sessions, index_gizmo).cast<float>().cast<double>();

            // Not while dragging: m_gizmo then holds ImGuizmo's in-progress result, and the sessions' m_pose (so the
            // pivot) stay as they were when the drag started (see session_drag_preview_poses).
            Eigen::Map<Eigen::Matrix4f> gizmo_map(m_gizmo);
            if (session_drag_preview_poses.empty())
                gizmo_map = pivot_frame.matrix().cast<float>();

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
                    m_ortho_gizmo_view,
                    m_ortho_projection,
                    ImGuizmo::TRANSLATE_X | ImGuizmo::TRANSLATE_Y | ImGuizmo::ROTATE_Z,
                    ImGuizmo::WORLD,
                    m_gizmo,
                    NULL);

            const bool dragging = ImGuizmo::IsUsing();
            gizmo_hovered = gizmo_enabled && ImGuizmo::IsOver();

            // World-frame motion of the gizmo. Applied on the left of a scan's pose, it moves the scan as if attached
            // to the gizmo, so rotations turn about the pivot.
            const Eigen::Affine3d delta = Eigen::Affine3d(gizmo_map.cast<double>()) * pivot_frame.inverse();

            // Single-session mode moves the gizmo session, "Gizmo all sessions" every session but ground truth.
            for (size_t i = 0; i < sessions.size(); i++)
            {
                const auto& point_clouds = sessions[i].point_clouds_container.point_clouds;
                const bool moved = static_cast<int>(i) == index_gizmo || (gizmo_all_sessions && !sessions[i].is_ground_truth);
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
                    commit_session_poses(i, candidate_poses);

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
                    m_ortho_gizmo_view,
                    m_ortho_projection,
                    ImGuizmo::TRANSLATE_X | ImGuizmo::TRANSLATE_Y | ImGuizmo::ROTATE_Z,
                    ImGuizmo::WORLD,
                    m_gizmo,
                    NULL);
            gizmo_hovered = ImGuizmo::IsOver();

            Eigen::Affine3d m_g = Eigen::Affine3d::Identity();

            m_g.matrix() = Eigen::Map<const Eigen::Matrix4f>(m_gizmo).cast<double>();

            const int& index_src = edges[index_active_edge].index_from;

            const Eigen::Affine3d& m_src =
                sessions[edges[index_active_edge].index_session_from].point_clouds_container.point_clouds.at(index_src).m_pose;
            edges[index_active_edge].relative_pose_tb = pose_tait_bryan_from_affine_matrix(m_src.inverse() * m_g);
        }
    }

    // Keys 1-9 set point_size, which the sessions' point clouds don't read by themselves
    const int point_size_before_keys = point_size;
    view_kbd_shortcuts();
    if (point_size != point_size_before_keys)
        applyPointSizeToSessions();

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

    if ((project_settings.session_file_names.size() > 0) && !loaded_sessions)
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
        const bool session_gizmo_visible = std::any_of(
            sessions.begin(),
            sessions.end(),
            [](const Session& s)
            {
                return s.is_gizmo && !s.is_ground_truth && !s.point_clouds_container.point_clouds.empty();
            });
        if (session_gizmo_visible || (edge_gizmo && !edges.empty()))
            setNewRotationCenter(Eigen::Map<const Eigen::Matrix4f>(m_gizmo).block<3, 1>(0, 3).cast<double>());
    }

    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false))
        openProject();

    if (project_settings.session_file_names.size() > 0)
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D, false))
            remove_gui = true;

    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_R, false)) // random colors per session
    {
        for (auto& session : sessions)
        {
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

    if (sessions.size() > 0)
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
        {
            if (io.KeyShift)
                saveProjectAs();
            else
                saveProject();
        }

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("File"))
        {
            if (ImGui::MenuItem("Open project", SHORTCUT_CTRL "+O"))
                openProject();
            if (ImGui::MenuItem("Save project", SHORTCUT_CTRL "+S", nullptr, project_settings.session_file_names.size() > 0))
                saveProject();
            if (ImGui::MenuItem("Save project as...", SHORTCUT_CTRL "+Shift+S", nullptr, project_settings.session_file_names.size() > 0))
                saveProjectAs();
            if (ImGui::IsItemHovered() && !project_file_name.empty())
                ImGui::SetTooltip("Current project: %s", project_file_name.c_str());

            ImGui::Separator();

            if (ImGui::MenuItem("Add session(s)", SHORTCUT_CTRL "+A"))
                addSession();
            if (ImGui::MenuItem("Remove session(s)", SHORTCUT_CTRL "+D", nullptr, project_settings.session_file_names.size() > 0))
                remove_gui = true;

            if (ImGui::MenuItem(
                    "Load sessions",
                    SHORTCUT_CTRL "+Shift+L",
                    nullptr,
                    (project_settings.session_file_names.size() > 0) && !loaded_sessions))
                loadSessions();

            ImGui::Separator();
            if (ImGui::MenuItem("Save session poses", nullptr, nullptr, loaded_sessions && !sessions.empty()))
                save_results(sessions);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Overwrite the poses file of every session except ground truth");

            if (ImGui::BeginMenu("Export trajectory as TUM", loaded_sessions && !sessions.empty()))
            {
                for (size_t i = 0; i < sessions.size(); i++)
                {
                    const Session& session = sessions[i];
                    // A point cloud session has no trajectory, only its scan pose
                    if (Session::is_point_cloud_file(session.session_file_name))
                        continue;

                    const fs::path session_path(session.session_file_name);
                    const std::string folder_name = session_path.parent_path().filename().string();
                    const std::string label = folder_name + "/" + session_path.filename().string() + "##tum" + std::to_string(i);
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

            if (ImGui::MenuItem("Save all point clouds as single LAZ", nullptr, nullptr, loaded_sessions && !sessions.empty()))
            {
                const std::string output_file_name = mandeye::fd::SaveFileDialog(
                    "Save all point clouds as single LAZ", mandeye::fd::LAS_LAZ_filter, ".laz", "all_sessions.laz");
                if (!output_file_name.empty())
                {
                    if (save_all_sessions_to_las(sessions, output_file_name))
                        std::cout << "Saved: " << output_file_name << std::endl;
                    else
                        pfd::message("Export failed", "Could not write '" + output_file_name + "'", pfd::choice::ok, pfd::icon::error);
                }
            }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Merge the visible scans of all visible sessions, with their current poses, into one las/laz file.\n"
                    "point_source_ID = session index. Points are written as loaded: with 'Downsample during load' on,\n"
                    "the file is downsampled too.");

            ImGui::Separator();
            if (ImGui::BeginMenu("Save all marked trajectories", sessions.size() > 0))
            {
                if (ImGui::MenuItem("Save all as las/laz files"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];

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
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as csv (timestamp Unix)##1"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];
                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as csv (timestamp Lidar, Unix)##1"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];
                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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

                ImGui::Separator();
                ImGui::Text("(x,y,z,qx,qy,qz,qw)");

                if (ImGui::MenuItem("Save all as csv (timestamp Lidar)##2"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as csv (timestamp Unix)##2"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as csv (timestamp Lidar, Unix)##2"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as TUM TXT"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];
                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }
                        Session& session = sessions[i];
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
                if (ImGui::MenuItem("Save all as TUM TXT (single folder)"))
                {
                    for (size_t i = 0; i < project_settings.session_file_names.size(); ++i)
                    {
                        const auto& session_path = project_settings.session_file_names[i];

                        if (i >= sessions.size())
                        {
                            std::cerr << "No loaded session for: " << session_path << std::endl;
                            continue;
                        }

                        Session& session = sessions[i];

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

                ImGui::EndMenu();
            }

            ImGui::Separator();

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Tools"))
        {
            ImGui::MenuItem("Normal Distributions Transform", nullptr, &is_ndt_gui, !is_loop_closure_gui && (sessions.size() > 0));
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

            ImGui::MenuItem("Instrument offset", nullptr, &is_instrument_offset_gui, !is_loop_closure_gui && (sessions.size() >= 2));
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Fixed pose of one instrument (e.g. camera session) relative to another (e.g. lidar session)\n"
                    "on the same rig, from their trajectories once both are registered. Needs 2 sessions.");

            // bool prev_is_loop_closure_gui
            ImGui::MenuItem(
                "Manual Loop Closure",
                SHORTCUT_CTRL "+L",
                &is_loop_closure_gui,
                (number_visible_sessions == 1 || number_visible_sessions == 2));
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Manually connect overlapping scan sections");

            ImGui::Separator();
            ImGui::MenuItem("Measure distance", SHORTCUT_CTRL "+M", &measure_tool.open, !is_loop_closure_gui);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Pick 2 points on the point clouds and measure the distance between them");

            ImGui::MenuItem("Section view", nullptr, &section_tool.open);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Cut the point clouds with 2 planes and keep only the section between them");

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
                for (auto& session : sessions)
                {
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
            ImGui::BeginDisabled(!(sessions.size() > 0));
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
                if (is_ortho)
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

            ImGui::MenuItem("Lock Z", "Shift + Z", &lock_z, !is_ortho);

            // ImGui::MenuItem("show_covs", nullptr, &show_covs);

            ImGui::Separator();

            ImGui::Text("Colors:");

            ImGui::ColorEdit3("Background", (float*)&bg_color, ImGuiColorEditFlags_NoInputs);
            pointsColorMenu();

            ImGui::Separator();

            ImGui::MenuItem("Settings", raylib_widgets::kSettingsShortcut, &is_settings_gui);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Show power user settings window with more parameters");

            ImGui::EndMenu();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Scene view relevant parameters");

        camMenu();

        ImGui::BeginDisabled(sessions.size() <= 0);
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
        static std::vector<bool> session_marked_for_removal;
        if (session_marked_for_removal.size() != project_settings.session_file_names.size())
            session_marked_for_removal.resize(project_settings.session_file_names.size(), false);

        ImGui::Text("Select session(s) to remove:");
        ImGui::Separator();

        for (size_t i = 0; i < project_settings.session_file_names.size(); i++)
        {
            bool checked = session_marked_for_removal[i];
            if (ImGui::Checkbox(project_settings.session_file_names[i].c_str(), &checked))
                session_marked_for_removal[i] = checked;
        }

        ImGui::Separator();

        if (ImGui::Button("Remove"))
        {
            removeSessions(session_marked_for_removal);
            session_marked_for_removal.clear();

            if (!sessions.empty())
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

    if (is_ndt_gui)
        ndt_gui();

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
        on_loop_closure_gui_close();
    }
    prev_is_loop_closure_gui = is_loop_closure_gui;

    cor_window();

    info_window(infoLines, appShortcuts);

    end3DAndDrawLabels();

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
            if ((sessions.size() > 0) && (number_visible_sessions > 0) && is_loop_closure_gui)
            {
                getClosestTrajectoriesPoint(
                    sessions,
                    x,
                    y,
                    first_session_index,
                    second_session_index,
                    number_visible_sessions,
                    index_loop_closure_source,
                    index_loop_closure_target,
                    io.KeyCtrl,
                    time_stamp_offset);
            }
            else if (io.KeyCtrl)
            {
                setNewRotationCenterToClosestTrajectoryPoint(sessions, x, y);
            }
        }

        // A press on a gizmo moves the session, it doesn't pick a point.
        const bool pick_click = glut_button == GLUT_LEFT_BUTTON && !io.KeyCtrl && !io.KeyShift && !(state == GLUT_DOWN && gizmo_hovered);
        if (pick_click && measure_tool.isPicking())
            measure_tool.onLeftButton(state == GLUT_DOWN, x, y, pickMeasurePoint);
        if (pick_click && gizmo_pivot.isPicking())
            gizmo_pivot.onLeftButton(state == GLUT_DOWN, x, y, pickGizmoPivot);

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
            loadProject(project_file, project_settings);
        }
        if (!session_files.empty())
            setLocationHintFromFile(session_files.back());

        if (is_decimate)
            std::cout << "Downsample during load: bucket " << bucket_x << " x " << bucket_y << " x " << bucket_z << " m" << std::endl;
        else
            std::cout << "Downsample during load: off" << std::endl;

        bool added = false;
        for (const auto& session_file : session_files)
            added |= addSessionFile(session_file);
        if (added)
            loadSessions();

        mainLoop();

        releaseSessionRenderers();
        shutdownGL();
    } catch (const std::bad_alloc& e)
    {
        std::cerr << "System is out of memory : " << e.what() << std::endl;
        mandeye::fd::OutOfMemMessage();
    }

    return 0;
}
