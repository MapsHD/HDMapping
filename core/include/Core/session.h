#pragma once

#include <Core/point_clouds.h>

#include <string>
#include <type_traits>
#include <vector>

#include <Core/control_points.h>
#include <Core/ground_control_points.h>
#include <Core/manual_pose_graph_loop_closure.h>

class Session
{
public:
    Session() = default;

    PointClouds point_clouds_container;
    std::string working_directory = "";
    bool visible = true;
    bool is_gizmo = false;
    float render_color[3];
    std::string session_file_name = "";
    bool is_ground_truth = false;
    // bool show_rgb = true;
    bool load_cache_mode = false;

    // No WITH_GUI branches here: Session is shared between core_math (WITH_GUI=0) and GUI apps, so its layout must not depend on it.
    ManualPoseGraphLoopClosure pose_graph_loop_closure;
    GroundControlPoints ground_control_points;
    ControlPoints control_points;

    //! Removes everything that belongs to the loaded session: scans, offsets, edges, GCPs and CPs. Display settings stay.
    void clear();
    // file_name is a session (*.mjs, *.json) or a single point cloud (*.laz, *.las), see load_from_point_cloud.
    // Replaces the session loaded before; after a failure the session is not usable.
    bool load(const std::string& file_name, bool is_decimate, double bucket_x, double bucket_y, double bucket_z, bool calculate_offset);
    // Builds a session in memory from one point cloud: identity pose, one identity trajectory node, no session files
    bool load_from_point_cloud(
        const std::string& file_name, bool is_decimate, double bucket_x, double bucket_y, double bucket_z, bool calculate_offset);
    static bool is_point_cloud_file(const std::string& file_name);
    bool save(
        const std::string& file_name, const std::string& poses_file_name, const std::string& initial_poses_file_name, bool is_subsession);
    //! Replaces the point clouds with the nodes' cache files. On a file that cannot be read: false, @p error names the file
    //! and the session has no point clouds.
    bool fill_session_from_worker_data(
        const std::vector<WorkerData>& worker_data,
        bool save_selected,
        bool filter_on_export,
        bool apply_pose,
        double threshould_output_filter,
        std::string& error);
};

// Step 3 moves sessions into its SessionStore when loading them, and into a std::vector for functions that take one. A
// user-declared destructor in Session or any of its members removes the implicit move, so each of these would copy
// all points of every session.
static_assert(std::is_nothrow_move_constructible_v<Session>, "Session must stay cheaply movable");
