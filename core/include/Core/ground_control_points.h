#pragma once

#include <Core/point_clouds.h>

#include <string>
#include <vector>

struct GroundControlPoint
{
    char name[64];
    double x;
    double y;
    double z;
    double sigma_x;
    double sigma_y;
    double sigma_z;
    double lidar_height_above_ground;
    int index_to_node_inner; //!< Session (point cloud) index of the linked trajectory node; -1 if unlinked.
    int index_to_node_outer; //!< Pose index within that session's trajectory; -1 if unlinked.
};

//! True if the GCP is linked to an existing trajectory node of point_clouds_container. Unlinked GCPs only hold
//! coordinates and are left out of registration and optimization.
//! Inline because core_math (pose_graph_loop_closure.cpp) calls it and links after the library defining this file's
//! other functions.
inline bool is_linked(const GroundControlPoint& gcp, const PointClouds& point_clouds_container)
{
    if (gcp.index_to_node_inner < 0 || static_cast<size_t>(gcp.index_to_node_inner) >= point_clouds_container.point_clouds.size())
        return false;
    const auto& trajectory = point_clouds_container.point_clouds[gcp.index_to_node_inner].local_trajectory;
    return gcp.index_to_node_outer >= 0 && static_cast<size_t>(gcp.index_to_node_outer) < trajectory.size();
}

class GroundControlPoints
{
public:
    GroundControlPoints() = default;
    ~GroundControlPoints() = default;

    std::vector<GroundControlPoint> gpcs;
    double default_lidar_height_above_ground = 0.15;
    //! sigma_z [m] of a GCP whose height is unknown, so it doesn't constrain the vertical.
    static constexpr double unknown_height_sigma_z = 100.0;
    // Data members stay outside WITH_GUI so the class layout is identical in GUI and non-GUI builds.
    bool is_imgui = false;
    bool picking_mode = false;
    int picking_mode_index_to_node_inner = -1;
    int picking_mode_index_to_node_outer = -1;
    bool draw_uncertainty = false;

    //! Button of a GCP row the mouse is over, so the 3D view can mark that GCP.
    enum class HoverAction
    {
        None,
        Link, //!< "Link to picked node"
        Remove, //!< "Remove"
    };
    //! GCP whose Link/Remove button is hovered (-1: none) and which button. imgui() updates both every frame.
    int hovered_gcp_index = -1;
    HoverAction hovered_action = HoverAction::None;

    //! Adds an unlinked GCP for each named horizontal position. The height is unknown: z is 0 with a loose sigma_z
    //! until it is set from a trajectory node. Names already present are skipped. Returns the number of GCPs added.
    int add_unlinked(const std::vector<std::string>& names, const std::vector<Eigen::Vector2d>& positions_xy, double sigma_xy);

#if WITH_GUI == 1
    void imgui(PointClouds& point_clouds_container);
    void render(const PointClouds& point_clouds_container);
    void draw_ellipse(const Eigen::Matrix3d& covar, const Eigen::Vector3d& mean, const Eigen::Vector3f& color, float nstd = 1);
#endif
};
