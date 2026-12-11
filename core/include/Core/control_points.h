#pragma once

#include <Core/point_clouds.h>

#include <string>
#include <vector>

struct ControlPoint
{
    char name[64];
    double x_source_local;
    double y_source_local;
    double z_source_local;
    double x_target_global;
    double y_target_global;
    double z_target_global;
    double sigma_x;
    double sigma_y;
    double sigma_z;
    int index_to_pose; //!< Point cloud (scan) index of the source point; -1 if unlinked.
    bool is_z_0 = false;
};

//! True if the CP is linked to a source point in an existing scan of point_clouds_container. Unlinked CPs only hold
//! target coordinates and are left out of registration and optimization.
//! Inline because core_math (pose_graph_loop_closure.cpp) calls it and links after the library defining this file's
//! other functions.
inline bool is_linked(const ControlPoint& cp, const PointClouds& point_clouds_container)
{
    return cp.index_to_pose >= 0 && static_cast<size_t>(cp.index_to_pose) < point_clouds_container.point_clouds.size();
}

class ControlPoints
{
public:
    ControlPoints() = default;
    ~ControlPoints() = default;

    bool is_imgui = false;
    std::vector<ControlPoint> cps;

    // Data members stay outside WITH_GUI so the class layout is identical in GUI and non-GUI builds.
    bool picking_mode = false;
    bool draw_uncertainty = false;
    int index_picked_point = -1;
    bool track_pose_with_camera = true;

    int index_pose = 0;

    //! Number of CPs linked to a source point, see is_linked().
    int count_linked(const PointClouds& point_clouds_container) const;

    //! sigma_z [m] of a CP whose target height is unknown, so it doesn't constrain the vertical.
    static constexpr double unknown_height_sigma_z = 100.0;

    //! Adds an unlinked CP for each named horizontal target position. The height is unknown: z_target_global is 0 with
    //! a loose sigma_z until it is set from a source point. Names already present are skipped. Returns the number of
    //! CPs added.
    int add_unlinked(const std::vector<std::string>& names, const std::vector<Eigen::Vector2d>& positions_xy, double sigma_xy);

#if WITH_GUI == 1
    void imgui(PointClouds& point_clouds_container, const Eigen::Vector3f& rotation_center);
    void render(const PointClouds& point_clouds_container, bool show_pc);
    void draw_ellipse(const Eigen::Matrix3d& covar, const Eigen::Vector3d& mean, const Eigen::Vector3f& color, float nstd = 1);
#endif
};
