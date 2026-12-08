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
bool is_linked(const GroundControlPoint& gcp, const PointClouds& point_clouds_container);

class GroundControlPoints
{
public:
    GroundControlPoints() = default;
    ~GroundControlPoints() = default;

    std::vector<GroundControlPoint> gpcs;
    double default_lidar_height_above_ground = 0.15;
    // Data members stay outside WITH_GUI so the class layout is identical in GUI and non-GUI builds.
    bool is_imgui = false;
    bool picking_mode = false;
    int picking_mode_index_to_node_inner = -1;
    int picking_mode_index_to_node_outer = -1;
    bool draw_uncertainty = false;

#if WITH_GUI == 1
    void imgui(PointClouds& point_clouds_container);
    void render(const PointClouds& point_clouds_container);
    void draw_ellipse(const Eigen::Matrix3d& covar, const Eigen::Vector3d& mean, const Eigen::Vector3f& color, float nstd = 1);
#endif
};
