#pragma once

#include <Core/lidar_hessian_gui.h>
#include <Core/point_clouds.h>
#include <Core/raylib_render.hpp>

#include <Eigen/Dense>

#include <unordered_map>
#include <vector>

//! Shows the LiDAR constraints that step 1 saved with the trajectories (PointCloud::trajectory_metadata): colored
//! trajectories, ellipsoids and the legend. Shared by steps 2 and 3. Everything is off by default, and nothing is drawn or
//! added to the menu when no scan has metadata.
class LidarConstraintsView
{
public:
    //! Call once per frame, before the other functions.
    //! @param sessions the scans of each loaded session
    //! @param generation changes whenever scans were loaded, so that the colors are computed again
    void update(const std::vector<const std::vector<PointCloud>*>& sessions, int generation);

    //! Colors for ScanRenderer::drawTrajectories(); nullptr when the trajectories keep their own color.
    const ScanRenderer::TrajectoryColors* trajectoryColors(const std::vector<PointCloud>& scans) const;

    //! The ellipsoids of one scan, drawn at pose.
    void drawEllipsoids(const PointCloud& scan, const Eigen::Affine3d& pose) const;

    //! Whether any scan has metadata.
    bool available() const
    {
        return available_;
    }

    //! ImGui submenu; nothing when no scan has metadata.
    void menu();

    //! ImGui window with the color scale, while the trajectories are colored.
    void legend();

private:
    enum class Metric
    {
        Off,
        Balance, //!< weakest / strongest eigenvalue
        Strength, //!< weakest eigenvalue
    };

    bool available_ = false;
    Metric metric_ = Metric::Off;
    int table_ = 0; //!< index in lidar_hessian_tables
    bool show_ellipsoids_[num_lidar_hessian_tables] = { false, false, false };
    int ellipsoid_spacing_ = 10; //!< nodes
    float ellipsoid_size_ = 0.3f; //!< [m], radius in the best constrained direction

    std::vector<double> key_; //!< what colors_ was computed from
    std::unordered_map<const std::vector<PointCloud>*, ScanRenderer::TrajectoryColors> colors_;
    int version_ = 0;
    double scale_min_ = 0.01; //!< ends of the logarithmic color scale
    double scale_max_ = 1.0;
};
