#pragma once

#include <Core/lidar_hessian_gui.h>
#include <Core/point_cloud.h>

#include <Eigen/Dense>

#include <functional>
#include <optional>
#include <vector>

//! Window with the LiDAR constraints that step 1 saved (PointCloud::trajectory_metadata): a plot along the trajectory and
//! the details of the selected node. Shared by steps 2 and 3. Needs an ImPlot context.
class LidarConstraintsPanel
{
public:
    //! Pose that a scan is shown at.
    using PoseOfScan = std::function<Eigen::Affine3d(size_t scan)>;

    bool open = false;

    //! Call once per frame, before the other functions. Does nothing while the window is closed.
    //! @param generation changes whenever scans were loaded
    void update(const std::vector<PointCloud>& scans, int generation);

    //! @param header widgets to draw at the top of the window
    //! @return true when the user asks to move the camera to selectedPosition()
    bool gui(const std::vector<PointCloud>& scans, const PoseOfScan& pose_of_scan, const std::function<void()>& header = {});

    //! Selects the node that a trajectory pose belongs to. Ignored while the window is closed or if the scan has no metadata.
    void select(size_t scan, size_t pose);

    //! Map position of the selected node; empty when the window is closed or nothing is selected.
    std::optional<Eigen::Vector3d> selectedPosition(const std::vector<PointCloud>& scans, const PoseOfScan& pose_of_scan) const;

private:
    struct Node
    {
        size_t scan = 0;
        size_t pose = 0; //!< the first one of the node
        size_t index = 0; //!< in TrajectoryMetadata::nodes
        double timestamp = 0.0; //!< of that pose
    };

    //! The selected node, if scans still hold it: they can be reloaded after update() in the same frame.
    const Node* selected(const std::vector<PointCloud>& scans) const;
    void plot();

    std::vector<Node> nodes_; //!< of all scans, in their order
    std::vector<double> x_; //!< index in nodes_
    std::vector<double> ratios_[num_lidar_hessian_tables]; //!< weakest / strongest direction [%], NaN when not optimized
    std::optional<size_t> selected_; //!< index in nodes_
    std::vector<double> key_; //!< what nodes_ was computed from
    bool fit_plot_ = true;
};
