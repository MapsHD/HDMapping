#pragma once

#include <Core/gnss.h>
#include <Core/point_clouds.h>
#include <Core/pose_graph_loop_closure.h>
#include <Core/tum.h>

#include <chrono>

//! Loop closure edges with the state of the "Manual Loop Closure" window, see manual_loop_closure_gui() in core_gui.h.
class ManualPoseGraphLoopClosure : public PoseGraphLoopClosure
{
public:
    int index_active_edge = 0;
    bool manipulate_active_edge = false;
    bool gizmo = false;
    //! N / P step the active edge in the window; the app turns this off while another list takes these keys.
    bool edge_hotkeys = true;
    double search_radious = 0.1;
    //! "ICP all edges": first search radius of its coarse-to-fine steps, see PoseGraphLoopClosure::icp_search_radii.
    double icp_all_edges_start_radius = 1.0;
    //! Edges the last "ICP all edges" could not refine.
    std::vector<int> icp_failed_edges;
    //! Number of edges when "ICP all edges" last finished; 0 when it hasn't, or the edges changed since.
    size_t icp_all_edges_count = 0;
    //! "ICP all edges" in progress: it runs one ICP step per frame, so the window keeps drawing its progress.
    struct IcpAllEdgesRun
    {
        bool running = false;
        int edge = 0; //!< edge being refined
        size_t step = 0; //!< index into radii
        std::vector<float> radii;
        std::vector<int> failed;
        std::chrono::steady_clock::time_point start;
        bool progress_drawn = false; //!< the progress bar has been shown at least once
    };
    IcpAllEdgesRun icp_all_edges_run;
    //! Methods of the "Calculate ICP uncertainty" dropdown.
    enum class IcpUncertaintyMethod : int
    {
        PointToPoint = 0, //!< sigma0^2 * (J^T J)^-1 from point-to-point residuals
        PointToPlane = 1, //!< sigma0^2 * (J^T J)^-1 from point-to-plane residuals
        MonteCarlo = 2, //!< spread of ICP runs from randomly perturbed start poses
    };
    //! "Calculate ICP uncertainty": its settings and last result. The result is shown only while the method, the edge
    //! and the relative pose it was computed for are unchanged.
    struct IcpUncertainty
    {
        IcpUncertaintyMethod method = IcpUncertaintyMethod::PointToPlane;
        int number_of_runs = 20; //!< Monte Carlo
        double start_offset_m = 0.05; //!< Monte Carlo
        double start_offset_deg = 0.5; //!< Monte Carlo
        //! Size of the drawn translation ellipsoid, in standard deviations.
        double ellipsoid_sigma = 10.0;

        IcpUncertaintyMethod computed_method = IcpUncertaintyMethod::PointToPlane;
        int edge = -1;
        TaitBryanPose relative_pose;
        IcpResidualStatistics residuals; //!< point-to-point, point-to-plane
        IcpSpread spread; //!< Monte Carlo
    };
    IcpUncertainty icp_uncertainty;
    //! True when edge is the active edge and its relative pose still equals relative_pose.
    bool is_active_edge_at(int edge, const TaitBryanPose& relative_pose) const
    {
        if (edge != index_active_edge || edge < 0 || edge >= static_cast<int>(edges.size()))
        {
            return false;
        }
        const TaitBryanPose& a = edges[edge].relative_pose_tb;
        const TaitBryanPose& b = relative_pose;
        return a.px == b.px && a.py == b.py && a.pz == b.pz && a.om == b.om && a.fi == b.fi && a.ka == b.ka;
    }
    //! True when icp_uncertainty was computed with the selected method for the active edge at its current relative pose.
    bool icp_uncertainty_is_current() const
    {
        return icp_uncertainty.computed_method == icp_uncertainty.method &&
            is_active_edge_at(icp_uncertainty.edge, icp_uncertainty.relative_pose);
    }

    ManualPoseGraphLoopClosure() = default;
};
