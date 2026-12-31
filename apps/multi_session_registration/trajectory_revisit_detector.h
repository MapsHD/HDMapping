#pragma once

#include "loop_closure_detector.h"

//! Finds the places where trajectories come back to within a radius of each other. Each revisit, from the moment two
//! paths come within range until they separate, gives one candidate: the scans of its closest pair of poses.
//! Ground truth sessions and sessions loaded from a single point cloud have no trajectory and are skipped.
class TrajectoryRevisitDetector : public LoopClosureDetector
{
public:
    struct Params
    {
        bool within_session = true;
        bool between_sessions = true;
        double xy_radius_m = 2.0;
        double z_tolerance_m = 1.0;
        double min_path_gap_m = 20.0; //!< within a session: least path travelled between the two poses
        double sample_spacing_m = 0.5; //!< the trajectory is thinned to one pose per this distance
    };

    explicit TrajectoryRevisitDetector(const Params& params);

    //! @return one candidate per revisit and scan pair, closest first
    std::vector<LoopClosureCandidate> detect(const SessionStore& sessions, const std::vector<SessionID>& session_ids) const override;

private:
    Params params_;
};
