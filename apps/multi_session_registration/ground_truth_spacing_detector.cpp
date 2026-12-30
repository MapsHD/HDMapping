#include "ground_truth_spacing_detector.h"

#include <limits>

namespace
{
    struct GroundTruthScan
    {
        SessionID session = InvalidSessionID;
        int scan = 0;
        Eigen::Vector3d origin;
    };
} // namespace

GroundTruthSpacingDetector::GroundTruthSpacingDetector(const Params& params)
    : params_(params)
{
}

std::vector<LoopClosureCandidate> GroundTruthSpacingDetector::detect(
    const SessionStore& sessions, const std::vector<SessionID>& session_ids) const
{
    if (params_.spacing_m <= 0.0)
        return {};

    std::vector<GroundTruthScan> ground_truth;
    for (const SessionID id : session_ids)
    {
        if (!sessions.isLoaded(id) || !sessions.at(id).is_ground_truth)
            continue;
        const auto& point_clouds = sessions.at(id).point_clouds_container.point_clouds;
        for (int scan = 0; scan < static_cast<int>(point_clouds.size()); scan++)
            ground_truth.push_back({ id, scan, point_clouds[scan].m_pose.translation() });
    }
    if (ground_truth.empty())
        return {};

    std::vector<LoopClosureCandidate> candidates;
    for (const SessionID id : session_ids)
    {
        if (!sessions.isLoaded(id) || sessions.at(id).is_ground_truth)
            continue;

        bool first = true;
        Eigen::Vector3d previous = Eigen::Vector3d::Zero();
        double since_last_m = 0.0; // path travelled since the last candidate
        int last_scan = -1;
        const auto visit = [&](const Eigen::Vector3d& position, int scan)
        {
            if (!first)
                since_last_m += (position - previous).norm();
            previous = position;
            if ((!first && since_last_m < params_.spacing_m) || scan == last_scan)
                return;
            first = false;
            since_last_m = 0.0;
            last_scan = scan;

            const GroundTruthScan* nearest = nullptr;
            double nearest_m = std::numeric_limits<double>::max();
            for (const GroundTruthScan& gt : ground_truth)
            {
                const double distance_m = (gt.origin - position).norm();
                if (distance_m < nearest_m)
                {
                    nearest_m = distance_m;
                    nearest = &gt;
                }
            }

            LoopClosureCandidate candidate;
            candidate.session_id_from = nearest->session;
            candidate.index_from = nearest->scan;
            candidate.session_id_to = id;
            candidate.index_to = scan;
            candidate.distance_m = nearest_m;
            candidates.push_back(candidate);
        };

        // A scan without a dense trajectory gives its origin.
        const auto& point_clouds = sessions.at(id).point_clouds_container.point_clouds;
        for (int scan = 0; scan < static_cast<int>(point_clouds.size()); scan++)
        {
            const auto& pc = point_clouds[scan];
            if (pc.local_trajectory.empty())
                visit(pc.m_pose.translation(), scan);
            for (const auto& node : pc.local_trajectory)
                visit(pc.m_pose * node.m_pose.translation(), scan);
        }
    }
    return candidates;
}
