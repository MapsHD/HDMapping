#include "trajectory_revisit_detector.h"

#include <Core/hash_utils.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <numeric>
#include <unordered_map>
#include <utility>

namespace
{
    //! A pose of a session's thinned trajectory.
    struct Sample
    {
        Eigen::Vector3d position;
        int scan = 0; //!< index of the scan the pose belongs to
        double path_m = 0.0; //!< path travelled from the session's start
    };

    //! Two samples within range of each other: `a` in the first trajectory, `b` in the second.
    struct Pair
    {
        int a = 0;
        int b = 0;
        double distance_m = 0.0;
    };

    //! The session's trajectory thinned to one pose per `spacing_m`. A scan without a dense trajectory gives its origin.
    std::vector<Sample> sampleTrajectory(const Session& session, double spacing_m)
    {
        std::vector<Sample> samples;
        const auto add = [&](const Eigen::Vector3d& position, int scan)
        {
            if (samples.empty())
            {
                samples.push_back({ position, scan, 0.0 });
                return;
            }
            const double step = (position - samples.back().position).norm();
            if (step >= spacing_m)
                samples.push_back({ position, scan, samples.back().path_m + step });
        };

        const auto& point_clouds = session.point_clouds_container.point_clouds;
        for (int scan = 0; scan < static_cast<int>(point_clouds.size()); scan++)
        {
            const auto& pc = point_clouds[scan];
            if (pc.local_trajectory.empty())
                add(pc.m_pose.translation(), scan);
            for (const auto& node : pc.local_trajectory)
                add(pc.m_pose * node.m_pose.translation(), scan);
        }
        return samples;
    }

    //! XY hash grid over samples, with cells of the search radius.
    class SampleGrid
    {
    public:
        SampleGrid(const std::vector<Sample>& samples, double cell_m)
            : cell_(cell_m, cell_m)
        {
            for (int i = 0; i < static_cast<int>(samples.size()); i++)
                cells_[get_rgd_index_2d(samples[i].position, cell_)].push_back(i);
        }

        //! Calls `f(index)` for every sample in the 3x3 cells around `p`.
        template<typename F>
        void forEachNear(const Eigen::Vector3d& p, F&& f) const
        {
            for (int dx = -1; dx <= 1; dx++)
            {
                for (int dy = -1; dy <= 1; dy++)
                {
                    const Eigen::Vector3d q = p + Eigen::Vector3d(dx * cell_.x(), dy * cell_.y(), 0.0);
                    const auto it = cells_.find(get_rgd_index_2d(q, cell_));
                    if (it == cells_.end())
                        continue;
                    for (const int index : it->second)
                        f(index);
                }
            }
        }

    private:
        Eigen::Vector2d cell_;
        std::unordered_map<uint64_t, std::vector<int>> cells_;
    };

    uint64_t pairKey(int a, int b)
    {
        return (static_cast<uint64_t>(static_cast<uint32_t>(a)) << 32) | static_cast<uint32_t>(b);
    }

    //! The closest pair of each revisit. Pairs belong to one revisit when they are neighbours along both trajectories.
    std::vector<Pair> closestPairPerRevisit(const std::vector<Pair>& pairs)
    {
        std::unordered_map<uint64_t, int> index_of;
        index_of.reserve(pairs.size());
        for (int i = 0; i < static_cast<int>(pairs.size()); i++)
            index_of.emplace(pairKey(pairs[i].a, pairs[i].b), i);

        std::vector<int> parent(pairs.size());
        std::iota(parent.begin(), parent.end(), 0);
        const auto find = [&](int i)
        {
            while (parent[i] != i)
            {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        };

        for (int i = 0; i < static_cast<int>(pairs.size()); i++)
        {
            for (int da = -1; da <= 1; da++)
            {
                for (int db = -1; db <= 1; db++)
                {
                    const int a = pairs[i].a + da;
                    const int b = pairs[i].b + db;
                    if ((da == 0 && db == 0) || a < 0 || b < 0)
                        continue;
                    const auto it = index_of.find(pairKey(a, b));
                    if (it != index_of.end())
                        parent[find(i)] = find(it->second);
                }
            }
        }

        std::unordered_map<int, Pair> best;
        for (int i = 0; i < static_cast<int>(pairs.size()); i++)
        {
            const auto [it, inserted] = best.emplace(find(i), pairs[i]);
            if (!inserted && pairs[i].distance_m < it->second.distance_m)
                it->second = pairs[i];
        }

        std::vector<Pair> result;
        result.reserve(best.size());
        for (const auto& [root, pair] : best)
            result.push_back(pair);
        return result;
    }
} // namespace

TrajectoryRevisitDetector::TrajectoryRevisitDetector(const Params& params)
    : params_(params)
{
}

std::vector<LoopClosureCandidate> TrajectoryRevisitDetector::detect(
    const SessionStore& sessions, const std::vector<SessionID>& session_ids) const
{
    if (params_.xy_radius_m <= 0.0 || params_.sample_spacing_m <= 0.0)
        return {};

    // Samples further apart than the radius would split one revisit into several.
    const double spacing = std::min(params_.sample_spacing_m, params_.xy_radius_m * 0.5);

    struct Trajectory
    {
        SessionID id;
        std::vector<Sample> samples;
    };
    std::vector<Trajectory> trajectories;
    for (const SessionID id : session_ids)
    {
        if (!sessions.isLoaded(id))
            continue;
        const Session& session = sessions.at(id);
        if (session.is_ground_truth || Session::is_point_cloud_file(session.session_file_name))
            continue;
        trajectories.push_back({ id, sampleTrajectory(session, spacing) });
    }

    // Keyed by scan pair, so two revisits that land on the same scans give one candidate.
    std::map<std::pair<std::pair<SessionID, int>, std::pair<SessionID, int>>, LoopClosureCandidate> by_scans;

    for (size_t t1 = 0; t1 < trajectories.size(); t1++)
    {
        for (size_t t2 = t1; t2 < trajectories.size(); t2++)
        {
            const bool same_session = t1 == t2;
            if (same_session ? !params_.within_session : !params_.between_sessions)
                continue;

            const auto& from = trajectories[t1].samples;
            const auto& to = trajectories[t2].samples;
            const SampleGrid grid(to, params_.xy_radius_m);

            std::vector<Pair> pairs;
            for (int a = 0; a < static_cast<int>(from.size()); a++)
            {
                grid.forEachNear(
                    from[a].position,
                    [&](int b)
                    {
                        if (same_session && (b <= a || to[b].path_m - from[a].path_m < params_.min_path_gap_m))
                            return;
                        const Eigen::Vector3d d = to[b].position - from[a].position;
                        if (d.head<2>().norm() <= params_.xy_radius_m && std::abs(d.z()) <= params_.z_tolerance_m)
                            pairs.push_back({ a, b, d.norm() });
                    });
            }

            for (const Pair& pair : closestPairPerRevisit(pairs))
            {
                LoopClosureCandidate candidate;
                candidate.session_id_from = trajectories[t1].id;
                candidate.session_id_to = trajectories[t2].id;
                candidate.index_from = from[pair.a].scan;
                candidate.index_to = to[pair.b].scan;
                candidate.distance_m = pair.distance_m;
                candidate.path_gap_m = same_session ? to[pair.b].path_m - from[pair.a].path_m : 0.0;
                if (same_session && candidate.index_from == candidate.index_to)
                    continue;

                const auto key = std::make_pair(
                    std::make_pair(candidate.session_id_from, candidate.index_from),
                    std::make_pair(candidate.session_id_to, candidate.index_to));
                const auto [it, inserted] = by_scans.emplace(key, candidate);
                if (!inserted && candidate.distance_m < it->second.distance_m)
                    it->second = candidate;
            }
        }
    }

    std::vector<LoopClosureCandidate> candidates;
    candidates.reserve(by_scans.size());
    for (const auto& [key, candidate] : by_scans)
        candidates.push_back(candidate);
    std::stable_sort(
        candidates.begin(),
        candidates.end(),
        [](const LoopClosureCandidate& l, const LoopClosureCandidate& r)
        {
            return l.distance_m < r.distance_m;
        });
    return candidates;
}
