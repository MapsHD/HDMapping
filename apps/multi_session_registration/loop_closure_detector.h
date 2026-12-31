#pragma once

#include "session_store.h"

#include <vector>

//! A proposed loop closure edge from scan `index_from` of session `session_id_from` to scan `index_to` of session
//! `session_id_to`. Becomes an Edge only when the user accepts it.
struct LoopClosureCandidate
{
    SessionID session_id_from = InvalidSessionID;
    SessionID session_id_to = InvalidSessionID;
    int index_from = -1;
    int index_to = -1;
    double distance_m = 0.0; //!< distance between the two places the candidate was found at
    double path_gap_m = 0.0; //!< path travelled between them; 0 if the sessions differ
};

//! Finds loop closure candidates in the sessions of a step 3 project.
class LoopClosureDetector
{
public:
    virtual ~LoopClosureDetector() = default;

    //! @param sessions the project's sessions, in a common frame
    //! @param session_ids the loaded sessions to search
    //! @return the candidates, best first
    virtual std::vector<LoopClosureCandidate> detect(const SessionStore& sessions, const std::vector<SessionID>& session_ids) const = 0;
};
