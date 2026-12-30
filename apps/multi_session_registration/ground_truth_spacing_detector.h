#pragma once

#include "loop_closure_detector.h"

//! Ties sessions to the ground truth: every `spacing_m` of a session's trajectory gives one candidate, from the
//! nearest ground truth scan (by scan origin) to the session's scan at that place.
class GroundTruthSpacingDetector : public LoopClosureDetector
{
public:
    struct Params
    {
        double spacing_m = 20.0; //!< path travelled between two candidates of a session
    };

    explicit GroundTruthSpacingDetector(const Params& params);

    //! @return the candidates in session and trajectory order; none without a ground truth session in `session_ids`
    std::vector<LoopClosureCandidate> detect(const SessionStore& sessions, const std::vector<SessionID>& session_ids) const override;

private:
    Params params_;
};
