#pragma once

#include "multi_session_factor_graph.h"

#include <optional>
#include <vector>

//! Step 3's "Edge explorer" window: a table of the project's edges, filtered by label and by session.
class EdgeExplorerWindow
{
public:
    //! What the user asked for in a frame; the caller applies it.
    struct Request
    {
        int show_edge = -1; //!< index of the edge to move the camera to, or -1
        std::vector<int> remove_edges; //!< indices of the edges to remove, ascending
    };

    bool open = false;

    //! Draws the window.
    Request gui(const SessionStore& sessions, const std::vector<Edge>& edges);

private:
    bool matches(const Edge& edge) const;

    bool filter_label_ = false;
    //! With `filter_label_`: the label an edge must carry; none for edges without any label.
    std::optional<EdgeLabel> label_;
    //! An edge must start or end in this session; InvalidSessionID for any.
    SessionID session_ = InvalidSessionID;
};
