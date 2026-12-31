#include "edge_explorer_window.h"

#include "raylib_utils.h"

#include <imgui.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <tuple>
#include <utility>

namespace
{
    constexpr const char* kNoLabel = "(no label)";

    std::string sessionName(const SessionStore& sessions, SessionID id)
    {
        const std::filesystem::path path(sessions.at(id).session_file_name);
        return std::to_string(id) + ": " + (path.parent_path().filename() / path.filename()).string();
    }

    const char* labelName(const std::optional<EdgeLabel>& label)
    {
        for (const EdgeLabelInfo& info : kEdgeLabels)
            if (label == info.label)
                return info.title;
        return kNoLabel;
    }

    //! The edge's labels as one number, to order edges by them.
    int labelBits(const Edge& edge)
    {
        int bits = 0;
        for (const EdgeLabel label : edge.labels)
            bits |= static_cast<int>(label);
        return bits;
    }

    //! "session:scan" with the session's ID in its color.
    void scanText(const SessionStore& sessions, SessionID session, int scan)
    {
        textSessionId(sessions, session);
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::Text(":%d", scan);
    }
} // namespace

bool EdgeExplorerWindow::matches(const Edge& edge) const
{
    if (session_ != InvalidSessionID && edge.session_id_from != session_ && edge.session_id_to != session_)
        return false;
    if (!filter_label_)
        return true;
    return label_ ? edge.labels.contains(*label_) : edge.labels.empty();
}

EdgeExplorerWindow::Request EdgeExplorerWindow::gui(const SessionStore& sessions, const std::vector<Edge>& edges)
{
    Request request;
    ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 36.0f, ImGui::GetFontSize() * 28.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Edge explorer", &open))
    {
        ImGui::End();
        return request;
    }

    if (!sessions.contains(session_))
        session_ = InvalidSessionID;

    ImGui::PushItemWidth(ImGui::GetFontSize() * 16.0f);
    if (ImGui::BeginCombo("Label", filter_label_ ? labelName(label_) : "any"))
    {
        if (ImGui::Selectable("any", !filter_label_))
            filter_label_ = false;
        for (const EdgeLabelInfo& info : kEdgeLabels)
        {
            if (ImGui::Selectable(info.title, filter_label_ && label_ == info.label))
            {
                filter_label_ = true;
                label_ = info.label;
            }
        }
        if (ImGui::Selectable(kNoLabel, filter_label_ && !label_))
        {
            filter_label_ = true;
            label_.reset();
        }
        ImGui::EndCombo();
    }
    if (ImGui::BeginCombo("Session", session_ == InvalidSessionID ? "any" : sessionName(sessions, session_).c_str()))
    {
        if (ImGui::Selectable("any", session_ == InvalidSessionID))
            session_ = InvalidSessionID;
        for (const SessionID id : sessions.ids())
            if (ImGui::Selectable(sessionName(sessions, id).c_str(), session_ == id))
                session_ = id;
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Edges that start or end in this session");
    ImGui::PopItemWidth();

    std::vector<int> listed;
    for (int i = 0; i < static_cast<int>(edges.size()); i++)
        if (matches(edges[i]))
            listed.push_back(i);

    ImGui::Text("edges: %zu of %zu", listed.size(), edges.size());
    ImGui::SameLine();
    ImGui::BeginDisabled(listed.empty());
    if (ImGui::Button("Remove listed"))
        request.remove_edges = listed;
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Removes the edges that pass the filters");

    // The table fills the rest of the window, so it grows with it.
    const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY |
        ImGuiTableFlags_Sortable | ImGuiTableFlags_Resizable;
    if (ImGui::BeginTable("Edges", 5, flags))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Edge", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_DefaultSort);
        ImGui::TableSetupColumn("From", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("To", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Labels", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("##actions", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoSort);
        ImGui::TableHeadersRow();

        // Sorted by the clicked column header; edges that compare equal stay in edge order.
        if (const ImGuiTableSortSpecs* specs = ImGui::TableGetSortSpecs(); specs && specs->SpecsCount > 0)
        {
            const int column = specs->Specs[0].ColumnIndex;
            const bool descending = specs->Specs[0].SortDirection == ImGuiSortDirection_Descending;
            std::stable_sort(
                listed.begin(),
                listed.end(),
                [&](int l, int r)
                {
                    if (descending)
                        std::swap(l, r);
                    const Edge& a = edges[l];
                    const Edge& b = edges[r];
                    switch (column)
                    {
                    case 1:
                        return std::tie(a.session_id_from, a.index_from) < std::tie(b.session_id_from, b.index_from);
                    case 2:
                        return std::tie(a.session_id_to, a.index_to) < std::tie(b.session_id_to, b.index_to);
                    case 3:
                        return labelBits(a) < labelBits(b);
                    default:
                        return l < r;
                    }
                });
        }

        ImGuiListClipper clipper;
        clipper.Begin(static_cast<int>(listed.size()), ImGui::GetFrameHeightWithSpacing());
        while (clipper.Step())
        {
            for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; row++)
            {
                const int index = listed[row];
                const Edge& edge = edges[index];
                ImGui::PushID(index);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::Text("%d", index);
                ImGui::TableNextColumn();
                scanText(sessions, edge.session_id_from, edge.index_from);
                ImGui::TableNextColumn();
                scanText(sessions, edge.session_id_to, edge.index_to);
                ImGui::TableNextColumn();
                if (!edge.is_valid)
                {
                    ImGui::TextDisabled("(session removed)");
                    ImGui::SameLine();
                }
                edgeLabelChips(edge);
                ImGui::TableNextColumn();
                ImGui::BeginDisabled(!sessions.isLoaded(edge.session_id_from) || !sessions.isLoaded(edge.session_id_to));
                if (ImGui::Button("Show"))
                    request.show_edge = index;
                ImGui::EndDisabled();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Moves the camera to the two scans of this edge");
                ImGui::SameLine();
                if (ImGui::Button("Delete"))
                    request.remove_edges = { index };
                ImGui::PopID();
            }
        }
        ImGui::EndTable();
    }

    ImGui::End();
    return request;
}
