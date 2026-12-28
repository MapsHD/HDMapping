#include "control_points_window.h"

#include "raylib_utils.h"

#include <Core/control_point_importer.h>
#include <Core/pfd_wrapper.hpp>
#include <Core/raylib_utils.hpp>

#include "raylib.h"
#include "rlgl.h"

#include <imgui.h>
#ifdef _WIN32
// windows.h (pulled in by portable-file-dialogs.h) declares CloseWindow/ShowCursor like raylib.h does.
#define CloseWindow CloseWindow_win32
#define ShowCursor ShowCursor_win32
#endif
#include <portable-file-dialogs.h>
#ifdef _WIN32
#undef CloseWindow
#undef ShowCursor
#endif
#include <spdlog/spdlog.h>

#include <cstdlib>
#include <filesystem>
#include <limits>

namespace
{
    constexpr int kMaxClickDragPx = 3;
    constexpr float kNumberWidth = 120.0f;
    const ImVec4 kNoteColor(1.0f, 0.5f, 0.0f, 1.0f);

    //! "<prefix><ID in the session's color> <session folder>" on one line; more text follows after SameLine(0, 0).
    void sessionLabel(const SessionStore& sessions, SessionID id, const char* prefix, const ImVec4* prefix_color = nullptr)
    {
        const std::string name = sessions.contains(id)
            ? std::filesystem::path(sessions.at(id).session_file_name).parent_path().filename().string()
            : std::string("(removed)");
        if (prefix_color)
            ImGui::TextColored(*prefix_color, "%s", prefix);
        else
            ImGui::TextUnformatted(prefix);
        ImGui::SameLine(0.0f, 0.0f);
        textSessionId(sessions, id);
        ImGui::SameLine(0.0f, 0.0f);
        if (prefix_color)
            ImGui::TextColored(*prefix_color, " %s", name.c_str());
        else
            ImGui::Text(" %s", name.c_str());
    }

    //! Text field for a std::string, up to 63 characters (the length of step 2's names).
    bool inputName(const char* label, std::string& name)
    {
        char buffer[64] = {};
        name.copy(buffer, sizeof(buffer) - 1);
        if (!ImGui::InputText(label, buffer, sizeof(buffer)))
            return false;
        name = buffer;
        return true;
    }

    //! Pushes undo when the last widget starts being edited, so one edit is one undo step.
    void undoOnActivate(const ControlPointsWindow::PushUndoFn& push_undo, const char* label)
    {
        if (ImGui::IsItemActivated())
            push_undo(label);
    }

    //! Inputs for position, sigma and the WGS84 readout of a GCP or CP.
    void positionGui(
        Eigen::Vector3d& position,
        Eigen::Vector3d& sigma,
        const Georeference& georeference,
        const ControlPointsWindow::PushUndoFn& push_undo)
    {
        ImGui::PushItemWidth(kNumberWidth);
        ImGui::InputDouble("E##p", &position.x(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");
        ImGui::SameLine();
        ImGui::InputDouble("N##p", &position.y(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");
        ImGui::SameLine();
        ImGui::InputDouble("U [m]##p", &position.z(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");

        ImGui::InputDouble("sigma E##s", &sigma.x(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");
        ImGui::SameLine();
        ImGui::InputDouble("N##s", &sigma.y(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");
        ImGui::SameLine();
        ImGui::InputDouble("U [m]##s", &sigma.z(), 0.0, 0.0, "%.3f");
        undoOnActivate(push_undo, "Edit point");
        ImGui::PopItemWidth();
        for (int i = 0; i < 3; i++)
            sigma[i] = std::max(sigma[i], 1e-4);

        if (const auto lla = georeference.toWgs84(position))
            ImGui::TextDisabled("WGS84: %.9f, %.9f, %.3f m", lla->x(), lla->y(), lla->z());
    }

    void residualText(const std::vector<LinkResidual>& residuals, bool is_gcp, size_t point, size_t link)
    {
        for (const auto& r : residuals)
        {
            if (r.is_gcp != is_gcp || r.point != point || r.link != link)
                continue;
            const char* format = "residual %.3f %.3f %.3f m";
            if (r.is_outlier)
                ImGui::TextColored(kNoteColor, format, r.delta.x(), r.delta.y(), r.delta.z());
            else
                ImGui::TextDisabled(format, r.delta.x(), r.delta.y(), r.delta.z());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Linked position minus target (ENU). Orange: more than 3 sigma off.\n"
                    "With a ground truth session, check that it is in the project's ENU frame.");
            return;
        }
        ImGui::TextDisabled("session not loaded");
    }
} // namespace

void ControlPointsWindow::gui(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo)
{
    hovered_index_ = -1;
    if (!open)
    {
        stopPicking();
        return;
    }

    ImGui::SetNextWindowSize(ImVec2(560, 600), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Ground control points", &open))
    {
        ImGui::End();
        return;
    }

    georeferenceGui(points, push_undo);

    ImGui::Separator();
    ImGui::PushItemWidth(kNumberWidth);
    ImGui::InputDouble("Import sigma [m]", &import_sigma_xy_, 0.0, 0.0, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Sigma of imported points on each axis, e.g. the accuracy of the RTK survey");
    import_sigma_xy_ = std::max(import_sigma_xy_, 1e-3);
    ImGui::SameLine();
    ImGui::InputDouble("Lidar height above ground [m]", &lidar_height_above_ground_, 0.0, 0.0, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("For new GCPs: height of the lidar above the ground point the operator stood on");
    ImGui::PopItemWidth();
    if (ImGui::Button("Import KMZ/KML..."))
    {
        const std::string file_name = mandeye::fd::OpenFileDialogOneFile("Import KMZ/KML", controlPointFileFilter());
        if (!file_name.empty())
            importKml(points, file_name, push_undo);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Adds the file's point placemarks as unlinked GCPs and CPs. Altitudes are WGS84 ellipsoid heights.\n"
            "The first placemark sets the georeference if there is none.\n"
            "You can also drop a KMZ/KML file on the window.");
    ImGui::SameLine();
    if (ImGui::Button("Export CSV..."))
        exportCsv(points, sessions);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Every GCP and CP in ENU and WGS84, with the RMS residual of its links");

    // Step 2's GCPs and CPs, stored in the session files, are observations too.
    for (const SessionID id : sessions.loadedIds())
    {
        const Session& session = sessions.at(id);
        const size_t gcp_count = session.ground_control_points.gpcs.size();
        const size_t cp_count = session.control_points.cps.size();
        if (gcp_count + cp_count > 0)
        {
            sessionLabel(sessions, id, "Session ", &kNoteColor);
            ImGui::SameLine(0.0f, 0.0f);
            ImGui::TextColored(
                kNoteColor, " has %zu GCP(s) and %zu CP(s) from step 2; they also constrain the optimization", gcp_count, cp_count);
        }
    }

    ImGui::Separator();
    pickingGui(sessions);

    if (ImGui::BeginTabBar("##points"))
    {
        if (ImGui::BeginTabItem("GCPs (trajectory nodes)"))
        {
            if (cp_tab_)
                picked_point_.reset();
            cp_tab_ = false;
            gcpTab(points, sessions, push_undo);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("CPs (scan points)"))
        {
            if (!cp_tab_)
                picked_node_.reset();
            cp_tab_ = true;
            cpTab(points, sessions, push_undo);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
}

void ControlPointsWindow::georeferenceGui(ProjectControlPoints& points, const PushUndoFn& push_undo)
{
    Georeference& georeference = points.georeference;
    ImGui::Text("Georeference (origin of the project's ENU frame, WGS84)");
    if (!georeference.is_set)
    {
        ImGui::TextColored(kNoteColor, "Not set: the first KMZ/KML import sets it from its first placemark");
        ImGui::SameLine();
        if (ImGui::SmallButton("Set by hand"))
        {
            push_undo("Set georeference");
            georeference.is_set = true;
        }
        return;
    }
    ImGui::PushItemWidth(kNumberWidth * 1.3f);
    ImGui::InputDouble("Latitude [deg]", &georeference.latitude_deg, 0.0, 0.0, "%.9f");
    undoOnActivate(push_undo, "Edit georeference");
    ImGui::SameLine();
    ImGui::InputDouble("Longitude [deg]", &georeference.longitude_deg, 0.0, 0.0, "%.9f");
    undoOnActivate(push_undo, "Edit georeference");
    ImGui::PopItemWidth();
    ImGui::TextDisabled("Origin on the WGS84 ellipsoid; ENU positions are kept when it changes");
}

void ControlPointsWindow::pickingGui(const SessionStore& sessions)
{
    if (ImGui::Checkbox("Pick", &picking_))
    {
        press_pending_ = false;
        SetMouseCursor(picking_ ? MOUSE_CURSOR_CROSSHAIR : MOUSE_CURSOR_DEFAULT);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Left click (without dragging) in the 3D view:\n"
            "GCP tab: the trajectory node closest to the click\n"
            "CP tab: a point cloud point");
    ImGui::SameLine();
    ImGui::PushItemWidth(kNumberWidth);
    ImGui::SliderFloat("Pick radius [m]", &pick_radius_m, 0.01f, 2.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
    ImGui::PopItemWidth();

    if (!cp_tab_ && picked_node_)
    {
        sessionLabel(sessions, picked_node_->session, "Picked node: session ");
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::Text(", scan %d, node %d", picked_node_->scan, picked_node_->node);
    }
    else if (cp_tab_ && picked_point_)
    {
        sessionLabel(sessions, picked_point_->session, "Picked point: session ");
        ImGui::SameLine(0.0f, 0.0f);
        ImGui::Text(
            ", scan %d (%.3f, %.3f, %.3f local)",
            picked_point_->scan,
            picked_point_->local.x(),
            picked_point_->local.y(),
            picked_point_->local.z());
    }
    else
        ImGui::TextColored(kNoteColor, cp_tab_ ? "No point picked" : "No node picked");
}

void ControlPointsWindow::gcpTab(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo)
{
    if (ImGui::Button("Add unlinked GCP"))
    {
        push_undo("Add GCP");
        ProjectGcp gcp;
        gcp.name = uniquePointName(points, "GCP_");
        gcp.lidar_height_above_ground = lidar_height_above_ground_;
        points.gcps.push_back(gcp);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("GCP with coordinates only. Type its coordinates, then link it with 'Link picked node'");
    const auto picked_world = picked_node_ ? linkWorld(*picked_node_, sessions) : std::nullopt;
    ImGui::SameLine();
    ImGui::BeginDisabled(!picked_world);
    if (ImGui::Button("Add GCP at picked node"))
    {
        push_undo("Add GCP");
        ProjectGcp gcp;
        gcp.name = uniquePointName(points, "GCP_");
        gcp.lidar_height_above_ground = lidar_height_above_ground_;
        gcp.position = *picked_world - Eigen::Vector3d(0.0, 0.0, gcp.lidar_height_above_ground);
        gcp.links.push_back(*picked_node_);
        points.gcps.push_back(gcp);
    }
    ImGui::EndDisabled();
    ImGui::TextDisabled("A GCP can be linked to several nodes, also of different sessions");

    const auto residuals = points.residuals(sessions);
    int remove_gcp = -1;
    for (size_t i = 0; i < points.gcps.size(); i++)
    {
        ProjectGcp& gcp = points.gcps[i];
        ImGui::PushID(static_cast<int>(i));
        const std::string header = gcp.name + " (" + std::to_string(gcp.links.size()) + " link(s))###gcp";
        const bool expanded = ImGui::CollapsingHeader(header.c_str());
        if (ImGui::IsItemHovered())
            setHovered(i, true, HoverAction::Show);
        if (expanded)
        {
            ImGui::PushItemWidth(kNumberWidth * 2);
            inputName("Name", gcp.name);
            undoOnActivate(push_undo, "Rename GCP");
            ImGui::PopItemWidth();
            positionGui(gcp.position, gcp.sigma, points.georeference, push_undo);
            ImGui::PushItemWidth(kNumberWidth);
            ImGui::InputDouble("Lidar height above ground [m]", &gcp.lidar_height_above_ground, 0.0, 0.0, "%.3f");
            undoOnActivate(push_undo, "Edit GCP");
            ImGui::PopItemWidth();

            int remove_link = -1;
            for (size_t k = 0; k < gcp.links.size(); k++)
            {
                const NodeLink& link = gcp.links[k];
                ImGui::PushID(static_cast<int>(k));
                if (ImGui::SmallButton("x"))
                    remove_link = static_cast<int>(k);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Remove this link");
                ImGui::SameLine();
                sessionLabel(sessions, link.session, "session ");
                ImGui::SameLine(0.0f, 0.0f);
                ImGui::Text(", scan %d, node %d", link.scan, link.node);
                ImGui::SameLine();
                residualText(residuals, true, i, k);
                ImGui::PopID();
            }
            if (remove_link >= 0)
            {
                push_undo("Unlink GCP");
                gcp.links.erase(gcp.links.begin() + remove_link);
            }

            const bool already_linked = picked_node_ && std::find(gcp.links.begin(), gcp.links.end(), *picked_node_) != gcp.links.end();
            ImGui::BeginDisabled(!picked_world || already_linked);
            if (ImGui::Button("Link picked node"))
            {
                push_undo("Link GCP");
                gcp.links.push_back(*picked_node_);
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                setHovered(i, true, HoverAction::Link);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Add the picked trajectory node as one more place the operator stood on this GCP. Coordinates are kept");
            ImGui::SameLine();
            const auto first_link = gcp.links.empty() ? std::nullopt : linkWorld(gcp.links.front(), sessions);
            ImGui::BeginDisabled(!first_link);
            if (ImGui::Button("Set Z from first link"))
            {
                push_undo("Set GCP Z");
                gcp.position.z() = first_link->z() - gcp.lidar_height_above_ground;
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Set the ground height (U) from the first linked node minus the lidar height above ground.\n"
                    "For GCPs with unknown height, e.g. imported from KMZ/KML. Leaves sigma U unchanged");
            ImGui::SameLine();
            if (ImGui::Button("Remove GCP"))
                remove_gcp = static_cast<int>(i);
            if (ImGui::IsItemHovered())
                setHovered(i, true, HoverAction::Remove);
        }
        ImGui::PopID();
    }
    if (remove_gcp >= 0)
    {
        push_undo("Remove GCP");
        points.gcps.erase(points.gcps.begin() + remove_gcp);
    }
}

void ControlPointsWindow::cpTab(ProjectControlPoints& points, const SessionStore& sessions, const PushUndoFn& push_undo)
{
    if (ImGui::Button("Add unlinked CP"))
    {
        push_undo("Add CP");
        ProjectCp cp;
        cp.name = uniquePointName(points, "CP_");
        points.cps.push_back(cp);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("CP with target coordinates only. Type them, then link it with 'Link picked point'");
    const auto picked_world = picked_point_ ? linkWorld(*picked_point_, sessions) : std::nullopt;
    ImGui::SameLine();
    ImGui::BeginDisabled(!picked_world);
    if (ImGui::Button("Add CP at picked point"))
    {
        push_undo("Add CP");
        ProjectCp cp;
        cp.name = uniquePointName(points, "CP_");
        cp.position = *picked_world;
        cp.links.push_back(*picked_point_);
        points.cps.push_back(cp);
    }
    ImGui::EndDisabled();
    ImGui::TextDisabled("A CP can be linked to points of several scans, also of different sessions");

    const auto residuals = points.residuals(sessions);
    int remove_cp = -1;
    for (size_t i = 0; i < points.cps.size(); i++)
    {
        ProjectCp& cp = points.cps[i];
        ImGui::PushID(static_cast<int>(i));
        const std::string header = cp.name + " (" + std::to_string(cp.links.size()) + " link(s))###cp";
        const bool expanded = ImGui::CollapsingHeader(header.c_str());
        if (ImGui::IsItemHovered())
            setHovered(i, false, HoverAction::Show);
        if (expanded)
        {
            ImGui::PushItemWidth(kNumberWidth * 2);
            inputName("Name", cp.name);
            undoOnActivate(push_undo, "Rename CP");
            ImGui::PopItemWidth();
            positionGui(cp.position, cp.sigma, points.georeference, push_undo);
            if (ImGui::Checkbox("Height only, Z = 0", &cp.is_z_0))
            {
                // The checkbox already changed: record the state before it.
                cp.is_z_0 = !cp.is_z_0;
                push_undo("Edit CP");
                cp.is_z_0 = !cp.is_z_0;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Constrain only the height of the linked points, to 0 (as step 2's is_z_0)");

            int remove_link = -1;
            for (size_t k = 0; k < cp.links.size(); k++)
            {
                const PointLink& link = cp.links[k];
                ImGui::PushID(static_cast<int>(k));
                if (ImGui::SmallButton("x"))
                    remove_link = static_cast<int>(k);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Remove this link");
                ImGui::SameLine();
                sessionLabel(sessions, link.session, "session ");
                ImGui::SameLine(0.0f, 0.0f);
                ImGui::Text(", scan %d", link.scan);
                ImGui::SameLine();
                residualText(residuals, false, i, k);
                ImGui::PopID();
            }
            if (remove_link >= 0)
            {
                push_undo("Unlink CP");
                cp.links.erase(cp.links.begin() + remove_link);
            }

            ImGui::BeginDisabled(!picked_world);
            if (ImGui::Button("Link picked point"))
            {
                push_undo("Link CP");
                cp.links.push_back(*picked_point_);
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                setHovered(i, false, HoverAction::Link);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Add the picked point as one more place this CP is seen. Coordinates are kept");
            ImGui::SameLine();
            const auto first_link = cp.links.empty() ? std::nullopt : linkWorld(cp.links.front(), sessions);
            ImGui::BeginDisabled(!first_link);
            if (ImGui::Button("Set Z from first link"))
            {
                push_undo("Set CP Z");
                cp.position.z() = first_link->z();
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Set the target height (U) from the first linked point. Leaves sigma U unchanged");
            ImGui::SameLine();
            if (ImGui::Button("Remove CP"))
                remove_cp = static_cast<int>(i);
            if (ImGui::IsItemHovered())
                setHovered(i, false, HoverAction::Remove);
        }
        ImGui::PopID();
    }
    if (remove_cp >= 0)
    {
        push_undo("Remove CP");
        points.cps.erase(points.cps.begin() + remove_cp);
    }
}

void ControlPointsWindow::stopPicking()
{
    if (picking_)
        SetMouseCursor(MOUSE_CURSOR_DEFAULT);
    picking_ = false;
    press_pending_ = false;
}

void ControlPointsWindow::onLeftButton(bool down, int x, int y, const PickFn& pick, const SessionStore& sessions)
{
    if (!isPicking())
        return;
    if (down)
    {
        press_pending_ = true;
        press_x_ = x;
        press_y_ = y;
        return;
    }
    if (!press_pending_)
        return;
    press_pending_ = false;
    if (std::abs(x - press_x_) > kMaxClickDragPx || std::abs(y - press_y_) > kMaxClickDragPx)
        return;

    ScanPoint hit;
    if (!pick(x, y, !cp_tab_, hit))
    {
        spdlog::info("Ground control points: nothing within the pick radius under the cursor");
        return;
    }
    if (cp_tab_)
    {
        picked_point_ = PointLink{ hit.session, hit.scan, hit.local };
        return;
    }

    // The picked point lies on the trajectory line; take the scan's node closest to it.
    const auto& trajectory = sessions.at(hit.session).point_clouds_container.point_clouds[hit.scan].local_trajectory;
    int best = -1;
    double best_distance = std::numeric_limits<double>::max();
    for (size_t k = 0; k < trajectory.size(); k++)
    {
        const double d = (trajectory[k].m_pose.translation() - hit.local).squaredNorm();
        if (d < best_distance)
        {
            best_distance = d;
            best = static_cast<int>(k);
        }
    }
    if (best >= 0)
        picked_node_ = NodeLink{ hit.session, hit.scan, best };
}

void ControlPointsWindow::clearPicked()
{
    picked_node_.reset();
    picked_point_.reset();
}

void ControlPointsWindow::importKml(ProjectControlPoints& points, const std::string& file_name, const PushUndoFn& push_undo)
{
    ProjectControlPoints imported = points;
    const std::filesystem::path path(file_name);
    const auto added_gcps = imported.importKml(path, true, import_sigma_xy_, lidar_height_above_ground_);
    const auto added_cps = added_gcps ? imported.importKml(path, false, import_sigma_xy_, lidar_height_above_ground_) : std::nullopt;
    if (!added_gcps || !added_cps)
    {
        pfd::message("Import KMZ/KML", "Can't import '" + file_name + "', see the log.", pfd::choice::ok, pfd::icon::warning);
        return;
    }
    if (*added_gcps + *added_cps == 0 && imported.georeference.is_set == points.georeference.is_set)
        return;
    push_undo("Import GCPs and CPs");
    points = std::move(imported);
    open = true;
}

void ControlPointsWindow::exportCsv(const ProjectControlPoints& points, const SessionStore& sessions)
{
    const std::string file_name = mandeye::fd::SaveFileDialog("Export GCPs and CPs", mandeye::fd::Csv_filter, ".csv", "control_points");
    if (file_name.empty())
        return;
    if (points.exportCsv(std::filesystem::path(file_name), sessions))
        spdlog::info("Wrote {} GCP(s) and {} CP(s) to '{}'", points.gcps.size(), points.cps.size(), file_name);
    else
        pfd::message("Export GCPs and CPs", "Can't write '" + file_name + "'.", pfd::choice::ok, pfd::icon::error);
}

std::optional<Eigen::Vector3d> ControlPointsWindow::pickedWorld(const SessionStore& sessions) const
{
    if (!open)
        return std::nullopt;
    if (cp_tab_)
        return picked_point_ ? linkWorld(*picked_point_, sessions) : std::nullopt;
    return picked_node_ ? linkWorld(*picked_node_, sessions) : std::nullopt;
}

void ControlPointsWindow::setHovered(size_t index, bool gcp, HoverAction action)
{
    hovered_index_ = static_cast<int>(index);
    hovered_gcp_ = gcp;
    hovered_action_ = action;
}

void ControlPointsWindow::drawHovered(const ProjectControlPoints& points, const SessionStore& sessions) const
{
    if (hovered_index_ < 0)
        return;
    const auto i = static_cast<size_t>(hovered_index_);
    if (hovered_gcp_ ? i >= points.gcps.size() : i >= points.cps.size())
        return;

    const auto toVector3 = [](const Eigen::Vector3d& p)
    {
        return Vector3{ static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()) };
    };
    // The GCP mark is at the lidar, above the ground point, where its links connect.
    const Eigen::Vector3d position = hovered_gcp_
        ? points.gcps[i].position + Eigen::Vector3d(0.0, 0.0, points.gcps[i].lidar_height_above_ground)
        : points.cps[i].position;
    const Vector3 top = toVector3(position);
    const Color color = hovered_action_ == HoverAction::Remove ? RED : YELLOW;
    constexpr float beacon_height = 20.0f;

    // Drawn over the point clouds: the point may be inside or behind them.
    rlDrawRenderBatchActive();
    rlDisableDepthTest();
    DrawSphere(top, 0.25f, Fade(color, 0.7f));
    DrawCylinderEx(top, Vector3{ top.x, top.y, top.z + beacon_height }, 0.04f, 0.04f, 8, color);

    std::vector<Eigen::Vector3d> links;
    if (hovered_gcp_)
    {
        for (const auto& link : points.gcps[i].links)
            if (const auto world = linkWorld(link, sessions))
                links.push_back(*world);
    }
    else
    {
        for (const auto& link : points.cps[i].links)
            if (const auto world = linkWorld(link, sessions))
                links.push_back(*world);
    }
    for (const auto& link : links)
        DrawSphere(toVector3(link), 0.1f, Fade(color, 0.6f));

    if (hovered_action_ == HoverAction::Link)
        if (const auto picked = hovered_gcp_ ? (picked_node_ ? linkWorld(*picked_node_, sessions) : std::nullopt)
                                             : (picked_point_ ? linkWorld(*picked_point_, sessions) : std::nullopt))
        {
            DrawSphere(toVector3(*picked), 0.1f, Fade(color, 0.6f));
            DrawLine3D(toVector3(*picked), top, color);
        }
    rlDrawRenderBatchActive();
    rlEnableDepthTest();

    addScreenMarker(top, color);
    addLabel(Vector3{ top.x, top.y, top.z + 0.3f }, hovered_gcp_ ? points.gcps[i].name : points.cps[i].name, color);
}
