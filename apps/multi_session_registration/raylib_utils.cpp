#include "raylib_utils.h"

#include <imgui.h>

#include <algorithm>
#include <filesystem>
#include <limits>
#include <memory>
#include <random>
#include <unordered_map>

namespace
{
    std::unordered_map<SessionID, std::unique_ptr<ScanRenderer>> renderers;
    bool renderers_valid = false;
    //! The store the renderers were built from; the render functions below read scans from it.
    const SessionStore* renderers_store = nullptr;
    PointClouds::PointCloudDimensions scene_dims{ 0, 0, 0, 0, 0, 1, 1, 1, 1 };
    ScanColorMode color_mode = ScanColorMode::FlatIntensity;
    bool rgb_enabled = false;

    CloudAccumulator accumulator;
    LidarConstraintsView constraints_view;
    int renderers_generation = 0; //!< counts full rebuilds of the renderers
    std::vector<Eigen::Vector4d> clip_planes;

    Vector3 toVec3(const Eigen::Vector3d& v)
    {
        return Vector3{ static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()) };
    }

    ScanRenderer* rendererOf(SessionID session_id)
    {
        const auto it = renderers.find(session_id);
        return it == renderers.end() ? nullptr : it->second.get();
    }

    // Ported from PointClouds::draw_grids() (core/src/point_clouds.cpp, legacy immediate-mode GL,
    // shared with the GLUT apps so it can't be changed) -- rl*() rename, one helper per cutting
    // plane instead of one copy-pasted block per grid density. Same port as step 2's
    // drawGridXZ/YZ/XY (apps/multi_view_tls_registration/multi_view_tls_registration_gui.cpp);
    // duplicated here rather than shared because this file is itself a from-scratch per-app
    // raylib port (see the header comment), not a shared library.
    void drawGridXZ(float step, Color color, const PointClouds::PointCloudDimensions& dims)
    {
        float x_min = std::floor(dims.x_min / step) * step;
        float x_max = std::ceil(dims.x_max / step) * step;
        float z_min = std::floor(dims.z_min / step) * step;
        float z_max = std::ceil(dims.z_max / step) * step;

        rlBegin(RL_LINES);
        rlColor3f(color.r / 255.f, color.g / 255.f, color.b / 255.f);
        for (float x = x_min; x <= x_max; x += step)
        {
            rlVertex3f(x, 0.0f, z_min);
            rlVertex3f(x, 0.0f, z_max);
        }
        for (float z = z_min; z <= z_max; z += step)
        {
            rlVertex3f(x_min, 0.0f, z);
            rlVertex3f(x_max, 0.0f, z);
        }
        rlEnd();
    }

    void drawGridYZ(float step, Color color, const PointClouds::PointCloudDimensions& dims)
    {
        float y_min = std::floor(dims.y_min / step) * step;
        float y_max = std::ceil(dims.y_max / step) * step;
        float z_min = std::floor(dims.z_min / step) * step;
        float z_max = std::ceil(dims.z_max / step) * step;

        rlBegin(RL_LINES);
        rlColor3f(color.r / 255.f, color.g / 255.f, color.b / 255.f);
        for (float y = y_min; y <= y_max; y += step)
        {
            rlVertex3f(0.0f, y, z_min);
            rlVertex3f(0.0f, y, z_max);
        }
        for (float z = z_min; z <= z_max; z += step)
        {
            rlVertex3f(0.0f, y_min, z);
            rlVertex3f(0.0f, y_max, z);
        }
        rlEnd();
    }

    void drawGridXY(float step, Color color, const PointClouds::PointCloudDimensions& dims)
    {
        float x_min = std::floor(dims.x_min / step) * step;
        float x_max = std::ceil(dims.x_max / step) * step;
        float y_min = std::floor(dims.y_min / step) * step;
        float y_max = std::ceil(dims.y_max / step) * step;

        rlBegin(RL_LINES);
        rlColor3f(color.r / 255.f, color.g / 255.f, color.b / 255.f);
        for (float x = x_min; x <= x_max; x += step)
        {
            rlVertex3f(x, y_min, 0.0f);
            rlVertex3f(x, y_max, 0.0f);
        }
        for (float y = y_min; y <= y_max; y += step)
        {
            rlVertex3f(x_min, y, 0.0f);
            rlVertex3f(x_max, y, 0.0f);
        }
        rlEnd();
    }
} // namespace

// Draws whichever of the 9 grid-density/plane checkboxes (Intersections menu) are on, spanning
// the whole scene's bounding box. Step 3 has no single active session, so -- same pattern as the
// xz/yz/xy_intersection toggles -- the Intersections menu pushes these flags to every session
// identically; the first loaded session is read here only as the (representative) place they live.
void drawIntersectionGrids(const SessionStore& sessions)
{
    const std::vector<SessionID> ids = sessions.loadedIds();
    if (ids.empty())
        return;

    const auto& pcc = sessions.at(ids.front()).point_clouds_container;
    const Color light = ColorFromNormalized(Vector4{ 0.7f, 0.7f, 0.7f, 1.0f });
    const Color dark = ColorFromNormalized(Vector4{ 0.3f, 0.3f, 0.3f, 1.0f });

    if (pcc.xz_grid_10x10)
        drawGridXZ(10.0f, light, scene_dims);
    if (pcc.xz_grid_1x1)
        drawGridXZ(1.0f, dark, scene_dims);
    if (pcc.xz_grid_01x01)
        drawGridXZ(0.1f, dark, scene_dims);

    if (pcc.yz_grid_10x10)
        drawGridYZ(10.0f, light, scene_dims);
    if (pcc.yz_grid_1x1)
        drawGridYZ(1.0f, dark, scene_dims);
    if (pcc.yz_grid_01x01)
        drawGridYZ(0.1f, dark, scene_dims);

    if (pcc.xy_grid_10x10)
        drawGridXY(10.0f, light, scene_dims);
    if (pcc.xy_grid_1x1)
        drawGridXY(1.0f, dark, scene_dims);
    if (pcc.xy_grid_01x01)
        drawGridXY(0.1f, dark, scene_dims);
}

// pick_target picks the loop closure target, otherwise the source (and time_stamp_offset);
// with more than two visible sessions all visible ones are searched. Moves the rotation center to the pick.
void getClosestTrajectoriesPoint(
    const SessionStore& sessions,
    int x,
    int y,
    const SessionID first_session_id,
    const SessionID second_session_id,
    const int number_visible_sessions,
    int& index_loop_closure_source,
    int& index_loop_closure_target,
    bool pick_target,
    double& time_stamp_offset)
{
    const auto laser_beam = GetLaserBeam(x, y);
    double min_distance = std::numeric_limits<double>::max();
    Vector3 center = camera.eulerGoal.rotationCenter;

    auto visit = [&](SessionID s, bool source_target)
    {
        if (!sessions.isLoaded(s))
            return;
        const auto& pcs = sessions.at(s).point_clouds_container.point_clouds;
        for (size_t i = 0; i < pcs.size(); i++)
            for (size_t j = 0; j < pcs[i].local_trajectory.size(); j++)
            {
                Eigen::Vector3d vp = pcs[i].m_pose * pcs[i].local_trajectory[j].m_pose.translation();
                double dist = distance_point_to_line(vp, laser_beam);
                if (dist >= min_distance)
                    continue;
                min_distance = dist;
                if (source_target && pick_target)
                {
                    index_loop_closure_target = static_cast<int>(i);
                    continue;
                }
                if (source_target)
                    index_loop_closure_source = static_cast<int>(i);
                center = toVec3(vp);
                time_stamp_offset = pcs[i].local_trajectory[j].timestamps.first;
            }
    };

    if (number_visible_sessions == 1)
        visit(first_session_id, true);
    else if (number_visible_sessions == 2)
        visit(pick_target ? second_session_id : first_session_id, true);
    else
        for (const SessionID s : sessions.loadedIds())
            if (sessions.at(s).visible)
                visit(s, false);

    camera.moveEulerRotationCenterTo(center);
}

std::optional<TrajectoryPick> setNewRotationCenterToClosestTrajectoryPoint(const SessionStore& sessions, int x, int y)
{
    const auto laser_beam = GetLaserBeam(x, y);
    double min_distance = std::numeric_limits<double>::max();
    Eigen::Vector3d center;
    std::optional<TrajectoryPick> pick;

    for (const SessionID id : sessions.loadedIds())
    {
        const Session& session = sessions.at(id);
        if (!session.visible)
            continue;
        const auto& pcs = session.point_clouds_container.point_clouds;
        for (size_t i = 0; i < pcs.size(); i++)
            for (size_t j = 0; j < pcs[i].local_trajectory.size(); j++)
            {
                Eigen::Vector3d vp = pcs[i].m_pose * pcs[i].local_trajectory[j].m_pose.translation();
                double dist = distance_point_to_line(vp, laser_beam);
                if (dist < min_distance)
                {
                    min_distance = dist;
                    center = vp;
                    pick = TrajectoryPick{ id, i, j };
                }
            }
    }

    if (pick)
        setNewRotationCenter(center);
    else
        setNewRotationCenter(x, y);
    return pick;
}

static void updateConstraintsView(const SessionStore& sessions, const std::vector<SessionID>& ids)
{
    std::vector<const std::vector<PointCloud>*> scans;
    for (const SessionID id : ids)
        scans.push_back(&sessions.at(id).point_clouds_container.point_clouds);
    constraints_view.update(scans, renderers_generation);
}

void syncSessionRenderers(const SessionStore& sessions)
{
    const std::vector<SessionID> ids = sessions.loadedIds();
    const auto has_renderer = [](SessionID id)
    {
        return renderers.contains(id);
    };
    if (renderers_valid && renderers_store == &sessions && renderers.size() == ids.size() &&
        std::all_of(ids.begin(), ids.end(), has_renderer))
    {
        for (const SessionID id : ids)
            renderers.at(id)->syncPoses(sessions.at(id).point_clouds_container.point_clouds);
        updateConstraintsView(sessions, ids);
        return;
    }

    renderers.clear();
    bool first = true;
    for (const SessionID id : ids)
    {
        const Session& s = sessions.at(id);
        auto renderer = std::make_unique<ScanRenderer>();
        renderer->init();
        renderer->setUploadColors(rgb_enabled);
        renderer->rebuildAll(s.point_clouds_container.point_clouds);
        renderers.emplace(id, std::move(renderer));

        if (s.point_clouds_container.point_clouds.empty())
            continue;
        const auto d = s.point_clouds_container.compute_point_cloud_dimension();
        if (first)
            scene_dims = d;
        scene_dims.x_min = std::min(scene_dims.x_min, d.x_min);
        scene_dims.x_max = std::max(scene_dims.x_max, d.x_max);
        scene_dims.y_min = std::min(scene_dims.y_min, d.y_min);
        scene_dims.y_max = std::max(scene_dims.y_max, d.y_max);
        scene_dims.z_min = std::min(scene_dims.z_min, d.z_min);
        scene_dims.z_max = std::max(scene_dims.z_max, d.z_max);
        first = false;
    }
    scene_dims.length = scene_dims.x_max - scene_dims.x_min;
    scene_dims.width = scene_dims.y_max - scene_dims.y_min;
    scene_dims.height = scene_dims.z_max - scene_dims.z_min;
    renderers_store = &sessions;
    renderers_valid = true;
    renderers_generation++;
    updateConstraintsView(sessions, ids);
}

void invalidateSessionRenderers()
{
    renderers_valid = false;
}

int sessionRenderersGeneration()
{
    return renderers_generation;
}

std::string sessionName(const SessionStore& sessions, SessionID id)
{
    const std::filesystem::path path(sessions.at(id).session_file_name);
    return std::to_string(id) + ": " + (path.parent_path().filename() / path.filename()).string();
}

void setRgbColors(const SessionStore& sessions, bool enabled)
{
    rgb_enabled = enabled;
    bool has_colors = false;
    for (const SessionID id : sessions.loadedIds())
        for (const auto& pc : sessions.at(id).point_clouds_container.point_clouds)
            has_colors = has_colors || pc.has_colors();

    if (enabled && has_colors)
        color_mode = ScanColorMode::Rgb;
    else if (color_mode == ScanColorMode::Rgb)
        color_mode = ScanColorMode::FlatIntensity;
    invalidateSessionRenderers();
}

void releaseSessionRenderers()
{
    renderers.clear();
    renderers_valid = false;
    accumulator.release();
}

void setSessionClipPlanes(const Eigen::Vector4d* planes, int count)
{
    for (auto& [id, renderer] : renderers)
        renderer->setClipPlanes(planes, count);
    clip_planes.assign(planes, planes + count);
}

namespace
{
    void renderSessionPoints(SessionID session_id, int decimate, PointPart part)
    {
        ScanRenderer* r = rendererOf(session_id);
        if (!r)
            return;
        const auto& pcc = renderers_store->at(session_id).point_clouds_container;
        if (pcc.point_clouds.empty())
            return;

        const Vector3 rc = camera.euler.rotationCenter;
        r->draw(
            pcc.point_clouds,
            static_cast<float>(pcc.point_clouds[0].point_size),
            color_mode,
            static_cast<float>(scene_dims.z_min),
            static_cast<float>(scene_dims.z_max),
            Eigen::Vector3d(rc.x, rc.y, rc.z),
            static_cast<float>(std::max({ scene_dims.length, scene_dims.width, scene_dims.height, 1.0 })),
            decimate,
            pcc.xz_intersection,
            pcc.yz_intersection,
            pcc.xy_intersection,
            static_cast<float>(pcc.intersection_width),
            pcc.show_with_initial_pose,
            part);
    }

    // Points of scan `index`, drawn at `pose`.
    void renderScanPoints(
        SessionID session_id,
        int index,
        const Eigen::Affine3d& pose,
        int decimate,
        const float color[3],
        bool useSceneColorMode,
        bool xzIntersection,
        bool yzIntersection,
        bool xyIntersection,
        double intersectionWidth,
        PointPart part)
    {
        ScanRenderer* r = rendererOf(session_id);
        if (!r || index < 0 || index >= static_cast<int>(renderers_store->at(session_id).point_clouds_container.point_clouds.size()))
            return;
        const PointCloud& pc = renderers_store->at(session_id).point_clouds_container.point_clouds[index];
        if (!pc.visible)
            return;

        const Vector3 rc = camera.euler.rotationCenter;
        r->drawCachedWithTransform(
            static_cast<size_t>(index),
            pose * pc.m_pose.inverse(),
            ColorFromNormalized(Vector4{ color[0], color[1], color[2], 1.f }),
            static_cast<float>(pc.point_size),
            useSceneColorMode ? color_mode : ScanColorMode::Flat,
            static_cast<float>(scene_dims.z_min),
            static_cast<float>(scene_dims.z_max),
            Eigen::Vector3d(rc.x, rc.y, rc.z),
            static_cast<float>(std::max({ scene_dims.length, scene_dims.width, scene_dims.height, 1.0 })),
            xzIntersection,
            yzIntersection,
            xyIntersection,
            static_cast<float>(intersectionWidth),
            decimate,
            part);
    }
} // namespace

void renderSessionClouds(const std::map<SessionID, std::vector<Eigen::Affine3d>>& preview_poses, int decimate)
{
    if (!renderers_store)
        return;
    const SessionStore& sessions = *renderers_store;
    const std::vector<SessionID> ids = sessions.loadedIds();

    // Everything the image of the clouds depends on.
    const Vector3 rc = camera.euler.rotationCenter;
    std::vector<double> state{ rc.x, rc.y, rc.z, double(renderers_generation), double(color_mode) };
    for (const Eigen::Vector4d& plane : clip_planes)
        state.insert(state.end(), plane.data(), plane.data() + 4);

    size_t points = 0;
    for (const SessionID id : ids)
    {
        const Session& session = sessions.at(id);
        if (!session.visible)
            continue;
        const PointClouds& pcc = session.point_clouds_container;
        const auto preview = preview_poses.find(id);
        const bool previewed = preview != preview_poses.end();
        state.insert(
            state.end(),
            { double(id),
              double(previewed),
              double(pcc.xz_intersection),
              double(pcc.yz_intersection),
              double(pcc.xy_intersection),
              pcc.intersection_width });
        for (size_t i = 0; i < pcc.point_clouds.size(); i++)
        {
            const PointCloud& pc = pcc.point_clouds[i];
            state.insert(
                state.end(), { double(pc.visible), double(pc.point_size), pc.render_color[0], pc.render_color[1], pc.render_color[2] });
            if (!pc.visible)
                continue;
            points += pc.points_local.size();
            if (previewed && i < preview->second.size())
                CloudAccumulator::appendPose(state, preview->second[i]);
            else
                CloudAccumulator::appendPose(state, pcc.show_with_initial_pose ? pc.m_initial_pose : pc.m_pose);
        }
    }

    const auto draw = [&](PointPart part)
    {
        for (const SessionID id : ids)
        {
            const Session& session = sessions.at(id);
            if (!session.visible)
                continue;
            const auto preview = preview_poses.find(id);
            if (preview == preview_poses.end())
            {
                renderSessionPoints(id, decimate, part);
                continue;
            }
            // Being dragged by its gizmo: drawn at the preview poses from the cached buffers, without a re-upload.
            const PointClouds& pcc = session.point_clouds_container;
            for (size_t i = 0; i < pcc.point_clouds.size() && i < preview->second.size(); i++)
                renderScanPoints(
                    id,
                    static_cast<int>(i),
                    preview->second[i],
                    decimate,
                    pcc.point_clouds[i].render_color,
                    /*useSceneColorMode=*/true,
                    pcc.xz_intersection,
                    pcc.yz_intersection,
                    pcc.xy_intersection,
                    pcc.intersection_width,
                    part);
        }
    };
    accumulator.render(std::move(state), points, decimate, draw);
}

void renderSessionTrajectories(SessionID session_id, int reduce_trajectory)
{
    ScanRenderer* r = rendererOf(session_id);
    if (!r)
        return;
    const auto& pcc = renderers_store->at(session_id).point_clouds_container;
    r->drawTrajectories(
        pcc.point_clouds,
        reduce_trajectory,
        pcc.show_imu_to_lio_diff,
        pcc.xz_intersection,
        pcc.yz_intersection,
        pcc.xy_intersection,
        pcc.show_with_initial_pose,
        pcc.imu_to_lio_diff_scale,
        constraints_view.trajectoryColors(pcc.point_clouds));
}

LidarConstraintsView& lidarConstraintsView()
{
    return constraints_view;
}

void renderSessionConstraintEllipsoids(const Session& session, const std::vector<Eigen::Affine3d>* preview_poses)
{
    const PointClouds& pcc = session.point_clouds_container;
    if (pcc.xz_intersection || pcc.yz_intersection || pcc.xy_intersection)
        return;
    for (size_t i = 0; i < pcc.point_clouds.size(); i++)
    {
        const PointCloud& pc = pcc.point_clouds[i];
        if (!pc.visible)
            continue;
        if (preview_poses && i < preview_poses->size())
            constraints_view.drawEllipsoids(pc, (*preview_poses)[i]);
        else
            constraints_view.drawEllipsoids(pc, pcc.show_with_initial_pose ? pc.m_initial_pose : pc.m_pose);
    }
}

void renderScansAtPoses(const std::vector<PosedScan>& scans, int reduce_trajectory)
{
    if (!renderers_store)
        return;

    // The leading NaN (states are compared bitwise) keeps this apart from renderSessionClouds()' state.
    std::vector<double> state{ std::numeric_limits<double>::quiet_NaN(), double(renderers_generation) };
    for (const Eigen::Vector4d& plane : clip_planes)
        state.insert(state.end(), plane.data(), plane.data() + 4);

    const auto color_of = [](const PosedScan& scan)
    {
        return scan.color ? scan.color->data()
                          : renderers_store->at(scan.session).point_clouds_container.point_clouds.at(scan.index).render_color;
    };

    size_t points = 0;
    for (const PosedScan& scan : scans)
    {
        const PointClouds& pcc = renderers_store->at(scan.session).point_clouds_container;
        const PointCloud& pc = pcc.point_clouds.at(scan.index);
        const float* color = color_of(scan);
        state.insert(
            state.end(),
            { double(scan.session),
              double(scan.index),
              double(pc.visible),
              double(pc.point_size),
              color[0],
              color[1],
              color[2],
              double(pcc.xz_intersection),
              double(pcc.yz_intersection),
              double(pcc.xy_intersection),
              pcc.intersection_width });
        CloudAccumulator::appendPose(state, scan.pose);
        if (pc.visible)
            points += pc.points_local.size();
    }

    const auto draw = [&](PointPart part)
    {
        for (const PosedScan& scan : scans)
        {
            const PointClouds& pcc = renderers_store->at(scan.session).point_clouds_container;
            renderScanPoints(
                scan.session,
                scan.index,
                scan.pose,
                /*decimate=*/1,
                color_of(scan),
                /*useSceneColorMode=*/false,
                pcc.xz_intersection,
                pcc.yz_intersection,
                pcc.xy_intersection,
                pcc.intersection_width,
                part);
        }
    };
    accumulator.render(std::move(state), points, /*decimate=*/1, draw);

    for (const PosedScan& scan : scans)
        renderScanTrajectory(scan.session, scan.index, reduce_trajectory, color_of(scan));
}

void renderScanTrajectory(SessionID session_id, int index, int reduce_trajectory, const float color[3])
{
    if (!rendererOf(session_id) || index < 0 ||
        index >= static_cast<int>(renderers_store->at(session_id).point_clouds_container.point_clouds.size()))
        return;
    const PointCloud& pc = renderers_store->at(session_id).point_clouds_container.point_clouds[index];
    if (!pc.visible)
        return;

    const size_t stride = std::max(1, reduce_trajectory);
    rlBegin(RL_LINES);
    rlColor3f(color[0], color[1], color[2]);
    for (size_t i = stride; i < pc.local_trajectory.size(); i += stride)
        for (size_t k : { i - stride, i })
        {
            Eigen::Vector3d p = (pc.m_pose * pc.local_trajectory[k].m_pose).translation();
            rlVertex3f(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
        }
    rlEnd();
}

void renderGroundControlPoints(const GroundControlPoints& ground_control_points, const PointClouds& point_clouds_container)
{
    const Color mark{ 179, 77, 128, 255 };
    const Color connector{ 0, 77, 153, 255 };
    for (const auto& gcp : ground_control_points.gpcs)
    {
        if (gcp.index_to_node_inner < 0 || gcp.index_to_node_inner >= static_cast<int>(point_clouds_container.point_clouds.size()))
            continue;
        const auto& pc = point_clouds_container.point_clouds[gcp.index_to_node_inner];
        if (gcp.index_to_node_outer < 0 || gcp.index_to_node_outer >= static_cast<int>(pc.local_trajectory.size()))
            continue;

        Vector3 c = toVec3(pc.m_pose * pc.local_trajectory[gcp.index_to_node_outer].m_pose.translation());
        float h = static_cast<float>(gcp.lidar_height_above_ground);
        Vector3 g{ static_cast<float>(gcp.x), static_cast<float>(gcp.y), static_cast<float>(gcp.z) };
        DrawLine3D(Vector3{ g.x - 0.05f, g.y, g.z }, Vector3{ g.x + 0.05f, g.y, g.z }, mark);
        DrawLine3D(Vector3{ g.x, g.y - 0.05f, g.z }, Vector3{ g.x, g.y + 0.05f, g.z }, mark);
        DrawLine3D(g, Vector3{ g.x, g.y, g.z + h }, mark);
        DrawLine3D(c, Vector3{ g.x, g.y, g.z + h }, connector);
        addLabel(Vector3{ g.x, g.y, g.z + h + 0.1f }, gcp.name, WHITE);
    }
}

void renderControlPoints(const ControlPoints& control_points, const PointClouds& point_clouds_container)
{
    const Color mark{ 179, 77, 128, 255 };
    const Color connector{ 0, 77, 153, 255 };
    const auto& pcs = point_clouds_container.point_clouds;
    for (const auto& cp : control_points.cps)
    {
        if (cp.index_to_pose < 0 || cp.index_to_pose >= static_cast<int>(pcs.size()))
            continue;
        Vector3 c = toVec3(pcs[cp.index_to_pose].m_pose * Eigen::Vector3d(cp.x_source_local, cp.y_source_local, cp.z_source_local));
        Vector3 g{ static_cast<float>(cp.x_target_global), static_cast<float>(cp.y_target_global), static_cast<float>(cp.z_target_global) };
        DrawLine3D(Vector3{ g.x - 0.05f, g.y, g.z }, Vector3{ g.x + 0.05f, g.y, g.z }, mark);
        DrawLine3D(Vector3{ g.x, g.y - 0.05f, g.z }, Vector3{ g.x, g.y + 0.05f, g.z }, mark);
        DrawLine3D(c, g, connector);
        addLabel(Vector3{ g.x, g.y, g.z + 0.1f }, cp.name, WHITE);
    }
}

void renderProjectControlPoints(const ProjectControlPoints& points, const SessionStore& sessions)
{
    const Color mark{ 179, 77, 128, 255 };
    const Color connector{ 0, 77, 153, 255 };
    const auto toVector3 = [](const Eigen::Vector3d& p)
    {
        return Vector3{ static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()) };
    };
    const auto cross = [&](const Vector3& g)
    {
        DrawLine3D(Vector3{ g.x - 0.05f, g.y, g.z }, Vector3{ g.x + 0.05f, g.y, g.z }, mark);
        DrawLine3D(Vector3{ g.x, g.y - 0.05f, g.z }, Vector3{ g.x, g.y + 0.05f, g.z }, mark);
    };

    for (const auto& gcp : points.gcps)
    {
        const Vector3 g = toVector3(gcp.position);
        const Vector3 lidar = toVector3(gcp.position + Eigen::Vector3d(0.0, 0.0, gcp.lidar_height_above_ground));
        cross(g);
        DrawLine3D(g, lidar, mark);
        for (const auto& link : gcp.links)
            if (const auto world = linkWorld(link, sessions))
                DrawLine3D(toVector3(*world), lidar, connector);
        addLabel(Vector3{ lidar.x, lidar.y, lidar.z + 0.1f }, gcp.name, WHITE);
    }
    for (const auto& cp : points.cps)
    {
        const Vector3 g = toVector3(cp.position);
        cross(g);
        for (const auto& link : cp.links)
            if (const auto world = linkWorld(link, sessions))
                DrawLine3D(toVector3(*world), cp.is_z_0 ? Vector3{ g.x, g.y, 0.0f } : g, connector);
        addLabel(Vector3{ g.x, g.y, g.z + 0.1f }, cp.name, WHITE);
    }
}

void pointsColorMenu()
{
    if (!ImGui::BeginMenu("Points color"))
        return;
    const std::tuple<const char*, ScanColorMode, const char*> items[] = {
        { "> Session color", ScanColorMode::FlatIntensity, "Each session in its own color (Settings window), shaded by intensity" },
        { "> By intensity (gradient)", ScanColorMode::Intensity, "Per-point jet colormap from LAS/LAZ intensity" },
        { "> By height (gradient)", ScanColorMode::Elevation, "Per-point jet colormap from world Z, over all sessions" },
        { "> By distance (gradient)", ScanColorMode::Distance, "Per-point jet colormap from distance to the rotation center" },
        { "> RGB (experimental)",
          ScanColorMode::Rgb,
          "The points' own colors; sessions without colors are drawn as in 'Session color'.\n"
          "Needs 'RGB colors in las/laz' in Settings" },
    };
    for (const auto& [label, mode, tooltip] : items)
    {
        if (ImGui::MenuItem(label, nullptr, color_mode == mode, mode != ScanColorMode::Rgb || rgb_enabled))
            color_mode = mode;
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tooltip);
    }
    ImGui::EndMenu();
}

CloudAccumulator& cloudAccumulator()
{
    return accumulator;
}

void assignDistinctSessionColors(SessionStore& sessions)
{
    static const float palette[][3] = {
        { 0.90f, 0.10f, 0.10f }, // red
        { 0.15f, 0.45f, 0.95f }, // blue
        { 1.00f, 0.55f, 0.05f }, // orange
        { 0.15f, 0.75f, 0.20f }, // green
        { 0.85f, 0.20f, 0.85f }, // magenta
        { 0.10f, 0.85f, 0.85f }, // cyan
        { 0.95f, 0.90f, 0.10f }, // yellow
        { 0.55f, 0.30f, 0.95f }, // violet
    };
    const size_t n = sizeof(palette) / sizeof(palette[0]);

    const std::vector<SessionID> ids = sessions.loadedIds();
    for (size_t i = 0; i < ids.size(); i++)
    {
        Session& session = sessions.at(ids[i]);
        float c[3];
        if (i < n)
            std::copy(palette[i], palette[i] + 3, c);
        else
        {
            std::mt19937 rng(static_cast<unsigned>(i));
            Color rgb = ColorFromHSV(std::uniform_real_distribution<float>(0.f, 360.f)(rng), 0.85f, 0.95f);
            c[0] = rgb.r / 255.f;
            c[1] = rgb.g / 255.f;
            c[2] = rgb.b / 255.f;
        }
        std::copy(c, c + 3, session.render_color);
        for (auto& pc : session.point_clouds_container.point_clouds)
        {
            std::copy(c, c + 3, pc.render_color);
            std::copy(c, c + 3, pc.traj_color);
        }
    }
}

void textSessionId(const SessionStore& sessions, SessionID id)
{
    const std::string text = std::to_string(id);
    if (sessions.isLoaded(id))
    {
        const float* c = sessions.at(id).render_color;
        ImGui::TextColored(ImVec4(c[0], c[1], c[2], 1.0f), "%s", text.c_str());
    }
    else
        ImGui::TextUnformatted(text.c_str());
}

void edgeLabelChips(const Edge& edge)
{
    const float pad_x = ImGui::GetFontSize() * 0.5f;
    bool first = true;
    for (const EdgeLabelInfo& info : kEdgeLabels)
    {
        if (!edge.labels.contains(info.label))
            continue;
        if (!first)
            ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
        first = false;

        const ImVec2 text_size = ImGui::CalcTextSize(info.title);
        const ImVec2 size(text_size.x + 2.0f * pad_x, text_size.y);
        const ImVec2 min = ImGui::GetCursorScreenPos();
        const ImVec2 max(min.x + size.x, min.y + size.y);
        ImDrawList* draw_list = ImGui::GetWindowDrawList();
        draw_list->AddRectFilled(min, max, ImGui::GetColorU32(ImVec4(info.color[0], info.color[1], info.color[2], 1.0f)), size.y * 0.5f);
        draw_list->AddText(ImVec2(min.x + pad_x, min.y), IM_COL32_WHITE, info.title);
        ImGui::Dummy(size);
    }
    // Keeps the line, so a following SameLine() works for an edge without labels.
    if (first)
        ImGui::Dummy(ImVec2(0.0f, 0.0f));
}
