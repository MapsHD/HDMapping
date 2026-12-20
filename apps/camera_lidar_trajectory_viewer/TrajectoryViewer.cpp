#include "RosExport.h"
#include "TrajectoryViewerShaders.h"
#include "external/glad.h"
#include "imgui.h"
#include "raylib.h"
#include "raymath.h"
#include "rlImGui.h"
#include "rlgl.h"
#include <CalibCore/Camera.h>
#include <CalibCore/CliArgs.h>
#include <CalibCore/PointCloud.h>
#include <CalibCore/Trajectory.h>
#include <Core/e57_utils.h>
#include <Core/pfd_wrapper.hpp>
#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>
#include <HDMapping/PoseInterpolation.h>
#include <HDMapping/SessionPaths.h>
#include <RaylibWidgets/CenterOfRotationWindow.h>
#include <RaylibWidgets/CompassRuler.h>
#include <RaylibWidgets/OrbitCamera.h>
#include <RaylibWidgets/PlatformKeys.h>
#include <RaylibWidgets/PointBufferParts.h>
#include <RaylibWidgets/PointPicking.h>
#include <RaylibWidgets/ShortcutsTable.h>
#include <RaylibWidgets/Timeline.h>
#include <RaylibWidgets/WindowFit.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <laszip/laszip_api.h>
#include <limits>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
using namespace calib;
namespace fs = std::filesystem;

//! Shortcuts help table (Help menu). Only lists this app's actual bindings --
//! no A-Z scaffold like multi_view_tls_registration_step_2's, since
//! ShowShortcutsTable() just renders whatever it's given.
static const std::vector<raylib_widgets::ShortcutEntry> appShortcuts = {
    { "Normal keys", "C", "Toggle compass/ruler" },
    { "", "P", "Toggle show path" },
    { "", "V", "Toggle show frustums" },
    { "", "1-9", "Point size" },
    { "", SHORTCUT_CTRL " (tap)", "Toggle Intensity <-> RGB point color" },
    { "", SHORTCUT_CTRL "+O", "Select session (.mjs)" },
    { "", SHORTCUT_CTRL "+Shift+O", "Select CAMERA_0 directory" },
    { "", SHORTCUT_CTRL "+Shift+C", "Open calibration" },
    { "", SHORTCUT_CTRL "+S", "Export colored point cloud (LAS/LAZ)" },
    { "Camera", "F", "Front view" },
    { "", "B", "Back view" },
    { "", "L", "Left view" },
    { "", "R", "Right view" },
    { "", "T", "Top view" },
    { "", "U", "Bottom view" },
    { "", "I", "Isometric view" },
    { "", "Z", "Reset camera" },
    { "", "O", "Toggle orthographic/perspective" },
    { "", "Shift+F", "Toggle flyover" },
    { "Special keys", "Left arrow", "Previous image (image preview)" },
    { "", "Right arrow", "Next image (image preview)" },
    { "", "Space", "Play/pause flyover" },
    { "Mouse related", "Left click + drag", "Orbit camera (flyover: look around)" },
    { "", "Right click + drag", "Pan camera" },
    { "", "Scroll", "Zoom camera" },
    { "", SHORTCUT_CTRL "+Right click", "Set center of rotation (ground plane)" },
    { "", SHORTCUT_CTRL "+Middle click", "Set center of rotation (nearest trajectory point)" },
    { "", "Shift+R", "Open 'Center of rotation' dialog" },
};

//! Copies `path` into `buf` (truncating to fit), for wiring a native-dialog
//! result back into the same fixed-size char[] the matching text field edits.
static void setBuf(char* buf, size_t bufSize, const std::string& path)
{
    if (path.empty())
        return;
    std::strncpy(buf, path.c_str(), bufSize - 1);
    buf[bufSize - 1] = '\0';
}

//! Build a time(seconds) -> T_world_lidar map suitable for getInterpolatedPose().
static std::map<double, Eigen::Matrix4d> buildTrajMap(const Trajectory& traj)
{
    std::map<double, Eigen::Matrix4d> m;
    for (const auto& p : traj.poses)
        m[p.ts_ns * 1e-9] = p.T.matrix().cast<double>();
    return m;
}

//! Interpolated T_world_lidar at a timestamp.
//! @param trajMap trajectory to sample
//! @param ts_ns timestamp, nanoseconds
//! @param out receives the pose
//! @return false when ts_ns lies outside the trajectory range, which
//!         getInterpolatedPose() signals with a zero matrix
static bool interpPose(const std::map<double, Eigen::Matrix4d>& trajMap, int64_t ts_ns, Eigen::Affine3f& out)
{
    Eigen::Matrix4d T = getInterpolatedPose(trajMap, ts_ns * 1e-9);
    if (T(3, 3) == 0.0)
        return false;
    out.matrix() = T.cast<float>();
    return true;
}

static constexpr double kRad2Deg = 57.295779513082320876;

//! Angular speed (deg/s) for every trajectory pose: the rotation change to the next
//! pose divided by the time step. Result is parallel to traj.poses; the last entry
//! repeats the previous one. Fewer than two poses -> all zeros. Non-increasing
//! timestamps (chunk boundaries, duplicates) reuse the previous value.
static std::vector<float> computePoseAngularSpeedDeg(const Trajectory& traj)
{
    const auto& poses = traj.poses;
    std::vector<float> speed(poses.size(), 0.f);
    for (size_t i = 0; i + 1 < poses.size(); ++i)
    {
        const double dt = (poses[i + 1].ts_ns - poses[i].ts_ns) * 1e-9;
        if (dt <= 1e-6)
        {
            speed[i] = (i > 0) ? speed[i - 1] : 0.f;
            continue;
        }
        const Eigen::Matrix3f dR = poses[i].T.linear().transpose() * poses[i + 1].T.linear();
        const float ang = Eigen::AngleAxisf(dR).angle(); // [0, pi] rad
        speed[i] = (float)(ang / dt * kRad2Deg);
    }
    if (poses.size() >= 2)
        speed.back() = speed[poses.size() - 2];
    return speed;
}

//! Angular speed (deg/s) at the trajectory pose nearest ts_ns. 0 when there's no
//! per-pose data (not loaded, or size mismatch with the trajectory).
static float angularSpeedDegAt(const Trajectory& traj, const std::vector<float>& perPose, int64_t ts_ns)
{
    if (traj.poses.empty() || perPose.size() != traj.poses.size())
        return 0.f;
    auto it = std::lower_bound(
        traj.poses.begin(),
        traj.poses.end(),
        ts_ns,
        [](const TrajPose& p, int64_t t)
        {
            return p.ts_ns < t;
        });
    size_t idx;
    if (it == traj.poses.end())
        idx = traj.poses.size() - 1;
    else if (it == traj.poses.begin())
        idx = 0;
    else
    {
        auto prev = std::prev(it);
        idx = (std::abs(it->ts_ns - ts_ns) < std::abs(prev->ts_ns - ts_ns)) ? (size_t)(it - traj.poses.begin())
                                                                            : (size_t)(prev - traj.poses.begin());
    }
    return perPose[idx];
}

//! Time span of the trajectory in seconds; 0 with fewer than two poses.
static double trajectoryDurationSec(const Trajectory& traj)
{
    if (traj.poses.size() < 2)
        return 0.0;
    return double(traj.poses.back().ts_ns - traj.poses.front().ts_ns) * 1e-9;
}

using trajectory_viewer_shaders::kFS;
using trajectory_viewer_shaders::kVS;

//! One point as kVS reads it.
struct GpuPoint
{
    float x, y, z; //!< chunk-local position (location 0)
    float colorPacked; //!< float bits = 0xFFRRGGBB, FF = 1 when the RGB came from the LAZ (location 1)
    uint16_t intensity; //!< 0-1 scaled to 0-65535 (location 2)
    int16_t depthCm; //!< distance from the LiDAR when captured, cm; -1 = unknown (location 4)
    int32_t cameraId; //!< image that colored it; -1 = projects into no image, -2 = rejected by ROI/mask (location 3)
    float captureTimeSec; //!< capture time, s after GpuCloud::timeOriginNs; < 0 = unknown (location 5)
};
static_assert(sizeof(GpuPoint) == 28, "kVS expects a tightly packed 28-byte vertex");

//! The loaded cloud on the GPU: one part per LIO chunk, in chunk-local
//! coordinates, placed in the world by the chunk's pose at draw time.
struct GpuCloud
{
    struct Chunk
    {
        raylib_widgets::PointBufferPart part;
        Matrix pose; //!< chunk-local -> world
    };
    std::vector<Chunk> chunks;
    size_t count = 0; //!< points over all chunks
    int64_t timeOriginNs = 0; //!< zero of GpuPoint::captureTimeSec: float seconds can't hold an absolute timestamp

    //! Uploads one chunk as a new part, after the ones already loaded.
    //! @param pts the chunk's points; empty is a no-op
    //! @param pose chunk-local -> world
    //! @param name chunk name, for the warning
    //! @note Warns on stderr above kMaxVerticesPerPart, which chunks aren't expected to reach.
    void addChunk(const std::vector<GpuPoint>& pts, const Eigen::Affine3f& pose, const std::string& name)
    {
        if (pts.empty())
            return;
        if (pts.size() > raylib_widgets::kMaxVerticesPerPart)
            std::fprintf(
                stderr,
                "Warning: %s has %zu points, more than %zu per GPU buffer\n",
                name.c_str(),
                pts.size(),
                raylib_widgets::kMaxVerticesPerPart);

        Chunk c;
        c.part.count = (int)pts.size();
        c.part.vao = rlLoadVertexArray();
        rlEnableVertexArray(c.part.vao);
        c.part.vbo = rlLoadVertexBuffer(pts.data(), c.part.count * (int)sizeof(GpuPoint), false);
        constexpr int stride = sizeof(GpuPoint);
        rlSetVertexAttribute(0, 3, RL_FLOAT, false, stride, offsetof(GpuPoint, x));
        rlSetVertexAttribute(1, 1, RL_FLOAT, false, stride, offsetof(GpuPoint, colorPacked));
        // rlSetVertexAttribute always converts to float; kVS reads these as uint/int.
        glVertexAttribIPointer(2, 1, GL_UNSIGNED_SHORT, stride, (const void*)offsetof(GpuPoint, intensity));
        glVertexAttribIPointer(3, 1, GL_INT, stride, (const void*)offsetof(GpuPoint, cameraId));
        glVertexAttribIPointer(4, 1, GL_SHORT, stride, (const void*)offsetof(GpuPoint, depthCm));
        rlSetVertexAttribute(5, 1, RL_FLOAT, false, stride, offsetof(GpuPoint, captureTimeSec));
        for (unsigned int loc = 0; loc <= 5; ++loc)
            rlEnableVertexAttribute(loc);
        rlDisableVertexArray();

        // Matrix's fields are declared row by row, so this lists pose row by row.
        const Eigen::Matrix4f& m = pose.matrix();
        c.pose = { m(0, 0), m(0, 1), m(0, 2), m(0, 3), m(1, 0), m(1, 1), m(1, 2), m(1, 3),
                   m(2, 0), m(2, 1), m(2, 2), m(2, 3), m(3, 0), m(3, 1), m(3, 2), m(3, 3) };
        chunks.push_back(c);
        count += pts.size();
    }
    //! Draws every chunk through its own pose; the caller binds the shader and sets
    //! every uniform but the MVP.
    //! @param view world -> camera (rlGetMatrixModelview())
    //! @param projection rlGetMatrixProjection()
    //! @param locMVP location of the shader's mvp uniform
    //! @param locRangeCenter location of the shader's rangeCenter uniform
    //! @param rangeCenter world point the range filter measures from; nullopt = LiDAR range, uniform left unset
    void draw(
        const Matrix& view,
        const Matrix& projection,
        int locMVP,
        int locRangeCenter,
        const std::optional<Eigen::Vector3f>& rangeCenter) const
    {
        for (const Chunk& c : chunks)
        {
            rlSetUniformMatrix(locMVP, MatrixMultiply(MatrixMultiply(c.pose, view), projection));
            if (rangeCenter)
            {
                // The shader works in chunk-local coordinates; the pose is rigid, so distances carry over.
                const Vector3 local = Vector3Transform({ rangeCenter->x(), rangeCenter->y(), rangeCenter->z() }, MatrixInvert(c.pose));
                rlSetUniform(locRangeCenter, &local, RL_SHADER_UNIFORM_VEC3, 1);
            }
            rlEnableVertexArray(c.part.vao);
            glDrawArrays(GL_POINTS, 0, c.part.count);
        }
        rlDisableVertexArray();
    }
    void unload()
    {
        for (const Chunk& c : chunks)
        {
            rlUnloadVertexArray(c.part.vao);
            rlUnloadVertexBuffer(c.part.vbo);
        }
        chunks.clear();
        count = 0;
    }
};

struct ColorPt
{
    float x, y, z;
    uint8_t r, g, b;
    float intensity;
    int64_t ts_ns;
    bool validColor; //!< RGB from an image or the LAZ; false = intensity-gray fallback
    int16_t depthCm; //!< LiDAR range as GpuPoint::depthCm holds it; -1 = unknown
};

//! kVS's Min/Max range cull on the CPU, so exports drop the points the view hides.
//! @param depthCm GpuPoint/ColorPt depth; < 0 (unknown) always passes
//! @param maxRange <= 0 = no upper limit
static bool passesRangeFilter(int16_t depthCm, float minRange, float maxRange)
{
    if (depthCm < 0)
        return true;
    const float range = float(depthCm) * 0.01f;
    return !(range < minRange || (maxRange > 0.f && range > maxRange));
}

// ── Application state ─────────────────────────────────────────────────────────
struct AppState
{
    Trajectory traj;
    std::vector<int64_t> imageTsNs;
    Intrinsics K; //!< K.model selects pinhole / Mei / fisheye (see CalibCore/Camera.h)
    Extrinsics E; //!< tx/ty/tz (camera position); rotation lives in R_wc below, not E.om/fi/ka
    Eigen::Matrix3f R_wc = Eigen::Matrix3f::Identity(); //!< camera orientation in world/LiDAR frame
    Roi roi;
    //! Free-form counterpart of `roi`: a per-pixel mask whose rejected pixels
    //! are excluded from coloring. Needed to drop the operator/backpack a
    //! fisheye rig has permanently in frame, which no rectangle can cut out
    //! without taking the scene with it. Kept at the file's own resolution, strictly
    //! 0/255 (see loadMask), and resampled where used since images are read at
    //! s.imgScale. Coloring only -- the ROS 2 and COLMAP exports are not masked.
    cv::Mat mask; //!< empty = none loaded
    bool maskEnabled = false; //!< acted on only while `mask` is non-empty
    bool maskInvert = false; //!< UI state; loadMask and the toggle flip `mask` itself
    char maskBuf[512] = {};
    float maskRejectFrac = 0.f; //!< share of pixels the mask drops, for the UI
    bool showMaskOverlay = true; //!< tint the rejected area over the image preview
    Texture2D maskTex = {}; //!< that tint, RGBA, built by refreshMaskDerived
    bool maskTexValid = false;
    bool calibLoaded = false;
    int imgW = 4656, imgH = 3496; //!< overwritten from the first scanned image by loadImages()
    bool imgSizeKnown = false; //!< imgW/imgH were read from an image rather than left at their defaults
    bool calibSizeKnown = false; //!< the calibration file gave the resolution it was made at (kept in K.width/height)

    //! loaded camera images: timestamp → resized BGR Mat
    std::map<int64_t, std::string> imagesFilenamesInTime;
    //! Downscale applied to every image used for coloring: full-resolution
    //! camera frames add up when multiImgColoring holds a chunk's worth at
    //! once. Intrinsics are scaled to match.
    float imgScale = 1.0f;
    //! Manual correction for a constant camera/LiDAR clock offset (e.g. a fixed
    //! trigger/USB latency the camera's own timestamps don't account for):
    //! t_traj = t_image + timeOffsetSec. Applied wherever an image timestamp is
    //! matched against the LiDAR/pose timeline (loadCloud's chunk selection +
    //! point matching, exportColmap's per-image pose lookup) -- never to the raw
    //! timestamps used for filename lookup or image-list indexing
    //! (s.imageTsNs/imagesFilenamesInTime).
    double timeOffsetSec = 0.0;
    GpuCloud cloud;
    Shader shader = {};
    bool shaderOk = false;
    int locMVP = -1, locPS = -1, locCM = -1, locDecim = -1, locSel = -1, locMinRange = -1, locMaxRange = -1, locDepthMax = -1,
        locRangeFromCenter = -1, locRangeCenter = -1, locTimeWindow = -1, locTimeCenter = -1;

    //! Driven in Euler mode (rotateX/rotateY/translate/rotationCenter/isOrtho),
    //! not azimuth/elevation/distance/target, through rlgl rather than raylib's
    //! Camera3D/BeginMode3D -- see display()'s camera setup.
    raylib_widgets::OrbitCamera orbit;
    //! Rebuilt from orbit.euler every frame in display() -- used only for
    //! drawCompassRuler()'s right/up vectors, same reasoning as step2's own
    //! app_state.viewLocal (OrbitCamera itself stays Eigen-free).
    Eigen::Affine3f viewLocal = Eigen::Affine3f::Identity();
    bool showCenterOfRotationWindow = false;

    //! controls
    bool showPath = true;
    bool showFrustums = true;
    bool showCompassRuler = true;
    bool showHelp = false;
    bool isolateCamera = false; //!< render only points colored by the selected (preview) image
    float frustumScale = 0.5f;
    float pointSize = 1.f;
    int cloudDecim = 1;
    int drawDecim = 1;
    float minRange = 0.f; //!< m: hide points the LiDAR saw closer than this
    float maxRange = 0.f; //!< m: hide points the LiDAR saw farther than this; 0 = no limit
    bool multiImgColoring = true; //!< false = single image per chunk (midpoint)
    //! How each point is matched to a camera image:
    //!   0 = temporal  — image nearest in time (± maxWiggle frames, within maxTemporalDist)
    //!   1 = geometry  — among all chunk images the point projects into, the one
    //!                   with the smallest depth (closest camera)
    int colorStrategy = 0;
    float maxTemporalDist = 0.5f; //!< s: skip images farther than this from the point (temporal)
    int maxWiggle = 1; //!< frames: search startIdx ± maxWiggle for a frustum hit (temporal)

    // ── flyover ───────────────────────────────────────────────────────────────
    //! Flyover mode: the bottom timeline bar is shown and the camera sits on the
    //! trajectory at @ref flyoverProgress (left-drag looks around instead of
    //! orbiting; pan/zoom have no effect).
    bool flyover = false;
    bool flyoverPlaying = false; //!< advance flyoverProgress each frame
    float flyoverProgress = 0.f; //!< 0-1 position along the trajectory's time span
    float flyoverSpeed = 1.f; //!< playback rate, multiple of real time
    float flyoverSmoothingSec = 1.f; //!< camera pose averaged over ± this much trajectory time; 0 = raw poses
    float flyoverTimeWindowSec = 0.f; //!< draw only points captured within ± this of the playhead; 0 = all
    bool flyoverLevelHorizon = true; //!< remove the camera's roll, keeping heading and pitch
    bool flyoverUpdateSelectedCamera = true; //!< select the camera image nearest the playhead
    float flyoverYawDeg = 0.f; //!< look-around offset from the trajectory heading, + = left
    float flyoverPitchDeg = 0.f; //!< look-around offset from the trajectory pitch, + = up
    cv::VideoWriter flyoverVideo; //!< open while the flyover is being recorded
    cv::Size flyoverVideoSize; //!< frame size, fixed when the writer opened
    std::string flyoverVideoPath;
    int flyoverVideoFrames = 0;
    // ── fast-rotation image filter ─────────────────────────────────────────────
    //! Per-pose angular speed (deg/s), parallel to traj.poses — filled by
    //! loadSession(). Images captured while the rig turns faster than
    //! maxImageAngSpeedDeg are dropped from the colorize pass (motion-smeared).
    std::vector<float> poseAngSpeedDeg;
    float poseAngSpeedMax = 0.f; //!< deg/s: peak over the whole session (display only)
    bool filterFastImages = true; //!< drop motion-smeared frames from the colorize pass
    float maxImageAngSpeedDeg = 60.f; //!< deg/s threshold
    int angFilteredImgs = 0; //!< images skipped by the filter in the last colorize pass

    bool useImageColor = false; //!< true once a colorize pass produced RGB data (from images or the LAZ)
    bool lazHasRgb = false; //!< some scan_lio_*.laz carried RGB; it colors points no image does
    int colorMode = 0; //!< 0=intensity (jet), 1=RGB by image, 2=camera id, 3=in ROI/mask, 4=local depth (jet)
    float depthColorMax = 50.f; //!< m: local depth mode maps 0..this onto the jet colormap
    int coloredPts = 0; //!< points that received RGB from an image
    int uncoloredPts = 0; //!< points left as intensity-gray (no image / out of frustum / outside ROI)
    int lazColoredPts = 0; //!< points no image colored that took their RGB from the LAZ

    char sessionBuf[512] = {};
    char calibBuf[512] = {};
    char cameraBuf[512] = {};
    char exportBuf[512] = "colored.laz";
    bool exportOnlyValidColor = false; //!< LAS/LAZ export skips points without image RGB
    std::vector<ColorPt> exportCloud;

    //! One entry per loaded LIO chunk ("scan_lio_N"), naming a contiguous
    //! [begin, begin+count) slice of exportCloud. Lets the E57 session export
    //! keep the chunks as separate Data3D blocks instead of one collapsed cloud.
    struct ExportSegment
    {
        std::string name;
        Eigen::Affine3f pose = Eigen::Affine3f::Identity();
        size_t begin = 0;
        size_t count = 0;
    };
    std::vector<ExportSegment> exportSegments;

    std::string status;

    // ── ROS 2 export ──────────────────────────────────────────────────────────
    char rosOutBuf[512] = "ros2_export";
    int rosStorageIdx = 0; //!< 0 = mcap, 1 = sqlite3
    RosExportOptions ros;
    std::thread rosThread;
    std::atomic<bool> rosBusy{ false };
    std::mutex rosMtx;
    std::string rosResult;
    bool rosResultReady = false;

    // ── COLMAP export ─────────────────────────────────────────────────────────
    char colmapBuf[512] = "colmap_out";
    bool colmapCopyImages = false;
    int colmapPtDecim = 50; //!< splat-friendly default (~500k from a 25M cloud)

    // ── image viewer ────────────────────────────────────────────────────────
    int imgViewIdx = 0;
    Texture2D imgViewTex = {};
    bool imgViewTexValid = false;
    std::atomic<int> imgViewRequest{ -1 };
    //! Bumped when the image set itself is replaced (a camera directory dropped). The loader
    //! thread skips a request whose index it already served, so without this a swap that keeps
    //! the same index would leave the previous frame on screen.
    std::atomic<int> imgViewEpoch{ 0 };
    std::atomic<bool> imgViewStop{ false };
    std::atomic<bool> imgViewLoading{ false };
    std::mutex imgViewMtx;
    cv::Mat imgViewPending;
    bool imgViewHasNew = false;
    std::thread imgViewThread;

    // ── synthetic intensity-projection image (drawn next to the photo) ─────
    //! Reprojects exportCloud through the same calibration as the colorize
    //! pass, jet-colormapped over intensity -- a reference image to check the
    //! calibration against the photo by eye.
    bool showIntensityProjection = false;
    bool intensityProjNeedsUpdate = false; //!< set on toggle/refresh/image change
    Texture2D intensityProjTex = {};
    bool intensityProjTexValid = false;
    int intensityProjDecim = 1; //!< use every Nth point of exportCloud (perf)
    float intensityProjPointRadius = 1.5f; //!< splat radius, in output-image pixels
    bool intensityProjOverlay = false; //!< true: alpha-blend on top of the photo instead of side-by-side
    float intensityProjAlpha = 0.6f; //!< blend strength when intensityProjOverlay is on
};

// ── helpers ───────────────────────────────────────────────────────────────────
//! Eigen::Vector3f -> raylib Vector3. A plain component copy: the camera is
//! Z-up, so geometry renders in its native coordinates with no axis remap.
static Vector3 toVec3(const Eigen::Vector3f& v)
{
    return { v.x(), v.y(), v.z() };
}

//! Trajectory pose closest to `ray` -- unconditional nearest, no distance
//! cutoff. Backed by the same picker step2's getClosestTrajectoryPoint() uses.
//! @param outPoint receives the world-space position
//! @return false, outPoint untouched, when the trajectory is empty
static bool nearestTrajectoryPoint(const Trajectory& traj, const Ray& ray, Vector3& outPoint)
{
    if (traj.poses.empty())
        return false;

    std::vector<Vector3> pts;
    pts.reserve(traj.poses.size());
    for (const auto& pose : traj.poses)
        pts.push_back(toVec3(pose.T.translation()));

    size_t idx;
    if (!raylib_widgets::pickNearestPointOnLine(pts.data(), pts.size(), ray, idx))
        return false;

    outPoint = pts[idx];
    return true;
}

//! Intersects `ray` with the Z=0 ground plane, as step2's
//! setNewRotationCenter() does -- in raylib/raymath terms, since step2's types
//! live in `core`, which this app deliberately doesn't link.
//! @param outPoint receives the intersection
//! @return false, outPoint untouched, when the ray is ~parallel to the plane
static bool intersectGroundPlaneZ0(const Ray& ray, Vector3& outPoint)
{
    const float kTolerance = 0.0001f;
    if (ray.direction.z > -kTolerance && ray.direction.z < kTolerance)
        return false;

    float t = -ray.position.z / ray.direction.z;
    outPoint = Vector3Add(ray.position, Vector3Scale(ray.direction, t));
    return true;
}

//! Timestamp for a camera frame, or -1 when the file isn't one. Prefers the
//! `.meta.json` sidecar's FRAME_WALL_CLOCK (@ref calib::LoadTimestampFromSideCar)
//! -- the camera's own capture wall clock -- falling back to the timestamp
//! encoded in the filename when no sidecar is found. Layout is "<any
//! prefix>_<timestamp_ns>.jpg" or a bare "<timestamp_ns>.jpg" -- everything up
//! to the last '_' is ignored, so Mandeye's "cam0_<ts>" parses without a list
//! of rigs here.
//! @param p file to parse
//! @return the timestamp, or -1 when the name doesn't match. The all-digits
//!         check rejects unrelated .jpgs, which would reach std::stoll.
//! @note The filename timestamp is when the frame was saved to disk; the
//!       sidecar's FRAME_WALL_CLOCK is a few ms earlier and more accurate, so
//!       it wins whenever present rather than merely filling a gap.
static int64_t parseImageTsNs(const fs::path& p)
{
    if (p.extension() != ".jpg")
        return -1;
    std::string stem = p.stem().string();
    if (auto us = stem.rfind('_'); us != std::string::npos)
        stem = stem.substr(us + 1);
    if (stem.empty() || stem.find_first_not_of("0123456789") != std::string::npos)
        return -1;
    int64_t ts;
    try
    {
        ts = std::stoll(stem);
    } catch (...)
    {
        return -1;
    }

    if (const auto sidecarTs = calib::LoadTimestampFromSideCar(p.string()))
        return static_cast<int64_t>(std::llround(*sidecarTs));
    return ts;
}

//! Directory holding the camera frames: whatever the user picked, else the
//! CAMERA_0 sibling of the session dir (the .mjs manifest's directory, or the
//! directory itself when one is entered instead of a manifest).
static fs::path cameraDir(const AppState& s)
{
    if (s.cameraBuf[0])
        return fs::path(s.cameraBuf);
    fs::path sess(s.sessionBuf);
    fs::path sessDir = fs::is_directory(sess) ? sess : sess.parent_path();
    return sessDir.parent_path() / "CAMERA_0";
}

//! AppState::timeOffsetSec in nanoseconds, to match the timestamps.
static int64_t imageTimeOffsetNs(const AppState& s)
{
    return (int64_t)std::llround(s.timeOffsetSec * 1e9);
}

//! Selects the camera image nearest `imageTs` (image clock) for Image Preview and
//! the frustum highlight. No-op without images, or when it is already selected.
static void selectImageNearest(AppState& s, int64_t imageTs)
{
    if (s.imageTsNs.empty())
        return;
    auto it = std::lower_bound(s.imageTsNs.begin(), s.imageTsNs.end(), imageTs);
    if (it == s.imageTsNs.end() || (it != s.imageTsNs.begin() && imageTs - *std::prev(it) < *it - imageTs))
        --it;
    const int idx = int(it - s.imageTsNs.begin());
    if (idx == s.imgViewIdx)
        return;
    s.imgViewIdx = idx;
    s.imgViewRequest.store(idx);
    s.intensityProjNeedsUpdate = true;
}

/**
 * @brief Rescales the calibration to the size of the images on disk when it was made at another resolution (e.g. a
 * calibration of the full-size frames used with a downscaled export). Until both sizes are known nothing changes; a
 * calibration without a size is taken to match the images.
 * @param s Viewer state; K, roi and status are updated.
 * @param roiInCalibPixels True scales the ROI along: it is in the calibration's pixels (read from the calibration
 * file, or set while the images had that size). False leaves it: it is already in the pixels of the images.
 */
static void fitCalibrationToImages(AppState& s, bool roiInCalibPixels)
{
    if (s.calibSizeKnown && !s.imgSizeKnown)
        return;
    if (s.calibSizeKnown && (s.K.width != s.imgW || s.K.height != s.imgH))
    {
        // scaleIntrinsics takes one factor, so the width ratio is it; the height ratio only detects a changed aspect.
        const float sx = static_cast<float>(s.imgW) / static_cast<float>(s.K.width);
        const float sy = static_cast<float>(s.imgH) / static_cast<float>(s.K.height);
        char note[192];
        std::snprintf(
            note, sizeof(note), "; calibration %dx%d scaled %.4fx to the %dx%d images", s.K.width, s.K.height, sx, s.imgW, s.imgH);
        s.K = scaleIntrinsics(s.K, sx);
        if (roiInCalibPixels)
            s.roi = scaleRoi(s.roi, sx);
        s.status += note;
        if (std::abs(sx - sy) > 0.01f * sx)
            s.status += " (WARNING: aspect ratio differs, the calibration does not fit these images)";
    }
    s.K.width = s.imgW;
    s.K.height = s.imgH;
}

//! Index every camera frame in the camera directory by timestamp. Also picks up
//! the image dimensions -- read by the ROI default, the frustums and COLMAP's
//! cameras.txt.
static void loadImages(AppState& s)
{
    s.imagesFilenamesInTime.clear();
    fs::path camDir = cameraDir(s);
    if (!fs::is_directory(camDir))
    {
        s.status = "No camera image dir found: " + camDir.string();
        return;
    }

    int loaded = 0;
    for (auto& e : fs::directory_iterator(camDir))
    {
        int64_t ts = parseImageTsNs(e.path());
        if (ts < 0)
            continue;
        s.imagesFilenamesInTime[ts] = e.path().string();
        ++loaded;
    }
    if (!s.imagesFilenamesInTime.empty())
    {
        cv::Mat probe = cv::imread(s.imagesFilenamesInTime.begin()->second, cv::IMREAD_COLOR);
        if (!probe.empty())
        {
            s.imgW = probe.cols;
            s.imgH = probe.rows;
            s.imgSizeKnown = true;
        }
    }

    s.status = "Images loaded: " + std::to_string(loaded) + " from " + camDir.string();
    fitCalibrationToImages(s, true);
}

//! Parse session_poses.mrp → map from chunk stem (e.g. "scan_lio_0") to Affine3f.
static std::map<std::string, Eigen::Affine3f> parseMRP(const fs::path& mrpPath)
{
    std::map<std::string, Eigen::Affine3f> result;
    std::ifstream f(mrpPath);
    if (!f)
        return result;
    int n;
    f >> n;
    for (int i = 0; i < n; i++)
    {
        std::string name;
        f >> name;
        auto dot = name.rfind('.');
        std::string key = (dot != std::string::npos) ? name.substr(0, dot) : name;
        float raw[16];
        for (int r = 0; r < 16; r++)
            f >> raw[r];
        if (!f)
            continue;
        Eigen::Matrix4f M4;
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
                M4(r, c) = raw[r * 4 + c];
        result[key] = Eigen::Affine3f(M4);
    }
    return result;
}

//! One session's files, read from its *.mjs manifest rather than by scanning
//! the directory -- a directory can hold more than one session, each with its
//! own poses file and chunk list.
struct SessionFiles
{
    fs::path mjs;
    std::map<std::string, Eigen::Affine3f> poses; //!< chunk stem -> pose; poses_file_name, else initial_poses_file_name
    bool hasPoses = false;
    std::vector<fs::path> lazPaths; //!< laz_file_names, in manifest order
};

//! The manifest s.sessionBuf names: a *.mjs file as is; a directory resolves to
//! its session.mjs (what lidar_odometry_step_1 writes), else its only *.mjs.
//! Empty path + err set when there is no single answer.
static fs::path resolveMjs(const fs::path& p, std::string& err)
{
    if (!fs::is_directory(p))
    {
        if (fs::is_regular_file(p))
            return p;
        err = "Session file not found: " + p.string();
        return {};
    }
    if (fs::is_regular_file(p / "session.mjs"))
        return p / "session.mjs";
    std::vector<fs::path> found;
    for (const auto& e : fs::directory_iterator(p))
        if (e.path().extension() == ".mjs")
            found.push_back(e.path());
    if (found.size() == 1)
        return found.front();
    err = found.empty() ? "No .mjs session file in " + p.string()
                        : std::to_string(found.size()) + " .mjs files in " + p.string() + " -- pick one";
    return {};
}

//! Read the manifest's poses and chunk list. Stored paths resolve as in
//! Session::load (see HDMapping/SessionPaths.h).
static bool readSessionFiles(const fs::path& mjs, SessionFiles& out, std::string& err)
{
    out = SessionFiles{};
    out.mjs = mjs;
    auto relocate = [&](const std::string& path) -> fs::path
    {
        return path.empty() ? fs::path() : fs::path(resolveSessionPath(path, mjs.string()));
    };
    try
    {
        std::ifstream f(mjs);
        if (!f)
        {
            err = "Cannot open " + mjs.string();
            return false;
        }
        nlohmann::json data = nlohmann::json::parse(f);
        const auto& settings = data["Session Settings"];
        out.poses = parseMRP(relocate(settings.value("poses_file_name", "")));
        if (out.poses.empty())
            out.poses = parseMRP(relocate(settings.value("initial_poses_file_name", "")));
        out.hasPoses = !out.poses.empty();
        for (const auto& fn : data["laz_file_names"])
            out.lazPaths.push_back(relocate(fn.value("file_name", "")));
    } catch (const std::exception& e)
    {
        err = "Bad session file " + mjs.string() + ": " + e.what();
        return false;
    }
    return true;
}

//! Resolve s.sessionBuf and read it; on success the buffer is set to the manifest
//! actually used, so a directory entry shows which session it picked.
static bool openSessionFiles(AppState& s, SessionFiles& out)
{
    std::string err;
    fs::path mjs = resolveMjs(fs::path(s.sessionBuf), err);
    if (mjs.empty() || !readSessionFiles(mjs, out, err))
    {
        s.status = err;
        return false;
    }
    setBuf(s.sessionBuf, sizeof(s.sessionBuf), mjs.string());
    return true;
}

//! "scan_lio_N" chunk's trajectory: trajectory_lio_N.csv next to its laz.
static fs::path chunkTrajectoryCsv(const fs::path& lazPath)
{
    std::string stem = lazPath.stem().string();
    return lazPath.parent_path() / ("trajectory_lio_" + stem.substr(stem.rfind('_') + 1) + ".csv");
}

static void loadSession(AppState& s)
{
    s.traj.poses.clear();
    s.imageTsNs.clear();
    s.exportCloud.clear();
    s.exportSegments.clear();
    s.poseAngSpeedDeg.clear();
    s.poseAngSpeedMax = 0.f;
    s.angFilteredImgs = 0;
    s.cloud.unload();
    loadImages(s);

    SessionFiles sf;
    if (!openSessionFiles(s, sf))
        return;
    const auto& mrp = sf.poses;

    // trajectory CSVs of the manifest's chunks — apply the chunk's pose to each
    for (const auto& lp : sf.lazPaths)
    {
        fs::path cp = chunkTrajectoryCsv(lp);
        if (!fs::exists(cp))
            continue;
        std::string key = lp.stem().string();
        const Eigen::Affine3f* M = mrp.count(key) ? &mrp.at(key) : nullptr;
        s.traj.loadCSV(cp.string(), M);
    }
    s.traj.sort();

    // angular speed per pose — feeds the "drop fast-rotating images" colorize filter
    s.poseAngSpeedDeg = computePoseAngularSpeedDeg(s.traj);
    s.poseAngSpeedMax = s.poseAngSpeedDeg.empty() ? 0.f : *std::max_element(s.poseAngSpeedDeg.begin(), s.poseAngSpeedDeg.end());

    // camera image timestamps
    fs::path camDir = cameraDir(s);
    if (fs::is_directory(camDir))
    {
        for (auto& e : fs::directory_iterator(camDir))
        {
            int64_t ts = parseImageTsNs(e.path());
            if (ts >= 0)
                s.imageTsNs.push_back(ts);
        }
        std::sort(s.imageTsNs.begin(), s.imageTsNs.end());
    }

    s.status = "Poses: " + std::to_string(s.traj.poses.size()) + "  Img: " + std::to_string(s.imageTsNs.size()) +
        (mrp.empty() ? "  (no MRP)" : "  +MRP") + "  — press Load cloud";
}

// The off-axis fold-back cutoff that used to live here now lives in
// calib_core (Camera.cpp's maxValidRadiusSq), applied inside
// calib::projectPoint so every caller gets it -- not just this one.

static void loadCloud(AppState& s)
{
    s.lazHasRgb = false;
    s.exportCloud.clear();
    s.exportSegments.clear();
    s.cloud.unload();
    s.cloud.timeOriginNs = s.traj.poses.empty() ? 0 : s.traj.poses.front().ts_ns;

    SessionFiles sf;
    if (!openSessionFiles(s, sf))
        return;
    const auto& mrp = sf.poses;
    const auto& lazPaths = sf.lazPaths;

    bool canColor = s.calibLoaded && !s.imagesFilenamesInTime.empty();
    Eigen::Matrix3f R_wc = canColor ? s.R_wc : Eigen::Matrix3f::Identity();
    Eigen::Vector3f C(s.E.tx, s.E.ty, s.E.tz);
    // Images are read at s.imgScale, so the intrinsics must match. For pinhole
    // calib::projectPoint applies the rational + tangential distortion, so
    // colours are sampled from the raw (distorted) images at the right pixel.
    const Intrinsics Ks = scaleIntrinsics(s.K, s.imgScale);
    // The ROI is in full-resolution pixels (see calib::Roi) but probe() tests
    // it against pixels read at s.imgScale, so it scales like the intrinsics.
    const Roi roiS = scaleRoi(s.roi, s.imgScale);
    const int64_t offNs = imageTimeOffsetNs(s);
    // The mask is at its file's resolution while images are read at s.imgScale,
    // so it is resampled -- lazily, on the first image probed, since the frame
    // size isn't known until one has been read.
    const bool haveMask = !s.mask.empty();
    cv::Mat maskFit;
    // Every image of a chunk is held in memory at once (multiImgColoring), so
    // for large frames the scale is what keeps that bounded.
    auto readImage = [&](const std::string& path)
    {
        cv::Mat img = cv::imread(path);
        if (!img.empty() && s.imgScale != 1.0f)
        {
            cv::Mat small;
            cv::resize(img, small, cv::Size(), s.imgScale, s.imgScale, cv::INTER_AREA);
            img = std::move(small);
        }
        return img;
    };
    auto packGray = [](float intensity) -> float
    {
        uint8_t g = (uint8_t)(std::min(1.f, std::max(0.f, intensity)) * 255.f);
        uint32_t p = (uint32_t(g) << 16) | (uint32_t(g) << 8) | uint32_t(g);
        float f;
        std::memcpy(&f, &p, 4);
        return f;
    };

    struct ImgEntry
    {
        int64_t ts;
        Eigen::Affine3f pose; // T_world_lidar at the image time (interpolated)
        cv::Mat img;
        int globalIdx; // index into s.imageTsNs (== imgViewIdx / selectedCamera)
    };

    // time(s) -> T_world_lidar, for interpolating the pose at each image time.
    std::map<double, Eigen::Matrix4d> trajMap = buildTrajMap(s.traj);

    float mx = 0.f;
    float sumX = 0, sumY = 0, sumZ = 0;
    int cnt = 0;
    int step = std::max(1, s.cloudDecim);
    int coloredChunks = 0;
    int coloredPts = 0, uncoloredPts = 0, lazColoredPts = 0;
    bool lazHasRgb = false;
    int angFilteredImgs = 0; // camera frames dropped for excessive pose angular speed
    const bool dropFastImgs = s.filterFastImages && s.maxImageAngSpeedDeg > 0.f;

    for (auto& lp : lazPaths)
    {
        std::string key = lp.stem().string(); // "scan_lio_N"
        const Eigen::Affine3f* M = mrp.count(key) ? &mrp.at(key) : nullptr;

        // ── step 1: read chunk time range from the matching trajectory CSV ──
        int64_t chunkFirst = 0, chunkLast = 0;
        {
            fs::path csvPath = chunkTrajectoryCsv(lp);
            std::ifstream cf(csvPath);
            if (cf)
            {
                std::string line;
                std::getline(cf, line);
                while (std::getline(cf, line))
                {
                    if (line.empty())
                        continue;
                    std::istringstream ss(line);
                    double tsD; // may carry a fraction, see Trajectory::loadCSV
                    ss >> tsD;
                    if (!ss)
                        continue;
                    const int64_t ts = std::llround(tsD);
                    if (!chunkFirst)
                        chunkFirst = ts;
                    chunkLast = ts;
                }
            }
        }

        // ── step 2: collect images for this chunk ───────────────────────────
        std::vector<ImgEntry> chunkImgs;
        if (canColor && chunkFirst && chunkLast)
        {
            if (s.multiImgColoring)
            {
                // new: every image whose timestamp falls inside the chunk range.
                // Search bounds are shifted by -offNs since s.imageTsNs holds raw
                // (unshifted) camera timestamps: imgTs+offNs in [chunkFirst,
                // chunkLast]  <=>  imgTs in [chunkFirst-offNs, chunkLast-offNs].
                auto it0 = std::lower_bound(s.imageTsNs.begin(), s.imageTsNs.end(), chunkFirst - offNs);
                auto it1 = std::upper_bound(s.imageTsNs.begin(), s.imageTsNs.end(), chunkLast - offNs);
                for (auto it = it0; it != it1; ++it)
                {
                    int64_t imgTs = *it; // raw camera-clock timestamp; keyed as-is into imagesFilenamesInTime
                    auto fnIt = s.imagesFilenamesInTime.find(imgTs);
                    if (fnIt == s.imagesFilenamesInTime.end())
                        continue;
                    if (dropFastImgs && angularSpeedDegAt(s.traj, s.poseAngSpeedDeg, imgTs) > s.maxImageAngSpeedDeg)
                    {
                        ++angFilteredImgs;
                        continue;
                    }
                    Eigen::Affine3f pose;
                    if (!interpPose(trajMap, imgTs + offNs, pose))
                        continue;
                    cv::Mat img = readImage(fnIt->second);
                    if (img.empty())
                        continue;
                    int gidx = (int)(it - s.imageTsNs.begin());
                    // ImgEntry.ts is stored already shifted into the LiDAR clock,
                    // since it's compared against pt.ts_ns further below.
                    chunkImgs.push_back({ imgTs + offNs, pose, std::move(img), gidx });
                }
            }
            else
            {
                // legacy: single image nearest to chunk midpoint (see note above
                // on why the search target is shifted by -offNs)
                int64_t mid = chunkFirst - offNs;
                auto it = std::lower_bound(s.imageTsNs.begin(), s.imageTsNs.end(), mid);
                if (it == s.imageTsNs.end())
                    --it;
                else if (it != s.imageTsNs.begin())
                {
                    auto prev = std::prev(it);
                    if (std::abs(*prev - mid) < std::abs(*it - mid))
                        it = prev;
                }
                int64_t imgTs = *it;
                auto fnIt = s.imagesFilenamesInTime.find(imgTs);
                Eigen::Affine3f pose;
                const bool tooFast = dropFastImgs && angularSpeedDegAt(s.traj, s.poseAngSpeedDeg, imgTs) > s.maxImageAngSpeedDeg;
                if (tooFast)
                    ++angFilteredImgs;
                if (!tooFast && fnIt != s.imagesFilenamesInTime.end() && interpPose(trajMap, imgTs + offNs, pose))
                {
                    cv::Mat img = readImage(fnIt->second);
                    int gidx = (int)(it - s.imageTsNs.begin());
                    if (!img.empty())
                        chunkImgs.push_back({ imgTs + offNs, pose, std::move(img), gidx });
                }
            }
        }
        if (!chunkImgs.empty())
            ++coloredChunks;

        // ── step 3: load point cloud ────────────────────────────────────────
        PointCloud pc;
        if (!pc.load(lp.string()))
            continue;

        int nImgs = (int)chunkImgs.size();
        lazHasRgb |= pc.hasRgb;

        const size_t segBegin = s.exportCloud.size();
        std::vector<GpuPoint> gpuPoints; // this chunk's points, uploaded as its own part below
        gpuPoints.reserve((pc.points.size() + step - 1) / step);

        // ── step 4: colorize each point ─────────────────────────────────────
        // chunkImgs is sorted by ts (imageTsNs was sorted)
        // For each point: find nearest image by pt.ts_ns, expand outward until
        // the point lands inside a frustum.
        for (int i = 0; i < (int)pc.points.size(); i += step)
        {
            auto& pt = pc.points[i];
            Eigen::Vector3f pw(pt.x, pt.y, pt.z);
            if (M)
                pw = *M * pw;

            const float rawIntensity = pt.intensity;
            float colorF = packGray(rawIntensity);
            float camIdF = -1.f; // which image colored this point (global index), -1 = none
            float inRoiF = -1.f; // 1=inside ROI, 0=outside ROI, -1=projects into no image

            if (nImgs > 0)
            {
                // nearest image by point timestamp
                int startIdx = 0;
                if (pt.ts_ns != 0)
                {
                    auto it = std::lower_bound(
                        chunkImgs.begin(),
                        chunkImgs.end(),
                        pt.ts_ns,
                        [](const ImgEntry& e, int64_t t)
                        {
                            return e.ts < t;
                        });
                    if (it == chunkImgs.end())
                        --it;
                    else if (it != chunkImgs.begin())
                    {
                        auto prev = std::prev(it);
                        if (std::abs(prev->ts - pt.ts_ns) < std::abs(it->ts - pt.ts_ns))
                            it = prev;
                    }
                    startIdx = (int)(it - chunkImgs.begin());
                }
                // Result of projecting the point into one image.
                struct Hit
                {
                    bool ok = false; // projects into frustum AND passes ROI filter
                    float depth = 0.f; // z in camera frame (only when ok)
                    float colorF = 0.f; // packed RGB (only when ok)
                    float inRoiF = -1.f; // 1 inside ROI, 0 outside, -1 not in frustum
                    int globalIdx = -1;
                };
                auto probe = [&](int idx) -> Hit
                {
                    Hit h;
                    if (idx < 0 || idx >= nImgs)
                        return h;
                    auto& e = chunkImgs[idx];
                    Eigen::Vector3f pl = e.pose.inverse() * pw;
                    float u, v, depth;
                    if (!projectPoint(pl.x(), pl.y(), pl.z(), Ks, R_wc, C, u, v, depth))
                        return h;
                    // Too close to the lens to be a real observation. Mei and
                    // Fisheye too: their depth is a range rather than a z, but
                    // 5 cm means the same thing physically, and projectPoint's
                    // guards only reject a point essentially AT the camera.
                    if (depth <= 0.05f)
                        return h;
                    int iu = (int)std::round(u);
                    int iv = (int)std::round(v);
                    if (iu < 0 || iu >= e.img.cols || iv < 0 || iv >= e.img.rows)
                        return h;
                    // point projects into this image — record ROI/mask membership
                    // so the "In ROI / mask" render mode can show it, independent
                    // of whether either filter is currently enabled.
                    bool haveRoi = roiS.w > 0 && roiS.h > 0;
                    bool insideRoi = !haveRoi || (iu >= roiS.x && iu < roiS.x + roiS.w && iv >= roiS.y && iv < roiS.y + roiS.h);
                    bool insideMask = true;
                    if (haveMask)
                    {
                        // INTER_NEAREST, so the mask stays strictly 0/255: a
                        // bilinear resize would invent half-masked pixels along
                        // every edge, which the test below would then silently
                        // round one way. Every frame of a session is the same
                        // size, so this resizes once.
                        if (maskFit.cols != e.img.cols || maskFit.rows != e.img.rows)
                            cv::resize(s.mask, maskFit, e.img.size(), 0, 0, cv::INTER_NEAREST);
                        insideMask = maskFit.at<uint8_t>(iv, iu) != 0;
                    }
                    h.inRoiF = (insideRoi && insideMask) ? 1.f : 0.f;
                    // outside the region of interest, or masked out? leave the
                    // point uncolored
                    if ((s.roi.enabled && !insideRoi) || (s.maskEnabled && !insideMask))
                        return h;
                    cv::Vec3b bgr = e.img.at<cv::Vec3b>(iv, iu);
                    uint32_t p = (uint32_t(bgr[2]) << 16) | (uint32_t(bgr[1]) << 8) | uint32_t(bgr[0]);
                    std::memcpy(&h.colorF, &p, 4);
                    h.globalIdx = e.globalIdx;
                    h.depth = depth;
                    h.ok = true;
                    return h;
                };
                // Record frustum/ROI membership even for images that don't win, so
                // the "In ROI" render mode stays meaningful. Latest wins.
                auto note = [&](const Hit& h)
                {
                    if (h.inRoiF >= 0.f)
                        inRoiF = h.inRoiF;
                };
                auto commit = [&](const Hit& h)
                {
                    colorF = h.colorF;
                    camIdF = (float)h.globalIdx;
                    inRoiF = h.inRoiF;
                };

                if (s.colorStrategy == 1)
                {
                    // Geometry: among every image the point projects into, keep the
                    // one with the smallest depth (closest camera → best resolution).
                    Hit best;
                    for (int idx = 0; idx < nImgs; ++idx)
                    {
                        Hit h = probe(idx);
                        note(h);
                        if (h.ok && (!best.ok || h.depth < best.depth))
                            best = h;
                    }
                    if (best.ok)
                        commit(best);
                }
                else
                {
                    // Temporal: search the temporally-nearest image, then its
                    // neighbours outward (±1, ±2, … ±maxWiggle), taking the first
                    // frustum hit. Only if the nearest image is within
                    // maxTemporalDist of the point.
                    const int64_t maxDtNs = (int64_t)(s.maxTemporalDist * 1e9);
                    if (std::abs(pt.ts_ns - chunkImgs[startIdx].ts) <= maxDtNs)
                    {
                        for (int w = 0; w <= s.maxWiggle && camIdF < 0.f; ++w)
                        {
                            Hit h = probe(startIdx - w);
                            note(h);
                            if (h.ok)
                            {
                                commit(h);
                                break;
                            }
                            if (w == 0)
                                continue;
                            h = probe(startIdx + w);
                            note(h);
                            if (h.ok)
                            {
                                commit(h);
                                break;
                            }
                        }
                    }
                }
            }
            // No image colored it: fall back to the LAZ's own RGB, if any
            bool lazColored = false;
            if (camIdF < 0.f && pc.hasRgb)
            {
                // top byte flags it for kFS, which otherwise drops points no image colored
                const uint32_t p = (1u << 24) | (uint32_t(pt.r) << 16) | (uint32_t(pt.g) << 8) | uint32_t(pt.b);
                std::memcpy(&colorF, &p, 4);
                lazColored = true;
            }
            if (camIdF >= 0.f)
                ++coloredPts;
            else if (lazColored)
                ++lazColoredPts;
            else
                ++uncoloredPts;

            float rangeM = -1.f; // distance from the LiDAR when the point was captured; -1 = unknown
            if (pt.ts_ns != 0)
            {
                if (const auto pose = s.traj.nearest(pt.ts_ns))
                    rangeM = (pw - pose->get().T.translation()).norm();
            }
            const uint16_t intensityU16 = (uint16_t)std::lround(std::clamp(rawIntensity, 0.f, 1.f) * 65535.f);
            // int16 cm tops out at 327.67 m
            const int16_t depthCm = rangeM < 0.f ? int16_t(-1) : (int16_t)std::min(32767L, std::lround(rangeM * 100.f));
            // -2 keeps kVS's "rejected by ROI/mask" state, which camIdF alone can't tell from "no image"
            const int32_t cameraId = camIdF >= 0.f ? (int32_t)camIdF : (inRoiF == 0.f ? -2 : -1);
            // chunk-local position: the GPU applies M per chunk (GpuCloud::draw)
            const float captureTimeSec = pt.ts_ns != 0 ? std::max(0.f, float(double(pt.ts_ns - s.cloud.timeOriginNs) * 1e-9)) : -1.f;
            gpuPoints.push_back({ pt.x, pt.y, pt.z, colorF, intensityU16, depthCm, cameraId, captureTimeSec });

            uint32_t packed;
            std::memcpy(&packed, &colorF, 4);
            s.exportCloud.push_back(
                { pw.x(),
                  pw.y(),
                  pw.z(),
                  (uint8_t)((packed >> 16) & 0xFF),
                  (uint8_t)((packed >> 8) & 0xFF),
                  (uint8_t)(packed & 0xFF),
                  rawIntensity,
                  pt.ts_ns,
                  camIdF >= 0.f || lazColored,
                  depthCm });

            float d2 = pw.squaredNorm();
            if (d2 > mx * mx)
                mx = std::sqrt(d2);
            sumX += pw.x();
            sumY += pw.y();
            sumZ += pw.z();
            cnt++;
        }

        // Record this chunk as an export segment (world-frame slice of
        // exportCloud + its MRP correction pose).
        if (s.exportCloud.size() > segBegin)
            s.exportSegments.push_back({ key, M ? *M : Eigen::Affine3f::Identity(), segBegin, s.exportCloud.size() - segBegin });
        s.cloud.addChunk(gpuPoints, M ? *M : Eigen::Affine3f::Identity(), key);

        // chunkImgs and their cv::Mat memory are released here
    }
    s.lazHasRgb = lazHasRgb;
    s.useImageColor = (canColor && coloredChunks > 0) || lazHasRgb;
    if (s.useImageColor)
        s.colorMode = 1; // default to RGB display once RGB data is available
    s.coloredPts = coloredPts;
    s.uncoloredPts = uncoloredPts;
    s.lazColoredPts = lazColoredPts;
    s.angFilteredImgs = angFilteredImgs;

    if (cnt > 0)
    {
        // Frame the loaded cloud, instant rather than eased -- this runs once on
        // load, with nothing to transition from. Set on both euler and eulerGoal
        // so no stale transition target survives from a previous session.
        Vector3 center = { sumX / cnt, sumY / cnt, sumZ / cnt };
        float dist = std::max(5.f, mx * 0.3f);
        s.orbit.euler.rotationCenter = center;
        s.orbit.euler.translate = { -center.x, -center.y, -dist };
        s.orbit.eulerGoal = s.orbit.euler;
        s.orbit.eulerTransitionActive = false;
    }

    s.status = "Pts: " + std::to_string(s.cloud.count) + "  Poses: " + std::to_string(s.traj.poses.size()) +
        "  Imgs/chunk: " + std::to_string(coloredChunks > 0 ? coloredChunks : 0) + (s.useImageColor ? "  +RGB" : "");
    if (s.useImageColor && cnt > 0)
    {
        double pct = 100.0 * coloredPts / cnt;
        s.status += "  | Colored: " + std::to_string(coloredPts) + "  Uncolored: " + std::to_string(uncoloredPts) + "  (" +
            std::to_string((int)std::lround(pct)) + "%)";
        if (lazHasRgb)
            s.status += "  LAZ RGB: " + std::to_string(lazColoredPts);
    }
    if (angFilteredImgs > 0)
        s.status += "  | Fast-img filtered: " + std::to_string(angFilteredImgs);
}

//! Small CPU jet colormap approximation, matching the GLSL one used by the
//! GPU point renderer's Intensity color mode (raylib_widgets::kColormapsGLSL)
//! closely enough for a visual reference image. Returns BGR (OpenCV order).
static cv::Vec3b jetColorBGR(float t)
{
    t = std::clamp(t, 0.f, 1.f);
    float r = std::clamp(1.5f - std::fabs(4.f * t - 3.f), 0.f, 1.f);
    float g = std::clamp(1.5f - std::fabs(4.f * t - 2.f), 0.f, 1.f);
    float b = std::clamp(1.5f - std::fabs(4.f * t - 1.f), 0.f, 1.f);
    return cv::Vec3b((uchar)(b * 255.f), (uchar)(g * 255.f), (uchar)(r * 255.f));
}

//! Vertical color scale for the Local depth mode, in the 3D view's top-right
//! corner: 0 m at the bottom, `maxM` at the top, as kFS maps jet(depth / depthColorMax).
//! @param rightX right edge of the 3D view, screen px
//! @param topY top edge of the 3D view, screen px
//! @param maxM depth at the top of the scale; farther points are clamped to its color
static void drawDepthColorScale(float rightX, float topY, float maxM)
{
    constexpr float kMargin = 12.f, kPad = 6.f, kBarW = 14.f, kBarH = 200.f, kTickW = 4.f;
    constexpr int kLabels = 5; // 0, 1/4, 1/2, 3/4, 1 of maxM
    auto label = [maxM](int i)
    {
        char buf[16];
        std::snprintf(buf, sizeof(buf), maxM < 10.f ? "%.1f m" : "%.0f m", maxM * float(i) / float(kLabels - 1));
        return std::string(buf);
    };
    float labelW = 0.f;
    for (int i = 0; i < kLabels; ++i)
        labelW = std::max(labelW, ImGui::CalcTextSize(label(i).c_str()).x);
    const float textH = ImGui::GetTextLineHeight();
    const char* title = "Local depth";
    const float titleW = ImGui::CalcTextSize(title).x;

    const float boxW = std::max(titleW, labelW + kTickW + kPad + kBarW) + 2.f * kPad;
    const float boxH = kPad + textH + kPad + kBarH + textH * 0.5f + kPad;
    const ImVec2 box0(rightX - kMargin - boxW, topY + kMargin);
    const ImVec2 box1(box0.x + boxW, box0.y + boxH);
    const float barX0 = box1.x - kPad - kBarW;
    const float barY0 = box0.y + kPad + textH + kPad; // top of the bar = maxM
    const float barY1 = barY0 + kBarH; // bottom = 0 m

    // Background draw list: over the 3D scene, under menus and popups.
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    dl->AddRectFilled(box0, box1, IM_COL32(20, 20, 20, 190), 4.f);
    dl->AddText(ImVec2(box1.x - kPad - titleW, box0.y + kPad), IM_COL32(220, 220, 220, 255), title);

    // jet() is piecewise linear with knots at these t, so one vertical gradient
    // per segment reproduces it exactly.
    static const float kKnots[] = { 0.f, 0.125f, 0.375f, 0.625f, 0.875f, 1.f };
    auto jetU32 = [](float t)
    {
        const cv::Vec3b c = jetColorBGR(t);
        return IM_COL32(c[2], c[1], c[0], 255);
    };
    for (size_t k = 0; k + 1 < std::size(kKnots); ++k)
    {
        const float yTop = barY1 - kKnots[k + 1] * kBarH;
        const float yBot = barY1 - kKnots[k] * kBarH;
        const ImU32 cTop = jetU32(kKnots[k + 1]);
        const ImU32 cBot = jetU32(kKnots[k]);
        dl->AddRectFilledMultiColor(ImVec2(barX0, yTop), ImVec2(barX0 + kBarW, yBot), cTop, cTop, cBot, cBot);
    }
    dl->AddRect(ImVec2(barX0, barY0), ImVec2(barX0 + kBarW, barY1), IM_COL32(200, 200, 200, 255));

    for (int i = 0; i < kLabels; ++i)
    {
        const float y = barY1 - kBarH * float(i) / float(kLabels - 1);
        dl->AddLine(ImVec2(barX0 - kTickW, y), ImVec2(barX0, y), IM_COL32(200, 200, 200, 255));
        const std::string text = label(i);
        const float w = ImGui::CalcTextSize(text.c_str()).x;
        dl->AddText(ImVec2(barX0 - kTickW - 2.f - w, y - textH * 0.5f), IM_COL32(220, 220, 220, 255), text.c_str());
    }
}

//! Rasterizes a synthetic "intensity image" for the camera pose at imgTsAdj,
//! reprojecting s.exportCloud through the same extrinsics and projectPoint() as
//! the colorize pass, jet-colormapped over intensity with a per-pixel depth test
//! so occluded points don't bleed through. Points more than s.maxTemporalDist
//! (1s fallback) from imgTsAdj are skipped, the same temporal gate the
//! "Temporal" coloring strategy applies -- otherwise every preview would test
//! the whole session's cloud.
static cv::Mat renderIntensityProjection(const AppState& s, int64_t imgTsAdj)
{
    const Intrinsics Ks = scaleIntrinsics(s.K, s.imgScale);
    cv::Mat out(std::max(1, Ks.height), std::max(1, Ks.width), CV_8UC3, cv::Scalar(25, 25, 25));
    if (s.exportCloud.empty() || Ks.width <= 0 || Ks.height <= 0)
        return out;

    auto trajMap = buildTrajMap(s.traj);
    Eigen::Affine3f pose;
    if (!interpPose(trajMap, imgTsAdj, pose))
        return out;
    const Eigen::Affine3f poseInv = pose.inverse();
    const Eigen::Matrix3f& R_wc = s.R_wc;
    const Eigen::Vector3f C(s.E.tx, s.E.ty, s.E.tz);

    const int64_t windowNs = (int64_t)((s.maxTemporalDist > 0.f ? s.maxTemporalDist : 1.0f) * 1e9);
    const int step = std::max(1, s.intensityProjDecim);
    const int radius = std::max(1, (int)std::lround(s.intensityProjPointRadius));

    cv::Mat depthBuf(out.rows, out.cols, CV_32F, cv::Scalar(std::numeric_limits<float>::max()));
    for (size_t i = 0; i < s.exportCloud.size(); i += step)
    {
        const auto& p = s.exportCloud[i];
        if (std::abs(p.ts_ns - imgTsAdj) > windowNs)
            continue;
        Eigen::Vector3f pl = poseInv * Eigen::Vector3f(p.x, p.y, p.z);
        float u, v, depth;
        if (!projectPoint(pl.x(), pl.y(), pl.z(), Ks, R_wc, C, u, v, depth))
            continue;
        if (Ks.model == CameraModel::Pinhole && depth <= 0.05f)
            continue;
        // Points near-grazing the camera plane get blown up to huge u/v by the
        // perspective divide, and this function pulls in a whole time window's
        // worth, so it hits that far more often than colorize() does. Casting
        // such a value with (int)std::round() is UB -- the "bowtie" artifact --
        // so reject before the cast.
        if (!std::isfinite(u) || !std::isfinite(v) || std::fabs(u) > 1e6f || std::fabs(v) > 1e6f)
            continue;
        int iu = (int)std::round(u);
        int iv = (int)std::round(v);
        const cv::Vec3b col = jetColorBGR(p.intensity);

        for (int dy = -radius; dy <= radius; ++dy)
        {
            int yy = iv + dy;
            if (yy < 0 || yy >= out.rows)
                continue;
            for (int dx = -radius; dx <= radius; ++dx)
            {
                if (dx * dx + dy * dy > radius * radius)
                    continue;
                int xx = iu + dx;
                if (xx < 0 || xx >= out.cols)
                    continue;
                float& zb = depthBuf.at<float>(yy, xx);
                if (depth < zb)
                {
                    zb = depth;
                    out.at<cv::Vec3b>(yy, xx) = col;
                }
            }
        }
    }
    return out;
}

static void loadCalib(AppState& s)
{
    std::ifstream f(s.calibBuf);
    if (!f)
    {
        s.status = std::string("Cannot open: ") + s.calibBuf;
        return;
    }
    nlohmann::json j;
    f >> j;
    // Any name calib::modelFromString knows ("mei", "fisheye"/"equidistant"),
    // plus the rig's "insta360_mei_v2"; anything else pinhole. Accepted at the
    // top level or inside "intrinsics". Assigned unconditionally, so loading
    // a pinhole calibration after another model does not inherit it.
    {
        const bool topLevel = j.contains("model");
        const bool nested = j.contains("intrinsics") && j["intrinsics"].contains("model");
        std::string model;
        if (topLevel)
            model = j.value("model", std::string{});
        else if (nested)
            model = j["intrinsics"].value("model", std::string{});
        std::transform(
            model.begin(),
            model.end(),
            model.begin(),
            [](unsigned char c)
            {
                return (char)std::tolower(c);
            });
        s.K.model = model == "insta360_mei_v2" ? CameraModel::Mei : modelFromString(model);
    }
    if (j.contains("intrinsics"))
    {
        auto& ji = j["intrinsics"];
        s.K.fx = ji.value("fx", s.K.fx);
        s.K.fy = ji.value("fy", s.K.fy);
        s.K.cx = ji.value("cx", s.K.cx);
        s.K.cy = ji.value("cy", s.K.cy);
        // The resolution the calibration was made at; 0 (not in the file) means "that of the images".
        s.K.width = ji.value("width", 0);
        s.K.height = ji.value("height", 0);
        s.calibSizeKnown = s.K.width > 0 && s.K.height > 0;
        // Pinhole: the rational distortion model (also what the ROS export
        // rectifies with). Mei reuses k1/k2/k3 and p1/p2 as its own plain
        // polynomial and adds xi, leaving k4/k5/k6 unused; Fisheye reads
        // k1..k4 as its theta polynomial -- see CalibCore/Camera.h.
        s.K.k1 = ji.value("k1", s.K.k1);
        s.K.k2 = ji.value("k2", s.K.k2);
        s.K.k3 = ji.value("k3", s.K.k3);
        s.K.k4 = ji.value("k4", s.K.k4);
        s.K.k5 = ji.value("k5", s.K.k5);
        s.K.k6 = ji.value("k6", s.K.k6);
        s.K.p1 = ji.value("p1", s.K.p1);
        s.K.p2 = ji.value("p2", s.K.p2);
        s.K.xi = ji.value("xi", s.K.xi);
    }
    if (j.contains("extrinsics"))
    {
        auto& je = j["extrinsics"];
        if (je.contains("camera_position_in_world_xyz") && je["camera_position_in_world_xyz"].size() >= 3)
        {
            s.E.tx = je["camera_position_in_world_xyz"][0];
            s.E.ty = je["camera_position_in_world_xyz"][1];
            s.E.tz = je["camera_position_in_world_xyz"][2];
        }
        // camera_rotation_matrix_in_world: 3x3 rows of R_wc, read straight into
        // s.R_wc -- the viewer only ever consumes this calibration, so there's
        // no need to round-trip it through Tait-Bryan angles.
        if (je.contains("camera_rotation_matrix_in_world") && je["camera_rotation_matrix_in_world"].size() >= 3)
        {
            auto& m = je["camera_rotation_matrix_in_world"];
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    s.R_wc(r, c) = m[r][c].get<float>();
        }
    }
    // Optional region of interest, in full-resolution image pixels:
    //   "roi": { "x": 0, "y": 0, "w": 4656, "h": 3496, "enabled": true }
    // "enabled" defaults to true when the object is present; it only takes
    // effect once w and h are positive.
    if (j.contains("roi"))
    {
        auto& jr = j["roi"];
        s.roi.x = jr.value("x", 0);
        s.roi.y = jr.value("y", 0);
        s.roi.w = jr.value("w", 0);
        s.roi.h = jr.value("h", 0);
        s.roi.enabled = jr.value("enabled", true) && s.roi.w > 0 && s.roi.h > 0;
    }
    s.calibLoaded = true;
    s.status = "Calibration loaded";
    fitCalibrationToImages(s, j.contains("roi"));
}

//! Rebuilds what is derived from s.mask: the rejected-pixel share the UI
//! reports, and the translucent red overlay drawn over the image preview. Call
//! after anything that changes the mask. Main thread only -- it creates a GL
//! texture.
static void refreshMaskDerived(AppState& s)
{
    if (s.maskTexValid)
    {
        UnloadTexture(s.maskTex);
        s.maskTexValid = false;
    }
    if (s.mask.empty())
    {
        s.maskRejectFrac = 0.f;
        return;
    }
    const int total = s.mask.rows * s.mask.cols;
    const int kept = cv::countNonZero(s.mask);
    s.maskRejectFrac = total ? (float)(total - kept) / (float)total : 0.f;

    // The overlay only has to read correctly in a preview pane, so it is capped
    // well below the camera's frame size rather than uploading a full-resolution
    // texture to show a hand-painted blob.
    cv::Mat m = s.mask;
    const int kMaxSide = 1024;
    const int longSide = std::max(m.cols, m.rows);
    if (longSide > kMaxSide)
        cv::resize(s.mask, m, cv::Size(), (double)kMaxSide / longSide, (double)kMaxSide / longSide, cv::INTER_NEAREST);
    cv::Mat rgba(m.rows, m.cols, CV_8UC4);
    for (int y = 0; y < m.rows; ++y)
    {
        const uint8_t* srcRow = m.ptr<uint8_t>(y);
        cv::Vec4b* dstRow = rgba.ptr<cv::Vec4b>(y);
        for (int x = 0; x < m.cols; ++x)
            dstRow[x] = srcRow[x] ? cv::Vec4b(0, 0, 0, 0) : cv::Vec4b(255, 40, 40, 110);
    }
    Image ri = { rgba.data, rgba.cols, rgba.rows, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
    s.maskTex = LoadTextureFromImage(ri);
    s.maskTexValid = s.maskTex.id > 0;
}

//! Loads the mask named by s.maskBuf. Any format OpenCV reads is reduced to one
//! 8-bit channel thresholded at 128, so a pixel is either kept or dropped, never
//! partly, and a jpeg mask's compression noise can't leak in as almost-black.
//! White keeps, black drops, unless "Invert mask" is on. Any resolution works --
//! the mask is resampled to the frame size in loadCloud.
static void loadMask(AppState& s)
{
    if (!s.maskBuf[0])
    {
        s.status = "No mask file selected";
        return;
    }
    cv::Mat img = cv::imread(s.maskBuf, cv::IMREAD_GRAYSCALE);
    if (img.empty())
    {
        s.status = std::string("Failed to read mask: ") + s.maskBuf;
        return;
    }
    cv::threshold(img, s.mask, 128, 255, s.maskInvert ? cv::THRESH_BINARY_INV : cv::THRESH_BINARY);
    s.maskEnabled = true;
    refreshMaskDerived(s);
    char msg[160];
    std::snprintf(msg, sizeof(msg), "Mask loaded: %dx%d, %.1f%% masked out", s.mask.cols, s.mask.rows, s.maskRejectFrac * 100.f);
    s.status = msg;
}

//! Drops the mask entirely, as opposed to unticking "Image mask", which keeps
//! it loaded and ready to re-enable.
static void clearMask(AppState& s)
{
    s.mask.release();
    s.maskEnabled = false;
    s.maskBuf[0] = '\0';
    refreshMaskDerived(s);
    s.status = "Mask cleared";
}

static void exportLAZ(AppState& s)
{
    // Same Min/Max range as the view, so the file holds what is on screen.
    auto keep = [&](const ColorPt& p)
    {
        return (!s.exportOnlyValidColor || p.validColor) && passesRangeFilter(p.depthCm, s.minRange, s.maxRange);
    };
    const size_t nOut = std::count_if(s.exportCloud.begin(), s.exportCloud.end(), keep);
    if (nOut == 0)
    {
        s.status = s.exportCloud.empty() ? "No cloud to export" : "No points left after the color and range filters";
        return;
    }

    double xmin = std::numeric_limits<double>::max(), xmax = std::numeric_limits<double>::lowest();
    double ymin = xmin, ymax = xmax;
    double zmin = xmin, zmax = xmax;
    for (auto& p : s.exportCloud)
    {
        if (!keep(p))
            continue;
        xmin = std::min(xmin, (double)p.x);
        xmax = std::max(xmax, (double)p.x);
        ymin = std::min(ymin, (double)p.y);
        ymax = std::max(ymax, (double)p.y);
        zmin = std::min(zmin, (double)p.z);
        zmax = std::max(zmax, (double)p.z);
    }

    laszip_POINTER writer = nullptr;
    if (laszip_create(&writer))
    {
        s.status = "laszip_create failed";
        return;
    }

    laszip_header* header = nullptr;
    laszip_get_header_pointer(writer, &header);

    header->version_major = 1;
    header->version_minor = 2;
    header->header_size = 227;
    header->offset_to_point_data = 227;
    header->point_data_format = 3; // XYZ + RGB + GPS time
    header->point_data_record_length = 34;
    header->number_of_point_records = (uint32_t)nOut;
    header->x_scale_factor = 0.001;
    header->y_scale_factor = 0.001;
    header->z_scale_factor = 0.001;
    header->x_offset = xmin;
    header->y_offset = ymin;
    header->z_offset = zmin;
    header->min_x = xmin;
    header->max_x = xmax;
    header->min_y = ymin;
    header->max_y = ymax;
    header->min_z = zmin;
    header->max_z = zmax;

    laszip_BOOL compress = (std::strstr(s.exportBuf, ".laz") != nullptr) ? 1 : 0;
    if (laszip_open_writer(writer, s.exportBuf, compress))
    {
        laszip_CHAR* err = nullptr;
        laszip_get_error(writer, &err);
        s.status = std::string("Export failed: ") + (err ? err : "?");
        laszip_destroy(writer);
        return;
    }

    laszip_point* point = nullptr;
    laszip_get_point_pointer(writer, &point);

    laszip_F64 coords[3];
    for (auto& p : s.exportCloud)
    {
        if (!keep(p))
            continue;
        coords[0] = p.x;
        coords[1] = p.y;
        coords[2] = p.z;
        laszip_set_coordinates(writer, coords);
        point->rgb[0] = (laszip_U16)p.r << 8;
        point->rgb[1] = (laszip_U16)p.g << 8;
        point->rgb[2] = (laszip_U16)p.b << 8;
        // intensity normalized [0,1] → LAS 16-bit field
        point->intensity = (laszip_U16)(std::min(1.f, std::max(0.f, p.intensity)) * 65535.f);
        // GPS time: ns since epoch → seconds (double)
        point->gps_time = (laszip_F64)p.ts_ns * 1e-9;
        laszip_write_point(writer);
    }

    laszip_close_writer(writer);
    laszip_destroy(writer);
    s.status = "Exported " + std::to_string(nOut) + " pts → " + s.exportBuf;
    if (nOut < s.exportCloud.size())
        s.status += "  (" + std::to_string(s.exportCloud.size() - nOut) + " filtered out)";
}

//! E57 counterpart of exportLAZ(): one Data3D block, points already in world
//! coordinates (identity pose), RGB + intensity + per-point timestamp.
static void exportE57(AppState& s)
{
    if (s.exportCloud.empty())
    {
        s.status = "No cloud to export";
        return;
    }

    std::vector<Eigen::Vector3d> pts;
    std::vector<std::array<uint8_t, 3>> cols;
    std::vector<unsigned short> inten;
    std::vector<double> ts;
    pts.reserve(s.exportCloud.size());
    cols.reserve(s.exportCloud.size());
    inten.reserve(s.exportCloud.size());
    ts.reserve(s.exportCloud.size());
    for (const auto& p : s.exportCloud)
    {
        pts.emplace_back(p.x, p.y, p.z);
        cols.push_back({ p.r, p.g, p.b });
        inten.push_back(static_cast<unsigned short>(std::min(1.f, std::max(0.f, p.intensity)) * 65535.f));
        ts.push_back(static_cast<double>(p.ts_ns) * 1e-9);
    }

    mandeye::e57io::E57WriteScan scan;
    scan.name = "colored_cloud";
    scan.description = std::string("HDMapping ") + HDMAPPING_CONFIGURE_PROJECT_VERSION + " camera_lidar_trajectory_viewer";
    scan.points = &pts;
    scan.colors = &cols;
    scan.intensities = &inten;
    scan.timestamps = &ts;

    std::string err;
    if (mandeye::e57io::save_e57(s.exportBuf, { scan }, err))
        s.status = "Exported " + std::to_string(s.exportCloud.size()) + " pts → " + s.exportBuf;
    else
        s.status = std::string("Export failed: ") + err;
}

//! Save the colored cloud as a session: one E57 Data3D block per LIO chunk
//! rather than one collapsed cloud, each in its own frame with the chunk's MRP
//! correction as the block pose, so it re-opens as a multi-scan session.
static void exportE57Session(AppState& s)
{
    if (s.exportSegments.empty())
    {
        s.status = "No segments to export (load a session cloud first)";
        return;
    }

    const std::string description =
        std::string("HDMapping ") + HDMAPPING_CONFIGURE_PROJECT_VERSION + " camera_lidar_trajectory_viewer segment";

    const size_t nSeg = s.exportSegments.size();
    std::vector<std::vector<Eigen::Vector3d>> segPts(nSeg);
    std::vector<std::vector<std::array<uint8_t, 3>>> segCols(nSeg);
    std::vector<std::vector<unsigned short>> segInten(nSeg);
    std::vector<std::vector<double>> segTs(nSeg);
    std::vector<mandeye::e57io::E57WriteScan> scans;
    scans.reserve(nSeg);

    for (size_t si = 0; si < nSeg; si++)
    {
        const auto& seg = s.exportSegments[si];
        const bool identityPose = seg.pose.isApprox(Eigen::Affine3f::Identity());
        const Eigen::Affine3d inv = seg.pose.inverse().cast<double>();

        segPts[si].reserve(seg.count);
        segCols[si].reserve(seg.count);
        segInten[si].reserve(seg.count);
        segTs[si].reserve(seg.count);

        const size_t end = std::min(seg.begin + seg.count, s.exportCloud.size());
        for (size_t k = seg.begin; k < end; k++)
        {
            const ColorPt& p = s.exportCloud[k];
            const Eigen::Vector3d world(p.x, p.y, p.z);
            segPts[si].push_back(identityPose ? world : (inv * world));
            segCols[si].push_back({ p.r, p.g, p.b });
            segInten[si].push_back(static_cast<unsigned short>(std::min(1.f, std::max(0.f, p.intensity)) * 65535.f));
            segTs[si].push_back(static_cast<double>(p.ts_ns) * 1e-9);
        }

        mandeye::e57io::E57WriteScan sc;
        sc.name = seg.name;
        sc.description = description;
        sc.points = &segPts[si];
        sc.colors = &segCols[si];
        sc.intensities = &segInten[si];
        sc.timestamps = &segTs[si];
        sc.pose = seg.pose.cast<double>();
        scans.push_back(sc);
    }

    std::string err;
    if (mandeye::e57io::save_e57(s.exportBuf, scans, err))
        s.status =
            "Exported session: " + std::to_string(nSeg) + " segment(s), " + std::to_string(s.exportCloud.size()) + " pts → " + s.exportBuf;
    else
        s.status = std::string("Export failed: ") + err;
}

//! Flyover video frame rate. Recording advances the playhead by exactly one frame
//! of this per rendered frame, so the video plays smoothly however slowly the
//! viewer renders while encoding.
static constexpr double kFlyoverVideoFps = 30.0;

//! Records the flyover from the start into flyover_<local time>.mp4 next to the
//! executable, at the window's render resolution.
static void startFlyoverRecording(AppState& s)
{
    const std::time_t now = std::time(nullptr);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
    const std::string base = (fs::path(GetApplicationDirectory()) / (std::string("flyover_") + stamp)).string();

    // Even dimensions: H.264's 4:2:0 chroma subsampling rejects odd ones.
    s.flyoverVideoSize = cv::Size(GetRenderWidth() & ~1, GetRenderHeight() & ~1);
    // H.264, else MPEG-4 Part 2 where no H.264 encoder is available, else
    // OpenCV's built-in Motion JPEG writer, which needs no FFmpeg at all.
    const std::pair<const char*, const char*> formats[] = { { ".mp4", "avc1" }, { ".mp4", "mp4v" }, { ".avi", "MJPG" } };
    std::string path;
    const char* codec = nullptr;
    for (const auto& [ext, fourcc] : formats)
    {
        path = base + ext;
        if (s.flyoverVideo.open(
                path, cv::VideoWriter::fourcc(fourcc[0], fourcc[1], fourcc[2], fourcc[3]), kFlyoverVideoFps, s.flyoverVideoSize))
        {
            codec = fourcc;
            break;
        }
    }
    if (!s.flyoverVideo.isOpened())
    {
        s.status = "Cannot open a video writer in " + fs::path(base).parent_path().string();
        std::fprintf(stderr, "Flyover video: %s (tried avc1, mp4v, MJPG)\n", s.status.c_str());
        return;
    }
    std::printf(
        "Flyover video: recording %s (%s, %dx%d @ %.0f fps)\n",
        path.c_str(),
        codec,
        s.flyoverVideoSize.width,
        s.flyoverVideoSize.height,
        kFlyoverVideoFps);

    s.flyoverVideoPath = path;
    s.flyoverVideoFrames = 0;
    s.flyoverProgress = 0.f;
    s.flyoverPlaying = true;
    s.status = "Recording flyover to " + path;
}

//! Finishes the flyover video; a no-op when not recording.
static void stopFlyoverRecording(AppState& s)
{
    if (!s.flyoverVideo.isOpened())
        return;
    s.flyoverVideo.release();
    s.status = "Saved flyover video (" + std::to_string(s.flyoverVideoFrames) + " frames): " + s.flyoverVideoPath;
    std::printf(
        "Flyover video: saved %s (%d frames, %.1f s)\n",
        s.flyoverVideoPath.c_str(),
        s.flyoverVideoFrames,
        s.flyoverVideoFrames / kFlyoverVideoFps);
}

//! Appends the 3D view drawn so far this frame to the flyover video. Called
//! before the compass and ImGui are drawn, so neither ends up in the video.
static void writeFlyoverVideoFrame(AppState& s)
{
    const int w = GetRenderWidth();
    const int h = GetRenderHeight();
    if (w < 2 || h < 2)
        return; // minimized
    cv::Mat frame(h, w, CV_8UC3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_BGR, GL_UNSIGNED_BYTE, frame.data);
    cv::flip(frame, frame, 0); // GL rows run bottom-up

    // A window resized since recording started is scaled to the writer's size.
    cv::Mat even = frame(cv::Rect(0, 0, w & ~1, h & ~1));
    cv::Mat out;
    if (even.size() == s.flyoverVideoSize)
        out = even;
    else
        cv::resize(even, out, s.flyoverVideoSize, 0, 0, cv::INTER_AREA);
    s.flyoverVideo.write(out);
    ++s.flyoverVideoFrames;
}

//! Opens the flyover bar and plays from the start, or closes it -- shared by the
//! View menu item, Shift+F and the bar's Close button. Opening is a no-op
//! without a trajectory; closing finishes any recording.
static void toggleFlyover(AppState& s)
{
    if (!s.flyover && s.traj.empty())
        return;
    if (s.flyover)
        stopFlyoverRecording(s);
    s.flyover = !s.flyover;
    s.flyoverProgress = 0.f;
    s.flyoverPlaying = s.flyover;
    s.flyoverYawDeg = 0.f;
    s.flyoverPitchDeg = 0.f;
}

//! Turns the flyover view by a mouse drag, grab-the-scene style like the orbit
//! drag (drag right turns left, drag down looks up), at the same 0.2 deg/px.
static void dragFlyoverLook(AppState& s, float dx, float dy)
{
    s.flyoverYawDeg = std::remainder(s.flyoverYawDeg + dx * 0.2f, 360.f);
    s.flyoverPitchDeg = std::clamp(s.flyoverPitchDeg + dy * 0.2f, -89.f, 89.f);
}

//! Plays or pauses the flyover, replaying from the start once it has reached the
//! end -- shared by the bar's Play/Pause button and Space.
static void toggleFlyoverPlaying(AppState& s)
{
    if (!s.flyoverPlaying && s.flyoverProgress >= 1.f)
        s.flyoverProgress = 0.f;
    s.flyoverPlaying = !s.flyoverPlaying;
}

// ── File actions ─────────────────────────────────────────────────────────────
//! Factored out so the File menu items and their keyboard shortcuts (in the
//! main loop below) call the exact same code, matching the openSession()-style
//! convention used by mandeye_single_session_viewer/multi_view_tls_registration.
static void actionSelectSession(AppState& s)
{
    std::string path = mandeye::fd::OpenFileDialogOneFile("Select session (*.mjs)", mandeye::fd::Session_filter);
    if (!path.empty())
        setBuf(s.sessionBuf, sizeof(s.sessionBuf), path);
}

static void actionSelectCamera0Dir(AppState& s)
{
    setBuf(s.cameraBuf, sizeof(s.cameraBuf), mandeye::fd::SelectFolder("Select CAMERA_0 directory"));
}

static void actionOpenCalibration(AppState& s)
{
    std::string path = mandeye::fd::OpenFileDialogOneFile("Select calibration file", mandeye::fd::json_filter);
    if (!path.empty())
    {
        setBuf(s.calibBuf, sizeof(s.calibBuf), path);
        loadCalib(s);
    }
}

//! Whether a directory holds a *.mjs session manifest directly -- lidar_odometry_step_1
//! writes session.mjs alongside session_poses.mrp/session_ini_poses.mri, so this is a
//! reliable positive marker for "this is a LIO result (session) directory".
static bool hasMjsFile(const fs::path& dir)
{
    for (const auto& e : fs::directory_iterator(dir))
        if (e.path().extension() == ".mjs")
            return true;
    return false;
}

//! Menu action: pick a mask image and load it into s.mask.
static void actionOpenMask(AppState& s)
{
    std::string path = mandeye::fd::OpenFileDialogOneFile("Select image mask", mandeye::fd::ImageFilter);
    if (!path.empty())
    {
        setBuf(s.maskBuf, sizeof(s.maskBuf), path);
        loadMask(s);
    }
}

//! Drag & drop equivalent of the menu load actions, applied immediately rather
//! than waiting for "Load session" -- a drop is already an explicit "load this".
//! A dropped directory containing a *.mjs manifest is a session (LIO result
//! dir); any other dropped directory is the camera directory (only the images
//! are swapped, so the trajectory and cloud survive); a *.mjs file is that
//! exact session, as with --mjs; a
//! *.json is a calibration file.
static void handleDroppedPath(AppState& s, const std::string& path)
{
    if (fs::is_directory(path))
    {
        // Checked before the session branch: only a *.mjs manifest marks a LIO
        // result dir, so dropping a plain image folder onto a loaded session
        // must not wipe the trajectory.
        if (!hasMjsFile(path))
        {
            setBuf(s.cameraBuf, sizeof(s.cameraBuf), path);
            loadImages(s);
            // imageTsNs is the sorted key set of imagesFilenamesInTime -- indices into it are
            // the "global image index" behind the preview slider, the per-point camera id and
            // the frustum highlight, so it has to follow the new image set. Normally built by
            // loadSession(), which we deliberately do not re-run here.
            s.imageTsNs.clear();
            s.imageTsNs.reserve(s.imagesFilenamesInTime.size());
            for (const auto& kv : s.imagesFilenamesInTime)
                s.imageTsNs.push_back(kv.first); // std::map iterates in key order
            s.imgViewIdx = std::clamp(s.imgViewIdx, 0, std::max(0, (int)s.imageTsNs.size() - 1));
            s.imgViewEpoch.fetch_add(1);
            s.imgViewRequest.store(s.imageTsNs.empty() ? -1 : s.imgViewIdx);
            return;
        }
        setBuf(s.sessionBuf, sizeof(s.sessionBuf), path);
        loadSession(s);
        return;
    }

    std::string ext = fs::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (ext == ".json")
    {
        setBuf(s.calibBuf, sizeof(s.calibBuf), path);
        loadCalib(s);
    }
    else if (ext == ".mjs")
    {
        // Session manifest, used as is -- its directory may hold other sessions too.
        setBuf(s.sessionBuf, sizeof(s.sessionBuf), path);
        loadSession(s);
    }
    else if (ext == ".png" || ext == ".bmp" || ext == ".jpg" || ext == ".jpeg")
    {
        // The only single image this app takes as input is a mask -- camera
        // frames arrive as the session's whole CAMERA_0 directory, never one
        // file at a time.
        setBuf(s.maskBuf, sizeof(s.maskBuf), path);
        loadMask(s);
    }
    else
    {
        s.status = "Unsupported dropped file: " + path;
    }
}

static void actionExportColoredLAZ(AppState& s)
{
    std::string defaultName = fs::path(s.exportBuf).replace_extension(".laz").filename().string();
    std::string path = mandeye::fd::SaveFileDialog("Export colored point cloud (LAS/LAZ)", mandeye::fd::LazFilter, ".laz", defaultName);
    if (!path.empty())
    {
        setBuf(s.exportBuf, sizeof(s.exportBuf), path);
        exportLAZ(s);
    }
}

static void actionExportColoredE57(AppState& s)
{
    std::string defaultName = fs::path(s.exportBuf).replace_extension(".e57").filename().string();
    std::string path = mandeye::fd::SaveFileDialog("Export colored point cloud (E57)", mandeye::fd::E57_filter, ".e57", defaultName);
    if (!path.empty())
    {
        setBuf(s.exportBuf, sizeof(s.exportBuf), path);
        exportE57(s);
    }
}

static void actionExportSessionE57(AppState& s)
{
    std::string defaultName = fs::path(s.exportBuf).replace_extension(".e57").filename().string();
    std::string path = mandeye::fd::SaveFileDialog("Save session as E57 (segments)", mandeye::fd::E57_filter, ".e57", defaultName);
    if (!path.empty())
    {
        setBuf(s.exportBuf, sizeof(s.exportBuf), path);
        exportE57Session(s);
    }
}

static void actionSelectRosOutputDir(AppState& s)
{
    setBuf(s.rosOutBuf, sizeof(s.rosOutBuf), mandeye::fd::SelectFolder("Select ROS 2 bag output directory"));
}

static void actionSelectColmapOutputDir(AppState& s)
{
    setBuf(s.colmapBuf, sizeof(s.colmapBuf), mandeye::fd::SelectFolder("Select COLMAP output directory"));
}

//! Export a COLMAP sparse text model (cameras/images/points3D) from the current
//! state. Poses are world->camera; the colored cloud becomes points3D.
static void exportColmap(AppState& s)
{
    if (!s.calibLoaded)
    {
        s.status = "COLMAP: load calibration first";
        return;
    }
    if (s.imagesFilenamesInTime.empty())
    {
        s.status = "COLMAP: no images";
        return;
    }
    if (s.K.model == CameraModel::Mei)
    {
        // None of COLMAP's fisheye types is the unified-sphere (Mei) model --
        // none carries an xi -- so the cameras.txt line below would
        // misdescribe the images.
        s.status = "COLMAP: Mei camera model is not supported by COLMAP";
        return;
    }

    fs::path out(s.colmapBuf);
    fs::path sparse = out / "sparse";
    std::error_code ec;
    fs::create_directories(sparse, ec);
    if (ec)
    {
        s.status = "COLMAP: cannot create " + sparse.string();
        return;
    }

    // T_lidar_camera (camera pose in the LiDAR frame, from the extrinsics)
    Eigen::Affine3f T_lc = Eigen::Affine3f::Identity();
    T_lc.linear() = s.R_wc;
    T_lc.translation() = Eigen::Vector3f(s.E.tx, s.E.ty, s.E.tz);

    // cameras.txt — rational OpenCV model == COLMAP FULL_OPENCV (12 params),
    // OpenCV fisheye == COLMAP OPENCV_FISHEYE (8 params)
    {
        std::ofstream f(sparse / "cameras.txt");
        f << std::setprecision(12);
        f << "# Camera list with one line of data per camera:\n"
             "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
        if (s.K.model == CameraModel::Fisheye)
            f << "1 OPENCV_FISHEYE " << s.imgW << ' ' << s.imgH << ' ' << s.K.fx << ' ' << s.K.fy << ' ' << s.K.cx << ' ' << s.K.cy << ' '
              << s.K.k1 << ' ' << s.K.k2 << ' ' << s.K.k3 << ' ' << s.K.k4 << '\n';
        else
            f << "1 FULL_OPENCV " << s.imgW << ' ' << s.imgH << ' ' << s.K.fx << ' ' << s.K.fy << ' ' << s.K.cx << ' ' << s.K.cy << ' '
              << s.K.k1 << ' ' << s.K.k2 << ' ' << s.K.p1 << ' ' << s.K.p2 << ' ' << s.K.k3 << ' ' << s.K.k4 << ' ' << s.K.k5 << ' '
              << s.K.k6 << '\n';
    }

    // images.txt — one image per camera frame, pose = world->camera
    int nImg = 0;
    {
        std::ofstream f(sparse / "images.txt");
        f << std::setprecision(12);
        f << "# Image list with two lines of data per image:\n"
             "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n"
             "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
        auto trajMap = buildTrajMap(s.traj);
        const int64_t offNs = imageTimeOffsetNs(s);
        int id = 1;
        for (auto& [ts, path] : s.imagesFilenamesInTime)
        {
            Eigen::Affine3f pose;
            if (!interpPose(trajMap, ts + offNs, pose))
                continue;
            Eigen::Affine3f T_wc = pose * T_lc; // camera in world
            Eigen::Affine3f T_cw = T_wc.inverse(); // world -> camera
            Eigen::Quaternionf q(T_cw.linear());
            q.normalize();
            Eigen::Vector3f t = T_cw.translation();
            std::string name = fs::path(path).filename().string();
            f << id << ' ' << q.w() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << " 1 "
              << name << '\n';
            f << '\n'; // empty POINTS2D line (no 2D-3D correspondences)
            ++id;
            ++nImg;
        }
    }

    // points3D.txt — the colored cloud (no tracks)
    size_t nPts = 0;
    {
        std::ofstream f(sparse / "points3D.txt");
        f << "# 3D point list with one line of data per point:\n"
             "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)\n";
        f << std::setprecision(9);
        int step = std::max(1, s.colmapPtDecim);
        size_t id = 1;
        for (size_t i = 0; i < s.exportCloud.size(); i += step)
        {
            const auto& p = s.exportCloud[i];
            f << id << ' ' << p.x << ' ' << p.y << ' ' << p.z << ' ' << (int)p.r << ' ' << (int)p.g << ' ' << (int)p.b << " 0\n";
            ++id;
            ++nPts;
        }
    }

    // points3D.ply — binary PLY (xyz + uchar rgb), same decimation. Convenient
    // init cloud for 3DGS trainers and opens directly in CloudCompare.
    {
        int step = std::max(1, s.colmapPtDecim);
        size_t n = (s.exportCloud.size() + step - 1) / step;
        std::ofstream f(sparse / "points3D.ply", std::ios::binary);
        f << "ply\nformat binary_little_endian 1.0\n"
          << "element vertex " << n << "\n"
          << "property float x\nproperty float y\nproperty float z\n"
          << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
          << "end_header\n";
        for (size_t i = 0; i < s.exportCloud.size(); i += step)
        {
            const auto& p = s.exportCloud[i];
            f.write(reinterpret_cast<const char*>(&p.x), sizeof(float) * 3);
            f.write(reinterpret_cast<const char*>(&p.r), 3); // r,g,b contiguous
        }
    }

    if (s.colmapCopyImages)
    {
        fs::path imgd = out / "images";
        fs::create_directories(imgd, ec);
        for (auto& [ts, path] : s.imagesFilenamesInTime)
            fs::copy_file(path, imgd / fs::path(path).filename(), fs::copy_options::overwrite_existing, ec);
    }

    s.status = "COLMAP: " + std::to_string(nImg) + " images, " + std::to_string(nPts) + " points (+ply) -> " + sparse.string();
}

#ifdef CALIB_ENABLE_ROS_EXPORT
//! Gather everything the ROS exporter needs from current viewer state.
static void buildRosInput(AppState& s, RosExportInput& in)
{
    in.traj = s.traj;
    // Stamps go into the bag on the trajectory clock, like every other topic.
    in.imageFiles.clear();
    for (const auto& [ts, path] : s.imagesFilenamesInTime)
        in.imageFiles[ts + imageTimeOffsetNs(s)] = path;
    in.calibLoaded = s.calibLoaded;
    in.K = s.K;
    in.E = s.E;
    in.R_wc = s.R_wc;

    SessionFiles sf;
    if (!openSessionFiles(s, sf))
        return;
    const auto& mrp = sf.poses;
    for (const auto& lp : sf.lazPaths)
    {
        RosExportInput::Chunk ch;
        ch.lazPath = lp.string();
        std::string key = lp.stem().string(); // "scan_lio_N"
        if (mrp.count(key))
        {
            ch.M = mrp.at(key);
            ch.hasM = true;
        }
        in.lidarChunks.push_back(std::move(ch));
    }
}

static void exportRos(AppState& s)
{
    if (s.rosBusy.load())
        return;

    // Gather the (owning) input on the UI thread, then run the heavy export on a
    // worker so the window keeps rendering. `in` and `opt` are owned by the thread.
    RosExportInput in;
    buildRosInput(s, in);
    RosExportOptions opt = s.ros;
    opt.outUri = s.rosOutBuf;
    opt.storageId = (s.rosStorageIdx == 1) ? "sqlite3" : "mcap";

    if (s.rosThread.joinable())
        s.rosThread.join();
    s.rosBusy = true;
    s.status = "Exporting ROS 2 bag... (see console)";
    s.rosThread = std::thread(
        [&s, in = std::move(in), opt]() mutable
        {
            std::string st;
            exportRos2Bag(in, opt, st);
            {
                std::lock_guard<std::mutex> lk(s.rosMtx);
                s.rosResult = std::move(st);
                s.rosResultReady = true;
            }
            s.rosBusy = false;
        });
}
#endif

static void drawScene(AppState& s)
{
    // ── trajectory path ───────────────────────────────────────────────────────
    if (s.showPath)
    {
        for (size_t i = 1; i < s.traj.poses.size(); i++)
        {
            auto& a = s.traj.poses[i - 1];
            auto& b = s.traj.poses[i];
            DrawLine3D(toVec3(a.T.translation()), toVec3(b.T.translation()), Color{ 100, 200, 255, 220 });
        }
    }

    // ── camera frustums ───────────────────────────────────────────────────────
    if (s.showFrustums && s.calibLoaded)
    {
        Eigen::Matrix3f R_wc = s.R_wc;
        Eigen::Vector3f C(s.E.tx, s.E.ty, s.E.tz);
        float fs = s.frustumScale;
        float ncx[4] = {
            (0.f - s.K.cx) / s.K.fx, (float(s.imgW) - s.K.cx) / s.K.fx, (float(s.imgW) - s.K.cx) / s.K.fx, (0.f - s.K.cx) / s.K.fx
        };
        float ncy[4] = {
            (0.f - s.K.cy) / s.K.fy, (0.f - s.K.cy) / s.K.fy, (float(s.imgH) - s.K.cy) / s.K.fy, (float(s.imgH) - s.K.cy) / s.K.fy
        };

        int64_t hlTs =
            (!s.imageTsNs.empty() && s.imgViewIdx >= 0 && s.imgViewIdx < (int)s.imageTsNs.size()) ? s.imageTsNs[s.imgViewIdx] : -1;

        for (int64_t ts : s.imageTsNs)
        {
            auto pose = s.traj.nearest(ts + imageTimeOffsetNs(s));
            if (!pose)
                continue;

            Vector3 origin = toVec3(pose->get().T * C);

            bool hl = (ts == hlTs);
            Color fc = hl ? Color{ 255, 255, 50, 255 } : ORANGE;
            float sc = hl ? fs * 1.05f : fs;

            if (s.K.model != CameraModel::Pinhole)
            {
                // A fisheye camera has no frustum the fx/fy/cx/cy pyramid
                // describes, so draw position and axes instead -- the usual
                // X=red, Y=green, Z=blue.
                DrawSphere(origin, fs * (hl ? 0.08f : 0.05f), fc);
                const Color axisColors[3] = { RED, GREEN, BLUE };
                for (int k = 0; k < 3; k++)
                {
                    Eigen::Vector3f tip = R_wc.col(k) * (sc * 0.5f) + C;
                    DrawLine3D(origin, toVec3(pose->get().T * tip), hl ? fc : axisColors[k]);
                }
                continue;
            }

            Vector3 w[4];
            for (int k = 0; k < 4; k++)
            {
                Eigen::Vector3f pl = R_wc * Eigen::Vector3f(ncx[k] * fs, ncy[k] * fs, fs) + C;
                w[k] = toVec3(pose->get().T * pl);
            }

            if (hl)
            {
                // filled quad highlight
                Vector3 w2[4];
                for (int k = 0; k < 4; k++)
                {
                    Eigen::Vector3f pl = R_wc * Eigen::Vector3f(ncx[k] * sc, ncy[k] * sc, sc) + C;
                    w2[k] = toVec3(pose->get().T * pl);
                }
                DrawTriangle3D(w2[0], w2[1], w2[2], Color{ 255, 255, 50, 40 });
                DrawTriangle3D(w2[2], w2[3], w2[0], Color{ 255, 255, 50, 40 });
                DrawSphere(origin, fs * 0.04f, fc);
            }

            DrawLine3D(origin, w[0], fc);
            DrawLine3D(origin, w[1], fc);
            DrawLine3D(origin, w[2], fc);
            DrawLine3D(origin, w[3], fc);
            DrawLine3D(w[0], w[1], fc);
            DrawLine3D(w[1], w[2], fc);
            DrawLine3D(w[2], w[3], fc);
            DrawLine3D(w[3], w[0], fc);
        }
    }

    // ── GPU point cloud ───────────────────────────────────────────────────────
    if (s.cloud.count > 0 && s.shaderOk)
    {
        rlDrawRenderBatchActive();
        rlEnableShader(s.shader.id);
        rlSetUniform(s.locPS, &s.pointSize, RL_SHADER_UNIFORM_FLOAT, 1);
        rlSetUniform(s.locCM, &s.colorMode, RL_SHADER_UNIFORM_INT, 1);
        rlSetUniform(s.locDecim, &s.drawDecim, RL_SHADER_UNIFORM_INT, 1);
        rlSetUniform(s.locMinRange, &s.minRange, RL_SHADER_UNIFORM_FLOAT, 1);
        rlSetUniform(s.locMaxRange, &s.maxRange, RL_SHADER_UNIFORM_FLOAT, 1);
        rlSetUniform(s.locDepthMax, &s.depthColorMax, RL_SHADER_UNIFORM_FLOAT, 1);
        int sel = (s.isolateCamera && s.imgViewIdx >= 0 && s.imgViewIdx < (int)s.imageTsNs.size()) ? s.imgViewIdx : -1;
        rlSetUniform(s.locSel, &sel, RL_SHADER_UNIFORM_INT, 1);
        // In flyover the range filter is a sphere around the camera, not the LiDAR's capture range.
        std::optional<Eigen::Vector3f> rangeCenter;
        if (s.flyover && !s.orbit.isOrtho && s.orbit.viewPose)
            rangeCenter = s.orbit.viewPose->translation();
        const int rangeFromCenter = rangeCenter ? 1 : 0;
        rlSetUniform(s.locRangeFromCenter, &rangeFromCenter, RL_SHADER_UNIFORM_INT, 1);
        // ...and the time window keeps only what was captured around the playhead.
        const float timeWindow = s.flyover ? s.flyoverTimeWindowSec : 0.f;
        const float timeCenter = float(double(s.traj.timeAt(s.flyoverProgress) - s.cloud.timeOriginNs) * 1e-9);
        rlSetUniform(s.locTimeWindow, &timeWindow, RL_SHADER_UNIFORM_FLOAT, 1);
        rlSetUniform(s.locTimeCenter, &timeCenter, RL_SHADER_UNIFORM_FLOAT, 1);
        s.cloud.draw(rlGetMatrixModelview(), rlGetMatrixProjection(), s.locMVP, s.locRangeCenter, rangeCenter);
        rlDisableShader();
    }
}

// ── main ──────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[])
{
    CliArgs args = parseArgs(argc, argv);
    static const char* kDesc = "View LIO trajectory, colorize and export point clouds";
    static const char* kMaskOpt = "  --mask <image>               image mask for coloring: white keeps, black drops";
    const std::vector<std::string> usage = { cliopt::MJS, cliopt::CAMERA_DIR, cliopt::CALIB, kMaskOpt };
    if (args.help)
    {
        printUsage("TrajectoryViewer", kDesc, usage);
        return 0;
    }
    if (!args.valid)
    {
        std::fprintf(stderr, "%s\n\n", args.error.c_str());
        printUsage("TrajectoryViewer", kDesc, usage, /*toStderr=*/true);
        return 1;
    }

    AppState s;
    // --mjs gives the session manifest, used as is. A directory is also accepted,
    // for symmetry with drag & drop; loadSession() resolves it to its session.mjs.
    std::string session;
    if (args.has("mjs"))
        session = args.get("mjs");
    else if (!args.positional.empty())
        session = args.positional.front(); // back-compat
    if (!session.empty())
        strncpy(s.sessionBuf, session.c_str(), sizeof(s.sessionBuf) - 1);

    if (args.has("camera_dir"))
        strncpy(s.cameraBuf, args.get("camera_dir").c_str(), sizeof(s.cameraBuf) - 1);

    // --calib: calibration json (intrinsic + extrinsic). Fall back to any
    // positional ending in .json for backward compatibility.
    std::string calib = args.get("calib");
    if (calib.empty())
        for (const auto& p : args.positional)
            if (p.size() > 5 && p.substr(p.size() - 5) == ".json")
            {
                calib = p;
                break;
            }
    if (!calib.empty())
        strncpy(s.calibBuf, calib.c_str(), sizeof(s.calibBuf) - 1);

    if (args.has("mask"))
        strncpy(s.maskBuf, args.get("mask").c_str(), sizeof(s.maskBuf) - 1);

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1400, 900, ("Trajectory Viewer " HDMAPPING_CONFIGURE_PROJECT_VERSION));
    // raylib's default exit key (Esc) closes the window outright -- too easy
    // to hit by accident. Disabled; there's no keyboard shortcut for quitting.
    SetExitKey(KEY_NULL);
    raylib_widgets::fitWindowToScreen();
    // panelW below is user-resizable but the 3D view still needs room.
    SetWindowMinSize(900, 500);
    SetTargetFPS(60);
    rlImGuiSetup(true);

    s.shader = LoadShaderFromMemory(kVS, kFS.c_str());
    s.shaderOk = s.shader.id > 0;
    if (s.shaderOk)
    {
        s.locMVP = rlGetLocationUniform(s.shader.id, "mvp");
        s.locPS = rlGetLocationUniform(s.shader.id, "pointSize");
        s.locCM = rlGetLocationUniform(s.shader.id, "colorMode");
        s.locDecim = rlGetLocationUniform(s.shader.id, "drawDecim");
        s.locSel = rlGetLocationUniform(s.shader.id, "selectedCamera");
        s.locMinRange = rlGetLocationUniform(s.shader.id, "minRange");
        s.locMaxRange = rlGetLocationUniform(s.shader.id, "maxRange");
        s.locRangeFromCenter = rlGetLocationUniform(s.shader.id, "rangeFromCenter");
        s.locRangeCenter = rlGetLocationUniform(s.shader.id, "rangeCenter");
        s.locTimeWindow = rlGetLocationUniform(s.shader.id, "timeWindow");
        s.locTimeCenter = rlGetLocationUniform(s.shader.id, "timeCenter");
        s.locDepthMax = rlGetLocationUniform(s.shader.id, "depthColorMax");
    }
    glEnable(GL_PROGRAM_POINT_SIZE);

    // image viewer background loader thread
    s.imgViewThread = std::thread(
        [&s]()
        {
            int lastLoaded = -1;
            int lastEpoch = -1;
            while (!s.imgViewStop.load())
            {
                int req = s.imgViewRequest.load();
                int epoch = s.imgViewEpoch.load();
                if ((req != lastLoaded || epoch != lastEpoch) && req >= 0 && req < (int)s.imageTsNs.size())
                {
                    lastLoaded = req;
                    lastEpoch = epoch;
                    s.imgViewLoading = true;
                    int64_t ts = s.imageTsNs[req];
                    auto it = s.imagesFilenamesInTime.find(ts);
                    if (it != s.imagesFilenamesInTime.end())
                    {
                        cv::Mat img = cv::imread(it->second);
                        if (!img.empty())
                        {
                            cv::cvtColor(img, img, cv::COLOR_BGR2RGB);
                            std::lock_guard<std::mutex> lk(s.imgViewMtx);
                            s.imgViewPending = std::move(img);
                            s.imgViewHasNew = true;
                        }
                    }
                    s.imgViewLoading = false;
                }
                else
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(8));
                }
            }
        });

    // auto-load if args given; the mask first, since it needs neither of the
    // others and would otherwise overwrite their status line
    if (s.maskBuf[0])
        loadMask(s);
    if (s.sessionBuf[0])
        loadSession(s);
    if (s.calibBuf[0])
        loadCalib(s);

    float panelW = 420.f;

    while (!WindowShouldClose())
    {
        bool imguiWants = ImGui::GetIO().WantCaptureMouse;
        s.orbit.updateEulerTransition(GetFrameTime());
        // Drag & drop a session (*.mjs, or its LIO result directory), a CAMERA_0 directory or a
        // calibration *.json onto the window to load it -- raylib's GLFW backend surfaces OS
        // drag & drop the same way on Windows, Linux and macOS, so no platform-specific code
        // is needed here. See handleDroppedPath() for how a dropped path is classified.
        if (IsFileDropped())
        {
            FilePathList dropped = LoadDroppedFiles();
            if (dropped.count > 0)
                handleDroppedPath(s, dropped.paths[0]);
            UnloadDroppedFiles(dropped);
        }

        // pick up the ROS export result from the worker thread (if any)
        {
            std::lock_guard<std::mutex> lk(s.rosMtx);
            if (s.rosResultReady)
            {
                s.status = s.rosResult;
                s.rosResultReady = false;
            }
        }

        // Ctrl toggles point coloring: intensity (jet) <-> RGB
        if (!ImGui::GetIO().WantCaptureKeyboard)
        {
            if (raylib_widgets::isShortcutModifierPressed())
                s.colorMode = (s.colorMode == 1) ? 0 : 1;

            // Chords avoid colliding in meaning with step2's, and keep Ctrl+O
            // and bare C/P aligned with it. Ctrl here is Cmd on macOS.
            bool ctrlDown = raylib_widgets::isShortcutModifierDown();
            bool shiftDown = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            if (ctrlDown && shiftDown && IsKeyPressed(KEY_O))
                actionSelectCamera0Dir(s);
            else if (ctrlDown && IsKeyPressed(KEY_O))
                actionSelectSession(s);
            if (ctrlDown && shiftDown && IsKeyPressed(KEY_C))
                actionOpenCalibration(s);
            if (ctrlDown && IsKeyPressed(KEY_S))
                actionExportColoredLAZ(s);

            if (!ctrlDown && IsKeyPressed(KEY_P))
                s.showPath = !s.showPath;
            if (!ctrlDown && IsKeyPressed(KEY_V))
                s.showFrustums = !s.showFrustums;
            if (!ctrlDown && IsKeyPressed(KEY_C))
                s.showCompassRuler = !s.showCompassRuler;

            // Camera drag/zoom via the same OrbitCamera Euler methods step2
            // uses, driven from per-frame deltas. Gated off while Ctrl/Shift is
            // held: those are the picking modifiers, and click jitter under a
            // modifier must not read as a drag.
            if (!imguiWants && !ctrlDown && !shiftDown)
            {
                Vector2 d = GetMouseDelta();
                if (IsMouseButtonDown(MOUSE_BUTTON_LEFT))
                {
                    // Ortho ignores the flyover pose, so it keeps orbiting.
                    if (s.flyover && !s.orbit.isOrtho)
                        dragFlyoverLook(s, d.x, d.y);
                    else
                        s.orbit.dragOrbit(d.x, d.y);
                }
                if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
                {
                    if (s.orbit.isOrtho)
                        s.orbit.dragPanOrtho(d.x, d.y, (float)GetScreenWidth(), (float)GetScreenHeight());
                    else
                        s.orbit.dragPanPerspective(d.x, d.y);
                }
            }
            if (!imguiWants)
            {
                float wheel = GetMouseWheelMove();
                if (wheel != 0.f)
                    s.orbit.zoom(wheel, shiftDown);
            }

            // Camera presets + orthographic toggle -- same bindings as
            // step2's camMenu()/view_kbd_shortcuts() (F/B/L/R/T/U/I/Z, O),
            // gated the same way (bare key, no Ctrl/Shift).
            if (!ctrlDown && !shiftDown)
            {
                if (IsKeyPressed(KEY_F))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Front);
                if (IsKeyPressed(KEY_B))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Back);
                if (IsKeyPressed(KEY_L))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Left);
                if (IsKeyPressed(KEY_R))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Right);
                if (IsKeyPressed(KEY_T))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Top);
                if (IsKeyPressed(KEY_U))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Bottom);
                if (IsKeyPressed(KEY_I))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Iso);
                if (IsKeyPressed(KEY_Z))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Reset);
                if (IsKeyPressed(KEY_O))
                    s.orbit.isOrtho = !s.orbit.isOrtho;
                // 1-9: point size, as in steps 2 and 3
                for (int size = 1; size <= 9; size++)
                    if (IsKeyPressed(KEY_ZERO + size))
                        s.pointSize = static_cast<float>(size);
            }

            if (shiftDown && IsKeyPressed(KEY_R))
                s.showCenterOfRotationWindow = true;
            if (shiftDown && !ctrlDown && IsKeyPressed(KEY_F))
                toggleFlyover(s);
            if (s.flyover && IsKeyPressed(KEY_SPACE))
                toggleFlyoverPlaying(s);
            // Ctrl+Right-click: ground-plane (Z=0) pick.
            if (!imguiWants && ctrlDown && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))
            {
                Vector2 mp = GetMousePosition();
                Ray ray = s.orbit.eulerScreenRay((int)mp.x, (int)mp.y, GetScreenWidth(), GetScreenHeight());
                Vector3 hit;
                if (intersectGroundPlaneZ0(ray, hit))
                    s.orbit.moveEulerRotationCenterTo(hit);
            }
            // Ctrl+Middle-click: nearest-trajectory-point pick (like step2's
            // Ctrl/Shift+Middle-click) -- falls back to the ground-plane
            // pick when no trajectory is loaded yet.
            if (!imguiWants && ctrlDown && IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE))
            {
                Vector2 mp = GetMousePosition();
                Ray ray = s.orbit.eulerScreenRay((int)mp.x, (int)mp.y, GetScreenWidth(), GetScreenHeight());
                Vector3 hit;
                if (nearestTrajectoryPoint(s.traj, ray, hit) || intersectGroundPlaneZ0(ray, hit))
                    s.orbit.moveEulerRotationCenterTo(hit);
            }

            if (IsKeyPressed(KEY_LEFT))
            {
                s.imgViewIdx = std::max(s.imgViewIdx - 1, 0);
                s.imgViewRequest.store(s.imgViewIdx);
                s.intensityProjNeedsUpdate = true;
            }
            if (IsKeyPressed(KEY_RIGHT))
            {
                s.imgViewIdx = std::min(s.imgViewIdx + 1, (int)s.imageTsNs.size());
                s.imgViewRequest.store(s.imgViewIdx);
                s.intensityProjNeedsUpdate = true;
            }
        }

        BeginDrawing();

        // GetRenderWidth/Height(), not io.DisplaySize: the GL viewport must
        // be sized in actual framebuffer pixels, which can differ under DPI
        // scaling -- same reasoning as step2's display().
        rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());
        ClearBackground(Color{ 25, 25, 25, 255 });
        rlEnableDepthTest();

        rlMatrixMode(RL_PROJECTION);
        rlLoadIdentity();
        float ratio = float(ImGui::GetIO().DisplaySize.x) / float(ImGui::GetIO().DisplaySize.y);

        // Camera setup -- ported 1:1 from multi_view_tls_registration_step_2's
        // display(), driving orbit's Euler mode through rlgl's matrix stack
        // directly instead of raylib's BeginMode3D/EndMode3D.
        s.viewLocal = Eigen::Affine3f::Identity();

        // Flyover: while its bar is open the camera sits on the trajectory at
        // the playhead (orbit.viewPose) instead of following the euler fields
        // below -- also when paused, so scrubbing the timeline previews it.
        // A recording only takes frames where the playhead moved, so pausing
        // pauses the video too.
        bool recordFlyoverFrame = false;
        if (s.flyover && s.flyoverPlaying)
        {
            const double durationSec = trajectoryDurationSec(s.traj);
            const double dt = s.flyoverVideo.isOpened() ? 1.0 / kFlyoverVideoFps : GetFrameTime();
            recordFlyoverFrame = s.flyoverVideo.isOpened();
            if (durationSec > 0.0)
                s.flyoverProgress += float(dt * s.flyoverSpeed / durationSec);
            if (durationSec <= 0.0 || s.flyoverProgress >= 1.f)
            {
                s.flyoverProgress = std::min(s.flyoverProgress, 1.f);
                s.flyoverPlaying = false;
            }
        }
        s.orbit.viewPose.reset();
        if (s.flyover)
        {
            // The continuous playhead time, not the nearest pose's, so the
            // smoothing window slides instead of stepping from pose to pose.
            const int64_t ts = s.traj.timeAt(s.flyoverProgress);
            if (auto pose = s.traj.smoothedPose(ts, s.flyoverSmoothingSec))
            {
                // Look-around offset in the rig frame (x forward, y left, z up),
                // before leveling so the horizon stays level wherever you look.
                pose->rotate(Eigen::AngleAxisf(s.flyoverYawDeg * DEG2RAD, Eigen::Vector3f::UnitZ()));
                pose->rotate(Eigen::AngleAxisf(-s.flyoverPitchDeg * DEG2RAD, Eigen::Vector3f::UnitY()));
                if (s.flyoverLevelHorizon)
                    pose->linear() = levelHorizon(pose->linear());
                s.orbit.setViewPose(*pose);
                if (s.flyoverUpdateSelectedCamera)
                    selectImageNearest(s, ts - imageTimeOffsetNs(s));
            }
        }

        if (!s.orbit.isOrtho)
        {
            s.orbit.applyPerspectiveProjection((int)ImGui::GetIO().DisplaySize.x, (int)ImGui::GetIO().DisplaySize.y);

            if (s.orbit.viewPose)
            {
                // viewPose is camera-to-world; the modelview matrix needs
                // world-to-camera.
                s.viewLocal = s.orbit.viewPose->inverse();
            }
            else
            {
                Eigen::Vector3f rotationCenter(
                    s.orbit.euler.rotationCenter.x, s.orbit.euler.rotationCenter.y, s.orbit.euler.rotationCenter.z);
                s.viewLocal.translate(rotationCenter);
                s.viewLocal.translate(Eigen::Vector3f(s.orbit.euler.translate.x, s.orbit.euler.translate.y, s.orbit.euler.translate.z));
                if (!s.orbit.lockZ)
                    s.viewLocal.rotate(Eigen::AngleAxisf(s.orbit.euler.rotateX * DEG2RAD, Eigen::Vector3f::UnitX()));
                else
                    s.viewLocal.rotate(Eigen::AngleAxisf(-90.0f * DEG2RAD, Eigen::Vector3f::UnitX()));
                s.viewLocal.rotate(Eigen::AngleAxisf(s.orbit.euler.rotateY * DEG2RAD, Eigen::Vector3f::UnitZ()));
                s.viewLocal.translate(-rotationCenter);
            }

            rlMultMatrixf(s.viewLocal.matrix().data());
        }
        else
        {
            // Still updating viewLocal for the compass -- the rest of the
            // ortho projection + gizmo-view lookAt lives in
            // OrbitCamera::updateOrtho(). viewPose is documented as
            // perspective-only, so ortho mode ignores it same as before.
            s.viewLocal.rotate(Eigen::AngleAxisf((s.orbit.euler.rotateX + s.orbit.euler.rotateY) * DEG2RAD, Eigen::Vector3f::UnitZ()));
            s.orbit.updateOrtho(ratio);
        }

        s.orbit.captureFrameMatrices();

        // Origin axes + rotation-center cross -- was step2's showAxes(),
        // unconditional here (this app has no show_axes toggle).
        DrawLine3D({ 0, 0, 0 }, { 100, 0, 0 }, RED);
        DrawLine3D({ 0, 0, 0 }, { 0, 100, 0 }, GREEN);
        DrawLine3D({ 0, 0, 0 }, { 0, 0, 100 }, BLUE);
        raylib_widgets::drawRotationCenterCross(
            s.orbit.euler.rotationCenter, std::max(0.1f, fabsf(s.orbit.euler.translate.z) * 0.05f), WHITE);

        drawScene(s);

        raylib_widgets::end3DMatrixStack(ImGui::GetIO().DisplaySize.x, ImGui::GetIO().DisplaySize.y);

        if (recordFlyoverFrame)
            writeFlyoverVideoFrame(s);
        // Playback stops at the end of the trajectory, which ends the video.
        if (!s.flyoverPlaying && s.flyoverProgress >= 1.f)
            stopFlyoverRecording(s);

        if (s.showCompassRuler)
        {
            const Eigen::Matrix3f& R = s.viewLocal.rotation();
            Vector3 right = { R(0, 0), R(0, 1), R(0, 2) };
            Vector3 up = { R(1, 0), R(1, 1), R(1, 2) };
            raylib_widgets::drawCompassRuler(right, up, s.orbit.euler.translate.z, LIGHTGRAY);
        }

        // ── upload image viewer texture if worker produced one ────────────────
        {
            cv::Mat toUpload;
            {
                std::lock_guard<std::mutex> lk(s.imgViewMtx);
                if (s.imgViewHasNew)
                {
                    std::swap(toUpload, s.imgViewPending);
                    s.imgViewHasNew = false;
                }
            }
            if (!toUpload.empty())
            {
                if (s.imgViewTexValid)
                    UnloadTexture(s.imgViewTex);
                Image ri = { toUpload.data, toUpload.cols, toUpload.rows, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8 };
                s.imgViewTex = LoadTextureFromImage(ri);
                s.imgViewTexValid = s.imgViewTex.id > 0;
            }
        }

        // ── (re)build the intensity-projection texture on demand ────────────────
        // Rasterization is cheap enough (already-decimated, in-memory
        // exportCloud) to do synchronously on toggle/refresh/image-change,
        // unlike the photo loader above which reads a file off disk.
        if (s.showIntensityProjection && s.intensityProjNeedsUpdate && s.imgViewIdx >= 0 && s.imgViewIdx < (int)s.imageTsNs.size())
        {
            s.intensityProjNeedsUpdate = false;
            int64_t imgTsAdj = s.imageTsNs[s.imgViewIdx] + imageTimeOffsetNs(s);
            cv::Mat proj = renderIntensityProjection(s, imgTsAdj);
            cv::cvtColor(proj, proj, cv::COLOR_BGR2RGB);
            if (s.intensityProjTexValid)
                UnloadTexture(s.intensityProjTex);
            Image ri = { proj.data, proj.cols, proj.rows, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8 };
            s.intensityProjTex = LoadTextureFromImage(ri);
            s.intensityProjTexValid = s.intensityProjTex.id > 0;
        }

        // ── ImGui panel ───────────────────────────────────────────────────────
        rlImGuiBegin();

        if (ImGui::BeginMainMenuBar())
        {
            if (ImGui::BeginMenu("File"))
            {
                if (ImGui::MenuItem("Select Session (.mjs)...", SHORTCUT_CTRL "+O"))
                    actionSelectSession(s);
                if (ImGui::MenuItem("Select CAMERA_0 Directory...", SHORTCUT_CTRL "+Shift+O"))
                    actionSelectCamera0Dir(s);
                ImGui::Separator();
                if (ImGui::MenuItem("Open Calibration...", SHORTCUT_CTRL "+Shift+C"))
                    actionOpenCalibration(s);
                if (ImGui::MenuItem("Open Image Mask..."))
                    actionOpenMask(s);
                ImGui::Separator();
                if (ImGui::MenuItem("Export Colored Point Cloud (LAS/LAZ)...", SHORTCUT_CTRL "+S"))
                    actionExportColoredLAZ(s);
                if (ImGui::MenuItem("Export Colored Point Cloud (E57)..."))
                    actionExportColoredE57(s);
                if (ImGui::MenuItem("Save Session as E57 (segments)..."))
                    actionExportSessionE57(s);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("One E57 Data3D block per LIO segment (scan_lio_N) instead of a single merged cloud");
                ImGui::Separator();
                if (ImGui::MenuItem("Select ROS 2 Bag Output Directory..."))
                    actionSelectRosOutputDir(s);
                ImGui::Separator();
                if (ImGui::MenuItem("Select COLMAP Output Directory..."))
                    actionSelectColmapOutputDir(s);
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Camera"))
            {
                if (ImGui::MenuItem("Front", "key F"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Front);
                if (ImGui::MenuItem("Back", "key B"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Back);
                if (ImGui::MenuItem("Left", "key L"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Left);
                if (ImGui::MenuItem("Right", "key R"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Right);
                if (ImGui::MenuItem("Top", "key T"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Top);
                if (ImGui::MenuItem("Bottom", "key U"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Bottom);
                if (ImGui::MenuItem("Isometric", "key I"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Iso);
                ImGui::Separator();
                if (ImGui::MenuItem("Reset", "key Z"))
                    s.orbit.setEulerPreset(raylib_widgets::OrbitCamera::EulerPreset::Reset);
                ImGui::Separator();
                ImGui::MenuItem("Orthographic", "key O", &s.orbit.isOrtho);
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("View"))
            {
                ImGui::MenuItem("Show path", "P", &s.showPath);
                ImGui::MenuItem("Show frustums", "V", &s.showFrustums);
                ImGui::MenuItem("Show compass/ruler", "C", &s.showCompassRuler);
                if (ImGui::MenuItem("Center of rotation...", "Shift+R"))
                    s.showCenterOfRotationWindow = true;
                ImGui::Separator();
                if (ImGui::MenuItem("Flyover", "Shift+F", s.flyover, !s.traj.empty()))
                    toggleFlyover(s);
                ImGui::Separator();

                ImGui::SetNextItemWidth(140.f);
                ImGui::SliderFloat("Frustum scale", &s.frustumScale, 0.05f, 5.f, "%.2f");
                ImGui::SetNextItemWidth(140.f);
                ImGui::SliderFloat("Point size", &s.pointSize, 1.f, 20.f, "%.1f");
                ImGui::SetNextItemWidth(140.f);
                ImGui::SliderInt("Draw decimation", &s.drawDecim, 1, 64);
                ImGui::SetNextItemWidth(140.f);
                ImGui::DragFloat("Min range", &s.minRange, 0.1f, 0.f, 327.f, "%.2f m");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Hide points closer than this to the LiDAR when they were captured\n(flyover: closer than this to the camera)");
                ImGui::SetNextItemWidth(140.f);
                ImGui::DragFloat("Max range", &s.maxRange, 0.5f, 0.f, 327.f, "%.1f m");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Hide points farther than this from the LiDAR when they were captured; 0 = no limit\n"
                        "(flyover: farther than this from the camera)");
                ImGui::SetNextItemWidth(140.f);
                ImGui::SliderFloat(
                    "Flyover time window",
                    &s.flyoverTimeWindowSec,
                    0.f,
                    120.f,
                    "%.1f s",
                    ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Flyover: draw only points captured within +/- this much time of the playhead; 0 = all points\n"
                        "Hides other passes through the same place (" SHORTCUT_CTRL "+click to type)");
                ImGui::Separator();
                ImGui::TextDisabled("Point color:");
                if (ImGui::MenuItem("Intensity", nullptr, s.colorMode == 0))
                    s.colorMode = 0;
                if (ImGui::MenuItem("Local depth", nullptr, s.colorMode == 4))
                    s.colorMode = 4;
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Distance from the LiDAR when the point was captured; gray = unknown");
                if (s.colorMode == 4)
                {
                    ImGui::SetNextItemWidth(140.f);
                    ImGui::DragFloat("Depth color max", &s.depthColorMax, 0.5f, 1.f, 327.f, "%.1f m");
                }
                if (s.lazHasRgb && s.imagesFilenamesInTime.empty())
                {
                    if (ImGui::MenuItem("RGB (LAZ)", SHORTCUT_CTRL, s.colorMode == 1))
                        s.colorMode = 1;
                }
                if (!s.imagesFilenamesInTime.empty())
                {
                    if (ImGui::MenuItem(s.lazHasRgb ? "RGB (image, LAZ fallback)" : "RGB (image)", SHORTCUT_CTRL, s.colorMode == 1))
                        s.colorMode = 1;
                    if (ImGui::MenuItem("Camera ID", nullptr, s.colorMode == 2))
                        s.colorMode = 2;
                    if (ImGui::MenuItem("In ROI / mask", nullptr, s.colorMode == 3))
                        s.colorMode = 3;
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Help"))
            {
                ImGui::MenuItem("Shortcuts...", nullptr, &s.showHelp);
                ImGui::EndMenu();
            }

            ImGui::SameLine();
            ImGui::Dummy(ImVec2(20, 0));
            ImGui::SameLine();

            constexpr float ImGuiNumberWidth = 120.0f;
            ImGui::SetNextItemWidth(ImGuiNumberWidth);

            ImGui::InputInt("Points render downsampling", &s.drawDecim, 2, 10);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("increase for better performance, decrease for rendering more points");
            ImGui::SameLine();

            // fps_avg = fps_avg * 0.7f + ImGui::GetIO().Framerate * 0.3f;  // exponential smoothing

            // double now = ImGui::GetTime();  // ImGui’s built-in timer (in seconds)

            if (s.drawDecim < 1)
                s.drawDecim = 1;

            ImGui::SameLine();
            // Counts come from ScanRenderer's own per-frame tally: rlgl's
            // internal counter only sees its immediate-mode batch, not the
            // custom glDrawArrays calls ScanRenderer issues.
            ImGui::Text("(%d FPS)", GetFPS());

            ImGui::EndMainMenuBar();
        }

        ImGuiIO& io = ImGui::GetIO();
        float menuBarH = ImGui::GetFrameHeight();
        ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - panelW, menuBarH), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(panelW, io.DisplaySize.y - menuBarH), ImGuiCond_Always);
        ImGui::Begin("##panel", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        panelW = ImGui::GetWindowWidth();

        ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.f, 1.f), "Trajectory Viewer");
        ImGui::Separator();

        if (ImGui::CollapsingHeader("Session", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::PushItemWidth(-1);
            ImGui::Text("Session (.mjs):");
            ImGui::InputText("##sess", s.sessionBuf, sizeof(s.sessionBuf));
            ImGui::Text("CAMERA_0 directory (empty = auto):");
            ImGui::InputText("##cam", s.cameraBuf, sizeof(s.cameraBuf));
            if (ImGui::Button("Load session", ImVec2(-1, 0)))
                loadSession(s);
            if (!s.imagesFilenamesInTime.empty())
                ImGui::TextDisabled("%d images found", (int)s.imagesFilenamesInTime.size());
            ImGui::Separator();
            // Scoped narrower width: -1 (the block's default) gives this
            // trailing-label widget the full row and clips its label off
            // the right edge of the panel.
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-140.f);
            ImGui::InputInt("Load decimation", &s.cloudDecim);
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-1);
            s.cloudDecim = std::max(1, s.cloudDecim);
            ImGui::Checkbox("Multi-image coloring", &s.multiImgColoring);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("ON: all images per chunk, per-point assignment\nOFF: single image per chunk (midpoint)");
            ImGui::Text("Coloring strategy:");
            ImGui::RadioButton("Temporal", &s.colorStrategy, 0);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Match each point to the image nearest in time\n(searched outward up to 'Wiggle' frames, within 'Max time').");
            ImGui::SameLine();
            ImGui::RadioButton("Geometry", &s.colorStrategy, 1);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Match each point to the chunk image it projects into\nwith the smallest depth (closest camera).");
            if (s.colorStrategy == 0)
            {
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-140.f);
                ImGui::InputInt("Wiggle (frames)", &s.maxWiggle);
                s.maxWiggle = std::max(0, s.maxWiggle);
                ImGui::InputFloat("Max time (s)", &s.maxTemporalDist, 0.05f, 0.5f, "%.2f");
                s.maxTemporalDist = std::max(0.f, s.maxTemporalDist);
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-1);
            }
            ImGui::Checkbox("Drop fast-rotating images", &s.filterFastImages);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Exclude camera frames whose pose angular speed exceeds\n"
                    "the threshold — motion-smeared, and prone to smearing\n"
                    "colour onto the wrong points from the time offset.");
            if (s.filterFastImages)
            {
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-140.f);
                ImGui::InputFloat("Max ang. speed (deg/s)", &s.maxImageAngSpeedDeg, 1.f, 10.f, "%.1f");
                s.maxImageAngSpeedDeg = std::max(0.f, s.maxImageAngSpeedDeg);
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-1);
                if (s.poseAngSpeedMax > 0.f)
                    ImGui::TextDisabled("session peak: %.1f deg/s", s.poseAngSpeedMax);
                if (s.angFilteredImgs > 0)
                    ImGui::TextDisabled("%d image(s) dropped last pass", s.angFilteredImgs);
            }
            if (ImGui::Button("Load cloud", ImVec2(-1, 0)))
                loadCloud(s);
            ImGui::PopItemWidth();
        }

        if (ImGui::CollapsingHeader("Calibration", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::PushItemWidth(-1);
            ImGui::Text("Calibration JSON:");
            ImGui::InputText("##cal", s.calibBuf, sizeof(s.calibBuf));
            if (ImGui::Button("Load calibration", ImVec2(-1, 0)))
                loadCalib(s);
            if (s.calibLoaded)
            {
                if (s.K.model == CameraModel::Mei)
                {
                    ImGui::Text("Model: mei (xi=%.4f)", s.K.xi);
                    ImGui::Text("fx=%.0f fy=%.0f", s.K.fx, s.K.fy);
                    ImGui::Text("cx=%.0f cy=%.0f", s.K.cx, s.K.cy);
                }
                else if (s.K.model == CameraModel::Fisheye)
                {
                    ImGui::Text("Model: fisheye (equidistant)");
                    ImGui::Text("fx=%.0f fy=%.0f", s.K.fx, s.K.fy);
                    ImGui::Text("cx=%.0f cy=%.0f", s.K.cx, s.K.cy);
                }
                else
                {
                    ImGui::Text("fx=%.0f fy=%.0f", s.K.fx, s.K.fy);
                    ImGui::Text("cx=%.0f cy=%.0f", s.K.cx, s.K.cy);
                }

                ImGui::Separator();
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-140.f);
                // Bounds every image the colorizer holds in memory: a whole
                // chunk's worth is resident at once when multi-image coloring
                // is on, which full-resolution frames make expensive.
                ImGui::SliderFloat("Image scale", &s.imgScale, 0.125f, 1.0f, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Downscale applied to images before coloring.\nLower = less RAM and faster, at coarser color detail.");
                ImGui::InputDouble("Time offset (s)", &s.timeOffsetSec, 0.001, 0.01, "%.4f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Camera clock minus trajectory clock: t_traj = t_image + offset.\n"
                        "Fixes colors smeared along the direction of travel.\n"
                        "Re-run Colorize to apply.");
                ImGui::PopItemWidth();
                ImGui::PushItemWidth(-1);

                ImGui::Separator();
                if (ImGui::Checkbox("Region of interest", &s.roi.enabled))
                {
                    // first enable with an empty ROI: default to the full image
                    if (s.roi.enabled && (s.roi.w <= 0 || s.roi.h <= 0))
                    {
                        s.roi.x = 0;
                        s.roi.y = 0;
                        s.roi.w = s.imgW;
                        s.roi.h = s.imgH;
                    }
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Only points projecting inside the ROI get colored.\n"
                        "Full-resolution image pixels, scaled along with Image scale.\n"
                        "Drawn on the image preview.");
                if (s.roi.enabled)
                {
                    ImGui::PopItemWidth();
                    ImGui::PushItemWidth(-140.f);
                    ImGui::InputInt("ROI x", &s.roi.x);
                    ImGui::InputInt("ROI y", &s.roi.y);
                    ImGui::InputInt("ROI w", &s.roi.w);
                    ImGui::InputInt("ROI h", &s.roi.h);
                    ImGui::PopItemWidth();
                    ImGui::PushItemWidth(-1);
                }

                ImGui::Separator();
                ImGui::BeginDisabled(s.mask.empty());
                ImGui::Checkbox("Image mask", &s.maskEnabled);
                ImGui::EndDisabled();
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip(
                        "Points projecting onto a masked-out (black) pixel stay uncolored.\n"
                        "Free-form counterpart of the ROI -- for the operator, the rig itself,\n"
                        "the sky. Coloring only: exported images are never masked.\n"
                        "Re-run Load cloud to apply.");
                ImGui::Text("Mask image:");
                ImGui::InputText("##mask", s.maskBuf, sizeof(s.maskBuf));
                if (ImGui::Button("Load mask", ImVec2(-1, 0)))
                    loadMask(s);
                if (!s.mask.empty())
                {
                    ImGui::TextDisabled("%dx%d, %.1f%% masked out", s.mask.cols, s.mask.rows, s.maskRejectFrac * 100.f);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("Resampled to the image size in use; any resolution with the same framing works.");
                    if (ImGui::Checkbox("Invert mask", &s.maskInvert))
                    {
                        // The mask is strictly 0/255, so flipping it in place is
                        // exact and its own inverse -- no need to re-read the file.
                        cv::bitwise_not(s.mask, s.mask);
                        refreshMaskDerived(s);
                    }
                    ImGui::Checkbox("Show mask on preview", &s.showMaskOverlay);
                    if (ImGui::Button("Clear mask", ImVec2(-1, 0)))
                        clearMask(s);
                }
            }
            ImGui::PopItemWidth();
        }

        if (ImGui::CollapsingHeader("Image Preview", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (s.imageTsNs.empty())
            {
                ImGui::TextDisabled("Load session first");
            }
            else
            {
                int nImgs = (int)s.imageTsNs.size();
                ImGui::PushItemWidth(-1);
                bool moved = ImGui::SliderInt("##imgidx", &s.imgViewIdx, 0, nImgs - 1);
                ImGui::PopItemWidth();
                ImGui::SameLine(0, 4);
                ImGui::TextDisabled("%d/%d", s.imgViewIdx + 1, nImgs);
                if (moved)
                {
                    s.imgViewIdx = std::clamp(s.imgViewIdx, 0, nImgs - 1);
                    s.imgViewRequest.store(s.imgViewIdx);
                    s.intensityProjNeedsUpdate = true;
                }
                ImGui::TextDisabled("ts: %lld", (long long)s.imageTsNs[s.imgViewIdx]);
                if (s.timeOffsetSec != 0.0)
                {
                    ImGui::SameLine();
                    ImGui::TextDisabled("(adj: %lld)", (long long)(s.imageTsNs[s.imgViewIdx] + imageTimeOffsetNs(s)));
                }
                {
                    float as = angularSpeedDegAt(s.traj, s.poseAngSpeedDeg, s.imageTsNs[s.imgViewIdx]);
                    bool fast = s.filterFastImages && s.maxImageAngSpeedDeg > 0.f && as > s.maxImageAngSpeedDeg;
                    ImGui::TextColored(
                        fast ? ImVec4(1.f, 0.5f, 0.3f, 1.f) : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled),
                        "ang. speed: %.1f deg/s%s",
                        as,
                        fast ? "  (dropped)" : "");
                }
                ImGui::Checkbox("Only this camera's points", &s.isolateCamera);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Render only points colored by the selected image.\nNeeds 'Color by image (RGB)' enabled.");
                if (s.imgViewLoading.load())
                    ImGui::TextColored(ImVec4(1, 1, 0, 1), "Loading...");
                else if (s.imgViewTexValid)
                    ImGui::TextColored(ImVec4(0, 1, 0, 1), "%dx%d", s.imgViewTex.width, s.imgViewTex.height);

                ImGui::Separator();
                if (ImGui::Checkbox("Show intensity projection", &s.showIntensityProjection))
                {
                    if (s.showIntensityProjection)
                        s.intensityProjNeedsUpdate = true;
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Draws a synthetic intensity image next to the photo, by\n"
                        "reprojecting the colorized cloud through the current\n"
                        "calibration -- a reference to check it against the photo.\n"
                        "Requires 'Load cloud' to have run first.");
                if (s.showIntensityProjection)
                {
                    ImGui::PushItemWidth(-140.f);
                    if (ImGui::InputInt("Point decimation##proj", &s.intensityProjDecim))
                        s.intensityProjDecim = std::max(1, s.intensityProjDecim);
                    if (ImGui::InputFloat("Point radius (px)##proj", &s.intensityProjPointRadius, 0.5f, 1.f, "%.1f"))
                        s.intensityProjPointRadius = std::max(1.f, s.intensityProjPointRadius);
                    ImGui::Checkbox("Overlay on photo", &s.intensityProjOverlay);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("ON: alpha-blended on top of the photo\nOFF: shown side-by-side with it");
                    if (s.intensityProjOverlay)
                        ImGui::SliderFloat("Overlay alpha", &s.intensityProjAlpha, 0.f, 1.f, "%.2f");
                    ImGui::PopItemWidth();
                    if (ImGui::Button("Refresh projection", ImVec2(-1, 0)))
                        s.intensityProjNeedsUpdate = true;
                    if (s.exportCloud.empty())
                        ImGui::TextColored(ImVec4(1, 0.6f, 0, 1), "No colorized cloud yet -- run 'Load cloud'.");
                }
            }
        }

        if (ImGui::CollapsingHeader("Export", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::PushItemWidth(-1);
            ImGui::Text("Output file:");
            ImGui::InputText("##out", s.exportBuf, sizeof(s.exportBuf));
            ImGui::Checkbox("LAZ: only points with valid color", &s.exportOnlyValidColor);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Skip points that got no RGB from an image (no image / out of frustum / outside ROI or mask)");
            if (s.minRange > 0.f || s.maxRange > 0.f)
                ImGui::TextDisabled("LAZ: Min/Max range from the View menu applies");
            if (ImGui::Button("Export colored LAZ", ImVec2(-1, 0)))
                actionExportColoredLAZ(s);
            if (ImGui::Button("Export colored E57", ImVec2(-1, 0)))
                actionExportColoredE57(s);
            ImGui::BeginDisabled(s.exportSegments.empty());
            if (ImGui::Button("Save session E57 (segments)", ImVec2(-1, 0)))
                actionExportSessionE57(s);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("One E57 Data3D block per LIO segment (scan_lio_N)");
            if (!s.exportCloud.empty())
                ImGui::TextDisabled("%d pts ready to export", (int)s.exportCloud.size());
            ImGui::PopItemWidth();
        }

        if (ImGui::CollapsingHeader("ROS 2 Export"))
        {
#ifdef CALIB_ENABLE_ROS_EXPORT
            ImGui::PushItemWidth(-1);
            ImGui::Text("Output bag directory:");
            ImGui::InputText("##rosout", s.rosOutBuf, sizeof(s.rosOutBuf));
            // Scoped narrower width -- see the "Load decimation" comment above.
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-140.f);
            ImGui::Combo("Storage", &s.rosStorageIdx, "mcap\0sqlite3\0");
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-1);

            ImGui::Separator();
            ImGui::Checkbox("TF + static TF", &s.ros.exportTf);
            ImGui::Checkbox("Camera", &s.ros.exportCamera);
            if (s.ros.exportCamera)
            {
                ImGui::Indent();
                ImGui::Checkbox("Compressed (jpeg)", &s.ros.compressCamera);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("ON: CompressedImage, the source jpeg copied verbatim\nOFF: raw Image bgr8");
                ImGui::TextDisabled("Frames are exported as captured.");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Images are never rectified. CameraInfo carries the real\ndistortion, so consumers can undistort from it.");
                ImGui::Unindent();
            }
            ImGui::Checkbox("LiDAR undistorted (map frame)", &s.ros.exportLidarUndistorted);
            ImGui::Checkbox("LiDAR raw (sensor frame)", &s.ros.exportLidarRaw);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Re-projects points into the lidar frame per-point\nusing the trajectory (needs poses loaded).");

            ImGui::Separator();
            // Scoped narrower width -- see the "Load decimation" comment above.
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-140.f);
            ImGui::InputDouble("Aggregation (s)", &s.ros.aggregationSec, 0.01, 0.1, "%.3f");
            s.ros.aggregationSec = std::max(0.001, s.ros.aggregationSec);
            ImGui::InputInt("LiDAR decimation", &s.ros.lidarDecim);
            s.ros.lidarDecim = std::max(1, s.ros.lidarDecim);
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-1);

            if (s.rosBusy.load())
            {
                ImGui::BeginDisabled();
                ImGui::Button("Exporting...", ImVec2(-1, 0));
                ImGui::EndDisabled();
            }
            else if (ImGui::Button("Export ROS 2 bag", ImVec2(-1, 0)))
            {
                exportRos(s);
            }
            ImGui::PopItemWidth();
#else
            ImGui::TextDisabled("Not available in this build");
            ImGui::TextDisabled("(rebuild with -DCALIB_ENABLE_ROS_EXPORT=ON)");
#endif
        }

        if (ImGui::CollapsingHeader("COLMAP Export"))
        {
            ImGui::PushItemWidth(-1);
            ImGui::Text("Output project dir:");
            ImGui::InputText("##colmapout", s.colmapBuf, sizeof(s.colmapBuf));
            ImGui::Checkbox("Copy images into project", &s.colmapCopyImages);
            // Scoped narrower width -- see the "Load decimation" comment above.
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-140.f);
            ImGui::InputInt("Point decimation", &s.colmapPtDecim);
            ImGui::PopItemWidth();
            ImGui::PushItemWidth(-1);
            s.colmapPtDecim = std::max(1, s.colmapPtDecim);
            const bool colmapUnsupported = s.K.model == CameraModel::Mei;
            ImGui::BeginDisabled(colmapUnsupported);
            if (ImGui::Button("Export COLMAP model", ImVec2(-1, 0)))
                exportColmap(s);
            ImGui::EndDisabled();
            if (colmapUnsupported && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("COLMAP has no unified-sphere (Mei) camera model.");
            ImGui::TextDisabled("Writes sparse/{cameras,images,points3D}.txt");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Needs calibration + a loaded cloud (for points3D).\n"
                    "Point COLMAP image_path at the images dir.");
            ImGui::PopItemWidth();
        }

        if (!s.status.empty())
        {
            ImGui::Separator();
            ImGui::TextColored(ImVec4(1, 1, 0, 1), "%s", s.status.c_str());
        }

        ImGui::Separator();
        ImGui::TextDisabled("LMB: orbit  RMB: pan  Scroll: zoom");

        ImGui::End();

        // ── flyover bar, along the bottom of the 3D view ────────────────────────
        if (s.flyover)
        {
            const double durationSec = trajectoryDurationSec(s.traj);
            const ImGuiStyle& style = ImGui::GetStyle();
            const float timelineH = 18.f + ImGui::GetTextLineHeight();
            const float barH = style.WindowPadding.y * 2.f + ImGui::GetFrameHeight() + style.ItemSpacing.y + timelineH;
            ImGui::SetNextWindowPos(ImVec2(0.f, io.DisplaySize.y - barH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x - panelW, barH), ImGuiCond_Always);
            ImGui::Begin(
                "##flyover",
                nullptr,
                ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse |
                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings);

            if (ImGui::Button(s.flyoverPlaying ? "Pause" : "Play", ImVec2(60.f, 0.f)))
                toggleFlyoverPlaying(s);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Space");
            ImGui::SameLine();
            if (s.flyoverVideo.isOpened())
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.1f, 0.1f, 1.f));
                if (ImGui::Button("Stop REC"))
                    stopFlyoverRecording(s);
                ImGui::PopStyleColor();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "%d frames (%.1f s) recorded to\n%s\nStops by itself at the end of the trajectory",
                        s.flyoverVideoFrames,
                        s.flyoverVideoFrames / kFlyoverVideoFps,
                        s.flyoverVideoPath.c_str());
            }
            else
            {
                if (ImGui::Button("Record"))
                    startFlyoverRecording(s);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Record the flyover from the start to flyover_<time>.mp4 next to the executable\n"
                        "3D view only, at the window's resolution and %.0f fps;\n"
                        "Speed, look-around and pausing apply while it records",
                        kFlyoverVideoFps);
            }
            ImGui::SameLine();
            ImGui::Text("%7.1f / %.1f s", s.flyoverProgress * durationSec, durationSec);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(160.f);
            ImGui::SliderFloat("Speed", &s.flyoverSpeed, 0.1f, 50.f, "%.1fx", ImGuiSliderFlags_Logarithmic);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Playback rate, as a multiple of real time (" SHORTCUT_CTRL "+click to type)");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(120.f);
            ImGui::SliderFloat("Smoothing", &s.flyoverSmoothingSec, 0.f, 5.f, "%.1f s");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Average the camera pose over +/- this much trajectory time; 0 = raw poses");
            ImGui::SameLine();
            ImGui::Checkbox("Level horizon", &s.flyoverLevelHorizon);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Remove camera roll; heading and pitch still follow the trajectory");
            ImGui::SameLine();
            ImGui::BeginDisabled(s.imageTsNs.empty());
            ImGui::Checkbox("Update selected camera", &s.flyoverUpdateSelectedCamera);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    s.imageTsNs.empty() ? "No camera images loaded"
                                        : "Select the camera image nearest the playhead (Image Preview, highlighted frustum)");
            ImGui::SameLine();
            ImGui::BeginDisabled(s.flyoverYawDeg == 0.f && s.flyoverPitchDeg == 0.f);
            if (ImGui::Button("Reset look"))
            {
                s.flyoverYawDeg = 0.f;
                s.flyoverPitchDeg = 0.f;
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip(
                    "Left-drag in the 3D view to look around\nyaw %+.0f deg, pitch %+.0f deg", s.flyoverYawDeg, s.flyoverPitchDeg);
            ImGui::SameLine();
            const float closeW = ImGui::CalcTextSize("Close").x + style.FramePadding.x * 2.f;
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.f, ImGui::GetContentRegionAvail().x - closeW));
            if (ImGui::Button("Close"))
                toggleFlyover(s);

            raylib_widgets::timeline("##flyoverTimeline", s.flyoverProgress, durationSec, timelineH);
            ImGui::End();
        }

        if (s.colorMode == 4 && s.cloud.count > 0)
            drawDepthColorScale(io.DisplaySize.x - panelW, menuBarH, s.depthColorMax);

        raylib_widgets::showEulerCenterOfRotationWindow(s.showCenterOfRotationWindow, s.orbit);

        // ── shortcuts help window ───────────────────────────────────────────────
        if (s.showHelp)
        {
            ImGui::SetNextWindowSize(ImVec2(420, 320), ImGuiCond_FirstUseEver);
            if (ImGui::Begin("Shortcuts", &s.showHelp))
                raylib_widgets::ShowShortcutsTable(appShortcuts);
            ImGui::End();
        }

        // ── floating image viewer window ──────────────────────────────────────
        if (s.imgViewTexValid)
        {
            ImGui::SetNextWindowPos(ImVec2(8, 8), ImGuiCond_Once);
            ImGui::SetNextWindowSize(ImVec2(640, 480), ImGuiCond_Once);
            ImGui::Begin("Image##viewer", nullptr, ImGuiWindowFlags_NoScrollbar);
            ImVec2 avail = ImGui::GetContentRegionAvail();
            const bool showProj = s.showIntensityProjection && s.intensityProjTexValid;
            const bool overlayMode = showProj && s.intensityProjOverlay;
            const float colW = (showProj && !overlayMode) ? (avail.x - 4.f) * 0.5f : avail.x;

            float aspect = (float)s.imgViewTex.height / (float)s.imgViewTex.width;
            int dispW = (int)colW;
            int dispH = (int)(colW * aspect);
            if (dispH > (int)avail.y)
            {
                dispH = (int)avail.y;
                dispW = (int)(avail.y / aspect);
            }
            ImVec2 imgPos = ImGui::GetCursorScreenPos();
            rlImGuiImageSize(&s.imgViewTex, dispW, dispH);

            if (overlayMode)
            {
                // Redraw the projection texture at the same screen rect, tinted
                // with a reduced alpha -- ImGui's renderer alpha-blends draw
                // commands, so this composites over the photo just drawn above.
                ImGui::SetCursorScreenPos(imgPos);
                ImVec4 tint(1.f, 1.f, 1.f, std::clamp(s.intensityProjAlpha, 0.f, 1.f));
                ImGui::ImageWithBg(
                    ImTextureID(s.intensityProjTex.id),
                    ImVec2((float)dispW, (float)dispH),
                    ImVec2(0.f, 0.f),
                    ImVec2(1.f, 1.f),
                    ImVec4(0.f, 0.f, 0.f, 0.f),
                    tint);
            }

            // masked-out pixels, tinted red over the same rect as the photo (the
            // mask is resampled wherever it is used, so a mask of a different
            // resolution is expected and stretches to fit here too)
            if (s.maskEnabled && s.showMaskOverlay && s.maskTexValid)
            {
                ImGui::SetCursorScreenPos(imgPos);
                rlImGuiImageSize(&s.maskTex, dispW, dispH);
            }

            // overlay the ROI, mapping full-res image pixels to the displayed rect
            if (s.roi.enabled && s.imgViewTex.width > 0 && s.imgViewTex.height > 0)
            {
                float sx = (float)dispW / s.imgViewTex.width;
                float sy = (float)dispH / s.imgViewTex.height;
                ImVec2 a(imgPos.x + s.roi.x * sx, imgPos.y + s.roi.y * sy);
                ImVec2 b(imgPos.x + (s.roi.x + s.roi.w) * sx, imgPos.y + (s.roi.y + s.roi.h) * sy);
                ImGui::GetWindowDrawList()->AddRect(
                    a,
                    b,
                    IM_COL32(0, 255, 0, 255),
                    /*rounding=*/0.f,
                    /*flags=*/0,
                    /*thickness=*/2.f);
            }

            if (showProj && !overlayMode)
            {
                ImGui::SameLine();
                float pAspect = (float)s.intensityProjTex.height / (float)s.intensityProjTex.width;
                int pDispW = (int)colW;
                int pDispH = (int)(colW * pAspect);
                if (pDispH > (int)avail.y)
                {
                    pDispH = (int)avail.y;
                    pDispW = (int)(avail.y / pAspect);
                }
                rlImGuiImageSize(&s.intensityProjTex, pDispW, pDispH);
            }
            ImGui::End();
        }

        rlImGuiEnd();
        EndDrawing();
    }

    s.imgViewStop = true;
    s.imgViewThread.join();
    if (s.rosThread.joinable())
        s.rosThread.join();
    if (s.imgViewTexValid)
        UnloadTexture(s.imgViewTex);
    if (s.intensityProjTexValid)
        UnloadTexture(s.intensityProjTex);
    if (s.maskTexValid)
        UnloadTexture(s.maskTex);

    s.cloud.unload();
    if (s.shaderOk)
        UnloadShader(s.shader);
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
