#include <imgui.h>
#include <imgui_internal.h>
#include <rlImGui.h>

#include <ImGuizmo.h>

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

#include "christmas_snow.h"
#include "lidar_odometry.h"
#include "lidar_odometry_utils.h"
#include "recording_source_factory.h"
#include "render_cache.h"
#include "trajectory_follow.h"

#include <Core/export_laz.h>
#include <Core/hash_utils.h>
#include <Core/pfd_wrapper.hpp>
#include <Core/processing_activity.h>
#include <Core/raylib_render.hpp>
#include <Core/raylib_utils.hpp>
#include <Core/registration_plane_feature.h>
#include <Core/session.h>
#include <RaylibWidgets/PlatformKeys.h>

#include "toml_io.h"
#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <mutex>
#include <spdlog/cfg/env.h>
#include <spdlog/spdlog.h>

#ifdef _WIN32
#include "resource.h"
#endif

///////////////////////////////////////////////////////////////////////////////////

// This is LiDAR odometry (step 1)
// This program calculates trajectory based on IMU and LiDAR data provided by MANDEYE mobile mapping system
// https://github.com/JanuszBedkowski/mandeye_controller The output is a session proving trajekctory and point clouds that can be  further
// processed by "multi_view_tls_registration" program.

std::string winTitle = std::string("Step 1 (Lidar odometry) ") + HDMAPPING_CONFIGURE_PROJECT_VERSION;

std::vector<std::string> infoLines = {
    "This program is first step in MANDEYE process.",
    "",
    "It results trajectory and point clouds as single session for 'multi_view_tls_registration_step_2' program.",
    "",
    "The camera follows the processing head smoothly by default.",
    "Orbit, zoom and pan keep the current pivot attached.",
    "Double left click explores around the nearest trajectory point on screen.",
    "Double right click returns smoothly to the processing head.",
    "During SLAM, exploration ends after the inactivity delay set in Progress.",
    "After SLAM, there is no automatic return; use double right click.",
    "F1 shows or hides this help. Controls / Help opens it during a run.",
    "",
    "Next step will be to load session.json file with 'multi_view_tls_registration_step_2' program."
};

// List only implemented controls; the same help is available during loading and processing.
static const std::vector<ShortcutEntry> appShortcuts = { { "Help", "F1", "Show / hide controls and help" },
                                                         { "Mouse", "Left drag", "Orbit around current pivot" },
                                                         { "", "Right drag", "Pan; keep pivot attached" },
                                                         { "", "Scroll", "Zoom; keep pivot attached" },
                                                         { "", "Shift + scroll", "Faster zoom in perspective view" },
                                                         { "", "Double left click", "Explore nearest trajectory point" },
                                                         { "", "Double right click", "Return to processing head" },
                                                         { "Camera", SHORTCUT_CTRL " + arrows", "Rotate camera" },
                                                         { "", "Shift + arrows", "Pan camera" },
                                                         { "", "F / B", "Front / back view" },
                                                         { "", "L / R", "Left / right view" },
                                                         { "", "T / U", "Top / bottom view" },
                                                         { "", "I", "Isometric view" },
                                                         { "", "Z", "Reset camera" },
                                                         { "", "Shift + Z", "Toggle Z lock in perspective view" },
                                                         { "Display", "O", "Toggle orthographic / perspective view" },
                                                         { "", "C", "Show / hide compass and ruler" },
                                                         { "", "X", "Show / hide axes" },
                                                         { "", "1-9", "Set point size" },
                                                         { "Data", SHORTCUT_CTRL " + O", "Load and process data when idle" },
                                                         { "Free exploration", "Shift + R", "Open rotation-center coordinates" },
                                                         { "", SHORTCUT_CTRL " + right/middle click", "Choose rotation center on Z=0" } };

namespace fs = std::filesystem;

bool is_settings_gui = false;
bool full_debug_messages = false;
NDT ndt;
bool show_reference_buckets_indoor = true;
bool show_reference_buckets_outdoor = false;
bool show_reference_points = false;
int dec_reference_points = 100;
bool show_initial_points = true;
bool show_trajectory = true;
bool show_trajectory_as_axes = false;
bool show_prediction_vectors = false;
bool show_hessian_ellipsoids = true; // all of the ones below
struct HessianEllipsoid
{
    const char* name;
    const char* hint;
    ImVec4 color;
    bool show = true;
};
HessianEllipsoid translation_ellipsoid{ "Translation",
                                        "Long along an axis: LiDAR holds the position weakly along it, e.g. along a corridor.",
                                        ImVec4(1.0f, 0.6f, 0.1f, 1.0f) };
HessianEllipsoid rotation_ellipsoid{ "Rotation",
                                     "Long along an axis: LiDAR holds the orientation weakly when turning about it (z: heading).",
                                     ImVec4(0.9f, 0.3f, 0.9f, 1.0f) };
HessianEllipsoid normals_ellipsoid{ "Normals",
                                    "Long along an axis: few matched surfaces face it. Describes the scene, not the optimizer.",
                                    ImVec4(0.2f, 0.8f, 1.0f, 1.0f) };
float hessian_ellipsoid_size = 0.3f; // [m], radius in the best constrained direction
bool intermediate_trajectory_prediction_axes = false;
bool show_covs_indoor = false;
bool show_covs_outdoor = false;
int dec_covs = 10;
bool simple_gui = true;

//! stationary_mode values, in StationaryMode order
const char* const kStationaryModeNames[] = { "off", "merge", "skip_map_update" };
const char* const kStationaryModeTooltip =
    "What to do with a stretch at rest (from the accelerometer) of at least the minimum duration:\n"
    "merge: one node with one fixed pose (no odometry, kept by consistency), added to the map once, one scan_lio_N;\n"
    "skip map update: odometry runs as usual, but the points stay out of the map.\n"
    "For handheld use: rest cannot be told from constant velocity or a steady turn about the vertical.\n"
    "Applies on the next run.";
bool step_1_done = false;
bool step_2_done = false;
bool step_3_done = false;
bool calculations_failed = false;
bool show_without_filtered_buckets = false;
bool show_normal_vectors_indoor = false;
bool show_normal_vectors_outdoor = false;
bool intensity_shading = true;

int lastPar = 1;

std::vector<WorkerData> worker_data;

ScanRenderer trajectory_renderer;
step1_render::TrajectoryCache trajectory_cache;
step1_render::PointCache initial_point_cache, reference_point_cache;
step1_render::BucketCache indoor_bucket_cache, outdoor_bucket_cache;
bool trajectory_points_dirty = true; // GUI-thread edits; worker changes are identified by the published snapshot

// Only display fields are copied; raw IMU, timestamps and point-cache paths stay with the worker.
std::mutex trajectory_preview_mutex;
std::shared_ptr<const std::vector<WorkerData>> trajectory_preview;
std::optional<Vector3> processing_head; // protected by trajectory_preview_mutex
std::optional<LidarHessian> lidar_hessian; // protected by trajectory_preview_mutex
step1_render::TrajectoryFollow trajectory_follow;

void publish_processing_head(const Eigen::Vector3d& position)
{
    const auto p = position.cast<float>().eval();
    if (!p.allFinite())
        return;
    std::scoped_lock lock(trajectory_preview_mutex);
    processing_head = Vector3{ p.x(), p.y(), p.z() };
}

void publish_lidar_hessian(const LidarHessian& hessian)
{
    std::scoped_lock lock(trajectory_preview_mutex);
    lidar_hessian = hessian;
}

void publish_trajectory_preview(const std::vector<WorkerData>& source, bool force)
{
    static auto last_update = std::chrono::steady_clock::time_point{}; // single producer, GUI only while the worker is stopped
    const auto now = std::chrono::steady_clock::now();
    if (!force && now - last_update < std::chrono::milliseconds(100))
        return;
    auto preview = std::make_shared<std::vector<WorkerData>>(source.size());
    for (size_t i = 0; i < source.size(); ++i)
    {
        (*preview)[i].intermediate_trajectory = source[i].intermediate_trajectory;
        (*preview)[i].intermediate_trajectory_prediction = source[i].intermediate_trajectory_prediction;
        (*preview)[i].imu_prediction_vector = source[i].imu_prediction_vector;
    }
    std::shared_ptr<const std::vector<WorkerData>> published = std::move(preview);
    {
        std::scoped_lock lock(trajectory_preview_mutex);
        trajectory_preview.swap(published);
    } // the previous snapshot is released outside the lock
    last_update = now;
}

std::string working_directory = "";
bool initial_transformation_gizmo = false;

float m_gizmo[] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

float x_displacement = 0.01;

int index_begin = -1;
int index_end = -1;
bool gizmo_stretch_interval = false;
Eigen::Affine3d stretch_gizmo_m = Eigen::Affine3d::Identity();

LidarOdometryParams params;
std::vector<std::string> csv_files;
std::vector<std::string> sn_files;
std::string imuSnToUse;
Session session;

std::vector<std::vector<Point3Di>> pointsPerFile;
Imu imu_data;
Trajectory trajectory;
std::atomic<bool> loRunning{ false };
std::atomic<bool> loComputing{ false }; // excludes loading and export
std::atomic<float> loProgress{ 0.0 };
std::atomic<bool> loPause{ false };
std::atomic<bool> loParked{ false }; //!< step 2 is waiting on loPause and touches no file (see compute_step_2)
std::atomic<bool> loQuitting{ false }; //!< quit confirmed mid-run: the run is paused, display() exits once it is parked or done
std::string pendingLoadFolder; // GUI-owned label; unchanged while the loading worker is running
std::atomic<double> loElapsedSeconds{ 0.0 };
std::atomic<double> loEstimatedTimeRemaining{ 0.0 };

fs::path outwd;
std::atomic<bool> loLoading{ false };
std::thread pipelineThread;
std::mutex completionMutex;
std::string completionMessage;
bool pipelinePending = false;
bool pendingCompute = true, pendingSave = true;
std::string pendingFolder;
void startPipeline(const std::string& folder, bool compute, bool save);
void openData(const std::string& folder = "", bool compute = true, bool save = true);
// What the next startPipeline() loads: a recording an options window already opened, or paths the kind opens in step1()
std::shared_ptr<RecordingSource> pending_recording;
std::shared_ptr<const RecordingSourceFactory> pending_kind;
std::vector<fs::path> pending_paths;
std::unique_ptr<RecordingSourceConfigUi> source_config_ui; //!< the open options window of a recording kind, if any
std::string source_open_error;
bool source_config_compute = true, source_config_save = true; //!< startPipeline arguments once the window opens the recording

//! Folder a recording given as paths is named after: the folder itself, or the folder of the first file.
static fs::path recording_folder(const std::vector<fs::path>& paths)
{
    if (paths.empty())
        return {};
    return fs::is_directory(paths.front()) ? paths.front() : paths.front().parent_path();
}

//! Progress bars of load_data: the IMU read, then the point chunks.
static void load_progress_gui()
{
    const auto progress = params.load_progress;
    if (!progress)
        return;
    const float imu = static_cast<float>(progress->imu.load());
    char text[64];
    std::snprintf(text, sizeof(text), "IMU data %.0f %%", imu * 100.0f);
    ImGui::ProgressBar(imu, ImVec2(400.0f, 0.0f), text);
    const size_t total = progress->chunks_total.load();
    if (total == 0)
        return;
    const size_t done = std::min(progress->chunks_done.load(), total);
    std::snprintf(text, sizeof(text), "Point clouds %zu / %zu", done, total);
    ImGui::ProgressBar(static_cast<float>(done) / static_cast<float>(total), ImVec2(400.0f, 0.0f), text);
}

static void resources_gui()
{
    if (!params.run_report || !ImGui::CollapsingHeader("Resources", ImGuiTreeNodeFlags_DefaultOpen))
        return;
    // OS queries run in the sampler; the GUI copies only the small aggregate snapshot.
    const auto live = params.run_report->live();
    ImGui::Text("Stage: %s | Total: %.1f s | Paused: %.1f s", live.label.c_str(), live.total, live.paused);
    auto memoryRow = [&](const char* key, const char* label)
    {
        auto it = live.memory.find(key);
        if (it == live.memory.end() || !it->second.current)
        {
            ImGui::Text("%s: N/A", label);
            return;
        }
        ImGui::Text(
            "%s: %.1f MiB | Peak sampled: %.1f MiB",
            label,
            *it->second.current / (1024 * 1024),
            it->second.maximum.value_or(0) / (1024 * 1024));
    };
    memoryRow("process_resident_bytes", "Application resident RAM");
    memoryRow("process_private_commit_bytes", "Application private commit");
    memoryRow("gpu_dedicated_bytes", "GPU dedicated (adapter sum)");
    memoryRow("gpu_shared_bytes", "GPU shared (adapter sum)");
    if (ImGui::TreeNode("GPU adapter detail"))
    {
        for (const auto& [name, metric] : live.memory)
            if (name.find("/luid_") != std::string::npos)
                memoryRow(name.c_str(), name.c_str());
        ImGui::TreePop();
    }
    memoryRow("system_available_ram_bytes", "System available RAM");
    memoryRow("system_commit_bytes", "System commit used");
    memoryRow("system_commit_limit_bytes", "System commit limit");
    for (const auto& volume : live.volumes)
    {
        std::string roles;
        for (const auto& role : volume.roles)
            roles += (roles.empty() ? "" : ", ") + role;
        if (volume.free.current)
            ImGui::Text(
                "%s free: %.2f GiB | Min sampled: %.2f GiB",
                volume.path.c_str(),
                *volume.free.current / (1024 * 1024 * 1024),
                volume.free.minimum.value_or(0) / (1024 * 1024 * 1024));
        else
            ImGui::Text("%s free: N/A", volume.path.c_str());
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", roles.c_str());
    }
    ImGui::Text(
        "Disk cache: %.1f MiB | Peak: %.1f MiB",
        static_cast<double>(live.cacheBytes) / (1024 * 1024),
        static_cast<double>(live.cachePeak) / (1024 * 1024));
    ImGui::TextDisabled("Commit is not physical pagefile usage. Peaks are sampled within this run.");
}

#if _WIN32
#define DEFAULT_PATH "C:\\"
#else
#define DEFAULT_PATH "~"
#endif

///////////////////////////////////////////////////////////////////////////////////

void set_lidar_odometry_default_params(LidarOdometryParams& params)
{
    params.decimation = 0.01;
    params.in_out_params_indoor.resolution_X = 0.1;
    params.in_out_params_indoor.resolution_Y = 0.1;
    params.in_out_params_indoor.resolution_Z = 0.1;

    params.in_out_params_outdoor.resolution_X = 0.3;
    params.in_out_params_outdoor.resolution_Y = 0.3;
    params.in_out_params_outdoor.resolution_Z = 0.3;

    params.filter_threshold_xy_inner = 0.3;
    params.filter_threshold_xy_outer = 70.0;
    params.threshould_output_filter = 0.3;

    params.use_robust_and_accurate_lidar_odometry = false;
    params.distance_bucket = 0.2;
    params.polar_angle_deg = 10.0;
    params.azimutal_angle_deg = 10.0;
    params.robust_and_accurate_lidar_odometry_iterations = 20;

    params.max_distance_lidar = 70.0;
    params.nr_iter = 1000;
    params.sliding_window_trajectory_length_threshold = 200;
    params.real_time_threshold_seconds = 10;
}

// Helper function to format time in human-readable format
std::string formatTime(double seconds)
{
    if (seconds < 0)
        return "Calculating...";

    int hours = static_cast<int>(seconds / 3600);
    int minutes = static_cast<int>((seconds - hours * 3600) / 60);
    int secs = static_cast<int>(seconds - hours * 3600 - minutes * 60);

    std::ostringstream oss;

    if (hours > 0)
    {
        oss << std::setw(2) << std::setfill('0') << hours << "h ";
    }
    if (minutes > 0 || hours > 0)
    {
        oss << std::setw(2) << std::setfill('0') << minutes << "m ";
    }

    oss << std::setw(2) << std::setfill('0') << secs << "s";

    return oss.str();
}

// Helper function to format estimated completion time
std::string formatCompletionTime(double remainingSeconds)
{
    if (remainingSeconds < 0)
        return "Calculating...";

    auto now = std::chrono::system_clock::now();
    auto estimatedCompletion = now + std::chrono::seconds(static_cast<int64_t>(remainingSeconds));
    auto completion_time_t = std::chrono::system_clock::to_time_t(estimatedCompletion);

    // Format as HH:MM:SS - Cross-platform time formatting
    struct tm completion_tm;
#ifdef _WIN32
    localtime_s(&completion_tm, &completion_time_t);
#else
    localtime_r(&completion_time_t, &completion_tm);
#endif

    char timeStr[32];
    strftime(timeStr, sizeof(timeStr), "%H:%M", &completion_tm);

    return std::string(timeStr);
}

#if 0
std::vector<std::vector<Point3Di>> get_batches_of_points(std::string laz_file, int point_count_threshold, conststd::vector<Point3Di>& prev_points)
{
    std::vector<std::vector<Point3Di>> res_points;
    std::vector<Point3Di> points = load_point_cloud(laz_file, false, 0, 10000, {});

    std::vector<Point3Di> tmp_points = prev_points;
    int counter = tmp_points.size();
    for (size_t i = 0; i < points.size(); i++)
    {
        counter++;
        tmp_points.push_back(points[i]);
        if (counter > point_count_threshold)
        {
            res_points.push_back(tmp_points);
            tmp_points.clear();
            counter = 0;
        }
    }

    if (tmp_points.size() > 0)
    {
        res_points.push_back(tmp_points);
    }
    return res_points;
}
#endif

void find_best_stretch(
    std::vector<Point3Di> points, std::vector<double> timestamps, std::vector<Eigen::Affine3d> poses, std::string fn1, std::string fn2)
{
    for (size_t i = 0; i < points.size(); i++)
    {
        auto lower = std::lower_bound(timestamps.begin(), timestamps.end(), points[i].timestamp);
        points[i].index_pose = std::distance(timestamps.begin(), lower);
    }

    std::set<int> indexes;

    for (size_t i = 0; i < points.size(); i++)
    {
        indexes.insert(points[i].index_pose);
    }
    // build trajectory
    std::vector<Eigen::Affine3d> trajectory;
    std::vector<double> ts;

    for (auto& s : indexes)
    {
        trajectory.push_back(poses[s]);
        ts.push_back(timestamps[s]);
    }

    std::cout << "trajectory.size() " << trajectory.size() << std::endl;
    // Sleep(2000);

    std::vector<Point3Di> points_reindexed = points;
    for (size_t i = 0; i < points_reindexed.size(); i++)
    {
        points_reindexed[i].index_pose = get_index_in_set(indexes, points[i].index_pose);
    }
    ///
    std::vector<Eigen::Affine3d> best_trajectory = trajectory;
    uint64_t min_buckets = ULLONG_MAX;

    for (double x = 0.0; x < 0.2; x += 0.0005)
    {
        std::vector<Eigen::Affine3d> trajectory_stretched;

        Eigen::Affine3d m_x_offset = Eigen::Affine3d::Identity();
        m_x_offset(0, 3) = x;

        Eigen::Affine3d m = trajectory[0];
        trajectory_stretched.push_back(m);
        for (size_t i = 1; i < trajectory.size(); i++)
        {
            Eigen::Affine3d m_update = trajectory[i - 1].inverse() * trajectory[i] * (m_x_offset);
            m = m * m_update;
            trajectory_stretched.push_back(m);
        }

        NDT::GridParameters rgd_params;
        rgd_params.resolution_X = 0.3;
        rgd_params.resolution_Y = 0.3;
        rgd_params.resolution_Z = 0.3;
        NDTBucketMapType my_buckets;

        std::vector<Point3Di> points_global = points_reindexed;

        std::vector<Point3Di> points_global2;

        for (auto& p : points_global)
        {
            if (p.point.z() > 0)
            {
                p.point = trajectory_stretched[p.index_pose] * p.point;
                points_global2.push_back(p);
                // if (p.point.norm() > 6 && p.point.norm() < 15)
                //{
                // points_global.push_back(p);
                // }
            }
        }
        std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);

        update_rgd(rgd_params, my_buckets, points_global2, trajectory_stretched[0].translation());

        std::cout << "number of buckets [" << x << "]: " << my_buckets.size() << std::endl;
        if (my_buckets.size() < min_buckets)
        {
            min_buckets = my_buckets.size();
            best_trajectory = trajectory_stretched;
        }
    }

    std::map<double, Eigen::Matrix4d> trajectory_for_interpolation;
    for (size_t i = 0; i < best_trajectory.size(); i++)
    {
        trajectory_for_interpolation[ts[i]] = best_trajectory[i].matrix();
    }

    std::vector<Eigen::Vector3d> pointcloud_global;
    std::vector<unsigned short> intensity;
    std::vector<double> timestamps_;
    for (const auto& p : points_reindexed)
    {
        Eigen::Matrix4d pose = getInterpolatedPose(trajectory_for_interpolation, p.timestamp);
        Eigen::Affine3d b;
        b.matrix() = pose;
        Eigen::Vector3d vec = b * p.point;
        pointcloud_global.push_back(vec);
        intensity.push_back(p.intensity);
        timestamps_.push_back(p.timestamp);
    }

    std::cout << "saving file: " << fn1 << std::endl;
    exportLaz(fn1, pointcloud_global, intensity, timestamps_);

    pointcloud_global.clear();
    for (const auto& p : points_reindexed)
    {
        Eigen::Vector3d vec = trajectory[p.index_pose] * p.point;
        pointcloud_global.push_back(vec);
    }
    exportLaz(fn2, pointcloud_global, intensity, timestamps_);
}

#if 0
void alternative_approach()
{
    int point_count_threshold = 10000;

    std::cout << "aternative_approach" << std::endl;

    std::vector<std::string> input_file_names;
    input_file_names = mandeye::fd::OpenFileDialog("Load las files", {}, true);
    std::sort(std::begin(input_file_names), std::end(input_file_names));

    std::vector<std::string> csv_files;
    std::vector<std::string> laz_files;
    std::for_each(std::begin(input_file_names), std::end(input_file_names), [&](const std::string& fileName)
        {
            if (fileName.ends_with(".laz") || fileName.ends_with(".las"))
            {
                laz_files.push_back(fileName);
            }
            if (fileName.ends_with(".csv"))
            {
                csv_files.push_back(fileName);
            } });

            std::cout << "imu files: " << std::endl;
            for (const auto& fn : csv_files)
            {
                std::cout << fn << std::endl;
            }

            std::cout << "loading imu" << std::endl;
            Imu imu_data;

            std::for_each(std::begin(csv_files), std::end(csv_files), [&imu_data](const std::string& fn)
                {
                    auto imu = load_imu(fn.c_str(), 0);
                    std::cout << fn << std::endl;
                    imu_data.insert(std::end(imu_data), std::begin(imu), std::end(imu)); });

            std::map<double, Eigen::Matrix4d> trajectory;
            int counter = 1;
            const float RAD_TO_DEG = 180.0f / static_cast<float>(M_PI);

            if (params.use_vqf)
            {
                double avg_dt = 1.0 / 200.0;
                if (imu_data.size() >= 2)
                {
                    double t0 = std::get<0>(imu_data.front()).first;
                    double t1 = std::get<0>(imu_data.back()).first;
                    if (t1 > t0)
                        avg_dt = (t1 - t0) / static_cast<double>(imu_data.size() - 1);
                }

                VQFParams vqf_params = buildVQFParams(params);
                VQF vqf(vqf_params, avg_dt);

                for (const auto& [timestamp_pair, gyr, acc] : imu_data)
                {
                    const double g = 9.80665;
                    vqf_real_t gyr_vqf[3] = { static_cast<double>(gyr.x()), static_cast<double>(gyr.y()), static_cast<double>(gyr.z()) };
                    vqf_real_t acc_vqf[3] = { static_cast<double>(acc.x()) * g, static_cast<double>(acc.y()) * g, static_cast<double>(acc.z()) * g };

                    vqf.update(gyr_vqf, acc_vqf);

                    vqf_real_t quat[4];
                    if (params.vqf_useMagnetometer)
                        vqf.getQuat9D(quat);
                    else
                        vqf.getQuat6D(quat);
                    Eigen::Quaterniond d(quat[0], quat[1], quat[2], quat[3]);
                    Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
                    t.rotate(d);
                    trajectory[timestamp_pair.first] = t.matrix();
                    counter++;
                    if (counter % 100 == 0)
                    {
                        Eigen::Vector3d euler = d.toRotationMatrix().eulerAngles(0, 1, 2) * (180.0 / M_PI);
                        std::cout << "Roll " << euler.x() << ", Pitch " << euler.y() << ", Yaw " << euler.z() << " [" << counter << " of " << imu_data.size() << "]" << std::endl;
                    }
                }
            }
            else
            {
                FusionAhrs ahrs;
                FusionAhrsInitialise(&ahrs);
                if (params.fusionConventionNwu) ahrs.settings.convention = FusionConventionNwu;
                else if (params.fusionConventionEnu) ahrs.settings.convention = FusionConventionEnu;
                else if (params.fusionConventionNed) ahrs.settings.convention = FusionConventionNed;
                ahrs.settings.gain = params.fusion_gain;

                bool first = true;
                double last_ts = 0.0;

                for (const auto& [timestamp_pair, gyr, acc] : imu_data)
                {
                    const FusionVector gyroscope = { static_cast<float>(gyr.x() * RAD_TO_DEG),
                                                     static_cast<float>(gyr.y() * RAD_TO_DEG),
                                                     static_cast<float>(gyr.z() * RAD_TO_DEG) };
                    const FusionVector accelerometer = { acc.x(), acc.y(), acc.z() };

                    if (first)
                    {
                        FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, 1.0f / 200.0f);
                        first = false;
                    }
                    else
                    {
                        float ts_diff = static_cast<float>(timestamp_pair.first - last_ts);
                        if (ts_diff < 0.01f)
                            FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, ts_diff);
                        else
                            FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, 1.0f / 200.0f);
                    }
                    last_ts = timestamp_pair.first;

                    FusionQuaternion quat = FusionAhrsGetQuaternion(&ahrs);
                    Eigen::Quaterniond d{ quat.element.w, quat.element.x, quat.element.y, quat.element.z };
                    Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
                    t.rotate(d);
                    trajectory[timestamp_pair.first] = t.matrix();
                    counter++;
                    if (counter % 100 == 0)
                    {
                        const FusionEuler euler = FusionQuaternionToEuler(quat);
                        std::cout << "Roll " << euler.angle.roll << ", Pitch " << euler.angle.pitch << ", Yaw " << euler.angle.yaw
                                  << " [" << counter << " of " << imu_data.size() << "]" << std::endl;
                    }
                }
            }

            ///////////////////////////////////////////////////////////////////////////////
            std::cout << "point cloud file names" << std::endl;
            for (const auto& fn : laz_files)
            {
                std::cout << fn << std::endl;
            }

            std::vector<Point3Di> prev_points;
            std::vector<std::vector<Point3Di>> all_points;
            std::vector<std::vector<Point3Di>> tmp_points = get_batches_of_points(laz_files[0], point_count_threshold, prev_points);

            for (size_t i = 0; i < tmp_points.size() - 1; i++)
            {
                all_points.push_back(tmp_points[i]);
            }

            for (size_t i = 1; i < laz_files.size(); i++)
            {
                prev_points = tmp_points[tmp_points.size() - 1];
                tmp_points = get_batches_of_points(laz_files[i], point_count_threshold, prev_points);
                for (size_t j = 0; j < tmp_points.size() - 1; j++)
                {
                    all_points.push_back(tmp_points[j]);
                }
            }

            //////////
            std::vector<double> timestamps;
            std::vector<Eigen::Affine3d> poses;
            for (const auto& t : trajectory)
            {
                timestamps.push_back(t.first);
                Eigen::Affine3d m;
                m.matrix() = t.second;
                poses.push_back(m);
            }

            for (size_t i = 0; i < all_points.size(); i++)
            {
                std::cout << all_points[i].size() << std::endl;
                std::string fn1 = "C:/data/tmp/" + std::to_string(i) + "_best.laz";
                std::string fn2 = "C:/data/tmp/" + std::to_string(i) + "_original.laz";

                find_best_stretch(all_points[i], timestamps, poses, fn1, fn2);
            }
}
#endif

Eigen::Vector3d GLWidgetGetOGLPos(int x, int y, const ObservationPicking& observation_picking)
{
    const auto laser_beam = GetLaserBeam(x, y);

    RegistrationPlaneFeature::Plane pl;

    pl.a = 0;
    pl.b = 0;
    pl.c = 1;
    pl.d = -observation_picking.picking_plane_height;

    Eigen::Vector3d pos = rayIntersection(laser_beam, pl);

    std::cout << "intersection: " << pos.x() << " " << pos.y() << " " << pos.z() << std::endl;

    return pos;
}

void step1(const std::string& input_folder_name, const std::atomic<bool>& loPause)
{
    trajectory_points_dirty = true;
    // a recording opened by an options window, or the paths its kind opens here
    std::shared_ptr<RecordingSource> recording = std::exchange(pending_recording, nullptr);
    const auto kind = std::exchange(pending_kind, nullptr);
    const auto paths = std::exchange(pending_paths, {});

    std::cout << "Selected recording: '" << input_folder_name << "'" << std::endl;
    check_output_folders(input_folder_name, params.session_cache_choice); // before anything is loaded

    std::string error;
    if (!recording && kind)
    {
        RunReport::Scope discovery(params.run_report.get(), RunReport::Stage::Loading);
        std::cout << "Opening as " << kind->name() << std::endl;
        recording = kind->open(paths, error);
        discovery.finish();
    }

    bool loaded = false;
    if (recording)
    {
        InputFileSpans spans;
        loaded = load_data(recording, params, pointsPerFile, imu_data, spans);
        if (loaded)
            working_directory = recording->workingDirectory().string();
    }
    if (loaded)
    {
        calculate_trajectory(trajectory, imu_data, params, full_debug_messages);
        if (compute_step_1(pointsPerFile, params, trajectory, worker_data, loPause))
        {
            release_raw_clouds(pointsPerFile, params); // nothing after step 1 reads them
            step_1_done = true;
            publish_trajectory_preview(worker_data, true);
        }
        else
            std::cerr << "Lidar odometry step 1 failed (see the messages above)" << std::endl;
    }
    else
    {
        std::string message_info = "Problem with loading data from '" + input_folder_name + "'" + (error.empty() ? "" : ": " + error) +
            ". Program will close once You click OK!!!";
        std::cout << message_info << std::endl;
        throw std::runtime_error("Input data loading failed: " + input_folder_name + (error.empty() ? "" : ": " + error));
    }
}

void step2(const std::atomic<bool>& loPause)
{
    double ts_failure = 0.0;
    const bool success = compute_step_2(worker_data, params, ts_failure, loProgress, loPause, full_debug_messages, loParked);
    publish_trajectory_preview(worker_data, true);
    if (success)
        step_2_done = true;
    else
    {
        for (size_t fileNo = 0; fileNo < csv_files.size(); fileNo++)
        {
            const std::string& imufn = csv_files.at(fileNo);
            const std::string snFn = (fileNo >= sn_files.size()) ? ("") : (sn_files.at(fileNo));
            const auto idToSn = MLvxCalib::GetIdToSnMapping(snFn);
            // GetId of Imu to use
            int imuNumberToUse = MLvxCalib::GetImuIdToUse(idToSn, imuSnToUse);
            auto imu = load_imu(imufn.c_str(), imuNumberToUse);

            if (imu.size() > 0)
            {
                if (std::get<0>(imu[imu.size() - 1]).first > ts_failure)
                    break;
            }
            std::cout << "file: '" << imufn << "' [OK]" << std::endl;
        }
        calculations_failed = true;
    }
}

// A LAZ export that found a node cache file it cannot read: no file was written; tell the user and the run report.
static void export_failed(const std::string& title, const std::string& error)
{
    if (params.run_report)
    {
        params.run_report->fail(error);
        if (!params.run_report->updateReports())
            std::cerr << "Could not update results report after failed export\n";
    }
    pfd::message(title, "File not written:\n" + error, pfd::choice::ok, pfd::icon::error).result();
}

void settings_gui()
{
    if (ImGui::Begin("Settings", &is_settings_gui))
    {
        ImGui::Checkbox("simple_gui", &simple_gui);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Show even more parameters");

        ImGui::NewLine();

        if (!loRunning)
        {
            // TaitBryanPose motion_model_correction;
            ImGui::Text("motion_model_correction [deg]:");
            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("om, rotation via X", &params.motion_model_correction.om);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(omText);
            ImGui::InputDouble("fi, rotation via Y", &params.motion_model_correction.fi);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(fiText);
            ImGui::InputDouble("ka, rotation via Z", &params.motion_model_correction.ka);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(kaText);
            ImGui::PopItemWidth();

            if (ImGui::Button("Set example"))
            {
                params.motion_model_correction.om = 0.0;
                params.motion_model_correction.fi = 0.05;
                params.motion_model_correction.ka = 0.0;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("motion_model_corrections for LiDAR X-axis (forward direction)");

            ImGui::NewLine();

            ImGui::Text("lidar_odometry_motion_model sigmas [m] / [deg]:");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("position/rotational uncertainties");

            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("x_1", &params.lidar_odometry_motion_model_x_1_sigma_m, 0.0, 0.0, "%.4f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(xText);
            ImGui::SameLine();
            ImGui::InputDouble("om_1", &params.lidar_odometry_motion_model_om_1_sigma_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(omText);

            ImGui::InputDouble("y_1", &params.lidar_odometry_motion_model_y_1_sigma_m, 0.0, 0.0, "%.4f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(yText);
            ImGui::SameLine();
            ImGui::InputDouble("fi_1", &params.lidar_odometry_motion_model_fi_1_sigma_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(fiText);

            ImGui::InputDouble("z_1", &params.lidar_odometry_motion_model_z_1_sigma_m, 0.0, 0.0, "%.4f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(zText);
            ImGui::SameLine();
            ImGui::InputDouble("ka_1", &params.lidar_odometry_motion_model_ka_1_sigma_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(kaText);

            ImGui::PopItemWidth();

            ImGui::Text("lidar_odometry_motion_model_fix_origin sigmas [m] / [deg]:");

            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("x_1##o", &params.lidar_odometry_motion_model_fix_origin_x_1_sigma_m);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(xText);
            ImGui::SameLine();
            ImGui::InputDouble("om_1##o", &params.lidar_odometry_motion_model_fix_origin_om_1_sigma_deg);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(omText);

            ImGui::InputDouble("y_1##o", &params.lidar_odometry_motion_model_fix_origin_y_1_sigma_m);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(yText);
            ImGui::SameLine();
            ImGui::InputDouble("fi_1##o", &params.lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(fiText);

            ImGui::InputDouble("z_1##o", &params.lidar_odometry_motion_model_fix_origin_z_1_sigma_m);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(zText);
            ImGui::SameLine();
            ImGui::InputDouble("ka_1##o", &params.lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(kaText);

            ImGui::PopItemWidth();
        }

        ImGui::NewLine();

        if (!simple_gui)
        {
            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            ImGui::InputInt("Threshold nr poses", &params.threshold_nr_poses);
            if (params.threshold_nr_poses < 1)
            {
                params.threshold_nr_poses = 1;
            }

            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("IMU target rate [Hz]", &params.imu_target_rate_hz, 0.0, 0.0, "%.1f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "> 0: average the IMU samples to this rate during load (one trajectory node per sample),\n"
                    "e.g. 207 for the 1451 Hz Murata IMU; -1: use every sample. Applies on Load data.");

            double imu_offset[4] = { params.imu_offset_qw, params.imu_offset_qx, params.imu_offset_qy, params.imu_offset_qz };
            ImGui::SetNextItemWidth(ImGuiNumberWidth * 2);
            if (ImGui::InputScalarN("IMU offset quaternion (w x y z)", ImGuiDataType_Double, imu_offset, 4, nullptr, nullptr, "%.4f"))
            {
                params.imu_offset_qw = imu_offset[0];
                params.imu_offset_qx = imu_offset[1];
                params.imu_offset_qy = imu_offset[2];
                params.imu_offset_qz = imu_offset[3];
            }

            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "rotation from the IMU frame to the lidar frame applied to the IMU readings during load,\n"
                    "e.g. 0.7071 0 0 0.7071 for an IMU turned +90 deg about z; 1 0 0 0: unchanged. Applies on Load data.");

            {
                int mode = static_cast<int>(parse_stationary_mode(params.stationary_mode));
                ImGui::SetNextItemWidth(ImGuiNumberWidth * 2);
                if (ImGui::Combo("Stationary segments", &mode, "off\0merge\0skip map update\0"))
                    params.stationary_mode = kStationaryModeNames[mode];
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("%s", kStationaryModeTooltip);
            }
            if (parse_stationary_mode(params.stationary_mode) != StationaryMode::Off)
            {
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("Minimum stationary duration [s]", &params.stationary_min_duration, 0.0, 0.0, "%.1f");
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("Rest min time [s]", &params.stationary_rest_min_t, 0.0, 0.0, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("time the accelerometer must stay below its threshold before rest is detected");
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("Rest acc threshold [m/s^2]", &params.stationary_rest_th_acc, 0.0, 0.0, "%.2f");
            }
#if WITH_GUI == 1
            ImGui::SeparatorText("LiDAR frame mounting");
            ImGui::Checkbox("Auto (estimate from initial rest)##angle_frame_auto", &params.angle_frame_auto);
            if (params.angle_frame_auto)
            {
                ImGui::BeginDisabled();
                ImGui::InputDouble("Frame roll##angle_frame_roll", &params.angle_frame_roll_deg, 0.0, 0.0, "%.2f");
                ImGui::InputDouble("Frame pitch##angle_frame_pitch", &params.angle_frame_pitch_deg, 0.0, 0.0, "%.2f");
                ImGui::EndDisabled();
                ImGui::InputDouble("Rest window [s]##angle_frame_auto_rest", &params.angle_frame_auto_rest_s, 0.5, 1.0, "%.1f");
                ImGui::InputInt("Min rest samples##angle_frame_auto_min", &params.angle_frame_auto_min_samples);
                ImGui::TextDisabled("roll/pitch are estimated from the accelerometer of the first rest window");
            }
            else
            {
                ImGui::InputDouble("Frame roll##angle_frame_roll", &params.angle_frame_roll_deg, 0.1, 1.0, "%.2f");
                ImGui::InputDouble("Frame pitch##angle_frame_pitch", &params.angle_frame_pitch_deg, 0.1, 1.0, "%.2f");
            }
#endif

            ImGui::NewLine();
        }

        // ImGui::Checkbox("show_all_points", &show_all_points);

        if (calculations_failed)
        {
            ImGui::Text("CALCULATIONS FAILED... please read information in console");
            ImGui::End();
            return;
        }

        ImGui::Checkbox("Skip first file", &params.skip_first_file);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("drop the points of the first LAZ file during load (its IMU data is kept)");

        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::InputDouble("Filter threshold XY inner [m]", &params.filter_threshold_xy_inner, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("all local points inside lidar xy_circle radius will be removed during load");
            ImGui::Text("Minimum value is given by Lidar's specs (Close Proximity Blind Zone)");
            ImGui::Text("Value can be higher to filter out close range permanent obstacles");
            ImGui::Text("e.g.: 0.1[m] for Livox Mid-360");
            ImGui::EndTooltip();
        }
        ImGui::InputDouble("Filter threshold XY outer [m]", &params.filter_threshold_xy_outer, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("all local points outside lidar xy_circle radius will be removed during load");
            ImGui::Text("Maximum value is given by Lidar's specs (Detection Range)");
            ImGui::Text("Value can be lower to adapt for different reflectivity or real world contrains");
            ImGui::Text("e.g.: 70[m] @ 80%% reflectivity for Livox Mid-360");
            ImGui::EndTooltip();
        }
        ImGui::InputDouble("Threshold output filter [m]", &params.threshould_output_filter, 0.0, 0.0, "%.3f");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("all local points inside lidar xy_circle radius will be removed during save");
        ImGui::PopItemWidth();

        if (!simple_gui)
        {
            ImGui::NewLine();
            ImGui::Text("NDT bucket size (inner/outer)");
            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("##x", &params.in_out_params_indoor.resolution_X, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(xText);
            if (params.in_out_params_indoor.resolution_X < 0.01)
            {
                params.in_out_params_indoor.resolution_X = 0.01;
            }
            ImGui::SameLine();
            ImGui::InputDouble("X##ndt", &params.in_out_params_outdoor.resolution_X, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(xText);
            if (params.in_out_params_outdoor.resolution_X < 0.01)
            {
                params.in_out_params_outdoor.resolution_X = 0.01;
            }

            ImGui::InputDouble("##y", &params.in_out_params_indoor.resolution_Y, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(yText);
            if (params.in_out_params_indoor.resolution_Y < 0.01)
            {
                params.in_out_params_indoor.resolution_Y = 0.01;
            }
            ImGui::SameLine();
            ImGui::InputDouble("Y##ndt", &params.in_out_params_outdoor.resolution_Y, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(yText);
            if (params.in_out_params_outdoor.resolution_Y < 0.01)
            {
                params.in_out_params_outdoor.resolution_Y = 0.01;
            }

            ImGui::InputDouble("##z", &params.in_out_params_indoor.resolution_Z, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(zText);
            if (params.in_out_params_indoor.resolution_Z < 0.01)
            {
                params.in_out_params_indoor.resolution_Z = 0.01;
            }
            ImGui::SameLine();
            ImGui::InputDouble("Z##ndt", &params.in_out_params_outdoor.resolution_Z, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(zText);
            if (params.in_out_params_outdoor.resolution_Z < 0.01)
            {
                params.in_out_params_outdoor.resolution_Z = 0.01;
            }

            ImGui::NewLine();

            ImGui::InputDouble("Downsampling", &params.decimation, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Larger value of downsampling better performance, but worse accuracy");

            ImGui::InputDouble("Max distance of processed points [m]", &params.max_distance_lidar, 0.0, 0.0, "%.2f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Local LiDAR coordinates");

            ImGui::InputInt("Number of iterations", &params.nr_iter);
            ImGui::InputDouble(
                "Sliding window trajectory length threshold [m]", &params.sliding_window_trajectory_length_threshold, 0.0, 0.0, "%.2f");
            ImGui::InputInt("Threshold initial points", &params.threshold_initial_points);

            ImGui::NewLine();

            // AHRS type selection
            ImGui::Checkbox("Use VQF (instead of Fusion/Madgwick)", &params.use_vqf);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Unchecked = Fusion (Madgwick complementary filter, default)\nChecked = VQF (Versatile Quaternion-based Filter)");

            if (!params.use_vqf)
            {
                // Fusion-specific parameters
                static int fusionConvention; // 0=NWU, 1=ENU, 2=NED
                if (fusionConvention < 0 || fusionConvention > 2)
                    fusionConvention = 0;

                ImGui::Text("Fusion convention: ");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Coordinate system conventions for sensor fusion defining how the axes are oriented relative to world frame");

                ImGui::SameLine();
                ImGui::RadioButton("NWU", &fusionConvention, 0);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("North West Up");
                ImGui::SameLine();
                ImGui::RadioButton("ENU", &fusionConvention, 1);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("East North Up");
                ImGui::SameLine();
                ImGui::RadioButton("NED", &fusionConvention, 2);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("North East Down");

                params.fusionConventionNwu = (fusionConvention == 0);
                params.fusionConventionEnu = (fusionConvention == 1);
                params.fusionConventionNed = (fusionConvention == 2);

                ImGui::InputDouble("Fusion gain", &params.fusion_gain, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Complementary filter gain (0-1). Higher = more accelerometer trust.");
            }

            ImGui::NewLine();

            ImGui::Checkbox("Use motion from previous step", &params.use_motion_from_previous_step);
            ImGui::Checkbox("Lidar-only odometry (no IMU)", &params.lidar_only_odometry);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Predict each window's rotation and translation from the previous one (constant velocity) instead of from "
                    "the IMU. For recordings without a usable IMU, e.g. a synthetic stationary one.");
            ImGui::Checkbox("Uniform point timestamps", &params.use_uniform_point_timestamps);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "On: overwrite each window's point timestamps with evenly spaced times between its first and last node.\n"
                    "Off: keep the lidar's own timestamps, better when its point rate is uneven (e.g. Hesai no-return sectors).");
            ImGui::Checkbox("Use IMU preintegration", &params.use_imu_preintegration);
            if (params.use_imu_preintegration)
            {
                const char* methods[] = { "Euler, no gravity comp., SM velocity",      "Trapezoidal, no gravity comp., SM velocity",
                                          "Euler, gravity comp., SM velocity",         "Trapezoidal, gravity comp., SM velocity",
                                          "Kalman, gravity comp., SM velocity",        "Euler, gravity comp., AHRS velocity",
                                          "Trapezoidal, gravity comp., AHRS velocity", "Kalman, gravity comp., AHRS velocity" };
                ImGui::Combo("IMU preintegration method", &params.imu_preintegration_method, methods, IM_ARRAYSIZE(methods));
            }
            if (params.use_vqf)
            {
                ImGui::InputDouble("VQF tauAcc [s]", &params.vqf_tauAcc, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                {
                    ImGui::BeginTooltip();
                    ImGui::Text("VQF accelerometer time constant (tauAcc) in seconds.");
                    ImGui::Text("Controls how strongly accelerometer corrects the gyroscope-based orientation.");
                    ImGui::Text("Higher = more gyro trust (stable but may drift). Lower = more acc trust (noisy but no drift).");
                    ImGui::EndTooltip();
                }

                if (ImGui::TreeNode("VQF Gyro Bias Estimation"))
                {
                    ImGui::Checkbox("Motion bias estimation", &params.vqf_motionBiasEstEnabled);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Enables gyroscope bias estimation during motion phases,\nbased on the inclination correction only (without "
                            "magnetometer).");

                    if (params.vqf_motionBiasEstEnabled)
                    {
                        ImGui::InputDouble("Bias sigma motion [deg/s]", &params.vqf_biasSigmaMotion, 0.0, 0.0, "%.4f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Std dev of converged bias estimation uncertainty during motion.\nDetermines trust on motion bias "
                                "estimation "
                                "updates.\nSmall value leads to fast convergence. Default: 0.1");
                        ImGui::InputDouble("Bias vertical forgetting", &params.vqf_biasVerticalForgettingFactor, 0.0, 0.0, "%.6f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Forgetting factor for unobservable bias in vertical direction during motion.\nGyro bias is not observable "
                                "vertically without magnetometer.\nRelative weight of artificial zero measurement ensuring\nbias estimate "
                                "decays to zero. Default: 0.0001");
                    }

                    ImGui::InputDouble("Bias sigma init [deg/s]", &params.vqf_biasSigmaInit, 0.0, 0.0, "%.3f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("Std dev of the initial bias estimation uncertainty. Default: 0.5 deg/s");
                    ImGui::InputDouble("Bias forgetting time [s]", &params.vqf_biasForgettingTime, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Time in which bias estimation uncertainty increases from 0 to 0.1 deg/s.\nDetermines the system noise assumed "
                            "by "
                            "the Kalman filter. Default: 100.0");
                    ImGui::InputDouble("Bias clip [deg/s]", &params.vqf_biasClip, 0.0, 0.0, "%.2f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Maximum expected gyroscope bias.\nUsed to clip bias estimate and measurement error in update step.\nAlso used "
                            "by "
                            "rest detection to not regard large constant angular rate as rest.\nDefault: 2.0");

                    ImGui::Checkbox("Rest bias estimation", &params.vqf_restBiasEstEnabled);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Enables rest detection and gyroscope bias estimation during rest phases.\nDuring rest, gyro bias is estimated "
                            "from low-pass filtered gyro readings.");

                    if (params.vqf_restBiasEstEnabled)
                    {
                        ImGui::InputDouble("Bias sigma rest [deg/s]", &params.vqf_biasSigmaRest, 0.0, 0.0, "%.4f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Std dev of converged bias estimation uncertainty during rest.\nDetermines trust on rest bias estimation "
                                "updates.\nSmall value leads to fast convergence. Default: 0.03");
                        ImGui::InputDouble("Rest min time [s]", &params.vqf_restMinT, 0.0, 0.0, "%.2f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Time threshold for rest detection.\nRest is detected when measurements have been close to\nthe low-pass "
                                "filtered reference for the given time. Default: 1.5");
                        ImGui::InputDouble("Rest filter tau [s]", &params.vqf_restFilterTau, 0.0, 0.0, "%.2f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Time constant for the second-order Butterworth low-pass filter\nused to obtain the reference for rest "
                                "detection. Default: 0.5");
                        ImGui::InputDouble("Rest threshold gyro [deg/s]", &params.vqf_restThGyr, 0.0, 0.0, "%.2f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Angular velocity threshold for rest detection.\nDeviation norm between measurement and reference must be "
                                "below threshold.\nEach component must also be below biasClip. Default: 2.0");
                        ImGui::InputDouble("Rest threshold acc [m/s2]", &params.vqf_restThAcc, 0.0, 0.0, "%.2f");
                        if (ImGui::IsItemHovered())
                            ImGui::SetTooltip(
                                "Acceleration threshold for rest detection.\nDeviation norm between measurement and reference must be "
                                "below threshold.\nDefault: 0.5");
                    }

                    ImGui::TreePop();
                }

                ImGui::Checkbox("Use magnetometer", &params.vqf_useMagnetometer);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Enable 9D mode (gyro+acc+mag) for absolute heading correction.\nDefault: off (6D mode, gyro+acc only, heading "
                        "from "
                        "gyro integration).");

                if (params.vqf_useMagnetometer && ImGui::TreeNode("VQF Magnetometer"))
                {
                    ImGui::InputDouble("tauMag [s]", &params.vqf_tauMag, 0.0, 0.0, "%.2f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Time constant for magnetometer update.\nSmall values imply trust on magnetometer, large values trust on "
                            "gyroscope.\nCorresponds to cutoff frequency of first-order LP filter\nfor heading correction. Default: 9.0");
                    ImGui::Checkbox("Mag disturbance rejection", &params.vqf_magDistRejectionEnabled);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Enables magnetic disturbance detection and rejection.\nFor short disturbances, mag correction is fully "
                            "disabled.\nFor long disturbances (>magMaxRejectionTime), correction uses\nincreased time constant "
                            "(magRejectionFactor).");
                    ImGui::InputDouble("Mag current tau [s]", &params.vqf_magCurrentTau, 0.0, 0.0, "%.3f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Time constant for current norm/dip value in disturbance detection.\nFast LP filter for robustness with noisy "
                            "or "
                            "async mag measurements.\nSet to -1 to disable. Default: 0.05");
                    ImGui::InputDouble("Mag ref tau [s]", &params.vqf_magRefTau, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Time constant for adjustment of the magnetic field reference.\nAllows reference to converge to observed "
                            "undisturbed field. Default: 20.0");
                    ImGui::InputDouble("Mag norm threshold", &params.vqf_magNormTh, 0.0, 0.0, "%.3f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Relative threshold for magnetic field strength for disturbance detection.\nRelative to the reference norm. "
                            "Default: 0.1 (10%%)");
                    ImGui::InputDouble("Mag dip threshold [deg]", &params.vqf_magDipTh, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("Threshold for the magnetic field dip angle for disturbance detection. Default: 10.0");
                    ImGui::InputDouble("Mag new time [s]", &params.vqf_magNewTime, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Duration after which to accept a different homogeneous magnetic field.\nNew reference accepted when within "
                            "magNormTh and magDipTh for this time.\nOnly phases with sufficient movement (magNewMinGyr) count. Default: "
                            "20.0");
                    ImGui::InputDouble("Mag new first time [s]", &params.vqf_magNewFirstTime, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Duration after which to accept a homogeneous magnetic field for the first time.\nUsed instead of magNewTime "
                            "when "
                            "no current estimate exists,\nto allow faster initial reference acquisition. Default: 5.0");
                    ImGui::InputDouble("Mag new min gyro [deg/s]", &params.vqf_magNewMinGyr, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Minimum angular velocity needed to count time for new mag field acceptance.\nPeriods with angular velocity "
                            "norm "
                            "below this threshold\ndo not count towards magNewTime. Default: 20.0");
                    ImGui::InputDouble("Mag min undisturbed [s]", &params.vqf_magMinUndisturbedTime, 0.0, 0.0, "%.2f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Minimum duration within thresholds after which to regard\nthe field as undisturbed again. Default: 0.5");
                    ImGui::InputDouble("Mag max rejection [s]", &params.vqf_magMaxRejectionTime, 0.0, 0.0, "%.1f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Maximum duration of full magnetic disturbance rejection.\nUp to this duration, heading correction is fully "
                            "disabled\nand tracked by gyroscope only. After this, correction uses\nincreased time constant "
                            "(magRejectionFactor). Default: 60.0");
                    ImGui::InputDouble("Mag rejection factor", &params.vqf_magRejectionFactor, 0.0, 0.0, "%.2f");
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip(
                            "Factor by which to slow heading correction during long disturbed phases.\nAfter magMaxRejectionTime of full "
                            "rejection, correction uses\nthis factor to increase the time constant. Default: 2.0");
                    ImGui::TreePop();
                }
            } // end if (params.use_vqf)

            ImGui::PopItemWidth();
        }
        ImGui::NewLine();
        if (!step_1_done)
        {
            if (ImGui::Button("Load data"))
            {
                openData("", false, false);
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Select folder containing IMU *.csv and LiDAR *.laz files produced by MANDEYE (e.g.: 'continousScanning_*')");
        }
        if (step_1_done && !step_2_done)
        {
            if (ImGui::Button("Compute all"))
                startPipeline("", true, false);

            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Press this button for automatic LiDAR odometry calculation -> it will produce trajectory");
        }

        if (step_1_done && step_2_done)
        {
            if (ImGui::Button("Point cloud consistency and trajectory smoothness"))
            {
                std::string error;
                if (run_consistency(worker_data, params, error))
                    trajectory_points_dirty = true;
                else
                    pfd::message(
                        "Point cloud consistency",
                        "Consistency failed, trajectory not changed:\n" + error,
                        pfd::choice::ok,
                        pfd::icon::error)
                        .result();
            }
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::Text("This process makes trajectory smooth, point cloud will be more consistent");
                ImGui::Text("Press optionally before pressing 'Save result'");
                ImGui::EndTooltip();
            }

            ImGui::SameLine();
            ImGui::Checkbox("Use multiple Gaussians for each bucket", &params.use_mutliple_gaussian);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Multiple Gaussians suppose to work better in floor plan indoor scenarios (multiple neighbouring rooms)");

            if (ImGui::Button("Save result"))
                startPipeline("", false, true);
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::Text("Press this button for saving resulting trajectory and point clouds");
                ImGui::Text("as single session for 'multi_view_tls_registration_step_2' program");
                ImGui::EndTooltip();
            }
        }
        if (step_1_done && step_2_done)
        {
            if (ImGui::Button("Save all point clouds to single las/laz file"))
            {
                const auto output_file_name = mandeye::fd::SaveFileDialog("Save las/laz file", mandeye::fd::LAS_LAZ_filter, ".laz");

                if (output_file_name.size() > 0)
                {
                    std::string error;
                    if (session.fill_session_from_worker_data(worker_data, false, true, true, params.threshould_output_filter, error))
                        // save_all_to_las(session, output_file_name, false);
                        save_all_to_las(session, output_file_name, true, true);
                    else
                        export_failed("Save point clouds", error);
                }
            }
        }
        if (!simple_gui)
        {
            ImGui::NewLine();
            ImGui::Checkbox("Use robust and accurate lidar odometry", &params.use_robust_and_accurate_lidar_odometry);

            if (params.use_robust_and_accurate_lidar_odometry)
            {
                ImGui::PushItemWidth(ImGuiNumberWidth);
                ImGui::InputDouble("Distance bucket [m]", &params.distance_bucket, 0.0, 0.0, "%.3f");
                ImGui::InputDouble("Polar angle [deg]", &params.polar_angle_deg, 0.0, 0.0, "%.3f");
                ImGui::InputDouble("Azimutal angle [deg]", &params.azimutal_angle_deg, 0.0, 0.0, "%.3f");
                ImGui::InputInt("Number of iterations", &params.robust_and_accurate_lidar_odometry_iterations);
                // ImGui::InputDouble("Max distance lidar", &params.max_distance_lidar);
                ImGui::PopItemWidth();
            }

            ImGui::NewLine();

            ImGui::Text("Rigid ICP using spherical coordinates");
            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("Distance bucket [m]##ricp", &params.distance_bucket_rigid_sf, 0.0, 0.0, "%.3f");
            ImGui::InputDouble("Polar angle [deg]##ricp", &params.polar_angle_deg_rigid_sf, 0.0, 0.0, "%.3f");
            ImGui::InputDouble("azimutal angle [deg]##ricp", &params.azimutal_angle_deg_rigid_sf, 0.0, 0.0, "%.3f");
            ImGui::InputInt("Number of iterations##ricp", &params.robust_and_accurate_lidar_odometry_rigid_sf_iterations);
            ImGui::InputDouble("Max distance [m]##ricp", &params.max_distance_lidar_rigid_sf, 0.0, 0.0, "%.2f");
            ImGui::PopItemWidth();

            ImGui::NewLine();

            ImGui::Text("Rigid spherical feature sigmas [m] / [deg]:");
            ImGui::PushItemWidth(ImGuiNumberWidth);
            ImGui::InputDouble("x##rgdsfs", &params.rgd_sf_sigma_x_m, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(xText);
            ImGui::SameLine();
            ImGui::InputDouble("om##rgdsfs", &params.rgd_sf_sigma_om_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(omText);

            ImGui::InputDouble("y##rgdsfs", &params.rgd_sf_sigma_y_m, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(yText);
            ImGui::SameLine();
            ImGui::InputDouble("fi##rgdsfs", &params.rgd_sf_sigma_fi_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(fiText);

            ImGui::InputDouble("z##rgdsfs", &params.rgd_sf_sigma_z_m, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(zText);
            ImGui::SameLine();
            ImGui::InputDouble("ka##rgdsfs", &params.rgd_sf_sigma_ka_deg, 0.0, 0.0, "%.3f");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(kaText);

            ImGui::PopItemWidth();

            ImGui::NewLine();

            if (ImGui::Button("Save trajectory to ASCII (x y z)"))
            {
                std::string output_file_name = "";
                output_file_name = mandeye::fd::SaveFileDialog("Save trajectory", {}, "");
                std::cout << "File to save: '" << output_file_name << "'" << std::endl;

                if (output_file_name.size() > 0)
                {
                    save_trajectory_to_ascii(worker_data, output_file_name);
                }
            }

            ImGui::NewLine();
            ImGui::Text("Reference point clouds for initial alignment:");

            static std::vector<std::string> input_file_names;

            if (ImGui::Button("Load laz/las files"))
            {
                input_file_names = mandeye::fd::OpenFileDialog("Load laz/las files", mandeye::fd::LAS_LAZ_filter, true);
                if (input_file_names.size() > 0)
                {
                    show_reference_points = true;
                    load_reference_point_clouds(input_file_names, params);
                }
            }

            if (ImGui::Button("Set parameters for drone with Ouster (https://ntu-aris.github.io/ntu_viral_dataset/)"))
            {
                params.decimation = 1.0;
                params.in_out_params_indoor.resolution_X = 1.0;
                params.in_out_params_indoor.resolution_Y = 1.0;
                params.in_out_params_indoor.resolution_Z = 1.0;

                params.in_out_params_outdoor.resolution_X = 2.0;
                params.in_out_params_outdoor.resolution_Y = 2.0;
                params.in_out_params_outdoor.resolution_Z = 2.0;
            }

            if (!input_file_names.empty())
            {
                ImGui::Checkbox("Show points", &show_reference_points);
                ImGui::SameLine();
                // ImGui::Checkbox("Show buckets ", &show_reference_buckets);
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputInt("Downsamplingn###ref", &dec_reference_points);

                if (ImGui::Button("Filter reference buckets"))
                {
                    filter_reference_buckets(params);
                }
            }

            if (params.initial_points.size() > 0)
            {
                ImGui::NewLine();
                ImGui::Text("Manipulate initial transformation:");
                ImGui::Checkbox("Show gizmo", &initial_transformation_gizmo);
                // gizmo_stretch_interval
                if (initial_transformation_gizmo)
                {
                    m_gizmo[0] = (float)params.m_g(0, 0);
                    m_gizmo[1] = (float)params.m_g(1, 0);
                    m_gizmo[2] = (float)params.m_g(2, 0);
                    m_gizmo[3] = (float)params.m_g(3, 0);
                    m_gizmo[4] = (float)params.m_g(0, 1);
                    m_gizmo[5] = (float)params.m_g(1, 1);
                    m_gizmo[6] = (float)params.m_g(2, 1);
                    m_gizmo[7] = (float)params.m_g(3, 1);
                    m_gizmo[8] = (float)params.m_g(0, 2);
                    m_gizmo[9] = (float)params.m_g(1, 2);
                    m_gizmo[10] = (float)params.m_g(2, 2);
                    m_gizmo[11] = (float)params.m_g(3, 2);
                    m_gizmo[12] = (float)params.m_g(0, 3);
                    m_gizmo[13] = (float)params.m_g(1, 3);
                    m_gizmo[14] = (float)params.m_g(2, 3);
                    m_gizmo[15] = (float)params.m_g(3, 3);
                }
                else
                {
                    if (ImGui::Button("Align to reference"))
                    {
                        for (int i = 0; i < 30; i++)
                        {
                            align_to_reference(params.in_out_params_indoor, params.initial_points, params.m_g, params.buckets_indoor);
                        }
                    }
                }
            }

            if (worker_data.size() > 0)
            {
                ImGui::NewLine();

                ImGui::Text("Scans selection:");

                ImGui::Text("index from: ");
                ImGui::SameLine();
                ImGui::PushItemWidth(ImGuiNumberWidth);
                ImGui::SliderInt("##fs", &index_begin, 0, index_end);
                ImGui::SameLine();
                ImGui::InputInt("##fi", &index_begin, 1, 5);
                if (index_begin < 0)
                    index_begin = 0;
                if (index_begin >= index_end)
                    index_begin = std::min(index_end, static_cast<int>(worker_data.size() - 1));

                ImGui::SameLine();
                ImGui::Text(" to: ");
                ImGui::SameLine();

                int prev = index_end;
                ImGui::SliderInt("##ts", &index_end, index_begin, static_cast<int>(worker_data.size() - 1));
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("max %zu", worker_data.size() - 1);
                ImGui::SameLine();
                ImGui::InputInt("##ti", &index_end, 1, 5);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("max %zu", worker_data.size() - 1);
                if (index_end < index_begin)
                    index_end = index_begin;
                if (index_end >= worker_data.size() - 1)
                    index_end = worker_data.size() - 1;
                if (prev != index_end)
                {
                    stretch_gizmo_m = worker_data[index_end].intermediate_trajectory[0];
                }

                ImGui::PopItemWidth();

                ImGui::Text("Selection: ");
                if (ImGui::Button("Select all"))
                {
                    for (size_t k = 0; k < worker_data.size(); k++)
                    {
                        worker_data[k].show = true;
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Unselect"))
                {
                    for (size_t k = 0; k < worker_data.size(); k++)
                    {
                        worker_data[k].show = false;
                    }
                }

                ImGui::Text("Select scans from range:");
                ImGui::SameLine();
                if (ImGui::Button("<from, to>"))
                {
                    for (size_t k = 0; k < worker_data.size(); k++)
                        worker_data[k].show = (k >= index_begin && k <= index_end);
                }

                if (ImGui::Button("<from - 1, to - 1>"))
                {
                    if (index_begin > 1 && index_end > 1)
                    {
                        index_begin--;
                        index_end--;

                        for (size_t k = 0; k < worker_data.size(); k++)
                            worker_data[k].show = (k >= index_begin && k <= index_end);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("<from + 1, to + 1>"))
                {
                    if (index_begin + 1 < worker_data.size() && index_end + 1 < worker_data.size())
                    {
                        index_begin++;
                        index_end++;

                        for (size_t k = 0; k < worker_data.size(); k++)
                            worker_data[k].show = (k >= index_begin && k <= index_end);
                    }
                }

                if (ImGui::Button("from - 10, to - 10>"))
                {
                    if (index_begin > 10 && index_end > 10)
                    {
                        index_begin -= 10;
                        index_end -= 10;

                        for (size_t k = 0; k < worker_data.size(); k++)
                            worker_data[k].show = (k >= index_begin && k <= index_end);
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("<from + 10, to + 10>"))
                {
                    if (index_begin + 10 < worker_data.size() && index_end + 10 < worker_data.size())
                    {
                        index_begin += 10;
                        index_end += 10;

                        for (size_t k = 0; k < worker_data.size(); k++)
                            worker_data[k].show = (k >= index_begin && k <= index_end);
                    }
                }

                if (ImGui::Button("Export selected scans"))
                {
                    auto output_file_name = mandeye::fd::SaveFileDialog("Save las/laz file", mandeye::fd::LAS_LAZ_filter, ".laz");
                    Eigen::Affine3d pose;
                    if (output_file_name.size() > 0)
                    {
                        std::string error;
                        if (session.fill_session_from_worker_data(worker_data, true, false, false, params.threshould_output_filter, error))
                            save_all_to_las(session, output_file_name, false, true);
                        else
                            export_failed("Export selected scans", error);
                    }
                    // TODO: give value to pose even if output_file_name is wrong

                    std::cout << "----------------------------------------" << std::endl;
                    std::cout << "please add following lines to RESSO file:" << std::endl;
                    std::cout << fs::path(output_file_name).filename() << "(!!!please remove brackets!!!)" << std::endl;
                    std::cout << pose.matrix() << std::endl;

                    std::cout << "example RESSO file" << std::endl;
                    std::cout << ".................................................." << std::endl;
                    std::cout << "3" << std::endl
                              << "scan_0.laz" << std::endl
                              << "0.999775 0.000552479 -0.0212158 -0.0251188" << std::endl
                              << "0.000834612 0.997864 0.0653156 -0.0381429" << std::endl
                              << "0.0212066 - 0.0653186 0.997639 -0.000757752"
                              << "0 0 0 1" << std::endl
                              << "scan_1.laz" << std::endl
                              << "0.999783 0.00178963 -0.0207603 -0.0309683" << std::endl
                              << "-0.000467341 0.99798 0.0635239 -0.0517512" << std::endl
                              << "0.0208321 -0.0635004 0.997764 0.00331449" << std::endl
                              << "0 0 0 1" << std::endl
                              << "scan_2.laz" << std::endl
                              << "0.999783 0.00163449 -0.0207736 -0.0309985" << std::endl
                              << "-0.000312224 0.997982 0.0634957 -0.0506113" << std::endl
                              << "0.0208355 -0.0634754 0.997766 0.0028499" << std::endl
                              << "0 0 0 1" << std::endl;
                    std::cout << "................................................." << std::endl;
                }

                ImGui::SameLine();

                if (ImGui::Button("Save RESSO file"))
                {
                    auto output_file_name = mandeye::fd::SaveFileDialog("Save RESSO file", {}, "");
                    std::cout << "RESSO file to save: '" << output_file_name << "'" << std::endl;

                    if (output_file_name.size() > 0)
                    {
                        session.point_clouds_container.save_poses(fs::path(output_file_name).string(), false);
                    }
                }

                if (index_end > index_begin)
                {
                    ImGui::Separator();
                    ImGui::Checkbox("Gizmo_stretch_interval", &gizmo_stretch_interval);
                }

                // gizmo_stretch_interval
                if (gizmo_stretch_interval)
                {
                    if (index_end < worker_data.size())
                    {
                        if (worker_data[index_end].intermediate_trajectory.size() > 0)
                        {
                            m_gizmo[0] = (float)stretch_gizmo_m(0, 0);
                            m_gizmo[1] = (float)stretch_gizmo_m(1, 0);
                            m_gizmo[2] = (float)stretch_gizmo_m(2, 0);
                            m_gizmo[3] = (float)stretch_gizmo_m(3, 0);
                            m_gizmo[4] = (float)stretch_gizmo_m(0, 1);
                            m_gizmo[5] = (float)stretch_gizmo_m(1, 1);
                            m_gizmo[6] = (float)stretch_gizmo_m(2, 1);
                            m_gizmo[7] = (float)stretch_gizmo_m(3, 1);
                            m_gizmo[8] = (float)stretch_gizmo_m(0, 2);
                            m_gizmo[9] = (float)stretch_gizmo_m(1, 2);
                            m_gizmo[10] = (float)stretch_gizmo_m(2, 2);
                            m_gizmo[11] = (float)stretch_gizmo_m(3, 2);
                            m_gizmo[12] = (float)stretch_gizmo_m(0, 3);
                            m_gizmo[13] = (float)stretch_gizmo_m(1, 3);
                            m_gizmo[14] = (float)stretch_gizmo_m(2, 3);
                            m_gizmo[15] = (float)stretch_gizmo_m(3, 3);
                        }
                    }

                    if (ImGui::Button("Accept Gizmo (only translation)"))
                    {
                        if (index_end < worker_data.size())
                        {
                            if (worker_data[index_end].intermediate_trajectory.size() > 0)
                            {
                                Eigen::Affine3d current_gizmo = Eigen::Affine3d::Identity();
                                current_gizmo(0, 0) = m_gizmo[0];
                                current_gizmo(1, 0) = m_gizmo[1];
                                current_gizmo(2, 0) = m_gizmo[2];
                                current_gizmo(3, 0) = m_gizmo[3];
                                current_gizmo(0, 1) = m_gizmo[4];
                                current_gizmo(1, 1) = m_gizmo[5];
                                current_gizmo(2, 1) = m_gizmo[6];
                                current_gizmo(3, 1) = m_gizmo[7];
                                current_gizmo(0, 2) = m_gizmo[8];
                                current_gizmo(1, 2) = m_gizmo[9];
                                current_gizmo(2, 2) = m_gizmo[10];
                                current_gizmo(3, 2) = m_gizmo[11];
                                current_gizmo(0, 3) = m_gizmo[12];
                                current_gizmo(1, 3) = m_gizmo[13];
                                current_gizmo(2, 3) = m_gizmo[14];
                                current_gizmo(3, 3) = m_gizmo[15];

                                auto first_pose = worker_data[index_begin].intermediate_trajectory[0];

                                Eigen::Vector3d translation = current_gizmo.translation() - first_pose.translation();

                                float number_all_nodes_inside_interval = 0;
                                for (int i = index_begin; i < index_end; i++)
                                {
                                    number_all_nodes_inside_interval += (float)worker_data[i].intermediate_trajectory.size();
                                }

                                std::vector<std::vector<Eigen::Affine3d>> all_poses;
                                for (size_t i = 0; i < worker_data.size(); i++)
                                {
                                    std::vector<Eigen::Affine3d> poses;
                                    for (size_t j = 0; j < worker_data[i].intermediate_trajectory.size(); j++)
                                    {
                                        poses.push_back(worker_data[i].intermediate_trajectory[j]);
                                    }
                                    all_poses.push_back(poses);
                                }

                                float counter = 0;

                                Eigen::Affine3d last_m = Eigen::Affine3d::Identity();

                                for (int i = index_begin; i < index_end; i++)
                                {
                                    for (size_t j = 0; j < worker_data[i].intermediate_trajectory.size(); j++)
                                    {
                                        TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(worker_data[i].intermediate_trajectory[j]);

                                        pose.px =
                                            first_pose.translation().x() + translation.x() * (counter / number_all_nodes_inside_interval);
                                        pose.py =
                                            first_pose.translation().y() + translation.y() * (counter / number_all_nodes_inside_interval);
                                        pose.pz =
                                            first_pose.translation().z() + translation.z() * (counter / number_all_nodes_inside_interval);

                                        counter += 1.0f;

                                        worker_data[i].intermediate_trajectory[j] = affine_matrix_from_pose_tait_bryan(pose);

                                        last_m = worker_data[i].intermediate_trajectory[j];
                                    }
                                }

                                for (size_t i = index_end; i < worker_data.size(); i++)
                                {
                                    for (size_t j = 0; j < worker_data[i].intermediate_trajectory.size(); j++)
                                    {
                                        Eigen::Affine3d m_update = Eigen::Affine3d::Identity();

                                        if (j == 0)
                                        {
                                            m_update = all_poses[i - 1][all_poses[i - 1].size() - 1].inverse() * all_poses[i][0];
                                        }
                                        else
                                        {
                                            m_update = all_poses[i][j - 1].inverse() * all_poses[i][j];
                                        }
                                        last_m = last_m * m_update;
                                        worker_data[i].intermediate_trajectory[j] = last_m;
                                    }
                                }
                                trajectory_points_dirty = true;
                            }
                        }
                    }
                    ImGui::Separator();
                }

                ImGui::NewLine();
                ImGui::Text("Show/hide individual scans:");

                int n_items = (int)worker_data.size();
                int digits = (n_items > 0) ? (int)std::log10(n_items - 1) + 1 : 1;

                for (int i = 0; i < n_items; i++)
                {
                    // std::string text = "[" + std::to_string(i) + "]";
                    // ImGui::Checkbox(text.c_str(), &worker_data[i].show);
                    std::stringstream ss;
                    ss << "[" << std::setw(digits) << std::setfill('0') << i << "]";

                    ImGui::Checkbox(ss.str().c_str(), &worker_data[i].show);

                    // Arrange checkboxes in rows of 5
                    if ((i + 1) % 5 != 0)
                        ImGui::SameLine();
                }
            }
        }
    }

    ImGui::End();
}

static void recording_span_gui()
{
    const auto seconds = params.run_report ? params.run_report->recordingSeconds() : std::nullopt;
    if (seconds)
        ImGui::Text("Raw recording span (IMU): %.3f s (%.2f min)", *seconds, *seconds / 60.0);
    else
        ImGui::TextDisabled("Raw recording span (IMU): awaiting timestamps");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Last minus first loaded raw IMU timestamp, including gaps. Separate from processing time.");
}

//! Balance of a matrix: red when a direction is not constrained, green when all are constrained equally. Below it, the
//! three eigenvalues in x, y, z order, each as a bar relative to the largest one.
static void balance_bars(const char* label, const Eigen::Matrix3d& information)
{
    constexpr float width = 400.0f;
    const DirectionalBalance result = directional_balance(information);
    const auto bar = [](float value, float bar_width, const char* text)
    {
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(ImColor::HSV(value / 3.0f, 0.8f, 0.7f)));
        ImGui::ProgressBar(value, ImVec2(bar_width, 0.0f), text);
        ImGui::PopStyleColor();
    };

    char text[64];
    const float balance = static_cast<float>(result.balance);
    std::snprintf(text, sizeof(text), "%s %.3f", label, balance);
    bar(balance, width, text);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "3 * smallest eigenvalue / trace\n"
            "0: a direction is not constrained, 1: all directions are constrained equally");

    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const double largest = result.eigenvalues.maxCoeff();
    for (int k = 0; k < 3; ++k)
    {
        if (k > 0)
            ImGui::SameLine();
        const double eigenvalue = result.eigenvalues[k];
        std::snprintf(text, sizeof(text), "%c %.3e", "xyz"[k], eigenvalue);
        bar(largest > 0.0 ? static_cast<float>(std::clamp(eigenvalue / largest, 0.0, 1.0)) : 0.0f, (width - 2.0f * spacing) / 3.0f, text);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Eigenvalue whose direction is closest to %c; the bar is relative to the largest\nIts direction (map axes): %.2f, %.2f, "
                "%.2f",
                "xyz"[k],
                result.directions(0, k),
                result.directions(1, k),
                result.directions(2, k));
    }
}

//! Table of a matrix. colors holds the entries scaled to [-1, 1]: red is positive, blue negative, no colour is zero.
static void matrix_table(
    const char* id, const Eigen::MatrixXd& matrix, const Eigen::MatrixXd& colors, const std::vector<const char*>& names, const char* format)
{
    const int size = static_cast<int>(matrix.rows());
    if (!ImGui::BeginTable(id, size + 1, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoHostExtendX))
        return;
    const float width = ImGui::CalcTextSize("-0.0e+00").x;
    ImGui::TableSetupColumn("");
    for (int col = 0; col < size; ++col)
        ImGui::TableSetupColumn(names[col], ImGuiTableColumnFlags_WidthFixed, width);
    ImGui::TableHeadersRow();
    for (int row = 0; row < size; ++row)
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(names[row]);
        for (int col = 0; col < size; ++col)
        {
            ImGui::TableNextColumn();
            const float value = static_cast<float>(colors(row, col));
            const float alpha = 0.75f * std::min(std::abs(value), 1.0f);
            const ImVec4 color = value > 0.0f ? ImVec4(0.85f, 0.2f, 0.15f, alpha) : ImVec4(0.15f, 0.4f, 0.9f, alpha);
            ImGui::TableSetBgColor(ImGuiTableBgTarget_CellBg, ImGui::GetColorU32(color));
            ImGui::Text(format, matrix(row, col));
        }
    }
    ImGui::EndTable();
}

//! Ellipsoid with radii proportional to 1 / eigenvalue: long in the directions that the LiDAR points constrain weakly.
static void draw_hessian_ellipsoid(const HessianEllipsoid& ellipsoid, const Eigen::Matrix3d& information, const Vector3& center)
{
    if (!ellipsoid.show)
        return;
    const DirectionalBalance balance = directional_balance(information);
    const Eigen::Vector3d radii = inverse_eigenvalue_radii(balance, hessian_ellipsoid_size);
    if (radii.isZero())
        return;
    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = balance.directions * radii.asDiagonal();
    transform.translation() = Eigen::Vector3d(center.x, center.y, center.z);
    draw_ellipse(transform, Eigen::Vector3f(ellipsoid.color.x, ellipsoid.color.y, ellipsoid.color.z));
}

static void hessian_ellipsoids_gui()
{
    ImGui::Checkbox("Show Hessian ellipsoids", &show_hessian_ellipsoids);
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Longer = weaker LiDAR constraint in that direction. Round = all directions are held equally.\n"
            "\n"
            "Radius ~ 1 / eigenvalue: 5 times longer means a 5 times smaller eigenvalue.\n"
            "Each ellipsoid is scaled to its own strongest direction, so compare shapes, not sizes.\n"
            "The length is limited to 20 times the strongest direction.\n"
            "\n"
            "The motion model is not included: a long ellipsoid is not an error, but LIO relies more on\n"
            "the motion prediction there. If it stays long over many nodes, check the trajectory for drift.");
    if (!show_hessian_ellipsoids)
        return;
    ImGui::Indent();
    for (HessianEllipsoid* ellipsoid : { &translation_ellipsoid, &rotation_ellipsoid, &normals_ellipsoid })
    {
        if (ellipsoid != &translation_ellipsoid)
            ImGui::SameLine();
        ImGui::PushID(ellipsoid);
        ImGui::Checkbox("##show", &ellipsoid->show);
        ImGui::SameLine();
        ImGui::TextColored(ellipsoid->color, "%s", ellipsoid->name);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", ellipsoid->hint);
        ImGui::PopID();
    }
    ImGui::TextDisabled("Longer = weaker LiDAR constraint in that direction");
    ImGui::SliderFloat("Ellipsoid size", &hessian_ellipsoid_size, 0.05f, 2.0f, "%.2f m");
    ImGui::Unindent();
}

//! What the LiDAR points of the last processed node constrain: bars and matrices.
static void lidar_hessian_gui()
{
    if (!ImGui::CollapsingHeader("LiDAR Hessian", ImGuiTreeNodeFlags_DefaultOpen))
        return;
    const auto latest = []
    {
        std::scoped_lock lock(trajectory_preview_mutex);
        return lidar_hessian;
    }();
    if (!latest)
    {
        ImGui::TextDisabled("Awaiting the first node");
        return;
    }
    if (latest->at_rest)
    {
        ImGui::TextDisabled("Node %zu is at rest: not optimized", latest->node + 1);
        return;
    }

    ImGui::Text("Node %zu, LiDAR only (without motion model)", latest->node + 1);
    balance_bars("Translation", latest->hessian.topLeftCorner<3, 3>());
    balance_bars("Rotation", latest->hessian.bottomRightCorner<3, 3>());
    const Eigen::Matrix3d mean_normals = latest->normals / static_cast<double>(std::max<size_t>(latest->num_normals, 1));
    balance_bars("Normals", mean_normals);

    if (ImGui::TreeNodeEx("Interpretation", ImGuiTreeNodeFlags_DefaultOpen))
    {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 400.0f);
        for (const LidarHessianNote& note : interpret_lidar_hessian(*latest))
        {
            ImGui::PushStyleColor(ImGuiCol_Text, note.warning ? ImVec4(1.0f, 0.6f, 0.2f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Text));
            ImGui::TextUnformatted(note.text.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::TextDisabled("Rules of thumb, not calibrated limits.");
        ImGui::PopTextWrapPos();
        ImGui::TreePop();
    }

    if (ImGui::TreeNodeEx("Hessian", ImGuiTreeNodeFlags_DefaultOpen))
    {
        matrix_table(
            "hessian", latest->hessian, scale_hessian_for_colors(latest->hessian), { "x", "y", "z", "rot x", "rot y", "rot z" }, "%.1e");
        ImGui::TextDisabled("Map axes [m, rad]. Red: positive, blue: negative.");
        ImGui::TreePop();
    }
    if (ImGui::TreeNodeEx("Normals", ImGuiTreeNodeFlags_DefaultOpen))
    {
        matrix_table("normals", mean_normals, mean_normals, { "x", "y", "z" }, "%.3f");
        ImGui::TextDisabled("Mean of n * n^T over %zu matched normals, unweighted", latest->num_normals);
        ImGui::TreePop();
    }
}

void progress_window()
{
    ImGui::Begin("Progress", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

    if (ImGui::SmallButton("Controls / Help (F1)"))
        info_gui = true;

    ImGui::Text(("Working directory:\n'" + working_directory + "'").c_str());
    recording_span_gui();

    // Calculate elapsed time and ETA
    double elapsedSeconds = params.run_report ? params.run_report->stageSeconds(RunReport::Stage::Odometry, true) : 0;
    loElapsedSeconds.store(elapsedSeconds);

    float progress = loProgress.load();
    double estimatedTimeRemaining = 0.0;

    if (progress > 0.01f && progress < 100.0f)
    { // Only estimate when we have meaningful progress
        double totalEstimatedTime = elapsedSeconds / progress;
        estimatedTimeRemaining = totalEstimatedTime - elapsedSeconds;
        loEstimatedTimeRemaining.store(estimatedTimeRemaining);
    }

    // Format progress text with time information
    char progressText[256];
    char timeInfo[512];

    if (progress > 0.01f)
    {
        std::string completionTime = formatCompletionTime(estimatedTimeRemaining);
        snprintf(progressText, sizeof(progressText), "Processing: %.1f%%", progress * 100.0f);
        snprintf(
            timeInfo,
            sizeof(timeInfo),
            "Odometry (without pauses): %s | Remaining: %s | Estimated finish: ~%s",
            formatTime(elapsedSeconds).c_str(),
            formatTime(estimatedTimeRemaining).c_str(),
            completionTime.c_str());
    }
    else
    {
        snprintf(progressText, sizeof(progressText), "Processing: %.1f%%", progress * 100.0f);
        snprintf(
            timeInfo,
            sizeof(timeInfo),
            "Odometry (without pauses): %s | Calculating completion time...",
            formatTime(elapsedSeconds).c_str());
    }

    if (params.run_report && params.run_report->live().stage == "export")
        snprintf(progressText, sizeof(progressText), "Writing results...");
    ImGui::ProgressBar(progress, ImVec2(-1.0f, 0.0f), progressText);
    ImGui::Text("%s", timeInfo);
    resources_gui();
    lidar_hessian_gui();

    ImGui::SliderFloat("Resume after inactivity", &trajectory_follow.idleSeconds, 1.f, 30.f, "%.0f s");
    if (!loComputing)
        ImGui::TextDisabled("Camera: automatic following off (double right click to return)");
    else
        ImGui::TextUnformatted(
            trajectory_follow.exploring() ? "Camera: exploring (double right click to return)" : "Camera: smooth following");

#ifdef _WIN32
    // Update Windows taskbar progress
    if (progress > 0.01f && progress < 1.0f)
    {
        SetTaskbarProgress(progress);
    }
    else if (progress >= 1.0f)
    {
        ClearTaskbarProgress();
    }
#endif

    ImGui::NewLine();

    if (loQuitting)
        ImGui::TextColored(ImVec4(1.f, 0.6f, 0.2f, 1.f), "Quitting: waiting for the current worker to finish...");
    else if (params.run_report && params.run_report->live().stage != "odometry")
        ImGui::Text("Finishing output...");
    else if (!loPause)
    {
        if (ImGui::Button("Pause"))
            loPause.store(true);

        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("Pausing calculation will not save intermediate state!");
            ImGui::Text("You can't resume if you close the program!");
            ImGui::EndTooltip();
        }
    }
    else
    {
        if (ImGui::Button("Resume"))
            loPause.store(false);
    }
    ImGui::SameLine();
    ImGui::Text("Also check console for progress..");

    ImGui::Checkbox("Show reference buckets indoor", &show_reference_buckets_indoor);
    ImGui::Checkbox("Show reference buckets outdoor", &show_reference_buckets_outdoor);
    ImGui::Checkbox("Show initial points", &show_initial_points);
    ImGui::Checkbox("Intensity shading", &intensity_shading);
    ImGui::Checkbox("Show trajectory", &show_trajectory);
    ImGui::Checkbox("Show trajectory as axes", &show_trajectory_as_axes);
    ImGui::Checkbox("Show prediction vectors", &show_prediction_vectors);
    hessian_ellipsoids_gui();
    ImGui::Checkbox("Show intermediate trajectory prediction axes", &intermediate_trajectory_prediction_axes);
    ImGui::Checkbox("Show without filtered buckets", &show_without_filtered_buckets);
    ImGui::Checkbox("Show normal vectors indoor", &show_normal_vectors_indoor);
    ImGui::Checkbox("Show normal vectors outdoor", &show_normal_vectors_outdoor);
    // ImGui::Checkbox("Show covs indoor", &show_covs_indoor);
    // ImGui::Checkbox("Show covs outdoor", &show_covs_outdoor);

    ImGui::End();
}

//! Hands paths to the recording kind that reads them: its options window when it has one, otherwise the pipeline, which
//! opens them in the worker.
void openRecording(const std::vector<fs::path>& paths, bool compute = true, bool save = true)
{
    if (paths.empty())
        return;
    const auto kind = RecordingSourceFactory::find(paths);
    if (!kind)
    {
        std::lock_guard lock(completionMutex);
        completionMessage =
            "No recording kind reads '" + paths.front().string() + "'" + (paths.size() > 1 ? " and the other dropped paths" : "");
        return;
    }
    if (auto ui = kind->configure(paths))
    {
        source_open_error.clear();
        source_config_ui = std::move(ui);
        source_config_compute = compute;
        source_config_save = save;
        return;
    }
    pending_kind = kind;
    pending_paths = paths;
    startPipeline(recording_folder(paths).string(), compute, save);
}

//! folder: recording folder to process; empty asks for one with a folder dialog.
//! Loading and processing share one owned worker; drawing is suspended only during initial preparation.
void openData(const std::string& folder, bool compute, bool save)
{
    const std::string input_folder_name = folder.empty() ? mandeye::fd::SelectFolder("Select Mandeye data folder") : folder;
    if (!input_folder_name.empty())
        openRecording({ fs::path(input_folder_name) }, compute, save);
}

//! Asks for recording files of any registered kind and opens them.
void openRecordingFiles()
{
    const auto files = mandeye::fd::OpenFileDialog("Select recording", RecordingSourceFactory::fileFilters(), true);
    openRecording(std::vector<fs::path>(files.begin(), files.end()));
}

void startPipeline(const std::string& folder, bool compute, bool save)
{
    if (loRunning)
        return;
    pendingFolder = folder;
    pendingCompute = compute;
    pendingSave = save;
    pipelinePending = true;
}

//! Options window of the recording kind being opened; its Open button starts the pipeline.
static void source_config_window()
{
    bool open = true;
    ImGui::Begin(source_config_ui->title().c_str(), &open, ImGuiWindowFlags_AlwaysAutoResize);
    if (source_config_ui->draw())
    {
        auto source = source_config_ui->open(source_open_error);
        if (source)
        {
            pending_recording = std::move(source);
            startPipeline(pending_recording->workingDirectory().string(), source_config_compute, source_config_save);
            open = false;
        }
    }
    if (!source_open_error.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", source_open_error.c_str());
    ImGui::End();
    if (!open)
        source_config_ui.reset();
}

static void launchPipeline(const std::string& folder, bool compute, bool save)
{
    if (loRunning)
        return;
    if (pipelineThread.joinable())
        pipelineThread.join();
    is_settings_gui = false;
    info_gui = false;
    loPause = false;
    loParked = false;
    loProgress = 0;
    loComputing = false;
    trajectory_follow.reset(GetTime());
    {
        std::scoped_lock lock(trajectory_preview_mutex);
        processing_head.reset();
        lidar_hessian.reset();
    }
    loQuitting = false;
    if (!folder.empty())
    {
        // Dispose the previous run before changing the shared report/data pointers.
        if (params.run_report && !params.working_directory_cache.empty())
            remove_cache(params);
        params.run_report = std::make_shared<RunReport>(folder, params.points_global_spill_directory, "gui");
        params.load_progress = std::make_shared<LoadProgress>();
        step_1_done = step_2_done = false;
        calculations_failed = false;
        pendingLoadFolder = folder;
        SetWindowTitle((winTitle + " - " + fs::path(folder).filename().string()).c_str());
    }
    if (folder.empty())
        publish_trajectory_preview(worker_data, true);
    loLoading = !folder.empty();
    loRunning = true;
    pipelineThread = std::thread(
        [folder, compute, save]
        {
            try
            {
                if (!folder.empty())
                    step1(folder, loPause);
                if (!folder.empty() && !step_1_done)
                    throw std::runtime_error("Initial preparation failed");
                loLoading = false; // release publishes the completed initial geometry to display()
                if (loQuitting)
                {
                    if (params.run_report)
                        params.run_report->finishOperation("cancelled");
                }
                else
                {
                    if (compute)
                    {
                        loComputing = true;
                        step2(loPause);
                        loComputing = false;
                        if (!step_2_done)
                            throw std::runtime_error("Odometry failed");
                    }
                    if (loQuitting)
                    {
                        if (params.run_report)
                            params.run_report->finishOperation("cancelled");
                    }
                    else if (save)
                    {
                        outwd = get_next_result_path(working_directory);
                        const bool success = save_result(worker_data, params, outwd, 0);
                        std::lock_guard lock(completionMutex);
                        completionMessage = std::string(success ? "Results saved to: " : "Export incomplete: ") + outwd.string() + "\n" +
                            "Calculated trajectory length: " + std::to_string(params.total_length_of_calculated_trajectory) + " m\n" +
                            params.run_report->summary() + "Report: HDMapping_results_*.json";
                    }
                    else if (params.run_report)
                        params.run_report->finishOperation(compute ? "processed" : "prepared");
                }
            } catch (const std::exception& error)
            {
                // Loading a folder starts a new run report, so its errors are this run's reasons for the failure.
                const auto reasons = params.run_report && !folder.empty() ? params.run_report->errors() : std::vector<std::string>{};
                if (params.run_report)
                {
                    params.run_report->fail(error.what());
                    params.run_report->finishOperation("failed");
                }
                std::lock_guard lock(completionMutex);
                completionMessage = std::string("Operation failed: ") + error.what();
                for (const auto& reason : reasons)
                    completionMessage += "\n" + reason;
                try
                {
                    const fs::path input = folder.empty() ? fs::path(working_directory) : fs::path(folder);
                    // a folder that is not writable gets no failure report: the popup is the report
                    if (!dynamic_cast<const NotWritableError*>(&error) && fs::is_directory(input))
                    {
                        const auto output = get_next_result_path(input.string());
                        if (save_failed_run_report(params, output, error.what()))
                            completionMessage += "\nFailure report: " + output.string();
                    }
                } catch (const std::exception&)
                {
                    completionMessage += "\nCould not save failure report.";
                }
            }
            loComputing = false;
            loLoading = false;
            loRunning = false;
        });
}

bool step1(
    const std::string& folder,
    LidarOdometryParams& params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    std::string& working_directory,
    Trajectory& trajectory,
    std::vector<WorkerData>& worker_data,
    const std::atomic<bool>& loPause)
{
    // any registered recording kind, opened with its default options (the GUI lets the user choose them)
    const std::vector<fs::path> paths{ fs::path(folder) };
    params.run_report = std::make_shared<RunReport>(recording_folder(paths), params.points_global_spill_directory, "cli");
    check_output_folders(recording_folder(paths), params.session_cache_choice); // before anything is loaded
    RunReport::Scope discovery(params.run_report.get(), RunReport::Stage::Loading);

    const auto kind = RecordingSourceFactory::find(paths);
    if (!kind)
    {
        std::cerr << "No recording kind reads '" << folder << "'" << std::endl;
        return false;
    }
    std::string error;
    const auto source = kind->open(paths, error);
    discovery.finish();
    if (!source)
    {
        std::cerr << "Cannot read '" << folder << "' as " << kind->name() << ": " << error << std::endl;
        return false;
    }
    InputFileSpans spans;
    if (load_data(source, params, pointsPerFile, imu_data, spans))
    {
        working_directory = source->workingDirectory().string();
        calculate_trajectory(trajectory, imu_data, params, full_debug_messages);
        if (!compute_step_1(pointsPerFile, params, trajectory, worker_data, loPause))
            return false;
        release_raw_clouds(pointsPerFile, params); // nothing after step 1 reads them
        std::cout << "step_1_done" << std::endl;
        return true;
    }
    return false;
}

bool step2(std::vector<WorkerData>& worker_data, LidarOdometryParams& params, const std::atomic<bool>& loPause)
{
    double ts_failure = 0.0;
    std::atomic<float> loProgress;
    std::atomic<bool> parked{ false };
    return compute_step_2(worker_data, params, ts_failure, loProgress, loPause, full_debug_messages, parked);
}

//! Window close: while odometry runs, ask first. A confirmed quit pauses the run and keeps the
//! window open until display() sees the run parked or finished (quit_abandoned_run()).
bool confirm_close()
{
    if (!loRunning)
        return true;
    if (loQuitting)
        return false;
    pfd::message message(
        "Lidar odometry is running",
        "Close after reaching a safe boundary? Unfinished processing is abandoned; an export already in progress finishes before cache "
        "cleanup.",
        pfd::choice::yes_no,
        pfd::icon::warning);
    if (message.result() != pfd::button::yes)
        return false;
    loQuitting = true;
    if (!loLoading)
        loPause.store(true);
    return false;
}

//! Menu bar entry next to "Load & process scanning": shows where the cache goes and picks another location for this
//! session. The menu bar is hidden during a run, so the location cannot change under one.
static void cache_location_menu()
{
    const CacheLocation location = current_cache_location({}, params.session_cache_choice);
    const char* kind = location.kind == CacheKind::DataFolder ? "data folder"
        : location.kind == CacheKind::SystemTemp              ? "system temp"
                                                              : "custom";
    const std::string title = std::string("Cache: ") + kind + "###cache_location";
    if (ImGui::BeginMenu(title.c_str()))
    {
        ImGui::TextDisabled("Where step 1 keeps its intermediate files (%s)", cache_source_label(location.source));
        if (location.kind == CacheKind::DataFolder)
            ImGui::TextUnformatted("Next to the data: <data folder>/cache_<time>_<process id>");
        else
        {
            const std::u8string base = location.base.u8string();
            ImGui::TextUnformatted(std::string(base.begin(), base.end()).c_str());
            std::error_code error;
            const auto space = fs::space(location.base, error);
            if (error)
                ImGui::TextDisabled("Free space unknown (%s)", error.message().c_str());
            else
                ImGui::Text("Free: %.1f GiB", static_cast<double>(space.available) / (1024.0 * 1024.0 * 1024.0));
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Data folder", nullptr, location.kind == CacheKind::DataFolder))
            params.session_cache_choice = CacheChoice{ CacheKind::DataFolder, {} };
        if (ImGui::MenuItem("System temporary folder", nullptr, location.kind == CacheKind::SystemTemp))
            params.session_cache_choice = CacheChoice{ CacheKind::SystemTemp, {} };
        if (ImGui::MenuItem("Custom folder...", nullptr, location.kind == CacheKind::Custom))
        {
            const std::string folder = mandeye::fd::SelectFolder("Select the cache location");
            if (!folder.empty())
                params.session_cache_choice = CacheChoice{ CacheKind::Custom, fs::path(folder) };
        }
        ImGui::EndMenu();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Cache location for intermediate files (gigabytes for long recordings). Set HD_MAPPING_CACHE_DIR to change the default.");
}

//! The detached run thread can't be joined and still uses the globals, so the process ends
//! without destructors, after removing the cache the parked (or finished) run no longer reads.
static void quit_abandoned_run()
{
    if (params.run_report && (loParked || params.run_report->live().status == "cancelled"))
    {
        params.run_report->finishOperation("cancelled");
        try
        {
            const fs::path input = working_directory.empty() ? fs::path(pendingLoadFolder) : fs::path(working_directory);
            if (fs::is_directory(input))
                save_run_status_report(params, get_next_result_path(input.string()), "cancelled", "");
        } catch (const std::exception& error)
        {
            std::cerr << "Cancellation report: " << error.what() << '\n';
        }
    }
    remove_cache(params);
    std::_Exit(0);
}

//! UTF-8 form of a path, for ImGui labels and toml++ (which widens UTF-8 on Windows).
static std::string path_utf8(const fs::path& path)
{
    const std::u8string utf8 = path.u8string();
    return std::string(utf8.begin(), utf8.end());
}

//! Folder with the user's own parameter presets: %APPDATA%\hdmapping on Windows, $XDG_CONFIG_HOME/hdmapping or
//! ~/.config/hdmapping elsewhere. Empty if neither variable is set.
static fs::path user_presets_directory()
{
#ifdef _WIN32
    if (const wchar_t* app_data = _wgetenv(L"APPDATA"); app_data && *app_data)
        return fs::path(app_data) / "hdmapping";
#else
    if (const char* xdg_config = std::getenv("XDG_CONFIG_HOME"); xdg_config && *xdg_config)
        return fs::path(xdg_config) / "hdmapping";
    if (const char* home = std::getenv("HOME"); home && *home)
        return fs::path(home) / ".config" / "hdmapping";
#endif
    return {};
}

//! The .toml files in @p directory, sorted by name. Empty if the folder is missing or unreadable.
static std::vector<fs::path> list_user_presets(const fs::path& directory)
{
    std::vector<fs::path> presets;
    try
    {
        if (directory.empty() || !fs::is_directory(directory))
            return presets;
        for (const auto& entry : fs::directory_iterator(directory))
            if (entry.is_regular_file() && entry.path().extension() == ".toml")
                presets.push_back(entry.path());
    } catch (const fs::filesystem_error& error)
    {
        std::cerr << "User presets: " << error.what() << std::endl;
    }
    std::sort(presets.begin(), presets.end());
    return presets;
}

void display()
{
    if (pipelinePending)
    {
        pipelinePending = false;
        launchPipeline(pendingFolder, pendingCompute, pendingSave);
    }
    if (loQuitting && (loParked || !loRunning))
        quit_abandoned_run();

    if (loLoading)
    {
        ClearBackground(LIGHTGRAY);
        rlImGuiBegin();
        if (ImGui::IsKeyPressed(ImGuiKey_F1, false))
            info_gui = !info_gui;
        ImGui::Begin("Loading data", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
        if (ImGui::SmallButton("Controls / Help (F1)"))
            info_gui = true;
        ImGui::Text("Loading and preparing: %s", pendingLoadFolder.c_str());
        load_progress_gui();
        recording_span_gui();
        resources_gui();
        ImGui::End();
        if (info_gui)
        {
            infoLines[infoLines.size() - 2] = "Preparing data: " + pendingLoadFolder;
            info_window(infoLines, appShortcuts);
        }
        rlImGuiEnd();
        return; // initial_points, m_g and buckets are being initialized; never read them concurrently
    }
    if (!loRunning)
    {
        std::string message;
        {
            std::lock_guard lock(completionMutex);
            message.swap(completionMessage);
        }
        if (!message.empty())
        {
            if (pipelineThread.joinable())
                pipelineThread.join();
            pfd::message popup("Run report", message, pfd::choice::ok, pfd::icon::info);
            popup.result();
        }
    }
    const bool trajectory_running = loRunning.load();
    const auto [preview, head, node_hessian] = [] // retain an immutable snapshot for this whole frame
    {
        std::scoped_lock lock(trajectory_preview_mutex);
        return std::make_tuple(trajectory_preview, processing_head, lidar_hessian);
    }();
    static const std::vector<WorkerData> empty_preview;
    const auto& display_workers = !trajectory_running ? worker_data : preview ? *preview : empty_preview;

    ImGuiIO& io = ImGui::GetIO();
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());

    // every frame, so the colour from the defaults, a preset or a loaded TOML shows from the start, not only after
    // the View menu's picker has been opened
    bg_color = params.clear_color;
    ClearBackground(ColorFromNormalized(Vector4{ bg_color.x * bg_color.w, bg_color.y * bg_color.w, bg_color.z * bg_color.w, bg_color.w }));
    rlEnableDepthTest();

    rlMatrixMode(RL_PROJECTION);
    rlLoadIdentity();

    trajectory_follow.update(
        camera,
        head,
        loComputing && !loPause && !loParked,
        ImGui::IsAnyItemActive() || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel) ||
            IsMouseButtonDown(MOUSE_BUTTON_LEFT) || IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE),
        IsWindowFocused(),
        GetTime(),
        GetFrameTime());

    reshape((int)io.DisplaySize.x, (int)io.DisplaySize.y);

    viewLocal = Eigen::Affine3f::Identity();

    viewLocal.translate(rotation_center);

    viewLocal.translate(Eigen::Vector3f(translate_x, translate_y, translate_z));
    if (!lock_z)
        viewLocal.rotate(Eigen::AngleAxisf(rotate_x * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
    else
        viewLocal.rotate(Eigen::AngleAxisf(-90.0 * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
    viewLocal.rotate(Eigen::AngleAxisf(rotate_y * DEG_TO_RAD, Eigen::Vector3f::UnitZ()));

    viewLocal.translate(-rotation_center);

    rlMultMatrixf(viewLocal.matrix().data());
    captureFrameMatrices();

    showAxes();

    if (show_initial_points)
        initial_point_cache.draw(
            params.initial_points, params.initial_points_revision, 1, intensity_shading, Eigen::Vector3f(0, 1, 0), point_size, params.m_g);

#if 0 // ToDo
    for (size_t i = 0; i < worker_data.size(); i++)
    {
        if (worker_data[i].show)
        {
            glPointSize(1);
            glColor3d(0.0, 0.0, 1.0);
            glBegin(GL_POINTS);
            for (const auto &p : worker_data[i].intermediate_points)
            {
                Eigen::Vector3d pt = worker_data[i].intermediate_trajectory[p.index_pose] * p.point;
                glVertex3d(pt.x(), pt.y(), pt.z());
            }
            glEnd();
            glPointSize(1);

            glLineWidth(1);
            glBegin(GL_LINES);
            const auto &it = worker_data[i].intermediate_trajectory[0];
            glColor3f(1, 0, 0);
            glVertex3f(it(0, 3), it(1, 3), it(2, 3));
            glVertex3f(it(0, 3) + it(0, 0), it(1, 3) + it(1, 0), it(2, 3) + it(2, 0));

            glColor3f(0, 1, 0);
            glVertex3f(it(0, 3), it(1, 3), it(2, 3));
            glVertex3f(it(0, 3) + it(0, 1), it(1, 3) + it(1, 1), it(2, 3) + it(2, 1));

            glEnd();
        }
    }
#endif

    if (show_reference_points)
        reference_point_cache.draw(
            params.reference_points,
            params.reference_points_revision,
            dec_reference_points,
            intensity_shading,
            Eigen::Vector3f(1, 0, 0),
            point_size);

    const unsigned trajectory_options = (show_trajectory ? step1_render::Points : 0) | (show_trajectory_as_axes ? step1_render::Axes : 0) |
        (show_prediction_vectors ? step1_render::Predictions : 0) |
        (intermediate_trajectory_prediction_axes ? step1_render::PredictionAxes : 0);
    trajectory_cache.draw(trajectory_renderer, display_workers, preview, trajectory_running, trajectory_points_dirty, trajectory_options);

    if (show_trajectory)
    {
        rlBegin(RL_LINES);
        rlColor3f(1, 0, 0);
        if (head)
        {
            rlVertex3f(head->x - 1, head->y, head->z);
            rlVertex3f(head->x + 1, head->y, head->z);
            rlVertex3f(head->x, head->y - 1, head->z);
            rlVertex3f(head->x, head->y + 1, head->z);
            rlVertex3f(head->x, head->y, head->z - 1);
            rlVertex3f(head->x, head->y, head->z + 1);
        }
        rlEnd();
    }

    if (show_hessian_ellipsoids && head && node_hessian)
    {
        draw_hessian_ellipsoid(translation_ellipsoid, node_hessian->hessian.topLeftCorner<3, 3>(), *head);
        draw_hessian_ellipsoid(rotation_ellipsoid, node_hessian->hessian.bottomRightCorner<3, 3>(), *head);
        draw_hessian_ellipsoid(normals_ellipsoid, node_hessian->normals, *head);
    }

    const unsigned indoor_flags =
        (show_reference_buckets_indoor ? 1 : 0) | (show_normal_vectors_indoor ? 2 : 0) | (show_covs_indoor ? 4 : 0);
    const unsigned outdoor_flags =
        (show_reference_buckets_outdoor ? 1 : 0) | (show_normal_vectors_outdoor ? 2 : 0) | (show_covs_outdoor ? 4 : 0);
    indoor_bucket_cache.prepare(
        params.buckets_indoor,
        params.mutex_buckets_indoor,
        params.buckets_indoor_revision,
        indoor_flags,
        trajectory_running,
        intensity_shading,
        show_without_filtered_buckets,
        Eigen::Vector3f(1, 0, 0),
        Eigen::Vector3f(0, 1, 1));
    outdoor_bucket_cache.prepare(
        params.buckets_outdoor,
        params.mutex_buckets_outdoor,
        params.buckets_outdoor_revision,
        outdoor_flags,
        trajectory_running,
        intensity_shading,
        show_without_filtered_buckets,
        Eigen::Vector3f(0, 0, 1),
        Eigen::Vector3f(1, 0, 1));
    if (show_reference_buckets_indoor)
        drawPointVertices(indoor_bucket_cache.points, point_size);
    if (show_reference_buckets_outdoor)
        drawPointVertices(outdoor_bucket_cache.points, point_size);
    if (show_normal_vectors_indoor && (indoor_bucket_cache.built & 2))
        drawLineVertices(indoor_bucket_cache.normals);
    if (show_normal_vectors_outdoor && (outdoor_bucket_cache.built & 2))
        drawLineVertices(outdoor_bucket_cache.normals);
    if (show_covs_indoor)
        indoor_bucket_cache.drawCovariances(Eigen::Vector3f(1, 0, 0));
    if (show_covs_outdoor)
        outdoor_bucket_cache.drawCovariances(Eigen::Vector3f(0, 0, 1));

    //
    if (display_workers.size() > 0)
    {
        if (index_begin < display_workers.size())
        {
            rlBegin(RL_LINES);
            rlColor3f(1, 1, 0);
            if (display_workers[index_begin].intermediate_trajectory.size() > 0)
            {
                auto p = display_workers[index_begin].intermediate_trajectory[0].translation();
                rlVertex3f(p.x() - 1, p.y(), p.z());
                rlVertex3f(p.x() + 1, p.y(), p.z());

                rlVertex3f(p.x(), p.y() - 1, p.z());
                rlVertex3f(p.x(), p.y() + 1, p.z());

                rlVertex3f(p.x(), p.y(), p.z() - 1);
                rlVertex3f(p.x(), p.y(), p.z() + 1);
            }
            rlEnd();
        }

        if (index_end < display_workers.size())
        {
            rlBegin(RL_LINES);
            rlColor3f(0, 1, 1);
            if (display_workers[index_end].intermediate_trajectory.size() > 0)
            {
                auto p = display_workers[index_end].intermediate_trajectory[0].translation();
                rlVertex3f(p.x() - 1, p.y(), p.z());
                rlVertex3f(p.x() + 1, p.y(), p.z());

                rlVertex3f(p.x(), p.y() - 1, p.z());
                rlVertex3f(p.x(), p.y() + 1, p.z());

                rlVertex3f(p.x(), p.y(), p.z() - 1);
                rlVertex3f(p.x(), p.y(), p.z() + 1);
            }
            rlEnd();
        }
    }

    rlImGuiBegin();

    if (ImGui::IsKeyPressed(ImGuiKey_F1, false))
        info_gui = !info_gui;

    ShowMainDockSpace();

    if (!io.WantCaptureMouse)
    {
        if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Right))
            trajectory_follow.returnToHead();
        else if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        {
            const auto picked = step1_render::nearestProjectedTrajectoryPoint(
                display_workers,
                camera.frameView3D,
                camera.frameProj3D,
                Vector2{ io.MousePos.x, io.MousePos.y },
                io.DisplaySize.x,
                io.DisplaySize.y);
            if (picked)
                trajectory_follow.explore(*picked, GetTime());
        }
    }

    view_kbd_shortcuts();

    // Drag and drop: the dropped files and folders go to the recording kind that reads them (see openRecording)
    const auto dropped = takeDroppedFiles();
    if (!dropped.empty() && !loRunning && !pipelinePending)
        openRecording(std::vector<fs::path>(dropped.begin(), dropped.end()));

    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false) && !loRunning && !pipelinePending)
    {
        openData();

        // workaround
        io.AddKeyEvent(ImGuiKey_O, false);
        io.AddKeyEvent(ImGuiMod_Ctrl, false);
    }

    if (!loRunning)
    {
        if (ImGui::BeginMainMenuBar())
        {
            if (ImGui::BeginMenu("Presets"))
            {
                if (ImGui::MenuItem("1 Velocity < 8km/h, tiny spaces (default)", nullptr, (lastPar == 1)))
                {
                    lastPar = 1;

                    set_lidar_odometry_default_params(params);

                    std::cout << "clicked: Set parameters for velocity up to 8km/h, tiny spaces" << std::endl;
                }
                if (ImGui::MenuItem("2 Velocity < 8km/h, larger spaces, precise forestry (generic)", nullptr, (lastPar == 2)))
                {
                    lastPar = 2;

                    params.decimation = 0.01;
                    params.in_out_params_indoor.resolution_X = 0.1;
                    params.in_out_params_indoor.resolution_Y = 0.1;
                    params.in_out_params_indoor.resolution_Z = 0.1;

                    params.in_out_params_outdoor.resolution_X = 0.3;
                    params.in_out_params_outdoor.resolution_Y = 0.3;
                    params.in_out_params_outdoor.resolution_Z = 0.3;

                    params.filter_threshold_xy_inner = 1.0;
                    params.filter_threshold_xy_outer = 70.0;
                    params.threshould_output_filter = 1.5;

                    params.use_robust_and_accurate_lidar_odometry = false;
                    params.distance_bucket = 0.2;
                    params.polar_angle_deg = 10.0;
                    params.azimutal_angle_deg = 10.0;
                    params.robust_and_accurate_lidar_odometry_iterations = 20;

                    params.max_distance_lidar = 70.0;
                    params.nr_iter = 500;
                    params.sliding_window_trajectory_length_threshold = 10000;
                    params.real_time_threshold_seconds = 10;

                    std::cout << "clicked: Set parameters for velocity < 8km/h, larger spaces, precise forestry (generic)" << std::endl;
                }
                if (ImGui::MenuItem("3 Velocity < 30 km/h, largest open spaces, fast motion", nullptr, (lastPar == 3)))
                {
                    lastPar = 3;

                    params.decimation = 0.03;
                    params.in_out_params_indoor.resolution_X = 0.3;
                    params.in_out_params_indoor.resolution_Y = 0.3;
                    params.in_out_params_indoor.resolution_Z = 0.3;

                    params.in_out_params_outdoor.resolution_X = 0.5;
                    params.in_out_params_outdoor.resolution_Y = 0.5;
                    params.in_out_params_outdoor.resolution_Z = 0.5;

                    params.filter_threshold_xy_inner = 1.0;
                    params.filter_threshold_xy_outer = 70.0;
                    params.threshould_output_filter = 3.0;

                    params.use_robust_and_accurate_lidar_odometry = false;
                    params.distance_bucket = 0.2;
                    params.polar_angle_deg = 10.0;
                    params.azimutal_angle_deg = 10.0;
                    params.robust_and_accurate_lidar_odometry_iterations = 20;

                    params.max_distance_lidar = 70.0;
                    params.nr_iter = 500;
                    params.sliding_window_trajectory_length_threshold = 200;
                    params.real_time_threshold_seconds = 10;

                    std::cout << "clicked: Set parameters for velocity < 30 km/h, largest open spaces, fast motion" << std::endl;
                }
                ImGui::Separator();
                if (ImGui::MenuItem(
                        "4: Best accuracy, precision, and robustness (uncheck to calculate faster)",
                        nullptr,
                        params.ablation_study_use_anisotropic_weighting))
                {
                    params.ablation_study_use_anisotropic_weighting = !params.ablation_study_use_anisotropic_weighting;
                }
                ImGui::MenuItem("5: No IMU, lidar-only odometry (combine with 1-3)", nullptr, &params.lidar_only_odometry);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "For recordings without IMU data, written with a synthetic stationary IMU (e.g. ouster_pcap_to_laz "
                        "--stationary-imu): each window's rotation and translation are predicted from the previous window instead of "
                        "from the IMU.");

                ImGui::Separator();
                // User presets: parameter .toml files in the user's config folder, re-read each time the menu opens.
                static fs::path user_presets_dir;
                static std::vector<fs::path> user_presets;
                static fs::path last_user_preset; // checked while lastPar == -1
                if (ImGui::IsWindowAppearing())
                {
                    user_presets_dir = user_presets_directory();
                    user_presets = list_user_presets(user_presets_dir);
                }
                for (const auto& preset : user_presets)
                {
                    const std::string preset_path = path_utf8(preset);
                    if (ImGui::MenuItem(path_utf8(preset.stem()).c_str(), nullptr, lastPar == -1 && preset == last_user_preset))
                    {
                        try
                        {
                            TomlIO toml_io;
                            if (toml_io.LoadParametersFromTomlFile(preset_path, params))
                            {
                                lastPar = -1;
                                last_user_preset = preset;
                                std::cout << "Parameters loaded from user preset: " << preset_path << std::endl;
                            }
                            else
                                std::cerr << "Failed to load user preset: " << preset_path << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error loading user preset " << preset_path << ": " << e.what() << std::endl;
                        }
                    }
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("%s", preset_path.c_str());
                }
                if (user_presets.empty())
                {
                    ImGui::MenuItem("No user presets", nullptr, false, false);
                    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    {
                        if (user_presets_dir.empty())
                            ImGui::SetTooltip("User config folder is unknown (no APPDATA / HOME)");
                        else
                            ImGui::SetTooltip(
                                "Save parameters (Parameters > Save parameters) as .toml files in\n%s\nto list them here",
                                path_utf8(user_presets_dir).c_str());
                    }
                }

                ImGui::EndMenu();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Set parameters for MANDEYE data processing");

            if (ImGui::BeginMenu("Parameters"))
            {
                ImGui::MenuItem(
                    "Remove IMU bias from first stationary scan", nullptr, &params.use_removie_imu_bias_from_first_stationary_scan);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("IMU bias will be removed given there's a stationary period at the start of the recording");

                if (ImGui::BeginMenu("Stationary segments"))
                {
                    const StationaryMode current = parse_stationary_mode(params.stationary_mode);
                    const char* labels[] = { "Off", "Merge (one fixed node, no odometry)", "Skip map update (odometry runs)" };
                    for (int m = 0; m < 3; m++)
                        if (ImGui::MenuItem(labels[m], nullptr, static_cast<int>(current) == m))
                            params.stationary_mode = kStationaryModeNames[m];
                    ImGui::EndMenu();
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("%s", kStationaryModeTooltip);

                ImGui::MenuItem("Multithread", nullptr, &params.useMultithread);
                ImGui::SetNextItemWidth(ImGuiNumberWidth / 2);
                ImGui::InputDouble("Time threshold [s]", &params.real_time_threshold_seconds, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                {
                    ImGui::BeginTooltip();
                    ImGui::Text("Optimization timeout");
                    ImGui::Text("smaller value gives faster calculations, less precise results");
                    ImGui::Text("e.g.: 0.1 [s] will make processing time aprox equal to scan time");
                    ImGui::Text("0.3 [s] will make processing time aprox equal to 3x scan time");
                    ImGui::EndTooltip();
                }

                if (ImGui::MenuItem("Set real time performance"))
                    params.real_time_threshold_seconds = 0.1;
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("For IMU 200Hz, 20 nodes in optimization window");

                ImGui::Separator();

                ImGui::Text("Debug:");

                ImGui::MenuItem("Full processing messages", nullptr, &full_debug_messages);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Show more messages during processing in console window");
                ImGui::MenuItem("Save calibration validation file", nullptr, &params.save_calibration_validation);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Save calibrated points from first laz file in 'calibrationValidation.asc' file");
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::InputInt("Number of calibration validation points", &params.calibration_validation_points);
                ImGui::MenuItem("Save preview point clouds", nullptr, &params.save_preview_point_clouds);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Save the points of every 100th processing step to the 'preview' folder (temp_point_cloud_<n>.laz)");

                ImGui::Separator();
                if (ImGui::BeginMenu("Ablation study"))
                {
                    ImGui::MenuItem("Use planarity", nullptr, &params.ablation_study_use_planarity);
                    ImGui::MenuItem("Use norm", nullptr, &params.ablation_study_use_norm);
                    ImGui::MenuItem("Use hierarchical RGD (outer RGD turned on)", nullptr, &params.ablation_study_use_hierarchical_rgd);
                    ImGui::MenuItem("Use view point and normal vectors", nullptr, &params.ablation_study_use_view_point_and_normal_vectors);
                    ImGui::MenuItem("Use threshold '1e-6' outer RGD", nullptr, &params.ablation_study_use_threshold_outer_rgd);
                    ImGui::MenuItem("Use anisotropic weighting", nullptr, &params.ablation_study_use_anisotropic_weighting);
                    ImGui::EndMenu();
                }

                ImGui::Separator();

                ImGui::MenuItem("Saving results with index pose", nullptr, &params.save_index_pose);

                ImGui::Separator();

                if (ImGui::MenuItem("Load parameters"))
                {
                    auto input_file_names = mandeye::fd::OpenFileDialog("Load parameters file", mandeye::fd::Toml_filter, ".toml");

                    if (input_file_names.size() > 0)
                    {
                        try
                        {
                            // Use the original TomlIO class for loading parameters in GUI
                            TomlIO toml_io;
                            toml_io.LoadParametersFromTomlFile(input_file_names[0], params);
                            std::cout << "Parameters loaded from: " << input_file_names[0] << std::endl;
                        } catch (const std::exception& e)
                        {
                            std::cerr << "Error loading TOML file: " << e.what() << std::endl;
                        }
                    }
                }

                if (ImGui::MenuItem("Save parameters"))
                {
                    // Open the dialog in the user presets folder, so saved files show up in the Presets menu. The other
                    // dialogs keep opening where they did before.
                    const std::string previous_location_hint = mandeye::fd::GetLastLocationHint();
                    if (const fs::path presets_dir = user_presets_directory(); !presets_dir.empty())
                    {
                        std::error_code error;
                        fs::create_directories(presets_dir, error);
                        if (error)
                            std::cerr << "Cannot create user presets folder " << path_utf8(presets_dir) << ": " << error.message()
                                      << std::endl;
                        else
                            mandeye::fd::SetLastLocationHint(path_utf8(presets_dir));
                    }
                    auto output_file_name = mandeye::fd::SaveFileDialog("Save parameters file", mandeye::fd::Toml_filter, ".toml");
                    mandeye::fd::SetLastLocationHint(previous_location_hint);
                    std::cout << "Parameters file to save: '" << output_file_name << "'" << std::endl;

                    if (!output_file_name.empty())
                    {
                        // Use the original TomlIO class for saving parameters in GUI
                        TomlIO toml_io;
                        bool success = toml_io.SaveParametersToTomlFile(output_file_name, params);
                        if (success)
                            std::cout << "Parameters file generated: " << output_file_name << std::endl;
                        else
                            std::cerr << "Failed to save parameters." << std::endl;
                    }
                }

                ImGui::EndMenu();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Processing parameter list");

            ImGui::SameLine();
            ImGui::Dummy(ImVec2(20, 0));
            ImGui::SameLine();

            if (ImGui::Button("Load & process scanning"))
                openData();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Select folder from where to load data and start processing (" SHORTCUT_CTRL "+O), or drop the folder on the window");

            cache_location_menu();

            ImGui::SameLine();
            if (ImGui::Button("Load & process recording files"))
                openRecordingFiles();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(
                    "Select the files of a recording (e.g. a ROS1 bag or an MCAP file), set its options and start processing");

            ImGui::SameLine();
            ImGui::Dummy(ImVec2(20, 0));
            ImGui::SameLine();

            if (ImGui::BeginMenu("View"))
            {
                ImGui::BeginDisabled(!(session.point_clouds_container.point_clouds.size() > 0));
                {
                    auto tmp = point_size;
                    ImGui::SetNextItemWidth(ImGuiNumberWidth);
                    ImGui::InputInt("Points size", &point_size);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("keyboard 1-9 keys");
                    if (point_size < 1)
                        point_size = 1;
                    else if (point_size > 10)
                        point_size = 10;

                    if (tmp != point_size)
                        for (auto& point_cloud : session.point_clouds_container.point_clouds)
                            point_cloud.point_size = point_size;

                    ImGui::Separator();
                }
                ImGui::EndDisabled();

                ImGui::MenuItem("Show initial points", nullptr, &show_initial_points);
                ImGui::MenuItem("Intensity shading", nullptr, &intensity_shading);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Shade initial and reference points by LiDAR intensity");
                ImGui::MenuItem("Show trajectory", nullptr, &show_trajectory);
                ImGui::MenuItem("Show trajectory as axes", nullptr, &show_trajectory_as_axes);
                ImGui::MenuItem("Show prediction vectors", nullptr, &show_prediction_vectors);
                ImGui::MenuItem("Show Hessian ellipsoids", nullptr, &show_hessian_ellipsoids);
                ImGui::MenuItem("Show intermediate trajectory prediction axes", nullptr, &intermediate_trajectory_prediction_axes);

                ImGui::MenuItem("Show compass/ruler", "key C", &compass_ruler);

                ImGui::MenuItem("Lock Z", "Shift + Z", &lock_z, !is_ortho);

                // ImGui::MenuItem("show_covs", nullptr, &show_covs);

                ImGui::Separator();

                ImGui::Text("Colors:");

                ImGui::ColorEdit3("Background", (float*)&params.clear_color, ImGuiColorEditFlags_NoInputs);

                ImGui::Separator();

                ImGui::MenuItem("Settings", nullptr, &is_settings_gui);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Show power user settings window with more parameters");

                ImGui::EndMenu();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Scene view relevant parameters");

            camMenu();

            ImGui::SameLine(
                ImGui::GetWindowWidth() - ImGui::CalcTextSize("Info").x - ImGui::GetStyle().ItemSpacing.x * 2 -
                ImGui::GetStyle().FramePadding.x * 2);

            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4, 2));
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyleColorVec4(ImGuiCol_HeaderHovered));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImGui::GetStyleColorVec4(ImGuiCol_Header));
            if (ImGui::SmallButton("Info"))
                info_gui = !info_gui;

            ImGui::PopStyleVar(2);
            ImGui::PopStyleColor(3);

            ImGui::EndMainMenuBar();
        }
    }

    if (!loRunning && initial_transformation_gizmo)
    {
        ImGuiIO& io = ImGui::GetIO();
        // ImGuizmo -----------------------------------------------
        ImGuizmo::BeginFrame();
        ImGuizmo::Enable(true);
        ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);

        float projection[16];
        getProjectionMatrix(projection);

        float modelview[16];
        getModelviewMatrix(modelview);

        ImGuizmo::Manipulate(
            &modelview[0],
            &projection[0],
            ImGuizmo::TRANSLATE | ImGuizmo::ROTATE_Z | ImGuizmo::ROTATE_X | ImGuizmo::ROTATE_Y,
            ImGuizmo::WORLD,
            m_gizmo,
            NULL);

        params.m_g(0, 0) = m_gizmo[0];
        params.m_g(1, 0) = m_gizmo[1];
        params.m_g(2, 0) = m_gizmo[2];
        params.m_g(3, 0) = m_gizmo[3];
        params.m_g(0, 1) = m_gizmo[4];
        params.m_g(1, 1) = m_gizmo[5];
        params.m_g(2, 1) = m_gizmo[6];
        params.m_g(3, 1) = m_gizmo[7];
        params.m_g(0, 2) = m_gizmo[8];
        params.m_g(1, 2) = m_gizmo[9];
        params.m_g(2, 2) = m_gizmo[10];
        params.m_g(3, 2) = m_gizmo[11];
        params.m_g(0, 3) = m_gizmo[12];
        params.m_g(1, 3) = m_gizmo[13];
        params.m_g(2, 3) = m_gizmo[14];
        params.m_g(3, 3) = m_gizmo[15];
    }

    if (!loRunning && gizmo_stretch_interval)
    {
        ImGuiIO& io = ImGui::GetIO();
        // ImGuizmo -----------------------------------------------
        ImGuizmo::BeginFrame();
        ImGuizmo::Enable(true);
        ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);

        float projection[16];
        getProjectionMatrix(projection);

        float modelview[16];
        getModelviewMatrix(modelview);

        ImGuizmo::Manipulate(
            &modelview[0],
            &projection[0],
            ImGuizmo::TRANSLATE | ImGuizmo::ROTATE_Z | ImGuizmo::ROTATE_X | ImGuizmo::ROTATE_Y,
            ImGuizmo::WORLD,
            m_gizmo,
            NULL);

        stretch_gizmo_m(0, 0) = m_gizmo[0];
        stretch_gizmo_m(1, 0) = m_gizmo[1];
        stretch_gizmo_m(2, 0) = m_gizmo[2];
        stretch_gizmo_m(3, 0) = m_gizmo[3];
        stretch_gizmo_m(0, 1) = m_gizmo[4];
        stretch_gizmo_m(1, 1) = m_gizmo[5];
        stretch_gizmo_m(2, 1) = m_gizmo[6];
        stretch_gizmo_m(3, 1) = m_gizmo[7];
        stretch_gizmo_m(0, 2) = m_gizmo[8];
        stretch_gizmo_m(1, 2) = m_gizmo[9];
        stretch_gizmo_m(2, 2) = m_gizmo[10];
        stretch_gizmo_m(3, 2) = m_gizmo[11];
        stretch_gizmo_m(0, 3) = m_gizmo[12];
        stretch_gizmo_m(1, 3) = m_gizmo[13];
        stretch_gizmo_m(2, 3) = m_gizmo[14];
        stretch_gizmo_m(3, 3) = m_gizmo[15];
    }

    if (!loRunning && is_settings_gui)
    {
        lastPar = 0;

        settings_gui();
    }

    if (!loRunning && source_config_ui)
        source_config_window();

    if (loRunning)
        progress_window();

    cor_window();

    if (info_gui)
    {
        infoLines[infoLines.size() - 2] = "It saves session file in " + working_directory + "\\lio_result_*";
        info_window(infoLines, appShortcuts);
    }

    end3DAndDrawLabels();

    if (compass_ruler)
        drawMiniCompassWithRuler();

    static ChristmasSnow christmas_snow;
    christmas_snow.draw();

    rlImGuiEnd();
}

void on_exit()
{
    remove_cache(params); // Persist final cleanup status without repeating the export notification.
}

void mouse(int glut_button, int state, int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();

    if (state == GLUT_UP)
        mouse_buttons &= ~(1 << glut_button);
    if (!io.WantCaptureMouse)
    {
        if ((glut_button == GLUT_MIDDLE_BUTTON || glut_button == GLUT_RIGHT_BUTTON) && state == GLUT_DOWN && io.KeyCtrl)
            setNewRotationCenter(x, y);

        if (state == GLUT_DOWN)
            mouse_buttons |= 1 << glut_button;

        mouse_old_x = x;
        mouse_old_y = y;
    }
}

int main(int argc, char* argv[])
{
    spdlog::cfg::load_env_levels();
    spdlog::flush_on(spdlog::level::warn);
    set_lidar_odometry_default_params(params);

    try
    {
        if (checkClHelp(argc, argv))
        {
            std::cout << winTitle << "\n\n"
                      << "USAGE:\n"
                      << std::filesystem::path(argv[0]).stem().string() << " <input_folder> <parameter_file> <output_folder> /?\n"
                      << std::filesystem::path(argv[0]).stem().string() << " <input_folder>\n"
                      << std::filesystem::path(argv[0]).stem().string() << " --gui [<input>...]\n"
                      << std::filesystem::path(argv[0]).stem().string() << " --dump-default-params <file.toml>\n\n"
                      << "where\n"
                      << "   <input_folder>       Path where scan files are located (*.csv, *.laz, *.sn), or a ROS1 bag\n"
                      << "                        (*.bag) / MCAP file (*.mcap) with one lidar and one IMU topic\n"
                      << "   <parameter_file>     Path to TOML parameter file (*.toml)\n"
                      << "   <output_folder>      Path where processed session should be stored\n"
                      << "                        (with <input_folder> alone, default parameters are used and the\n"
                      << "                        session is stored in the next free <input_folder>/lio_result_N,\n"
                      << "                        as the GUI does)\n"
                      << "   --gui [<input>...]   Open the GUI even with inputs given; the inputs (folders, files,\n"
                      << "                        bags) open as if dropped on the window\n"
                      << "   --dump-default-params <file.toml>\n"
                      << "                        Write the default parameters to <file.toml> and exit\n"
                      << "   -h, /h, --help, /?   Show this help and exit\n\n";

            return 0;
        }

        for (int i = 1; i < argc; ++i)
        {
            if (std::string(argv[i]) == "--dump-default-params")
            {
                if (i + 1 >= argc)
                {
                    std::cerr << "--dump-default-params requires an output file (*.toml)" << std::endl;
                    return 1;
                }
                const fs::path out_file(argv[i + 1]);
                // Value-initialised, as the static `params` is: the NDT grid members carry no
                // initialisers, and a default-initialised local would dump stack garbage.
                LidarOdometryParams default_params{};
                set_lidar_odometry_default_params(default_params);
                TomlIO toml_io;
                toml_io.SaveParametersToTomlFile(out_file.string(), default_params);
                std::error_code ec;
                if (!fs::exists(out_file, ec) || fs::file_size(out_file, ec) == 0 || ec)
                {
                    std::cerr << "Could not write default parameters to: " << out_file.string() << std::endl;
                    return 1;
                }
                std::cout << "Default parameters saved to: " << out_file.string() << std::endl;
                return 0;
            }
        }

        // --gui opens the GUI whatever else is given; the remaining arguments are recordings to open in it
        std::vector<char*> gui_args{ argv[0] };
        bool force_gui = false;
        for (int i = 1; i < argc; ++i)
        {
            if (std::string(argv[i]) == "--gui")
                force_gui = true;
            else
                gui_args.push_back(argv[i]);
        }
        if (force_gui)
        {
            argc = static_cast<int>(gui_args.size());
            gui_args.push_back(nullptr);
            argv = gui_args.data();
        }

        if (argc == 2 && !force_gui) // running from command line
        {
            auto path = fs::path(argv[1]);
            if (RecordingSourceFactory::find({ path }))
            {
                // results and failure reports go next to a bag file, or into the data folder
                const fs::path input_dir = is_directory(path) ? path : path.parent_path();
                std::string working_directory;
                std::vector<WorkerData> worker_data;

                std::chrono::time_point<std::chrono::system_clock> start, end;
                start = std::chrono::system_clock::now();

                std::atomic<bool> loPause{ false };
                if (!step1(path.string(), params, pointsPerFile, imu_data, working_directory, trajectory, worker_data, loPause) ||
                    !step2(worker_data, params, loPause))
                {
                    std::cerr << "Lidar odometry failed: no point-cloud results saved" << std::endl;
                    save_failed_run_report(params, get_next_result_path(input_dir.string()), "Loading/preparation/odometry failed");
                    remove_cache(params);
                    return 1;
                }

                end = std::chrono::system_clock::now();
                std::chrono::duration<double> elapsed_seconds = end - start;
                std::cout << "Odometry finished; exporting results...\n";

                // Only the input folder was given: store the session where the GUI would,
                // in the next free lio_result_N under the working directory.
                if (working_directory.empty())
                {
                    std::cerr << "No Mandeye data could be loaded from: '" << path.string() << "'" << std::endl;
                    return 1;
                }
                const fs::path result_dir = get_next_result_path(working_directory);
                const bool success = save_result(worker_data, params, result_dir, elapsed_seconds.count());
                remove_cache(params);
                std::cout << params.run_report->summary();
                if (!success || params.run_report->live().status != "completed")
                    return 1;
                std::cout << "Results and run report saved to: '" << result_dir.string() << "'\n";
            }
        }
        else if (argc == 4 && !force_gui) // runnning from command line with custom params
        {
            // Load parameters from file using original TomlIO class
            TomlIO toml_io;
            if (!toml_io.LoadParametersFromTomlFile(argv[2], params))
                return 1;
            std::cout << "Parameters loaded OK from: " << argv[2] << std::endl;

            std::string working_directory;
            std::vector<WorkerData> worker_data;

            std::chrono::time_point<std::chrono::system_clock> start, end;
            start = std::chrono::system_clock::now();

            std::atomic<bool> loPause{ false };
            if (!step1(argv[1], params, pointsPerFile, imu_data, working_directory, trajectory, worker_data, loPause) ||
                !step2(worker_data, params, loPause))
            {
                std::cerr << "Lidar odometry failed: no point-cloud results saved" << std::endl;
                save_failed_run_report(params, argv[3], "Loading/preparation/odometry failed");
                remove_cache(params);
                return 1;
            }

            end = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end - start;
            std::cout << "Odometry finished; exporting results...\n";

            const bool success = save_result(worker_data, params, argv[3], elapsed_seconds.count());
            remove_cache(params);
            std::cout << params.run_report->summary();
            if (!success || params.run_report->live().status != "completed")
                return 1;
        }
        else // full GUI mode
        {
            std::cout << argv[0] << " input_folder parameters(*.toml) output_folder" << std::endl;

            params.publish_trajectory = publish_trajectory_preview;
            params.publish_processing_head = publish_processing_head;
            params.publish_lidar_hessian = publish_lidar_hessian;
            [[maybe_unused]] ProcessingActivity activity;
            initGL(&argc, argv, winTitle, display, mouse);
            trajectory_renderer.init();
            if (force_gui && argc > 1)
                openRecording(std::vector<fs::path>(argv + 1, argv + argc));

#ifdef _WIN32
            InitTaskbarProgress();
#endif

            mainLoop(confirm_close);
            if (pipelineThread.joinable())
                pipelineThread.join();

            trajectory_cache.clear(trajectory_renderer);
            unloadPointVertices(initial_point_cache.parts);
            unloadPointVertices(reference_point_cache.parts);
            indoor_bucket_cache.clear();
            outdoor_bucket_cache.clear();
            trajectory_renderer.shutdown();
            shutdownGL();
            on_exit();
        }
    } catch (const std::bad_alloc& e)
    {
        std::cerr << "System is out of memory : " << e.what() << std::endl;
        mandeye::fd::OutOfMemMessage();
        loPause = false;
        if (pipelineThread.joinable())
            pipelineThread.join();
        return 1;
    } catch (const std::exception& e)
    {
        std::cout << e.what();
        loPause = false;
        if (pipelineThread.joinable())
            pipelineThread.join();
        return 1;
    } catch (...)
    {
        std::cerr << "Unknown fatal error occurred." << std::endl;
        loPause = false;
        if (pipelineThread.joinable())
            pipelineThread.join();
        return 1;
    }

    return 0;
}
